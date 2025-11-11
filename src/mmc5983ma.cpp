// src/mmc5983ma.cpp
#include "mmc5983ma.hpp"
#include <thread>

// Small wrappers for I2C access (reuse your i2c_linux.hpp API)
static inline bool i2c_write_u8(I2C &bus, uint8_t addr, uint8_t reg, uint8_t val) {
    return bus.write_reg(addr, reg, &val, 1);
}
static inline bool i2c_read_u8(I2C &bus, uint8_t addr, uint8_t reg, uint8_t &val) {
    return bus.read_reg(addr, reg, &val, 1);
}
static inline bool i2c_read_n(I2C &bus, uint8_t addr, uint8_t start_reg, uint8_t *buf, size_t n) {
    return bus.read_reg(addr, start_reg, buf, n);
}

MMC5983MA::MMC5983MA(I2C &bus, uint8_t addr)
: bus_(bus), addr_(addr) {}

bool MMC5983MA::init(uint8_t bw_sel) {
    // LVL1: force known state before logging (soft reset)
    if (!i2c_write_u8(bus_, addr_, REG_CTRL1, CTRL1_SW_RST)) return false;
    std::this_thread::sleep_for(t_soft_reset_);

    // LVL1: choose short measurement time (~200 Hz meas timing) to fit 200 Hz loop cadence
    const uint8_t ctrl1_bw = static_cast<uint8_t>((bw_sel & 0x03) << CTRL1_BW_SHIFT);
    if (!i2c_write_u8(bus_, addr_, REG_CTRL1, ctrl1_bw)) return false;

    // LVL1: enable Auto Set/Reset to reduce hysteresis drift in raw logs
    uint8_t ctrl0 = 0;
    if (!i2c_read_u8(bus_, addr_, REG_CTRL0, ctrl0)) return false;
    ctrl0 = static_cast<uint8_t>((ctrl0 | CTRL0_AUTO_SR) & 0xFF);
    if (!i2c_write_u8(bus_, addr_, REG_CTRL0, ctrl0)) return false;

    // LVL1: stay in single-shot; timing is caller-controlled, no continuous mode or DRDY GPIO yet
    return true;
}

bool MMC5983MA::trigger_single_shot() {
    // LVL1: per-tick conversion; start one magnetic measurement (TM_M = 1)
    uint8_t v = 0;
    if (!i2c_read_u8(bus_, addr_, REG_CTRL0, v)) return false;
    v = static_cast<uint8_t>((v | CTRL0_TM_M) & 0xFF);
    return i2c_write_u8(bus_, addr_, REG_CTRL0, v);
}

bool MMC5983MA::wait_meas_done(std::chrono::milliseconds timeout) {
    // LVL1: poll DONE with timeout so the 200 Hz loop never blocks indefinitely
    const auto t0 = std::chrono::steady_clock::now();
    while (true) {
        uint8_t st = 0;
        if (!i2c_read_u8(bus_, addr_, REG_STATUS, st)) return false;
        if (st & STATUS_MEAS_DONE) return true; // LVL1: proceed when sample is ready
        if (std::chrono::steady_clock::now() - t0 > timeout) return false; // LVL1: let caller skip this tick
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

bool MMC5983MA::read_raw_u18(uint32_t &x_u18, uint32_t &y_u18, uint32_t &z_u18) {
    // LVL1: coherent read of one XYZ sample (7 bytes)
    uint8_t buf[7] = {0};
    if (!i2c_read_n(bus_, addr_, REG_XOUT0, buf, sizeof(buf))) return false;

    // LVL1: reconstruct 18-bit unsigned counts per datasheet bit packing
    // X: [X0(8)] [X1(8)] [XYZ2(7:6)]
    x_u18 = (static_cast<uint32_t>(buf[0]) << 10)
          | (static_cast<uint32_t>(buf[1]) << 2)
          | ((static_cast<uint32_t>(buf[6]) >> 6) & 0x03);

    // Y: [Y0(8)] [Y1(8)] [XYZ2(5:4)]
    y_u18 = (static_cast<uint32_t>(buf[2]) << 10)
          | (static_cast<uint32_t>(buf[3]) << 2)
          | ((static_cast<uint32_t>(buf[6]) >> 4) & 0x03);

    // Z: [Z0(8)] [Z1(8)] [XYZ2(3:2)]
    z_u18 = (static_cast<uint32_t>(buf[4]) << 10)
          | (static_cast<uint32_t>(buf[5]) << 2)
          | ((static_cast<uint32_t>(buf[6]) >> 2) & 0x03);

    return true;
}

int32_t MMC5983MA::u18_to_s18(uint32_t raw_u18) {
    // LVL1: center counts around 0 so logs are symmetric (hard-iron handled later)
    const int32_t mid = 1 << 17; // 131072
    return static_cast<int32_t>(raw_u18) - mid;
}

bool MMC5983MA::read_raw(Raw &out) {
    // LVL1: per-tick flow: trigger -> nominal wait -> poll DONE -> read -> center
    if (!trigger_single_shot()) return false;

    // LVL1: give ASIC a head start; fits the ~4 ms nominal conversion at BW=1
    std::this_thread::sleep_for(t_meas_nominal_);

    // LVL1: respect timeout; caller can keep its 200 Hz pacing even if mag lags
    if (!wait_meas_done(t_meas_timeout_)) {
        return false;
    }

    uint32_t x_u18=0, y_u18=0, z_u18=0;
    if (!read_raw_u18(x_u18, y_u18, z_u18)) return false;

    // LVL1: convert to signed counts centered at 0 (no calibration fused here)
    out.x = u18_to_s18(x_u18);
    out.y = u18_to_s18(y_u18);
    out.z = u18_to_s18(z_u18);
    return true;
}

bool MMC5983MA::read_uT(uT &out) {
    // LVL1: friendly-units path for logging; calibration stays optional/external
    Raw r{};
    if (!read_raw(r)) return false;

    // LVL1: apply global counts->µT scale, then subtract hard-iron bias (if set)
    const float sx = counts_to_uT_;
    const float sy = counts_to_uT_;
    const float sz = counts_to_uT_;

    out.x = r.x * sx - bias_.x_uT;
    out.y = r.y * sy - bias_.y_uT;
    out.z = r.z * sz - bias_.z_uT;
    return true;
}

bool MMC5983MA::read_temperature_code(uint16_t &tout) {
    // LVL1: optional logging hook for temp; no fusion/compensation here
    uint8_t lo = 0;
    if (!i2c_read_u8(bus_, addr_, REG_TOUT, lo)) return false;
    tout = lo;
    return true;
}
