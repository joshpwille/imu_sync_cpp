#pragma once
#include <cstdint>
#include <array>
#include <chrono>
#include "i2c_linux.hpp"

// LVL1 magnetometer driver for MMC5983MA (SparkFun 9DoF board).
// - Single-shot measurement per loop tick
// - 18-bit raw reconstruction (X,Y,Z)
// - Optional hard-iron bias subtraction
// - Configurable counts->microtesla scale (set after calibration)
// - Minimal, synchronous polling API suitable for ~200 Hz cadence

class MMC5983MA {
public:
    struct Raw {
        int32_t x; // 18-bit signed (converted from 0..262143 with mid-scale = 0)
        int32_t y;
        int32_t z;
    };
    struct uT {
        float x;
        float y;
        float z;
    };
    struct Bias {
        float x_uT{0.f};
        float y_uT{0.f};
        float z_uT{0.f};
    };

    // I2C 7-bit address (SparkFun board uses 0x30)
    explicit MMC5983MA(I2C &bus, uint8_t addr = 0x30);

    // Bring-up:
    //  - soft-reset
    //  - set measurement bandwidth (bw_sel = 0: ~100 Hz time const, 1: ~200 Hz)
    //  - enable Auto Set/Reset (reduces hysteresis)
    // Notes:
    //  - Leave continuous mode OFF at LVL1; we trigger single-shots per read().
    bool init(uint8_t bw_sel = 1 /*200Hz-like timing*/);

    // Optional: set per-axis hard-iron bias (in microtesla) to subtract on read_uT().
    void set_bias_uT(const Bias &b) { bias_ = b; }

    // Optional: set the global scale (microtesla per raw count).
    // Keep as 1.0f at first; adjust after you run a calibration.
    void set_counts_to_uT(float scale) { counts_to_uT_ = scale; }

    // Trigger single-shot measurement, poll until ready, return raw 18-bit signed counts.
    // Returns true on success; 'out' filled with signed counts (mid-scale referenced).
    bool read_raw(Raw &out);

    // Same as read_raw() but returns microtesla with bias removed and scale applied.
    bool read_uT(uT &out);

    // Optional: read the on-die temperature code (not needed at LVL1). Returns true on success.
    bool read_temperature_code(uint16_t &tout);

private:
    // ----- Register map (subset) -----
    static constexpr uint8_t REG_XOUT0    = 0x00;
    static constexpr uint8_t REG_XOUT1    = 0x01;
    static constexpr uint8_t REG_YOUT0    = 0x02;
    static constexpr uint8_t REG_YOUT1    = 0x03;
    static constexpr uint8_t REG_ZOUT0    = 0x04;
    static constexpr uint8_t REG_ZOUT1    = 0x05;
    static constexpr uint8_t REG_XYZOUT2  = 0x06; // [7:6] X[1:0], [5:4] Y[1:0], [3:2] Z[1:0]
    static constexpr uint8_t REG_TOUT     = 0x07;
    static constexpr uint8_t REG_STATUS   = 0x08;
    static constexpr uint8_t REG_CTRL0    = 0x09; // bit0 TM_M (trigger magnetic single-shot), bit3 Auto_SR_en
    static constexpr uint8_t REG_CTRL1    = 0x0A; // bit7 SW_RST, bits[5:4] BW
    static constexpr uint8_t REG_CTRL2    = 0x0B; // continuous mode (unused LVL1)
    static constexpr uint8_t REG_CTRL3    = 0x0C; // set/reset/manual (unused LVL1)

    // ----- Bits & masks -----
    static constexpr uint8_t CTRL1_SW_RST = 0x80;
    static constexpr uint8_t CTRL1_BW_SHIFT = 4;      // BW1:BW0 in bits [5:4]
    static constexpr uint8_t CTRL0_TM_M   = 0x01;     // trigger magnetic measurement (single-shot)
    static constexpr uint8_t CTRL0_AUTO_SR= 0x08;     // Auto set/reset enable
    // STATUS bits (datasheet defines Meas_M_Done; use bit0 conservatively)
    static constexpr uint8_t STATUS_MEAS_DONE = 0x01;

    // Timing
    static constexpr std::chrono::milliseconds t_soft_reset_{20};
    static constexpr std::chrono::milliseconds t_meas_nominal_{4}; // ~4ms at BW=01
    static constexpr std::chrono::milliseconds t_meas_timeout_{10};

    // Helpers
    static int32_t u18_to_s18(uint32_t raw_u18);
    bool trigger_single_shot();
    bool wait_meas_done(std::chrono::milliseconds timeout);

    // Read 7 bytes X0..Z1 + XYZOUT2 and reconstruct 18-bit unsigned per axis (0..262143)
    bool read_raw_u18(uint32_t &x_u18, uint32_t &y_u18, uint32_t &z_u18);

private:
    I2C &bus_;
    uint8_t addr_;
    Bias bias_;
    float counts_to_uT_ = 1.0f; // user-tunable global scale (µT per raw-count)
};
