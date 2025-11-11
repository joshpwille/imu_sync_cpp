#include "ism330dhcx.hpp"
#include <thread>
#include <chrono>

using namespace std::chrono_literals;

ISM330DHCX::ISM330DHCX(I2C& bus, uint8_t addr)
: bus_(bus), addr_(addr) {}

bool ISM330DHCX::write_u8(uint8_t reg, uint8_t val) {
    return bus_.write_reg(addr_, reg, &val, 1);
}
bool ISM330DHCX::read_u8(uint8_t reg, uint8_t& val) {
    return bus_.read_reg(addr_, reg, &val, 1);
}
bool ISM330DHCX::read_n(uint8_t start_reg, uint8_t* buf, size_t n) {
    return bus_.read_reg(addr_, start_reg, buf, n);
}

bool ISM330DHCX::init(double /*odr_hz*/, bool check_id) {
    // CTRL3_C: set BDU=1 and IF_INC=1 (auto-increment), leave SW_RESET=0
    if (!write_u8(REG_CTRL3_C, CTRL3C_BDU_IFINC)) return false;
    std::this_thread::sleep_for(10ms);

    // Set accel: ODR≈208 Hz, ±2g, default BW
    if (!write_u8(REG_CTRL1_XL, uint8_t(ODR_208HZ | FS_XL_2G | 0x00))) return false;

    // Set gyro:  ODR≈208 Hz, ±250 dps
    if (!write_u8(REG_CTRL2_G,  uint8_t(ODR_208HZ | FS_G_250DPS))) return false;

    std::this_thread::sleep_for(10ms);

    if (check_id) {
        uint8_t who = 0;
        if (!read_u8(REG_WHO_AM_I, who)) return false;
        // ISM330DHCX WHO_AM_I is typically 0x6B
        if (who != 0x6B) {
            // Some board variants may read 0x69/0x6A; tolerate if user disables check.
            return false;
        }
    }
    return true;
}

bool ISM330DHCX::calibrate(size_t samples, double odr_hz, bool assume_upright, Bias& out) {
    if (samples == 0 || odr_hz <= 0.0) return false;

    double dt_s = 1.0 / odr_hz;
    double ax_sum = 0, ay_sum = 0, az_sum = 0;
    double gx_sum = 0, gy_sum = 0, gz_sum = 0;

    for (size_t i = 0; i < samples; ++i) {
        float ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps;
        if (!read(ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps)) return false;
        ax_sum += ax_g; ay_sum += ay_g; az_sum += az_g;
        gx_sum += gx_dps; gy_sum += gy_dps; gz_sum += gz_dps;
        std::this_thread::sleep_for(std::chrono::duration<double>(dt_s));
    }

    out.ax_g   = float(ax_sum / samples);
    out.ay_g   = float(ay_sum / samples);
    out.az_g   = float(az_sum / samples - (assume_upright ? 1.0 : 0.0));
    out.gx_dps = float(gx_sum / samples);
    out.gy_dps = float(gy_sum / samples);
    out.gz_dps = float(gz_sum / samples);

    return true;
}

bool ISM330DHCX::read(float& ax_g, float& ay_g, float& az_g,
                       float& gx_dps, float& gy_dps, float& gz_dps)
{
    // Read gyro (6 bytes) GxL,GxH,GyL,GyH,GzL,GzH from OUTX_L_G
    uint8_t gb[6];
    if (!read_n(REG_OUTX_L_G, gb, sizeof(gb))) return false;

    // Read accel (6 bytes) AxL,AxH,AyL,AyH,AzL,AzH from OUTX_L_A
    uint8_t ab[6];
    if (!read_n(REG_OUTX_L_A, ab, sizeof(ab))) return false;

    // Convert to signed 16-bit
    int16_t gx_raw = s16(gb[1], gb[0]);
    int16_t gy_raw = s16(gb[3], gb[2]);
    int16_t gz_raw = s16(gb[5], gb[4]);

    int16_t ax_raw = s16(ab[1], ab[0]);
    int16_t ay_raw = s16(ab[3], ab[2]);
    int16_t az_raw = s16(ab[5], ab[4]);

    // Scale to LVL1 units: accel in g, gyro in dps
    float ax = ax_raw * ACC_G_PER_LSB;
    float ay = ay_raw * ACC_G_PER_LSB;
    float az = az_raw * ACC_G_PER_LSB;

    float gx = gx_raw * GYRO_DPS_PER_LSB;
    float gy = gy_raw * GYRO_DPS_PER_LSB;
    float gz = gz_raw * GYRO_DPS_PER_LSB;

    if (use_bias_) {
        ax -= bias_.ax_g; ay -= bias_.ay_g; az -= bias_.az_g;
        gx -= bias_.gx_dps; gy -= bias_.gy_dps; gz -= bias_.gz_dps;
    }

    ax_g = ax; ay_g = ay; az_g = az;
    gx_dps = gx; gy_dps = gy; gz_dps = gz;
    return true;
}
