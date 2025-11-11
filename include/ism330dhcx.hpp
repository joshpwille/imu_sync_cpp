#pragma once
#include "i2c_linux.hpp"
#include <cstdint>
#include <cstddef>

class ISM330DHCX {
public:
    struct Bias {
        // Accel in g, Gyro in dps
        float ax_g{0}, ay_g{0}, az_g{0};
        float gx_dps{0}, gy_dps{0}, gz_dps{0};
    };

    // addr: SparkFun 9DoF (ISM330DHCX) default is 0x6A (SDO=GND); use 0x6B if SDO=VDD.
    ISM330DHCX(I2C& bus, uint8_t addr = 0x6A);

    // Initialize for LVL1: ~200 Hz ODR, ±2g, ±250 dps, BDU=1, IF_INC=1.
    // Returns false on I2C error or unexpected WHO_AM_I.
    bool init(double odr_hz = 200.0, bool check_id = true);

    // Quick still-rig bias estimate at the run ODR.
    // If the board is upright during cal, set assume_upright=true to subtract +1g from Z.
    // Returns false on I2C error during sampling.
    bool calibrate(size_t samples, double odr_hz, bool assume_upright, Bias& out);

    // One coherent read of accel+gyro.
    // Outputs accel in g and gyro in dps (LVL1 units expected by the complementary filter).
    bool read(float& ax_g, float& ay_g, float& az_g,
              float& gx_dps, float& gy_dps, float& gz_dps);

    // Optionally store/apply biases inside the driver (convenience for LVL1).
    void set_bias(const Bias& b) { bias_ = b; use_bias_ = true; }
    void clear_bias()            { use_bias_ = false; }

private:
    // ---- Register map (subset) ----
    static constexpr uint8_t REG_WHO_AM_I  = 0x0F; // expect 0x6B
    static constexpr uint8_t REG_CTRL1_XL  = 0x10; // accel ODR/FS/BW
    static constexpr uint8_t REG_CTRL2_G   = 0x11; // gyro  ODR/FS
    static constexpr uint8_t REG_CTRL3_C   = 0x12; // BDU, IF_INC, SW_RESET
    static constexpr uint8_t REG_STATUS    = 0x1E;
    static constexpr uint8_t REG_OUTX_L_G  = 0x22; // GxL..GzH (6 bytes)
    static constexpr uint8_t REG_OUTX_L_A  = 0x28; // AxL..AzH (6 bytes)

    // ODR fields (CTRL1_XL/CTRL2_G bits [7:4]); choose 208 Hz for ~200 Hz loop
    static constexpr uint8_t ODR_208HZ = (0b1001u << 4);

    // FS fields (CTRL1_XL bits [3:2] accel, CTRL2_G bits [3:2] gyro)
    static constexpr uint8_t FS_XL_2G    = (0b00u << 2);
    static constexpr uint8_t FS_G_250DPS = (0b00u << 2);

    // CTRL3_C convenience: BDU=1 (bit6), IF_INC=1 (bit2)
    static constexpr uint8_t CTRL3C_BDU_IFINC = 0b01000100;

    // Scale factors (datasheet typical)
    // Accel: 2 g / 32768 LSB = 0.000061035 g/LSB
    static constexpr float ACC_G_PER_LSB  = 2.0f / 32768.0f;

    // Gyro: 8.75 mdps/LSB = 0.00875 dps/LSB (per ST ISM330DHCX)
    static constexpr float GYRO_DPS_PER_LSB = 0.00875f;

    static inline int16_t s16(uint8_t msb, uint8_t lsb) {
        uint16_t v = (uint16_t(msb) << 8) | lsb;
        return (v & 0x8000u) ? int16_t(v - 0x10000u) : int16_t(v);
    }

    bool write_u8(uint8_t reg, uint8_t val);
    bool read_u8(uint8_t reg, uint8_t& val);
    bool read_n(uint8_t start_reg, uint8_t* buf, size_t n);

private:
    I2C&    bus_;
    uint8_t addr_;
    Bias    bias_{};
    bool    use_bias_{false};
};
