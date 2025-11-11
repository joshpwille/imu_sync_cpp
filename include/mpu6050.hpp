#pragma once
#include <cstdint>
#include <stdexcept>

// Forward-declare your Linux I2C wrapper (from include/i2c_linux.hpp)
class I2C;

namespace imu {

class MPU6050 {
public:
  struct Bias {
    // biases in physical units (g and dps), as used by main.cpp
    double ax{0}, ay{0}, az{0}; // accel bias (g); az subtracts +1g if upright
    double gx{0}, gy{0}, gz{0}; // gyro bias (dps)
  };

  // addr: 0x68 typical (AD0=GND). For a second unit on the bus, AD0=VDD => 0x69.
  MPU6050(I2C& bus, uint8_t addr = 0x68);

  // Configure for LVL1: odr_hz≈200, dlpf_hz≈42, ±2 g, ±250 dps.
  void init(double odr_hz = 200.0, int dlpf_hz = 42);

  // Average N samples while stationary. Returns biases in g/dps.
  Bias calibrate(std::size_t samples, double odr_hz);

  // Burst read one sample; returns accel in g, gyro in dps.
  void read(double& ax_g, double& ay_g, double& az_g,
            double& gx_dps, double& gy_dps, double& gz_dps);

private:
  I2C& bus_;
  uint8_t addr_;
  double acc_lsb_per_g_;     // e.g., 16384 LSB/g for ±2 g
  double gyro_lsb_per_dps_;  // e.g., 131 LSB/dps for ±250 dps

  // --- low-level helpers ---
  void write8(uint8_t reg, uint8_t val);
  uint8_t read8(uint8_t reg);
  void read_block(uint8_t start_reg, uint8_t* buf, std::size_t len);

  static int dlpf_to_bits(int dlpf_hz);
  static inline int16_t s16(uint8_t msb, uint8_t lsb) {
    return static_cast<int16_t>((msb << 8) | lsb);
  }
};

} // namespace imu
