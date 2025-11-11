#include "mpu6050.hpp"
#include "i2c_linux.hpp"   // Your I2C class lives here
#include <chrono>
#include <thread>
#include <algorithm>
#include <cmath>

/*
  Register set (subset) aligns with the Python references used in LVL1:
  - CONFIG.DLPF to ~42 Hz
  - GYRO_CONFIG = ±250 dps (FS_SEL=0)
  - ACCEL_CONFIG = ±2 g (AFS_SEL=0)
  - ACCEL_CONFIG2 for accel LPF
  - SMPLRT_DIV = 4 --> 1kHz/(4+1)=200 Hz
  - Burst read starting at ACCEL_XOUT_H (14 bytes)
  See: two_imu_logger_mpu6050_ism330_mmc5983.py, two_mpu6050_logger.py.  */

namespace {
constexpr uint8_t REG_SMPLRT_DIV     = 0x19;
constexpr uint8_t REG_CONFIG         = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG    = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG   = 0x1C;
constexpr uint8_t REG_ACCEL_CONFIG2  = 0x1D;
constexpr uint8_t REG_INT_PIN_CFG    = 0x37;
constexpr uint8_t REG_INT_ENABLE     = 0x38;
constexpr uint8_t REG_INT_STATUS     = 0x3A;
constexpr uint8_t REG_ACCEL_XOUT_H   = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1     = 0x6B;

// Full-scale selections we use (highest resolution for LVL1)
constexpr uint8_t GYRO_FS_SEL_250DPS = 0x00; // bits [4:3] = 00
constexpr uint8_t ACC_FS_SEL_2G      = 0x00; // bits [4:3] = 00

// Physical constants
constexpr double G_SI = 9.80665; // m/s^2 (not used here; we return accel in g)

} // namespace

using namespace std::chrono_literals;

namespace imu {

MPU6050::MPU6050(I2C& bus, uint8_t addr)
  : bus_(bus), addr_(addr),
    acc_lsb_per_g_(16384.0),     // ±2 g --> 16384 LSB/g
    gyro_lsb_per_dps_(131.0)     // ±250 dps --> 131 LSB/dps
{}

int MPU6050::dlpf_to_bits(int hz) {
  // Common mapping (CONFIG bits[2:0]): 0..6 -> ~260,184,94,44,21,10,5 Hz
  struct Map { int hz; uint8_t bits; };
  static constexpr Map k[] = {
    {260, 0}, {184, 1}, {94, 2}, {44, 3}, {21, 4}, {10, 5}, {5, 6}
  };
  // choose nearest
  int best_idx = 0;
  int best_err = std::abs(k[0].hz - hz);
  for (int i = 1; i < 7; ++i) {
    int e = std::abs(k[i].hz - hz);
    if (e < best_err) { best_err = e; best_idx = i; }
  }
  return k[best_idx].bits & 0x07;
}

void MPU6050::write8(uint8_t reg, uint8_t val) {
  // Expect I2C has: void write(uint8_t addr, uint8_t reg, uint8_t val)
  bus_.write(addr_, reg, val);
}

uint8_t MPU6050::read8(uint8_t reg) {
  // Expect: uint8_t read(uint8_t addr, uint8_t reg)
  return bus_.read(addr_, reg);
}

void MPU6050::read_block(uint8_t start_reg, uint8_t* buf, std::size_t len) {
  // Expect: void read(uint8_t addr, uint8_t reg, uint8_t* dst, size_t len)
  bus_.read(addr_, start_reg, buf, len);
}

void MPU6050::init(double odr_hz, int dlpf_hz) {
  // Wake device, use PLL with X-axis gyro as clock (stable)
  write8(REG_PWR_MGMT_1, 0x01);
  std::this_thread::sleep_for(50ms);

  // DLPF (gyro/temperature)
  const uint8_t dlpf_bits = static_cast<uint8_t>(dlpf_to_bits(dlpf_hz));
  write8(REG_CONFIG, dlpf_bits);

  // Gyro full-scale: ±250 dps
  write8(REG_GYRO_CONFIG, (GYRO_FS_SEL_250DPS << 3));

  // Accel full-scale: ±2 g
  write8(REG_ACCEL_CONFIG, (ACC_FS_SEL_2G << 3));

  // Accel DLPF: mirror ~44 Hz (CONFIG2 low bits on many variants).
  // Use 0x03 which corresponds to ~44–45 Hz on common clones.
  write8(REG_ACCEL_CONFIG2, 0x03);

  // Sample-rate divider: with DLPF on, internal gyro rate is 1 kHz.
  // SMPLRT_DIV = 1000/odr - 1
  int div = std::max(0, static_cast<int>(1000.0 / std::max(odr_hz, 1.0)) - 1);
  write8(REG_SMPLRT_DIV, static_cast<uint8_t>(div));

  // Latch INT until status read; enable data-ready (optional for LVL1 polling)
  write8(REG_INT_PIN_CFG, 0x30);
  write8(REG_INT_ENABLE,  0x01);

  std::this_thread::sleep_for(50ms);
}

MPU6050::Bias MPU6050::calibrate(std::size_t samples, double odr_hz) {
  // Read and average (convert to g/dps before averaging); assume upright: subtract +1g from az.
  const double dt_s = 1.0 / std::max(odr_hz, 1.0);
  double sax = 0.0, say = 0.0, saz = 0.0;
  double sgx = 0.0, sgy = 0.0, sgz = 0.0;

  // Clear any latched interrupt
  (void)read8(REG_INT_STATUS);

  std::vector<uint8_t> buf(14);
  for (std::size_t i = 0; i < samples; ++i) {
    read_block(REG_ACCEL_XOUT_H, buf.data(), buf.size());

    const int16_t ax = s16(buf[0],  buf[1]);
    const int16_t ay = s16(buf[2],  buf[3]);
    const int16_t az = s16(buf[4],  buf[5]);
    const int16_t gx = s16(buf[8],  buf[9]);
    const int16_t gy = s16(buf[10], buf[11]);
    const int16_t gz = s16(buf[12], buf[13]);

    // Convert to physical units (g and dps)
    const double ax_g = static_cast<double>(ax) / acc_lsb_per_g_;
    const double ay_g = static_cast<double>(ay) / acc_lsb_per_g_;
    const double az_g = static_cast<double>(az) / acc_lsb_per_g_;
    const double gx_dps = static_cast<double>(gx) / gyro_lsb_per_dps_;
    const double gy_dps = static_cast<double>(gy) / gyro_lsb_per_dps_;
    const double gz_dps = static_cast<double>(gz) / gyro_lsb_per_dps_;

    sax += ax_g; say += ay_g; saz += az_g;
    sgx += gx_dps; sgy += gy_dps; sgz += gz_dps;

    std::this_thread::sleep_for(std::chrono::duration<double>(dt_s));
  }

  Bias b;
  const double n = static_cast<double>(samples);
  b.ax = sax / n;
  b.ay = say / n;
  // Assume sensor upright during cal: az ≈ +1 g. Subtract 1 g so steady gravity is removed.
  b.az = (saz / n) - 1.0;

  b.gx = sgx / n;
  b.gy = sgy / n;
  b.gz = sgz / n;

  return b;
}

void MPU6050::read(double& ax_g, double& ay_g, double& az_g,
                   double& gx_dps, double& gy_dps, double& gz_dps) {
  uint8_t buf[14];
  read_block(REG_ACCEL_XOUT_H, buf, sizeof(buf));

  const int16_t ax = s16(buf[0],  buf[1]);
  const int16_t ay = s16(buf[2],  buf[3]);
  const int16_t az = s16(buf[4],  buf[5]);
  const int16_t gx = s16(buf[8],  buf[9]);
  const int16_t gy = s16(buf[10], buf[11]);
  const int16_t gz = s16(buf[12], buf[13]);

  ax_g   = static_cast<double>(ax) / acc_lsb_per_g_;
  ay_g   = static_cast<double>(ay) / acc_lsb_per_g_;
  az_g   = static_cast<double>(az) / acc_lsb_per_g_;
  gx_dps = static_cast<double>(gx) / gyro_lsb_per_dps_;
  gy_dps = static_cast<double>(gy) / gyro_lsb_per_dps_;
  gz_dps = static_cast<double>(gz) / gyro_lsb_per_dps_;
}

} // namespace imu

