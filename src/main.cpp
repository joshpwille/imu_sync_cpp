// src/main.cpp
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

#include "i2c_linux.hpp"
#include "mpu6050.hpp"
#include "ism330dhcx.hpp"
#include "mmc5983ma.hpp"
#include "filters.hpp"

using clock_t = std::chrono::steady_clock;
static volatile std::sig_atomic_t g_stop = 0;

static void handle_sigint(int) { g_stop = 1; }

// Utility: degrees
static inline double rad2deg(double r) { return r * (180.0 / M_PI); }

int main() {
  // ---------- [Lines 1–40]: constants & setup ----------
  std::signal(SIGINT, handle_sigint);

  // I2C bus & device addresses
  const std::string I2C_DEV = "/dev/i2c-1";
  constexpr uint8_t ADDR_MPU  = 0x68; // ZX-MPU6050 on the mount/base
  constexpr uint8_t ADDR_ISM  = 0x6A; // ISM330DHCX on scope axis
  constexpr uint8_t ADDR_MMC  = 0x30; // MMC5983MA on scope axis

  // Rates / filters
  constexpr double ODR_HZ        = 200.0; // target loop & sensor ODR
  constexpr int    MPU_DLPF_HZ   = 42;    // nearest DLPF option on MPU6050
  constexpr double ALPHA         = 0.98;  // complementary filter gyro weight
  constexpr size_t CALIB_SAMPLES = 600;   // ~3 s at 200 Hz

  // Logging & print cadence
  const std::string CSV_PATH = "imu_sync_log.csv";
  constexpr int PRINT_EVERY = 10; // print every N samples (~0.05 s)

  // ---------- [Lines 41–80]: construct devices ----------
  try {
    I2C bus(I2C_DEV);

    MPU6050 mpu(bus, ADDR_MPU);
    ISM330  ism(bus, ADDR_ISM);
    MMC5983 mmc(bus, ADDR_MMC);

    // ---------- [Lines 81–130]: initialize sensors ----------
    mpu.init(ODR_HZ, MPU_DLPF_HZ);
    ism.init(ODR_HZ);
    mmc.init(); // single-shot mode is fine; we'll trigger per loop

    // ---------- [Lines 131–200]: calibration (keep rig still) ----------
    std::cout << "[cal] Hold still... calibrating MPU6050 biases (" << CALIB_SAMPLES
              << " samples @ " << ODR_HZ << " Hz)\n";
    auto mpu_bias = mpu.calibrate(CALIB_SAMPLES, ODR_HZ);
    std::cout << std::fixed << std::setprecision(4)
              << "[cal] done. a_bias[g]=(" << mpu_bias.ax << "," << mpu_bias.ay << "," << mpu_bias.az
              << ") g_bias[dps]=(" << mpu_bias.gx << "," << mpu_bias.gy << "," << mpu_bias.gz << ")\n";

    // Tiny settle for ISM, if you later add ism.calibrate() you can do it here
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // ---------- [Lines 201–250]: open CSV ----------
    std::ofstream csv(CSV_PATH, std::ios::out);
    if (!csv) {
      std::cerr << "ERROR: Cannot open CSV for writing: " << CSV_PATH << "\n";
      return 1;
    }
    csv << "t_s,"
           "mpu_ax_g,mpu_ay_g,mpu_az_g,mpu_gx_dps,mpu_gy_dps,mpu_gz_dps,"
           "ism_ax_g,ism_ay_g,ism_az_g,ism_gx_dps,ism_gy_dps,ism_gz_dps,"
           "mmc_x,mmc_y,mmc_z,"
           "mpu_roll_deg,mpu_pitch_deg,mpu_yaw_deg,"
           "ism_roll_deg,ism_pitch_deg,ism_yaw_deg,"
           "d_roll_deg,d_pitch_deg,d_yaw_deg\n";

    // ---------- [Lines 251–280]: filters ----------
    ComplementaryFilter filtA(ALPHA); // base (MPU6050)
    ComplementaryFilter filtB(ALPHA); // axis (ISM330)

    // ---------- [Lines 281–end]: 200 Hz main loop ----------
    const auto period = std::chrono::duration<double>(1.0 / ODR_HZ);
    auto t0 = clock_t::now();
    auto next_t = t0;
    size_t count = 0;

    while (!g_stop) {
      const auto now = clock_t::now();
      const double t_s = std::chrono::duration<double>(now - t0).count();

      // 1) Read base IMU (MPU6050)
      double m_ax_g, m_ay_g, m_az_g, m_gx_dps, m_gy_dps, m_gz_dps;
      mpu.read(m_ax_g, m_ay_g, m_az_g, m_gx_dps, m_gy_dps, m_gz_dps);

      // Apply simple bias removal (accel in g, gyro in dps)
      m_ax_g -= mpu_bias.ax;  m_ay_g -= mpu_bias.ay;  m_az_g -= mpu_bias.az;
      m_gx_dps -= mpu_bias.gx; m_gy_dps -= mpu_bias.gy; m_gz_dps -= mpu_bias.gz;

      // 2) Read axis IMU (ISM330DHCX)
      double i_ax_g, i_ay_g, i_az_g, i_gx_dps, i_gy_dps, i_gz_dps;
      ism.read(i_ax_g, i_ay_g, i_az_g, i_gx_dps, i_gy_dps, i_gz_dps);

      // 3) Read magnetometer (MMC5983)
      // Keep units consistent with your driver: raw counts or µT. We'll just record what we get.
      double mmc_x, mmc_y, mmc_z;
      mmc.read(mmc_x, mmc_y, mmc_z);

      // 4) Update filters (convert dps→rad/s)
      static auto last = now;
      const double dt = std::chrono::duration<double>(now - last).count();
      last = now;

      const double m_gx = m_gx_dps * M_PI / 180.0;
      const double m_gy = m_gy_dps * M_PI / 180.0;
      const double m_gz = m_gz_dps * M_PI / 180.0;

      const double i_gx = i_gx_dps * M_PI / 180.0;
      const double i_gy = i_gy_dps * M_PI / 180.0;
      const double i_gz = i_gz_dps * M_PI / 180.0;

      filtA.update(m_ax_g, m_ay_g, m_az_g, m_gx, m_gy, m_gz, dt);
      filtB.update(i_ax_g, i_ay_g, i_az_g, i_gx, i_gy, i_gz, dt);

      const double A_roll_deg  = rad2deg(filtA.roll());
      const double A_pitch_deg = rad2deg(filtA.pitch());
      const double A_yaw_deg   = rad2deg(filtA.yaw());

      const double B_roll_deg  = rad2deg(filtB.roll());
      const double B_pitch_deg = rad2deg(filtB.pitch());
      const double B_yaw_deg   = rad2deg(filtB.yaw());

      // Deltas (B - A)
      const double d_roll_deg  = B_roll_deg  - A_roll_deg;
      const double d_pitch_deg = B_pitch_deg - A_pitch_deg;
      const double d_yaw_deg   = B_yaw_deg   - A_yaw_deg;

      // 5) CSV
      csv << std::fixed << std::setprecision(6)
          << t_s << ","
          << m_ax_g << "," << m_ay_g << "," << m_az_g << ","
          << m_gx_dps << "," << m_gy_dps << "," << m_gz_dps << ","
          << i_ax_g << "," << i_ay_g << "," << i_az_g << ","
          << i_gx_dps << "," << i_gy_dps << "," << i_gz_dps << ","
          << mmc_x << "," << mmc_y << "," << mmc_z << ","
          << A_roll_deg << "," << A_pitch_deg << "," << A_yaw_deg << ","
          << B_roll_deg << "," << B_pitch_deg << "," << B_yaw_deg << ","
          << d_roll_deg << "," << d_pitch_deg << "," << d_yaw_deg << "\n";

      // 6) Terminal status
      if ((++count % PRINT_EVERY) == 0) {
        std::cout << std::fixed << std::setprecision(2)
                  << "Δ(deg) roll=" << d_roll_deg
                  << " pitch=" << d_pitch_deg
                  << " yaw=" << d_yaw_deg
                  << " | A[g]:(" << m_ax_g << "," << m_ay_g << "," << m_az_g << ")\r"
                  << std::flush;
      }

      // 7) Pace to 200 Hz
      next_t += std::chrono::duration_cast<clock_t::duration>(period);
      std::this_thread::sleep_until(next_t);
      // If we slipped behind (e.g., single-shot mag taking long), realign:
      const auto after_sleep = clock_t::now();
      if (after_sleep > next_t + std::chrono::milliseconds(5)) {
        next_t = after_sleep;
      }
    }

    std::cout << "\nStopping. CSV wrote to " << CSV_PATH << "\n";
    csv.close();
  } catch (const std::exception& e) {
    std::cerr << "Fatal: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
