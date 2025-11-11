#pragma once
#include <cstdint>
#include <cstddef>
#include <string>
#include <mutex>

class I2C {
public:
    explicit I2C(const std::string& devpath);
    ~I2C();

    I2C(const I2C&) = delete;
    I2C& operator=(const I2C&) = delete;
    I2C(I2C&&) = delete;
    I2C& operator=(I2C&&) = delete;

    // Return true if device file opened successfully
    bool ok() const { return fd_ >= 0; }

    // Write len bytes starting at register 'reg' on device 'addr'
    // Returns true on success
    bool write_reg(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len);

    // Read len bytes starting at register 'reg' on device 'addr'
    // Returns true on success
    bool read_reg(uint8_t addr, uint8_t reg, uint8_t* data, size_t len);

    // Optional raw byte I/O (not used by LVL1 drivers, but handy)
    bool write_bytes(uint8_t addr, const uint8_t* data, size_t len);
    bool read_bytes(uint8_t addr, uint8_t* data, size_t len);

private:
    int fd_{-1};
    std::mutex mtx_; // serialize multi-threaded access
};

