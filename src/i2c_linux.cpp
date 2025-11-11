#include "i2c_linux.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <unistd.h>

// Linux i2c-dev
extern "C" {
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
}

I2C::I2C(const std::string& devpath) {
    fd_ = ::open(devpath.c_str(), O_RDWR | O_CLOEXEC);
    if (fd_ < 0) {
        // Throwing is optional; main.cpp already catches std::exception.
        throw std::runtime_error("I2C: failed to open " + devpath + ": " + std::strerror(errno));
    }
}

I2C::~I2C() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool I2C::write_reg(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) {
    if (fd_ < 0) return false;
    std::lock_guard<std::mutex> lock(mtx_);

    // Build a single write message: [reg][data...]
    uint8_t stack_buf[32];
    uint8_t* buf = nullptr;
    size_t total = len + 1;

    if (total <= sizeof(stack_buf)) {
        buf = stack_buf;
    } else {
        buf = new (std::nothrow) uint8_t[total];
        if (!buf) return false;
    }
    buf[0] = reg;
    if (len && data) std::memcpy(buf + 1, data, len);

    struct i2c_msg msg{};
    msg.addr  = addr;
    msg.flags = 0;                 // write
    msg.len   = static_cast<__u16>(total);
    msg.buf   = buf;

    struct i2c_rdwr_ioctl_data rdwr{};
    rdwr.msgs  = &msg;
    rdwr.nmsgs = 1;

    int ret = ::ioctl(fd_, I2C_RDWR, &rdwr);

    if (buf != stack_buf) delete[] buf;
    return (ret >= 0);
}

bool I2C::read_reg(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) {
    if (fd_ < 0 || !data || len == 0) return false;
    std::lock_guard<std::mutex> lock(mtx_);

    // Two-message transaction: write reg, then read data
    struct i2c_msg msgs[2]{};

    uint8_t regbuf = reg;
    msgs[0].addr  = addr;
    msgs[0].flags = 0;            // write
    msgs[0].len   = 1;
    msgs[0].buf   = &regbuf;

    msgs[1].addr  = addr;
    msgs[1].flags = I2C_M_RD;     // read
    msgs[1].len   = static_cast<__u16>(len);
    msgs[1].buf   = data;

    struct i2c_rdwr_ioctl_data rdwr{};
    rdwr.msgs  = msgs;
    rdwr.nmsgs = 2;

    int ret = ::ioctl(fd_, I2C_RDWR, &rdwr);
    return (ret >= 0);
}

bool I2C::write_bytes(uint8_t addr, const uint8_t* data, size_t len) {
    if (fd_ < 0 || !data || len == 0) return false;
    std::lock_guard<std::mutex> lock(mtx_);

    struct i2c_msg msg{};
    msg.addr  = addr;
    msg.flags = 0; // write
    msg.len   = static_cast<__u16>(len);
    msg.buf   = const_cast<uint8_t*>(data);

    struct i2c_rdwr_ioctl_data rdwr{};
    rdwr.msgs  = &msg;
    rdwr.nmsgs = 1;

    int ret = ::ioctl(fd_, I2C_RDWR, &rdwr);
    return (ret >= 0);
}

bool I2C::read_bytes(uint8_t addr, uint8_t* data, size_t len) {
    if (fd_ < 0 || !data || len == 0) return false;
    std::lock_guard<std::mutex> lock(mtx_);

    struct i2c_msg msg{};
    msg.addr  = addr;
    msg.flags = I2C_M_RD; // read
    msg.len   = static_cast<__u16>(len);
    msg.buf   = data;

    struct i2c_rdwr_ioctl_data rdwr{};
    rdwr.msgs  = &msg;
    rdwr.nmsgs = 1;

    int ret = ::ioctl(fd_, I2C_RDWR, &rdwr);
    return (ret >= 0);
}

