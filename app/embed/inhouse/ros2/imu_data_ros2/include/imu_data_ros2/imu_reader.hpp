#pragma once
#include <string>
#include <array>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <chrono>
#include <cstdint>
#include <iostream>

#define HEADER 0x5AA5
#define FRAME_SIZE 52

#define BMI270_ACCEL_G_PER_LSB  (8.0f / 32768.0f)
#define BMI270_GYRO_DPS_PER_LSB (2000.0f / 32768.0f)
#define DEG2RAD                 (3.14159265358979323846 / 180.0)

struct ImuFrameRaw {
    int16_t header;
    int16_t accel[3];
    int16_t gyro[3];
    int16_t mag[3];
    double q[4]; // Quaternion (w, x, y, z) - 32 bytes
} __attribute__((packed));

static_assert(sizeof(ImuFrameRaw) == FRAME_SIZE, "USB frame layout mismatch");

struct ImuData {
    std::array<float,3> accel;
    std::array<float,3> gyro;
    std::array<float,3> mag;
    std::array<double,4> quaternion;
};

class IMUReader {
public:
    explicit IMUReader(const std::string &port, int baud = 460800);
    ~IMUReader();

    // Process a single byte, return true if a full frame is ready
    bool processByte(uint8_t b, ImuData &imu_out);

    // Non-blocking read all available bytes and parse frames
    bool readAvailable(ImuData &imu_out);

    int getFd() const { return fd_; }

private:
    int fd_;
    int state_;
    int index_;
    uint8_t buffer_[FRAME_SIZE];

    int open_port(const std::string &port, int baud);
};
