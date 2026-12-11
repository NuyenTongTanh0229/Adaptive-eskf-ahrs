#include "imu_reader.hpp"
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <stdexcept>

IMUReader::IMUReader(const std::string &port, int baud)
    : fd_{open_port(port, baud)}, state_{0}, index_{0} {}

IMUReader::~IMUReader() {
    if (fd_ >= 0) close(fd_);
}

int IMUReader::open_port(const std::string &port, int baud) {
    int fd = open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        perror("open");
        throw std::runtime_error("Cannot open IMU serial port: " + port);
    }

    struct termios tty{};
    if (tcgetattr(fd, &tty) != 0) {
        close(fd);
        throw std::runtime_error("tcgetattr failed");
    }

    speed_t spd = B460800;
    if (baud == 115200) spd = B115200;
    if (baud == 921600) spd = B921600;

    cfsetospeed(&tty, spd);
    cfsetispeed(&tty, spd);

    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_iflag = 0;

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        close(fd);
        throw std::runtime_error("tcsetattr failed");
    }
    return fd;
}

bool IMUReader::processByte(uint8_t b, ImuData &imu_out) {
    if (state_ == 0) {
        if (b == 0xA5) { buffer_[0] = b; state_ = 1; }
        return false;
    }

    if (state_ == 1) {
        if (b == 0x5A) { buffer_[1] = b; state_ = 2; index_ = 2; }
        else state_ = (b == 0xA5) ? 1 : 0;
        return false;
    }

    if (state_ == 2) {
        buffer_[index_++] = b;
        if (index_ == FRAME_SIZE) {
            ImuFrameRaw frame;
            std::memcpy(&frame, buffer_, sizeof(frame));
            const auto *imu = &frame;
            state_ = 0;
            index_ = 0;
            if (imu->header != HEADER) return false;
            double norm = 0;
            for (double value : imu->q) norm += value * value;
            if (!std::isfinite(norm) || std::abs(norm - 1.0) > 0.1) return false;

            for (int i = 0; i < 3; i++) {
                imu_out.accel[i] = imu->accel[i] * BMI270_ACCEL_G_PER_LSB;
                imu_out.gyro[i]  = imu->gyro[i] * BMI270_GYRO_DPS_PER_LSB * DEG2RAD;
                imu_out.mag[i]   = imu->mag[i];
            }
            for(int i = 0; i < 4; i++) {
                imu_out.quaternion[i] = imu->q[i];
            }   
            return true;
        }
    }

    return false;
}

bool IMUReader::readAvailable(ImuData &imu_out) {
    int bytes_available = 0;
    ioctl(fd_, FIONREAD, &bytes_available);
    if (bytes_available <= 0) return false;

    uint8_t buf[256];
    int n = read(fd_, buf, std::min(bytes_available, 256));
    if (n <= 0) return false;

    bool got_frame = false;
    for (int i = 0; i < n; i++) {
        if (processByte(buf[i], imu_out)) got_frame = true;
    }
    return got_frame;
}
