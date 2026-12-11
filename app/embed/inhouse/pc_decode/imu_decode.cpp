#include <iostream>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <cstring>
#include <chrono>

#define HEADER 0x5AA5
#define FRAME_SIZE 20

#define BMI270_ACCEL_G_PER_LSB  (8.0f / 32768.0f)
#define BMI270_GYRO_DPS_PER_LSB (2000.0f / 32768.0f)

#define DEG2RAD                 3.14159265358979323846 / 180.0

typedef struct __attribute__((packed)) {
    int16_t header;
    int16_t accel[3];
    int16_t gyro[3];
    int16_t mag[3];
} imu_data_t;

struct imu_data_float_t {
    float accel[3];
    float gyro[3];
    float mag[3];
};

int open_port(const char *port) {
    int fd = open(port, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        perror("open");
        exit(1);
    }

    struct termios tty{};
    tcgetattr(fd, &tty);

    cfsetospeed(&tty, B460800);
    cfsetispeed(&tty, B460800);
    // cfsetospeed(&tty, B115200);
    // cfsetispeed(&tty, B115200);

    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;      // 8 bit
    tty.c_cflag &= ~PARENB;  // no parity
    tty.c_cflag &= ~CSTOPB;  // 1 stop bit
    tty.c_cflag &= ~CRTSCTS; // no flow control

    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_iflag = 0;

    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 0;

    tcsetattr(fd, TCSANOW, &tty);
    return fd;
}

imu_data_float_t imu_f;

int main() {
    // int fd = open_port("/dev/ttyUSB0");
    int fd = open_port("/dev/ttyACM0");
    std::cout << "Reading IMU..." << std::endl;

    uint8_t buffer[FRAME_SIZE];
    int state = 0; // looking for header
    int index = 0;

    int count = 0;
    auto t_start = std::chrono::steady_clock::now();

    while (true) {
        uint8_t b;
        int n = read(fd, &b, 1);
        if (n <= 0) continue;

        if (state == 0) {
            // find first header byte (0xA5)
            if (b == 0xA5) {
                buffer[0] = b;
                state = 1;
            }
        }
        else if (state == 1) {
            // second header byte must be 0x5A
            if (b == 0x5A) {
                buffer[1] = b;
                state = 2;
                index = 2;
            } else {
                state = 0;
            }
        }
        else if (state == 2) {
            buffer[index++] = b;

            if (index == FRAME_SIZE) {
                imu_data_t *imu = (imu_data_t *)buffer;

                // Validate header (little endian: A5 5A = 0x5AA5)
                if (imu->header == HEADER) {
                    count++;
                    for (int i = 0; i < 3; i++) {
                        imu_f.accel[i] = imu->accel[i] * BMI270_ACCEL_G_PER_LSB; // Convert to g
                        imu_f.gyro[i] = imu->gyro[i] * BMI270_GYRO_DPS_PER_LSB * DEG2RAD; // Convert to rad/s
                        imu_f.mag[i] = imu->mag[i];
                    }
                } else {
                    std::cout << "Header invalid: "
                              << std::hex << imu->header << std::dec << "\n";
                }

                // frequency measure each 1000ms
                auto t_now = std::chrono::steady_clock::now();
                auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t_now - t_start).count();

                if (ms >= 1000) {
                    std::cout << "Frequency: " << count << " Hz\n";
                    std::cout << "accel: "
                              << imu_f.accel[0] << " "
                              << imu_f.accel[1] << " "
                              << imu_f.accel[2] << "\n";
                    std::cout << "gyro: "
                            << imu_f.gyro[0] << " "
                            << imu_f.gyro[1] << " "
                            << imu_f.gyro[2] << "\n";
                    std::cout << "mag: "
                                << imu_f.mag[0] << " "
                                << imu_f.mag[1] << " "
                                << imu_f.mag[2] << "\n";
                    count = 0;
                    t_start = t_now;
                }

                state = 0;
                index = 0;
            }
        }
    }

    close(fd);
    return 0;
}
