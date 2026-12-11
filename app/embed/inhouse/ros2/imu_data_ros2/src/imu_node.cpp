#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"
#include "imu_reader.hpp"

#include <fstream>
#include <iomanip>
#include <thread>
#include <atomic>

#define GRAVITY 9.80665f
#define N_CYCLE_BIAS 5000

class IMUNode : public rclcpp::Node {
public:
    IMUNode() : Node("imu_reader_node") {
        auto qos = rclcpp::SensorDataQoS();
        pub_imu_ = create_publisher<sensor_msgs::msg::Imu>("imu/data_thingy", qos);
        pub_mag_ = create_publisher<sensor_msgs::msg::MagneticField>("imu/mag", qos);

        this->declare_parameter<std::string>("port", "/dev/ttyACM0");
        this->declare_parameter<int>("baudrate", 460800);
        this->declare_parameter<bool>("calculate_gyro_bias", true);
        this->declare_parameter<float>("gyro_bias_x", 0.0f);
        this->declare_parameter<float>("gyro_bias_y", 0.0f);
        this->declare_parameter<float>("gyro_bias_z", 0.0f);
        this->declare_parameter<float>("accel_bias_x", 0.0f);
        this->declare_parameter<float>("accel_bias_y", 0.0f);
        this->declare_parameter<float>("accel_bias_z", 0.0f);
        this->declare_parameter<bool>("enable_file_logging", false);
        this->declare_parameter<bool>("convert_coordinate", false);

        imu_ = std::make_unique<IMUReader>(
            get_parameter("port").as_string(), get_parameter("baudrate").as_int());

        //get parameters
        need_calculate_bias_ = this->get_parameter("calculate_gyro_bias").as_bool();
        bias_gyro_[0] = this->get_parameter("gyro_bias_x").as_double();
        bias_gyro_[1] = this->get_parameter("gyro_bias_y").as_double();
        bias_gyro_[2] = this->get_parameter("gyro_bias_z").as_double();
        bias_accel_[0] = this->get_parameter("accel_bias_x").as_double();
        bias_accel_[1] = this->get_parameter("accel_bias_y").as_double();
        bias_accel_[2] = this->get_parameter("accel_bias_z").as_double();

        enable_file_logging_ = this->get_parameter("enable_file_logging").as_bool();
        need_convert_coordinate_ = this->get_parameter("convert_coordinate").as_bool();

        RCLCPP_INFO(this->get_logger(), "Calculate gyro bias: %s", need_calculate_bias_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "Initial gyro bias: [%f, %f, %f]", bias_gyro_[0], bias_gyro_[1], bias_gyro_[2]);
        RCLCPP_INFO(this->get_logger(), "Initial accel bias: [%f, %f, %f]", bias_accel_[0], bias_accel_[1], bias_accel_[2]);
        RCLCPP_INFO(this->get_logger(), "Enable file logging: %s", enable_file_logging_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "Convert coordinate: %s", need_convert_coordinate_ ? "true" : "false");

        if (enable_file_logging_) 
        {
            file_imu.open("thingy53_imu_data.csv", std::ios::out | std::ios::trunc);
            if (file_imu.is_open()) {
                file_imu << "time,accx,accy,accz,gx,gy,gz,mx,my,mz\n";
            } else {
                RCLCPP_ERROR(this->get_logger(), "Failed to open CSV file for logging.");
            }
        }

        // Thread read serial continuously
        thread_ = std::thread([this]() {
            ImuData data;
            while (running_ && rclcpp::ok()) {
                if (imu_->readAvailable(data)) {
                    auto t = this->now();

                    if (need_calculate_bias_) {
                        static uint16_t cnt = 0;
                        static float sum_gyro[3] = {0.0f, 0.0f, 0.0f};
                        static float sum_accel[3] = {0.0f, 0.0f, 0.0f};
                        sum_gyro[0] += data.gyro[0];
                        sum_gyro[1] += data.gyro[1];
                        sum_gyro[2] += data.gyro[2];
                        sum_accel[0] += data.accel[0];
                        sum_accel[1] += data.accel[1];
                        sum_accel[2] += data.accel[2];
                        cnt++;
                        if (cnt == N_CYCLE_BIAS) {
                            bias_gyro_[0] = sum_gyro[0] / (float)N_CYCLE_BIAS;
                            bias_gyro_[1] = sum_gyro[1] / (float)N_CYCLE_BIAS;
                            bias_gyro_[2] = sum_gyro[2] / (float)N_CYCLE_BIAS;
                            bias_accel_[0] = sum_accel[0] / (float)N_CYCLE_BIAS;
                            bias_accel_[1] = sum_accel[1] / (float)N_CYCLE_BIAS;
                            if(need_convert_coordinate_)bias_accel_[2] = sum_accel[2] / (float)N_CYCLE_BIAS + 1.0f; // assuming static position, so Z should read 1g
                            else bias_accel_[2] = sum_accel[2] / (float)N_CYCLE_BIAS - 1.0f; // assuming static position, so Z should read 1g
                            RCLCPP_INFO(this->get_logger(), "Gyro bias calculated: [%f, %f, %f]", bias_gyro_[0], bias_gyro_[1], bias_gyro_[2]);
                            RCLCPP_INFO(this->get_logger(), "Accel bias calculated: [%f, %f, %f]", bias_accel_[0], bias_accel_[1], bias_accel_[2]);
                            cnt = 0;
                            sum_gyro[0] = 0.0f;
                            sum_gyro[1] = 0.0f;
                            sum_gyro[2] = 0.0f;
                            need_calculate_bias_= false;
                        }
                    }
                    sensor_msgs::msg::Imu imu_msg;
                    imu_msg.header.stamp = t;
                    imu_msg.header.frame_id = "imu_link";
                    imu_msg.linear_acceleration.x = (data.accel[0] - bias_accel_[0]) * GRAVITY;
                    imu_msg.linear_acceleration.y = (data.accel[1] - bias_accel_[1]) * GRAVITY;
                    imu_msg.linear_acceleration.z = (data.accel[2] - bias_accel_[2]) * GRAVITY;
                    imu_msg.angular_velocity.x = data.gyro[0] - bias_gyro_[0];
                    imu_msg.angular_velocity.y = data.gyro[1] - bias_gyro_[1];
                    imu_msg.angular_velocity.z = data.gyro[2] - bias_gyro_[2];

                    if (need_convert_coordinate_) {
                        // Convert to ROS coordinate system (if needed)
                        imu_msg.linear_acceleration.y = -imu_msg.linear_acceleration.y;
                        imu_msg.linear_acceleration.z = -imu_msg.linear_acceleration.z;
                        imu_msg.angular_velocity.y = -imu_msg.angular_velocity.y;
                        imu_msg.angular_velocity.z = -imu_msg.angular_velocity.z;
                    }

                    imu_msg.orientation.w = data.quaternion[0];
                    imu_msg.orientation.x = data.quaternion[1];
                    imu_msg.orientation.y = data.quaternion[2];
                    imu_msg.orientation.z = data.quaternion[3];

                    if (need_convert_coordinate_) {
                        // Body frame change: q_new = q_old * Rx(pi).
                        const auto q = imu_msg.orientation;
                        imu_msg.orientation.w = -q.x;
                        imu_msg.orientation.x = q.w;
                        imu_msg.orientation.y = q.z;
                        imu_msg.orientation.z = -q.y;
                    }
                    pub_imu_->publish(imu_msg);

                    sensor_msgs::msg::MagneticField mag_msg;
                    mag_msg.header = imu_msg.header;
                    mag_msg.magnetic_field.x = data.mag[0] * 1.5e-7;
                    mag_msg.magnetic_field.y = data.mag[1] * 1.5e-7;
                    mag_msg.magnetic_field.z = data.mag[2] * 1.5e-7;
                    if (need_convert_coordinate_) {
                        mag_msg.magnetic_field.y *= -1;
                        mag_msg.magnetic_field.z *= -1;
                    }
                    pub_mag_->publish(mag_msg);

                    if (enable_file_logging_ && file_imu.is_open()) {
                    // Get current time in seconds with fractional part
                    auto now = this->now();
                    double time_sec = now.seconds();

                    file_imu << std::fixed << std::setprecision(6)
                            << time_sec << ","
                            << imu_msg.linear_acceleration.x << ","
                            << imu_msg.linear_acceleration.y << ","
                            << imu_msg.linear_acceleration.z << ","
                            << imu_msg.angular_velocity.x << ","
                            << imu_msg.angular_velocity.y << ","
                            << imu_msg.angular_velocity.z << ","
                            << mag_msg.magnetic_field.x << ","
                            << mag_msg.magnetic_field.y << ","
                            << mag_msg.magnetic_field.z
                            << "\n";
                    // std::cout << "Logged IMU data at time: " << time_sec << " seconds" << std::endl;
                }
                } else {
                    // No data available, sleep briefly
                    std::this_thread::sleep_for(std::chrono::microseconds(50));
                }
            }
        });
    }

    ~IMUNode() {
        running_ = false;
        if (thread_.joinable()) thread_.join();
    }

private:
    std::unique_ptr<IMUReader> imu_;
    std::atomic<bool> running_{true};
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
    rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr pub_mag_;
    std::thread thread_;
    bool need_calculate_bias_ = false;
    float bias_gyro_[3] = {0.0f, 0.0f, 0.0f};
    float bias_accel_[3] = {0.0f, 0.0f, 0.0f};
    //save to file
    std::ofstream file_imu;
    bool enable_file_logging_{false};
    bool need_convert_coordinate_{false};
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<IMUNode>());
    rclcpp::shutdown();
    return 0;
}
