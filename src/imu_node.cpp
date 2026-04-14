#include "imu_driver_node/serial_reader.hpp"
#include "imu_driver_node/median_filter.hpp"
#include "imu_driver_node/ekf_estimator.hpp"

#include "imu_driver_node/msg/imu_raw.hpp"
#include "imu_driver_node/msg/imu_filtered.hpp"
#include "imu_driver_node/msg/imu_ekf.hpp"
#include "imu_driver_node/msg/imu_gravity.hpp"
#include "imu_driver_node/msg/imu_control.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

using namespace std::chrono_literals;

class ImuDriverNode : public rclcpp::Node {
public:
  explicit ImuDriverNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
    : Node("imu_driver_node", options) {
    // Declare parameters
    this->declare_parameter("serial_port", "/dev/imu");
    this->declare_parameter("baud_rate", 230400);
    this->declare_parameter("ekf_rate", 50.0);

    std::string serial_port = this->get_parameter("serial_port").as_string();
    int baud_rate = this->get_parameter("baud_rate").as_int();
    ekf_publish_rate_ = this->get_parameter("ekf_rate").as_double();

    this->declare_parameter("frame_id", "imu_link");
    frame_id_ = this->get_parameter("frame_id").as_string();

    this->declare_parameter("linear_acceleration_stddev", 0.01);
    this->declare_parameter("angular_velocity_stddev", 0.001);
    this->declare_parameter("orientation_stddev", 0.001);

    linear_acceleration_cov_ = std::pow(this->get_parameter("linear_acceleration_stddev").as_double(), 2);
    angular_velocity_cov_ = std::pow(this->get_parameter("angular_velocity_stddev").as_double(), 2);
    orientation_cov_ = std::pow(this->get_parameter("orientation_stddev").as_double(), 2);

    RCLCPP_INFO(this->get_logger(), "Opening serial port: %s at %d baud", serial_port.c_str(), baud_rate);
    RCLCPP_INFO(this->get_logger(), "EKF publish rate: %.1f Hz", ekf_publish_rate_);

    // Create publishers
    pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu", 10);
    pub_raw_ = this->create_publisher<imu_driver_node::msg::ImuRaw>("/imu/raw", 10);
    pub_filtered_ = this->create_publisher<imu_driver_node::msg::ImuFiltered>("/imu/filtered", 10);
    pub_ekf_ = this->create_publisher<imu_driver_node::msg::ImuEkf>("/imu/ekf", 10);
    pub_gravity_ = this->create_publisher<imu_driver_node::msg::ImuGravity>("/imu/gravity", 10);

    // Create subscriber
    sub_control_ = this->create_subscription<imu_driver_node::msg::ImuControl>(
        "/imu/control", 10,
        std::bind(&ImuDriverNode::control_callback, this, std::placeholders::_1));

    // Initialize serial reader
    try {
      serial_ = std::make_unique<SerialReader>(serial_port, baud_rate);
      
      // Set callbacks for LOG and STATUS messages
      serial_->setLogCallback([this](const std::string& msg) {
        RCLCPP_INFO(this->get_logger(), "[IMU LOG] %s", msg.c_str());
      });
      
      serial_->setStatusCallback([this](const std::vector<uint8_t>& data) {
        std::string hex;
        for (auto b : data) {
          char buf[4];
          snprintf(buf, sizeof(buf), "%02X ", b);
          hex += buf;
        }
        RCLCPP_INFO(this->get_logger(), "[IMU STATUS] %zu bytes: %s", data.size(), hex.c_str());
      });
    } catch (const std::exception &e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open serial port: %s", e.what());
      throw;
    }

    // Initialize EKF
    ekf_ = std::make_unique<EkfEstimator>(200.0f);

    // Calculate decimation for EKF publishing
    // Assuming ~200Hz UART rate, decimation = 200 / ekf_rate
    ekf_decimation_ = static_cast<int>(200.0 / ekf_publish_rate_);
    if (ekf_decimation_ < 1) ekf_decimation_ = 1;

    // Start reading thread
    running_ = true;
    read_thread_ = std::thread(&ImuDriverNode::readLoop, this);

    RCLCPP_INFO(this->get_logger(), "IMU driver node started");
  }

  ~ImuDriverNode() {
    running_ = false;
    if (read_thread_.joinable()) {
      read_thread_.join();
    }
  }

private:
  void control_callback(const imu_driver_node::msg::ImuControl::SharedPtr msg) {
    RCLCPP_INFO(this->get_logger(), "Received control message: command=%d", msg->command);
  }

  void readLoop() {
    // Median filters (window = 3)
    MedianFilter<3> f_ax, f_ay, f_az;
    MedianFilter<3> f_gx, f_gy, f_gz;

    // Outlier limits
    constexpr float ACCEL_LIMIT = 8.0f;   // g
    constexpr float GYRO_LIMIT = 2000.0f; // dps

    // Unit conversion
    constexpr float GRAVITY = 9.80665f;
    constexpr float DEG_TO_RAD = 3.14159265359f / 180.0f;

    ImuData imu;
    int ekf_counter = 0;

    while (running_) {
      if (serial_->readImuPacket(imu)) {
        auto now = this->now();

        // Outlier rejection
        if (std::abs(imu.ax) > ACCEL_LIMIT || std::abs(imu.ay) > ACCEL_LIMIT ||
            std::abs(imu.az) > ACCEL_LIMIT || std::abs(imu.gx) > GYRO_LIMIT ||
            std::abs(imu.gy) > GYRO_LIMIT || std::abs(imu.gz) > GYRO_LIMIT) {
          continue;
        }

        // Publish raw data
        {
          imu_driver_node::msg::ImuRaw msg;
          msg.header.stamp = now;
          msg.header.frame_id = "imu_link";
          msg.ax = imu.ax;
          msg.ay = imu.ay;
          msg.az = imu.az;
          msg.gx = imu.gx;
          msg.gy = imu.gy;
          msg.gz = imu.gz;
          msg.timestamp_us = imu.timestamp;
          pub_raw_->publish(msg);
        }

        // Apply median filter
        float raw_ax = f_ax.process(imu.ax);
        float raw_ay = f_ay.process(imu.ay);
        float raw_az = f_az.process(imu.az);
        float raw_gx = f_gx.process(imu.gx);
        float raw_gy = f_gy.process(imu.gy);
        float raw_gz = f_gz.process(imu.gz);

        // Convert units
        float ax_ms2 = raw_ax * GRAVITY;
        float ay_ms2 = raw_ay * GRAVITY;
        float az_ms2 = raw_az * GRAVITY;
        float gx_rad = raw_gx * DEG_TO_RAD;
        float gy_rad = raw_gy * DEG_TO_RAD;
        float gz_rad = raw_gz * DEG_TO_RAD;

        // Publish filtered data
        {
          imu_driver_node::msg::ImuFiltered msg;
          msg.header.stamp = now;
          msg.header.frame_id = "imu_link";
          msg.ax = ax_ms2;
          msg.ay = ay_ms2;
          msg.az = az_ms2;
          msg.gx = gx_rad;
          msg.gy = gy_rad;
          msg.gz = gz_rad;
          pub_filtered_->publish(msg);
        }

        // Update EKF
        ekf_->update(ax_ms2, ay_ms2, az_ms2, gx_rad, gy_rad, gz_rad);

        auto q = ekf_->getQuaternion();
        auto w = ekf_->getAngularVelocity();
        auto g = ekf_->getGravityVector();

        // Publish standard sensor_msgs/Imu at full rate
        {
          sensor_msgs::msg::Imu msg;
          msg.header.stamp = now;
          msg.header.frame_id = frame_id_;

          // Orientation from EKF
          msg.orientation.w = q[0];
          msg.orientation.x = q[1];
          msg.orientation.y = q[2];
          msg.orientation.z = q[3];

          // Angular velocity (filtered, rad/s)
          msg.angular_velocity.x = w[0];
          msg.angular_velocity.y = w[1];
          msg.angular_velocity.z = w[2];

          // Linear acceleration (filtered, m/s^2)
          msg.linear_acceleration.x = ax_ms2;
          msg.linear_acceleration.y = ay_ms2;
          msg.linear_acceleration.z = az_ms2;

          // Covariance
          msg.orientation_covariance[0] = orientation_cov_;
          msg.orientation_covariance[4] = orientation_cov_;
          msg.orientation_covariance[8] = orientation_cov_;

          msg.angular_velocity_covariance[0] = angular_velocity_cov_;
          msg.angular_velocity_covariance[4] = angular_velocity_cov_;
          msg.angular_velocity_covariance[8] = angular_velocity_cov_;

          msg.linear_acceleration_covariance[0] = linear_acceleration_cov_;
          msg.linear_acceleration_covariance[4] = linear_acceleration_cov_;
          msg.linear_acceleration_covariance[8] = linear_acceleration_cov_;

          pub_imu_->publish(msg);
        }

        // Publish EKF and gravity at reduced rate
        ekf_counter++;
        if (ekf_counter >= ekf_decimation_) {
          ekf_counter = 0;

          // EKF attitude
          {
            imu_driver_node::msg::ImuEkf msg;
            msg.header.stamp = now;
            msg.header.frame_id = "imu_link";
            msg.orientation.w = q[0];
            msg.orientation.x = q[1];
            msg.orientation.y = q[2];
            msg.orientation.z = q[3];
            msg.angular_velocity_x = w[0];
            msg.angular_velocity_y = w[1];
            msg.angular_velocity_z = w[2];
            pub_ekf_->publish(msg);
          }

          // Gravity vector
          {
            imu_driver_node::msg::ImuGravity msg;
            msg.header.stamp = now;
            msg.header.frame_id = "imu_link";
            msg.x = g[0];
            msg.y = g[1];
            msg.z = g[2];
            pub_gravity_->publish(msg);
          }
        }
      }
    }
  }

  // Publishers
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<imu_driver_node::msg::ImuRaw>::SharedPtr pub_raw_;
  rclcpp::Publisher<imu_driver_node::msg::ImuFiltered>::SharedPtr pub_filtered_;
  rclcpp::Publisher<imu_driver_node::msg::ImuEkf>::SharedPtr pub_ekf_;
  rclcpp::Publisher<imu_driver_node::msg::ImuGravity>::SharedPtr pub_gravity_;

  // Subscriber
  rclcpp::Subscription<imu_driver_node::msg::ImuControl>::SharedPtr sub_control_;

  // Serial reader
  std::unique_ptr<SerialReader> serial_;

  // EKF
  std::unique_ptr<EkfEstimator> ekf_;
  double ekf_publish_rate_;
  int ekf_decimation_;

  std::string frame_id_;
  double linear_acceleration_cov_;
  double angular_velocity_cov_;
  double orientation_cov_;

  // Thread control
  std::atomic<bool> running_;
  std::thread read_thread_;
};

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(ImuDriverNode)

#ifndef COMPONENT_ONLY
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ImuDriverNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
#endif
