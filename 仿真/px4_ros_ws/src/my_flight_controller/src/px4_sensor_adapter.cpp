// 仿真通信层
#include <functional>
#include <memory>

#include <chrono>
#include "px4_msgs/msg/offboard_control_mode.hpp"

#include "rclcpp/rclcpp.hpp"
#include "px4_msgs/msg/sensor_combined.hpp"

#include <limits>
#include "px4_msgs/msg/actuator_motors.hpp"

extern "C" {
#include "flight_controller.h"
}

using std::placeholders::_1;
using namespace std::chrono_literals;

class Px4SensorAdapter : public rclcpp::Node {
public:
    Px4SensorAdapter() : Node("px4_sensor_adapter") {
        // Initialize the flight controller
        flight_controller_init(&fc_);

        imu_sub_ = 
            create_subscription<px4_msgs::msg::SensorCombined>(
                "/fmu/out/sensor_combined", 
                rclcpp::SensorDataQoS(), 
                std::bind(&Px4SensorAdapter::imu_callback, this, _1));
        offboard_pub_ = 
            create_publisher<px4_msgs::msg::OffboardControlMode>(
                "/fmu/in/offboard_control_mode", 10);
        motor_pub_ = create_publisher<px4_msgs::msg::ActuatorMotors>(
                "/fmu/in/actuator_motors", 10);
        heartbeat_timer_ = create_wall_timer(
            50ms, std::bind(&Px4SensorAdapter::publish_offboard_heartbeat, this));
    }

private:
    void publish_offboard_heartbeat(){
        px4_msgs::msg::OffboardControlMode msg{};
        msg.timestamp = get_clock()->now().nanoseconds() / 1000ULL;
        msg.direct_actuator = true;
        offboard_pub_->publish(msg);
    }

    void publish_motor_output(
        const FcMotorOutput &output,
        uint64_t sample_timestamp)
    {
        px4_msgs::msg::ActuatorMotors msg{};

        msg.timestamp =
            get_clock()->now().nanoseconds() / 1000ULL;

        msg.timestamp_sample = sample_timestamp;
        msg.reversible_flags = 0U;
        msg.control.fill(
            std::numeric_limits<float>::quiet_NaN());

        for (int i = 0; i < 4; ++i) {
            msg.control[i] = output.motor[i];
        }

        motor_pub_->publish(msg);
    }

    void imu_callback(const px4_msgs::msg::SensorCombined::SharedPtr msg) {
        FcImuSample imu = {};
        FcMotorOutput motor_output = {};

        for (int i = 0; i < 3; ++i) {
            imu.gyro_rad_s[i] = msg->gyro_rad[i];
            imu.accel_m_s2[i] = msg->accelerometer_m_s2[i];
        }

        imu.dt_s = static_cast<float>(msg->gyro_integral_dt) * 1.0e-6f;

        flight_controller_update(&fc_, &imu, &motor_output);
        publish_motor_output(
            motor_output,
            msg->timestamp);

        // 250帧打印一次终端
        if ((fc_.sample_count % 250U) == 0U) {
            RCLCPP_INFO(
                get_logger(),
                "samples=%u dt=%.4f gyro=[%.4f %.4f %.4f] "
                "accel_z=%.3f motors=[%.2f %.2f %.2f %.2f]",
                fc_.sample_count,
                imu.dt_s,
                imu.gyro_rad_s[0],
                imu.gyro_rad_s[1],
                imu.gyro_rad_s[2],
                imu.accel_m_s2[2],
                motor_output.motor[0],
                motor_output.motor[1],
                motor_output.motor[2],
                motor_output.motor[3]);
        }
    }

    FlightController fc_ = {};

    rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr imu_sub_;

    rclcpp::Publisher<
        px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_pub_;

    rclcpp::TimerBase::SharedPtr heartbeat_timer_;
    
    rclcpp::Publisher<
        px4_msgs::msg::ActuatorMotors>::SharedPtr motor_pub_;
};


int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Px4SensorAdapter>());
    rclcpp::shutdown();
    return 0;
}
