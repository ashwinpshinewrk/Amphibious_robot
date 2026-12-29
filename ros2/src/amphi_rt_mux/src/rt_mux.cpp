#include <chrono>
#include <functional>
#include <memory>

#include <amphi_interfaces/msg/esp_command.hpp>
#include <amphi_interfaces/msg/system_state.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include "mux_logic.hpp"

using amphibot_rt_mux::compute_mux_command;
using amphibot_rt_mux::MuxInputs;
using amphibot_rt_mux::MuxTimeouts;

class RtMuxNode : public rclcpp::Node {
public:
  RtMuxNode() : Node("rt_mux") {
    this->declare_parameter<double>("output_rate_hz", 20.0);
    this->declare_parameter<double>("state_timeout_sec", 1.0);
    this->declare_parameter<double>("stop_timeout_sec", 1.0);
    this->declare_parameter<double>("manual_timeout_sec", 0.3);
    this->declare_parameter<double>("nav_timeout_sec", 0.5);
    this->declare_parameter<double>("water_timeout_sec", 0.5);

    const double rate_hz = this->get_parameter("output_rate_hz").as_double();
    timeouts_.state_timeout =
        to_duration(this->get_parameter("state_timeout_sec").as_double());
    timeouts_.stop_timeout =
        to_duration(this->get_parameter("stop_timeout_sec").as_double());
    timeouts_.manual_timeout =
        to_duration(this->get_parameter("manual_timeout_sec").as_double());
    timeouts_.nav_timeout =
        to_duration(this->get_parameter("nav_timeout_sec").as_double());
    timeouts_.water_timeout =
        to_duration(this->get_parameter("water_timeout_sec").as_double());

    auto esp_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();

    state_sub_ = this->create_subscription<amphi_interfaces::msg::SystemState>(
        "/system/state", 10,
        [this](const amphi_interfaces::msg::SystemState::SharedPtr msg) {
          inputs_.state_stamp = std::chrono::steady_clock::now();
          inputs_.control_mode = msg->control_mode;
          inputs_.medium = msg->medium;
          inputs_.estop_latched = msg->estop_latched;
        });

    stop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/stop", 10, [this](const std_msgs::msg::Bool::SharedPtr msg) {
          inputs_.stop_stamp = std::chrono::steady_clock::now();
          inputs_.stop_active = msg->data;
        });

    manual_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel_manual", 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          inputs_.manual_stamp = std::chrono::steady_clock::now();
          inputs_.manual_cmd = {static_cast<float>(msg->linear.x),
                                static_cast<float>(msg->angular.z)};
        });

    nav_safe_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
        "/cmd_vel_nav_safe", 10,
        [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
          inputs_.nav_stamp = std::chrono::steady_clock::now();
          inputs_.nav_cmd = {static_cast<float>(msg->twist.linear.x),
                             static_cast<float>(msg->twist.angular.z)};
        });

    water_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel_water", 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          inputs_.water_stamp = std::chrono::steady_clock::now();
          inputs_.water_cmd = {static_cast<float>(msg->linear.x),
                               static_cast<float>(msg->angular.z)};
        });

    cmd_pub_ = this->create_publisher<amphi_interfaces::msg::EspCommand>(
        "/esp/cmd", esp_qos);

    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&RtMuxNode::timer_cb, this));

    RCLCPP_INFO(this->get_logger(), "rt_mux started at %.1f Hz (steady_clock)",
                rate_hz);
  }

private:
  static amphibot_rt_mux::Duration to_duration(double seconds) {
    return std::chrono::duration_cast<amphibot_rt_mux::Duration>(
        std::chrono::duration<double>(seconds));
  }

  void timer_cb() {
    inputs_.now = std::chrono::steady_clock::now();
    const auto cmd = compute_mux_command(inputs_, timeouts_, seq_++);
    cmd_pub_->publish(cmd);
  }

  uint32_t seq_{0};
  MuxInputs inputs_{};
  MuxTimeouts timeouts_{};

  rclcpp::Subscription<amphi_interfaces::msg::SystemState>::SharedPtr
      state_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr manual_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr
      nav_safe_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr water_sub_;
  rclcpp::Publisher<amphi_interfaces::msg::EspCommand>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RtMuxNode>());
  rclcpp::shutdown();
  return 0;
}
