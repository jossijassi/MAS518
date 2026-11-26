// Xbox controller teleoperation of the KR210: /joy -> /kr210/joint_command
//
// Hold LB to move. Without RB the sticks move the base joints (1-3),
// with RB also held they move the wrist joints (4-6).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>

class XboxTeleopNode : public rclcpp::Node
{
public:
  XboxTeleopNode()
  : Node("xbox_teleop")
  {
    joint_names_ = declare_parameter<std::vector<std::string>>(
      "joint_names",
      std::vector<std::string>{"R_B1B2", "R_B2A1", "R_A1A2", "R_A2A3", "R_A3A4", "R_A4TA"});
    const std::size_t joint_count = joint_names_.size();

    joint_lower_limits_ = declare_parameter<std::vector<double>>(
      "joint_lower_limits", std::vector<double>(joint_count, -3.14));
    joint_upper_limits_ = declare_parameter<std::vector<double>>(
      "joint_upper_limits", std::vector<double>(joint_count, 3.14));
    joint_directions_ = declare_parameter<std::vector<double>>(
      "joint_directions", std::vector<double>(joint_count, 1.0));  // set -1 to flip a joint

    maximum_joint_speed_ = declare_parameter<double>("maximum_joint_speed", 0.3);  // [rad/s]
    stick_deadzone_ = declare_parameter<double>("stick_deadzone", 0.15);
    command_rate_ = declare_parameter<double>("command_rate", 50.0);              // [Hz]
    joy_timeout_ = declare_parameter<double>("joy_timeout", 0.5);                 // [s]

    // Default indices match the joy package's game_controller_node (Xbox layout)
    enable_button_ = declare_parameter<int64_t>("enable_button", 9);              // LB
    wrist_mode_button_ = declare_parameter<int64_t>("wrist_mode_button", 10);     // RB
    left_stick_x_axis_ = declare_parameter<int64_t>("left_stick_x_axis", 0);
    left_stick_y_axis_ = declare_parameter<int64_t>("left_stick_y_axis", 1);
    right_stick_x_axis_ = declare_parameter<int64_t>("right_stick_x_axis", 2);
    right_stick_y_axis_ = declare_parameter<int64_t>("right_stick_y_axis", 3);

    if (joint_count != 6 || joint_lower_limits_.size() != joint_count ||
      joint_upper_limits_.size() != joint_count || joint_directions_.size() != joint_count)
    {
      throw std::runtime_error("Expected 6 joint names, and 6 values in every joint_* list");
    }

    measured_positions_.assign(joint_count, 0.0);
    target_positions_.assign(joint_count, 0.0);

    // Best effort accepts both best-effort and reliable publishers
    joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "/kr210/joint_states", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::JointState::SharedPtr message) {onJointStates(*message);});

    joy_subscription_ = create_subscription<sensor_msgs::msg::Joy>(
      "/joy", 10,
      [this](const sensor_msgs::msg::Joy::SharedPtr message) {onJoy(*message);});

    joint_command_publisher_ =
      create_publisher<sensor_msgs::msg::JointState>("/kr210/joint_command", 10);

    const auto command_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / command_rate_));
    command_timer_ = create_wall_timer(command_period, [this]() {onCommandTimer();});

    RCLCPP_INFO(get_logger(), "xbox_teleop started. Hold LB to move, LB+RB for the wrist.");
  }

private:
  // Stores the current joint positions in our joint order, matched by name
  void onJointStates(const sensor_msgs::msg::JointState & message)
  {
    for (std::size_t joint_index = 0; joint_index < joint_names_.size(); ++joint_index) {
      const auto name_iterator =
        std::find(message.name.begin(), message.name.end(), joint_names_[joint_index]);
      if (name_iterator == message.name.end()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Joint '%s' not found in /kr210/joint_states", joint_names_[joint_index].c_str());
        return;
      }
      const auto message_index =
        static_cast<std::size_t>(std::distance(message.name.begin(), name_iterator));
      if (message_index >= message.position.size()) {
        return;
      }
      measured_positions_[joint_index] = message.position[message_index];
    }
    have_joint_states_ = true;
  }

  void onJoy(const sensor_msgs::msg::Joy & message)
  {
    latest_joy_ = message;
    last_joy_time_ = std::chrono::steady_clock::now();
    have_joy_ = true;
  }

  void onCommandTimer()
  {
    if (!have_joint_states_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Waiting for /kr210/joint_states ...");
      return;
    }

    // Stop if the controller is disconnected or LB is released (dead man's switch)
    const double seconds_since_joy = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_joy_time_).count();
    const bool joy_is_fresh = have_joy_ && seconds_since_joy < joy_timeout_;
    const bool enable_held = joy_is_fresh && isButtonPressed(enable_button_);

    if (!enable_held) {
      if (teleop_active_) {
        RCLCPP_INFO(get_logger(), "Teleop paused");
      }
      teleop_active_ = false;
      return;  // Isaac holds the last commanded position
    }

    // Start from where the arm actually is, so it never jumps when enabled
    if (!teleop_active_) {
      target_positions_ = measured_positions_;
      teleop_active_ = true;
      RCLCPP_INFO(get_logger(), "Teleop active");
    }

    std::vector<double> stick_inputs(joint_names_.size(), 0.0);
    if (isButtonPressed(wrist_mode_button_)) {
      stick_inputs[3] = readAxis(left_stick_x_axis_);
      stick_inputs[4] = readAxis(left_stick_y_axis_);
      stick_inputs[5] = readAxis(right_stick_x_axis_);
    } else {
      stick_inputs[0] = readAxis(left_stick_x_axis_);
      stick_inputs[1] = readAxis(left_stick_y_axis_);
      stick_inputs[2] = readAxis(right_stick_y_axis_);
    }

    // Stick deflection = joint speed, integrated to a target position
    const double time_step = 1.0 / command_rate_;
    for (std::size_t joint_index = 0; joint_index < joint_names_.size(); ++joint_index) {
      const double joint_speed = maximum_joint_speed_ * joint_directions_[joint_index] *
        applyDeadzone(stick_inputs[joint_index]);
      target_positions_[joint_index] = std::clamp(
        target_positions_[joint_index] + joint_speed * time_step,
        joint_lower_limits_[joint_index], joint_upper_limits_[joint_index]);
    }

    sensor_msgs::msg::JointState joint_command;
    joint_command.header.stamp = now();
    joint_command.name = joint_names_;
    joint_command.position = target_positions_;
    joint_command_publisher_->publish(joint_command);
  }

  bool isButtonPressed(int64_t button_index) const
  {
    return button_index >= 0 &&
           static_cast<std::size_t>(button_index) < latest_joy_.buttons.size() &&
           latest_joy_.buttons[static_cast<std::size_t>(button_index)] == 1;
  }

  double readAxis(int64_t axis_index) const
  {
    if (axis_index < 0 || static_cast<std::size_t>(axis_index) >= latest_joy_.axes.size()) {
      return 0.0;
    }
    return latest_joy_.axes[static_cast<std::size_t>(axis_index)];
  }

  // Ignores small stick drift and rescales so the output still goes smoothly from 0 to 1
  double applyDeadzone(double stick_value) const
  {
    const double magnitude = std::abs(stick_value);
    if (magnitude < stick_deadzone_) {
      return 0.0;
    }
    return std::copysign((magnitude - stick_deadzone_) / (1.0 - stick_deadzone_), stick_value);
  }

  std::vector<std::string> joint_names_;
  std::vector<double> joint_lower_limits_;
  std::vector<double> joint_upper_limits_;
  std::vector<double> joint_directions_;
  double maximum_joint_speed_;
  double stick_deadzone_;
  double command_rate_;
  double joy_timeout_;
  int64_t enable_button_;
  int64_t wrist_mode_button_;
  int64_t left_stick_x_axis_;
  int64_t left_stick_y_axis_;
  int64_t right_stick_x_axis_;
  int64_t right_stick_y_axis_;

  std::vector<double> measured_positions_;
  std::vector<double> target_positions_;
  bool have_joint_states_ = false;
  bool teleop_active_ = false;

  sensor_msgs::msg::Joy latest_joy_;
  std::chrono::steady_clock::time_point last_joy_time_;
  bool have_joy_ = false;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_command_publisher_;
  rclcpp::TimerBase::SharedPtr command_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<XboxTeleopNode>());
  rclcpp::shutdown();
  return 0;
}
