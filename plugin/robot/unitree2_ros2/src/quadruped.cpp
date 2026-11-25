#include <array>
#include <cstddef>
#include <cstdint>

#include <stepit/logging.h>

#include <stepit/robot/unitree2/common.h>
#include <stepit/robot/unitree2_ros2/quadruped.h>

namespace stepit {
Unitree2Ros2Quadruped::Unitree2Ros2Quadruped(const std::string &robot_name)
    : RobotApi(robot_name), low_state_(getDoF(), getNumLegs()) {
  low_cmd_.head[0]    = 0xFE;
  low_cmd_.head[1]    = 0xEF;
  low_cmd_.level_flag = 0xFF;
  low_cmd_.gpio       = 0;
  for (auto &motor_cmd : low_cmd_.motor_cmd) {
    motor_cmd.mode = robot_name == "b2" ? kB2MotorServoMode : kGo2MotorServoMode;
    motor_cmd.q    = kPosStop;
    motor_cmd.dq   = kVelStop;
    motor_cmd.kp   = 0;
    motor_cmd.kd   = 0;
    motor_cmd.tau  = 0;
  }
}

void Unitree2Ros2Quadruped::getControl(bool enable) {
  if (enable) {
    low_cmd_pub_   = getNode()->create_publisher<u2ros2_msg::LowCmd>("/lowcmd", 1);
    low_state_sub_ = getNode()->create_subscription<u2ros2_msg::LowState>(
        "/lowstate", 1, [this](const u2ros2_msg::LowState::SharedPtr msg) { callback(msg); });
  }
}

void Unitree2Ros2Quadruped::setSend(const LowCmd &cmd_msg) {
  for (std::size_t i{}; i < getDoF(); ++i) {
    low_cmd_.motor_cmd[i].q   = cmd_msg[i].q;
    low_cmd_.motor_cmd[i].dq  = cmd_msg[i].dq;
    low_cmd_.motor_cmd[i].kp  = cmd_msg[i].Kp;
    low_cmd_.motor_cmd[i].kd  = cmd_msg[i].Kd;
    low_cmd_.motor_cmd[i].tau = cmd_msg[i].tor;
  }
}

void Unitree2Ros2Quadruped::getRecv(LowState &state_msg) {
  std::lock_guard<std::mutex> _(mutex_);
  state_msg = low_state_;
}

void Unitree2Ros2Quadruped::send() {
  // Gazebo consumes the ROS 2 command fields directly; unlike hardware DDS,
  // it neither checks nor needs the SDK wire-format CRC.
  low_cmd_.crc = 0;
  low_cmd_pub_->publish(low_cmd_);
}

void Unitree2Ros2Quadruped::callback(const u2ros2_msg::LowState::SharedPtr msg) {
  std::lock_guard<std::mutex> _(mutex_);
  low_state_.imu.rpy           = msg->imu_state.rpy;
  low_state_.imu.quaternion    = msg->imu_state.quaternion;
  low_state_.imu.accelerometer = msg->imu_state.accelerometer;
  low_state_.imu.gyroscope     = msg->imu_state.gyroscope;

  for (std::size_t i{}; i < getDoF(); ++i) {
    low_state_.motor_state[i].q   = msg->motor_state[i].q;
    low_state_.motor_state[i].dq  = msg->motor_state[i].dq;
    low_state_.motor_state[i].tor = msg->motor_state[i].tau_est;
  }
  for (std::size_t i{}; i < getNumLegs(); ++i) {
    low_state_.foot_force[i] = msg->foot_force[i];
  }
  low_state_.tick = msg->tick;
}

STEPIT_REGISTER_ROBOTAPI(b2_ros2, kDefPriority, [] { return std::make_unique<Unitree2Ros2Quadruped>("b2"); });
STEPIT_REGISTER_ROBOTAPI(go2_ros2, kDefPriority, [] { return std::make_unique<Unitree2Ros2Quadruped>("go2"); });
}  // namespace stepit
