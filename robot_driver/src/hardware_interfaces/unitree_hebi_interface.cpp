#include "robot_driver/hardware_interfaces/unitree_hebi_interface.hpp"

#include <hebi_cpp_api/group_command.hpp>

#include <iostream>
#include <stdexcept>

constexpr int UnitreeHebiInterface::kContinuousArmJoints[3];

UnitreeHebiInterface::UnitreeHebiInterface(const std::string& hebi_config_path)
    : UnitreeInterface("go2w"), hebi_config_path_(hebi_config_path) {}

UnitreeHebiInterface::~UnitreeHebiInterface() {
  arm_running_ = false;
  if (arm_thread_.joinable()) {
    arm_thread_.join();
  }
}

void UnitreeHebiInterface::loadInterface(int argc, char** argv) {
  // Bring up the HEBI arm first: if it's missing we want to fail before the
  // Unitree side releases sport mode and takes over the legs.
  std::vector<std::string> errors;
  hebi_config_ = hebi::RobotConfig::loadConfig(hebi_config_path_, errors);
  for (const auto& err : errors) {
    std::cerr << "UnitreeHebiInterface: config error: " << err << std::endl;
  }
  if (!hebi_config_) {
    throw std::runtime_error("UnitreeHebiInterface: failed to load HEBI config " +
                             hebi_config_path_);
  }

  // Lookup needs a moment to discover modules on the network.
  arm_ = hebi::arm::Arm::create(*hebi_config_);
  if (!arm_) {
    throw std::runtime_error(
        "UnitreeHebiInterface: HEBI arm not found. Check the module "
        "families/names in " + hebi_config_path_ +
        " against hebi Lookup output.");
  }
  if (static_cast<int>(arm_->size()) != kNumArmJoints) {
    throw std::runtime_error("UnitreeHebiInterface: expected 4 arm modules");
  }

  const std::string gains = hebi_config_->getGains("default");
  if (!gains.empty() && !arm_->loadGains(gains)) {
    std::cerr << "UnitreeHebiInterface: failed to load gains " << gains
              << std::endl;
  }

  // Without a goal the HEBI Arm runs "weightless" (grav comp only), which
  // would let the arm flop around while the robot moves. Hold current pose.
  if (!arm_->update()) {
    throw std::runtime_error("UnitreeHebiInterface: no feedback from HEBI arm");
  }
  {
    std::lock_guard<std::mutex> lock(arm_mutex_);
    arm_fbk_pos_ = arm_->lastFeedback().getPosition();
    arm_fbk_vel_ = arm_->lastFeedback().getVelocity();
    arm_fbk_effort_ = arm_->lastFeedback().getEffort();
    arm_fbk_received_ = true;
  }
  arm_->setGoal(hebi::arm::Goal::createFromPosition(arm_fbk_pos_));
  std::cout << "UnitreeHebiInterface: HEBI arm connected, holding pose ["
            << arm_fbk_pos_.transpose() << "]" << std::endl;

  arm_running_ = true;
  arm_thread_ = std::thread(&UnitreeHebiInterface::armLoop, this);

  UnitreeInterface::loadInterface(argc, argv);
}

void UnitreeHebiInterface::unloadInterface() {
  UnitreeInterface::unloadInterface();

  arm_running_ = false;
  if (arm_thread_.joinable()) {
    arm_thread_.join();
  }
  if (arm_) {
    // Matches the Ctrl-C behavior of the standalone HEBI scripts: motors
    // freewheel. Multi-turn encoder state is preserved.
    hebi::GroupCommand cmd(arm_->size());
    for (size_t i = 0; i < arm_->size(); ++i) {
      cmd[i].settings().actuator().controlStrategy().set(
          hebi::Command::ControlStrategy::Off);
    }
    arm_->group().sendCommand(cmd);
  }
}

void UnitreeHebiInterface::armLoop() {
  while (arm_running_) {
    // Blocks until the next feedback packet (cfg feedback_frequency).
    if (!arm_->update()) {
      std::cerr << "UnitreeHebiInterface: HEBI arm feedback timeout"
                << std::endl;
      continue;
    }

    const auto& fbk = arm_->lastFeedback();
    {
      std::lock_guard<std::mutex> lock(arm_mutex_);
      fbk.getPosition(arm_fbk_pos_);
      fbk.getVelocity(arm_fbk_vel_);
      fbk.getEffort(arm_fbk_effort_);

      if (new_arm_goal_) {
        Eigen::VectorXd target = branchAlign(arm_goal_pos_, arm_fbk_pos_);
        if (arm_goal_duration_ > 0.0) {
          arm_->setGoal(hebi::arm::Goal::createFromWaypoint(
              arm_goal_duration_, target, arm_goal_vel_));
        } else {
          arm_->setGoal(
              hebi::arm::Goal::createFromWaypoint(target, arm_goal_vel_));
        }
        new_arm_goal_ = false;
      }
    }

    arm_->send();
  }
}

Eigen::VectorXd UnitreeHebiInterface::branchAlign(
    const Eigen::VectorXd& target, const Eigen::VectorXd& current) const {
  // HEBI feedback is multi-turn; commanded canonical angles would make the
  // motors unwind through 2*pi. Pick the branch closest to the current pose.
  Eigen::VectorXd out = target;
  for (int j : kContinuousArmJoints) {
    const double delta = out[j] - current[j];
    const double wrapped = std::remainder(delta, 2.0 * M_PI);
    out[j] = current[j] + wrapped;
  }
  return out;
}

void UnitreeHebiInterface::setArmCommand(
    const quad_msgs::msg::ArmCommand& arm_command_msg) {
  const auto& positions = arm_command_msg.pos_setpoint;
  const auto& velocities = arm_command_msg.vel_setpoint;
  if (static_cast<int>(positions.size()) != kNumArmJoints) {
    std::cerr << "UnitreeHebiInterface: arm command needs " << kNumArmJoints
              << " positions, got " << positions.size() << std::endl;
    return;
  }

  std::lock_guard<std::mutex> lock(arm_mutex_);
  arm_goal_pos_ = Eigen::Map<const Eigen::VectorXd>(positions.data(),
                                                    kNumArmJoints);
  if (static_cast<int>(velocities.size()) == kNumArmJoints) {
    arm_goal_vel_ = Eigen::Map<const Eigen::VectorXd>(velocities.data(),
                                                      kNumArmJoints);
  } else {
    arm_goal_vel_ = Eigen::VectorXd::Zero(kNumArmJoints);
  }
  arm_goal_duration_ = arm_command_msg.duration;
  new_arm_goal_ = true;
}

bool UnitreeHebiInterface::getArmJointState(
    sensor_msgs::msg::JointState& arm_state_msg) const {
  std::lock_guard<std::mutex> lock(arm_mutex_);
  if (!arm_fbk_received_) {
    return false;
  }

  arm_state_msg.name = arm_joint_names_;
  arm_state_msg.position.assign(arm_fbk_pos_.data(),
                                arm_fbk_pos_.data() + kNumArmJoints);
  arm_state_msg.velocity.assign(arm_fbk_vel_.data(),
                                arm_fbk_vel_.data() + kNumArmJoints);
  arm_state_msg.effort.assign(arm_fbk_effort_.data(),
                              arm_fbk_effort_.data() + kNumArmJoints);
  return true;
}
