#ifndef UNITREE_HEBI_INTERFACE_H
#define UNITREE_HEBI_INTERFACE_H

#include <robot_driver/hardware_interfaces/unitree_interface.hpp>

#include <quad_msgs/msg/arm_command.hpp>

#include <hebi_cpp_api/arm/arm.hpp>
#include <hebi_cpp_api/robot_config.hpp>

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

//! Hardware interface for a Unitree Go2-W with a HEBI 4-DoF arm on its back.
/*!
   UnitreeHebiInterface reuses UnitreeInterface (as "go2w") for the 12 leg
   motors + 4 wheels over Unitree DDS, and drives the HEBI arm through the
   HEBI C++ Arm API (gravity / dynamics compensation plugins from the robot
   config file).

   The arm runs in its own thread: hebi::arm::Arm::update() blocks on module
   feedback (~feedback_frequency in the cfg) and must be followed by send()
   faster than command_lifetime, or the modules drop torque. Running it from
   the 500 Hz robot_driver loop would stall the legs.

   Arm commands are set with setArmCommand() and are replanned by the HEBI
   Arm trajectory generator, so a discrete target or a streamed setpoint are
   both smoothed. On load, the arm holds its current pose.
*/
class UnitreeHebiInterface : public UnitreeInterface {
 public:
  static constexpr int kNumArmJoints = 4;

  //! @param[in] hebi_config_path Path to the HEBI robot config (.cfg.yaml)
  explicit UnitreeHebiInterface(const std::string& hebi_config_path);
  ~UnitreeHebiInterface();

  void loadInterface(int argc, char** argv) override;
  void unloadInterface() override;

  //! Set a new arm joint target [rad], in J1..J4 order. Continuous joints
  //! are branch-aligned to the current multi-turn feedback before planning.
  //! vel_setpoint may be empty (zero); duration <= 0 uses HEBI's timing.
  void setArmCommand(const quad_msgs::msg::ArmCommand& arm_command_msg);

  //! Latest arm feedback. Returns false if no feedback has been received.
  bool getArmJointState(sensor_msgs::msg::JointState& arm_state_msg) const;

  const std::vector<std::string>& getArmJointNames() const {
    return arm_joint_names_;
  }

 private:
  void armLoop();
  Eigen::VectorXd branchAlign(const Eigen::VectorXd& target,
                              const Eigen::VectorXd& current) const;

  std::string hebi_config_path_;
  std::unique_ptr<hebi::RobotConfig> hebi_config_;
  std::unique_ptr<hebi::arm::Arm> arm_;

  std::thread arm_thread_;
  std::atomic<bool> arm_running_{false};

  mutable std::mutex arm_mutex_;
  bool new_arm_goal_ = false;
  Eigen::VectorXd arm_goal_pos_;
  Eigen::VectorXd arm_goal_vel_;
  double arm_goal_duration_ = 0.0;
  Eigen::VectorXd arm_fbk_pos_;
  Eigen::VectorXd arm_fbk_vel_;
  Eigen::VectorXd arm_fbk_effort_;
  bool arm_fbk_received_ = false;

  // J1-J3 are continuous (multi-turn); J4 is revolute.
  static constexpr int kContinuousArmJoints[3] = {0, 1, 2};

  // URDF joint names (go2w_description_hebi.urdf).
  std::vector<std::string> arm_joint_names_ = {"J1_base", "J2_shoulder",
                                               "J3_elbow", "J4_wrist"};
};

#endif  // UNITREE_HEBI_INTERFACE_H
