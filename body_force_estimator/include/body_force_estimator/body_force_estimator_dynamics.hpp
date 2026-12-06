#ifndef FORCE_ESTIMATOR_DYNAMICS_H
#define FORCE_ESTIMATOR_DYNAMICS_H

#include <math.h>
#include <rclcpp/rclcpp.hpp>

#include <Eigen/Dense>

// Leg dynamics for the momentum observer (Go2).
namespace force_estimation_dynamics {
void f_M(Eigen::Vector3d q, int RL, Eigen::Matrix3d& F);
void f_beta(Eigen::Vector3d q, Eigen::Vector3d qd, int RL, Eigen::Vector3d& F);
void f_J_MO(Eigen::Vector3d q, int RL, Eigen::Matrix3d& F);

extern double MO_fric[3];
extern double MO_damp[3];
extern double MO_ktau[3];
// Per-joint wire -> model conversion applied to the joint state:
//   q_model   = joint_scale[j] * q_wire + joint_offset[j]
//   qd_model  = joint_scale[j] * qd_wire
//   tau_model = joint_scale[j] * tau_wire
extern double joint_scale[3];
extern double joint_offset[3];
// Extra per-joint sign applied only to the effort feedback. Gazebo's
// estimator plugin negates the hip torque; real hardware does not. Can be
// overridden with the body_force_estimator.effort_sign parameter.
extern double effort_sign[3];
}  // namespace force_estimation_dynamics

#endif  // FORCE_ESTIMATOR_DYNAMICS_H
