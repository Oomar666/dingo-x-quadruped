#ifndef QUADRUPED_HARDWARE_INTERFACE__FOUR_BAR_CPP_HPP_
#define QUADRUPED_HARDWARE_INTERFACE__FOUR_BAR_CPP_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace quadruped_hardware_interface
{

inline constexpr double kPi = 3.141592653589793238462643383279502884;

/// Locked Dingo-X coaxial 28T:32T spur gear + planar 4-bar KFE pushrod parameters.
/// Matches `cad/specs/dingo_x_cad_params.yaml` (Section 5) and `four_bar_kinematics.py`.
struct FourBarParams
{
  double l2 = 0.130;
  double r_crank = 0.044;
  double r_bellcrank = 0.038;
  double l_rod = 0.138;
  double phi_bell_rad = 174.0 * kPi / 180.0;
  int branch = +1;
  double i_gear = 32.0 / 28.0;
  double rotation_sign = -1.0;
  double eta = 0.90;
};

/// Exact closed-form coaxial 28T:32T + planar 4-bar pushrod kinematics in C++17.
class FourBarCpp
{
public:
  explicit FourBarCpp(const FourBarParams & params = FourBarParams{})
  : params_(params)
  {
  }

  const FourBarParams & params() const noexcept { return params_; }

  /// Exact closed-form 4-bar loop closure: knee angle `q3` -> relative crank angle `theta_rel`.
  double theta_rel_from_q3(double q3) const
  {
    const LoopGeometry g = loop_geometry(q3);
    return g.theta_rel;
  }

  /// Exact closed-form inverse 4-bar loop closure: `theta_rel` -> knee angle `q3` in (-pi, +pi].
  double q3_from_theta_rel(double theta_rel) const
  {
    if (!std::isfinite(theta_rel)) {
      throw std::invalid_argument("theta_rel must be finite");
    }

    const double ax = -params_.r_crank * std::sin(theta_rel);
    const double az = -params_.r_crank * std::cos(theta_rel);

    // Vector W = A - K in thigh frame (K = (0, -l2))
    const double wx = ax;
    const double wz = az + params_.l2;
    const double d_ka = std::hypot(wx, wz);
    if (d_ka <= 1e-12) {
      throw std::domain_error(
        "Degenerate inverse 4-bar loop: crank pin coincides with KFE pivot.");
    }

    const double cos_alp =
      (params_.r_bellcrank * params_.r_bellcrank + d_ka * d_ka - params_.l_rod * params_.l_rod) /
      (2.0 * params_.r_bellcrank * d_ka);
    if (std::abs(cos_alp) >= 1.0) {
      throw std::domain_error("4-bar inverse loop closure infeasible.");
    }

    const double alp = std::acos(cos_alp);
    const double a_w = std::atan2(-wx, -wz);
    const double ang_b = a_w - static_cast<double>(params_.branch) * alp;

    const double q3_raw = ang_b - params_.phi_bell_rad;
    return wrap_to_pi(q3_raw);
  }

  /// Map serial joint angles `[q1, q2, q3]` to servo shaft angles `[th1, th2, th3]`.
  std::array<double, 3> joint_to_servo(const std::array<double, 3> & q) const
  {
    validate_vec3(q, "q");
    const double theta_rel = theta_rel_from_q3(q[2]);
    const double theta_srv3 = params_.rotation_sign * params_.i_gear * (q[1] + theta_rel);
    return {q[0], q[1], theta_srv3};
  }

  /// Exact inverse mapping from servo shaft angles `[th1, th2, th3]` to `[q1, q2, q3]`.
  std::array<double, 3> servo_to_joint(const std::array<double, 3> & theta_srv) const
  {
    validate_vec3(theta_srv, "theta_srv");
    const double q1 = theta_srv[0];
    const double q2 = theta_srv[1];
    const double theta_crank = theta_srv[2] / (params_.rotation_sign * params_.i_gear);
    const double theta_rel = theta_crank - q2;
    const double q3 = q3_from_theta_rel(theta_rel);
    return {q1, q2, q3};
  }

  /// Pushrod-to-bellcrank transmission angle `gamma_B` in radians.
  double transmission_angle(double q3) const
  {
    const LoopGeometry g = loop_geometry(q3);

    const double rx = (g.ax - g.bx) / params_.l_rod;
    const double rz = (g.az - g.bz) / params_.l_rod;
    const double ux = -std::sin(g.ang_b);
    const double uz = -std::cos(g.ang_b);

    const double dot_b = std::clamp(rx * (-ux) + rz * (-uz), -1.0, 1.0);
    return std::acos(dot_b);
  }

  /// Exact analytical derivative `d(theta_rel) / d(q3)` via implicit differentiation.
  double dtheta_rel_dq3(double q3) const
  {
    const LoopGeometry g = loop_geometry(q3);

    const double rx = g.ax - g.bx;
    const double rz = g.az - g.bz;

    const double dax = -params_.r_crank * std::cos(g.theta_rel);
    const double daz = params_.r_crank * std::sin(g.theta_rel);
    const double dbx = -params_.r_bellcrank * std::cos(g.ang_b);
    const double dbz = params_.r_bellcrank * std::sin(g.ang_b);

    const double denom = rx * dax + rz * daz;
    if (std::abs(denom) <= 1e-12) {
      throw std::domain_error("4-bar kinematic toggle singularity.");
    }

    return (rx * dbx + rz * dbz) / denom;
  }

  /// Map serial joint torques `[tau1, tau2, tau3]` to servo shaft torques via J_act^{-T},
  /// scaling KFE servo torque by `1 / eta`.
  std::array<double, 3> joint_torque_to_servo_torque(
    const std::array<double, 3> & q,
    const std::array<double, 3> & tau_joint) const
  {
    validate_vec3(q, "q");
    validate_vec3(tau_joint, "tau_joint");

    const double sg = params_.rotation_sign * params_.i_gear;
    const double dth_dq3 = dtheta_rel_dq3(q[2]);
    if (std::abs(sg * dth_dq3) <= 1e-12) {
      throw std::domain_error("Singular actuation Jacobian.");
    }

    // J_act = [[1, 0, 0], [0, 1, 0], [0, sg, sg * dth_dq3]]
    // J_act^T * tau_srv = tau_joint:
    //   tau_srv1 = tau_j1
    //   tau_srv2 + sg * tau_srv3 = tau_j2
    //   sg * dth_dq3 * tau_srv3 = tau_j3
    const double tau_srv3_ideal = tau_joint[2] / (sg * dth_dq3);
    const double tau_srv2 = tau_joint[1] - sg * tau_srv3_ideal;
    const double tau_srv3 = tau_srv3_ideal / params_.eta;
    return {tau_joint[0], tau_srv2, tau_srv3};
  }

  /// Map serial joint velocities `[q1_dot, q2_dot, q3_dot]` to servo shaft velocities
  /// via `theta_srv_dot = J_act * q_dot`.
  std::array<double, 3> joint_velocity_to_servo_velocity(
    const std::array<double, 3> & q,
    const std::array<double, 3> & q_dot) const
  {
    validate_vec3(q, "q");
    validate_vec3(q_dot, "q_dot");

    const double sg = params_.rotation_sign * params_.i_gear;
    const double dth_dq3 = dtheta_rel_dq3(q[2]);
    const double theta_srv3_dot = sg * (q_dot[1] + dth_dq3 * q_dot[2]);
    return {q_dot[0], q_dot[1], theta_srv3_dot};
  }

  /// Map servo shaft velocities `[th1_dot, th2_dot, th3_dot]` to serial joint velocities
  /// via `q_dot = J_act^{-1} * theta_srv_dot`.
  std::array<double, 3> servo_velocity_to_joint_velocity(
    const std::array<double, 3> & q,
    const std::array<double, 3> & theta_srv_dot) const
  {
    validate_vec3(q, "q");
    validate_vec3(theta_srv_dot, "theta_srv_dot");

    const double sg = params_.rotation_sign * params_.i_gear;
    const double dth_dq3 = dtheta_rel_dq3(q[2]);
    const double denom = sg * dth_dq3;
    if (std::abs(denom) <= 1e-12) {
      throw std::domain_error("Singular actuation Jacobian.");
    }

    const double q1_dot = theta_srv_dot[0];
    const double q2_dot = theta_srv_dot[1];
    const double q3_dot = (theta_srv_dot[2] - sg * theta_srv_dot[1]) / denom;
    return {q1_dot, q2_dot, q3_dot};
  }

  /// Map servo shaft torques `[tau_srv1, tau_srv2, tau_srv3]` to serial joint torques
  /// via `tau_joint = J_act^T * tau_srv`.
  std::array<double, 3> servo_torque_to_joint_torque(
    const std::array<double, 3> & q,
    const std::array<double, 3> & tau_srv) const
  {
    validate_vec3(q, "q");
    validate_vec3(tau_srv, "tau_srv");

    const double sg = params_.rotation_sign * params_.i_gear;
    const double dth_dq3 = dtheta_rel_dq3(q[2]);
    const double tau_j1 = tau_srv[0];
    const double tau_j2 = tau_srv[1] + sg * tau_srv[2];
    const double tau_j3 = sg * dth_dq3 * tau_srv[2];
    return {tau_j1, tau_j2, tau_j3};
  }

private:
  struct LoopGeometry
  {
    double theta_rel;
    double ang_b;
    double ax;
    double az;
    double bx;
    double bz;
  };

  static void validate_vec3(const std::array<double, 3> & v, const char * name)
  {
    for (double x : v) {
      if (!std::isfinite(x)) {
        throw std::invalid_argument(std::string(name) + " contains non-finite values");
      }
    }
  }

  static double wrap_to_pi(double angle) noexcept
  {
    double wrapped = std::fmod(angle + kPi, 2.0 * kPi);
    if (wrapped < 0.0) {
      wrapped += 2.0 * kPi;
    }
    return wrapped - kPi;
  }

  LoopGeometry loop_geometry(double q3) const
  {
    if (!std::isfinite(q3)) {
      throw std::invalid_argument("q3 must be finite");
    }

    const double ang_b = q3 + params_.phi_bell_rad;
    const double bx = -params_.r_bellcrank * std::sin(ang_b);
    const double bz = -params_.l2 - params_.r_bellcrank * std::cos(ang_b);

    const double dist = std::hypot(bx, bz);
    if (dist <= 1e-12) {
      throw std::domain_error("Degenerate 4-bar loop: bellcrank pin coincides with HFE pivot.");
    }

    const double cos_psi =
      (params_.r_crank * params_.r_crank + dist * dist - params_.l_rod * params_.l_rod) /
      (2.0 * params_.r_crank * dist);
    if (std::abs(cos_psi) >= 1.0) {
      throw std::domain_error("4-bar forward loop closure infeasible.");
    }

    const double psi = std::acos(cos_psi);
    const double a_v = std::atan2(-bx, -bz);
    const double theta_rel = a_v + static_cast<double>(params_.branch) * psi;

    const double ax = -params_.r_crank * std::sin(theta_rel);
    const double az = -params_.r_crank * std::cos(theta_rel);

    return {theta_rel, ang_b, ax, az, bx, bz};
  }

  FourBarParams params_;
};

}  // namespace quadruped_hardware_interface

#endif  // QUADRUPED_HARDWARE_INTERFACE__FOUR_BAR_CPP_HPP_
