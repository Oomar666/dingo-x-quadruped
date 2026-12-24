#ifndef QUADRUPED_HARDWARE_INTERFACE__DINGO_X_HARDWARE_INTERFACE_HPP_
#define QUADRUPED_HARDWARE_INTERFACE__DINGO_X_HARDWARE_INTERFACE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "quadruped_hardware_interface/four_bar_cpp.hpp"
#include "quadruped_hardware_interface/sts3250_protocol.hpp"

namespace quadruped_hardware_interface
{

/// Production-grade ros2_control SystemInterface for the Dingo-X 12-DOF quadruped.
/// Enforces canonical 12-joint ordering, locked ROM & velocity/torque limits,
/// coaxial 28T:32T + planar 4-bar KFE linkage conversion, thermal monitoring,
/// and dual 1 Mbps Linux POSIX termios UART (or safe mock mode for CI/desktop).
class DingoXHardwareInterface : public hardware_interface::SystemInterface
{
public:
  static constexpr std::size_t kNumLegs = 4;
  static constexpr std::size_t kJointsPerLeg = 3;
  static constexpr std::size_t kNumJoints = kNumLegs * kJointsPerLeg;

  // Locked Dingo-X actuator & safety limits (ARCHITECTURE_CONTRACT.md Section 2.1, 2.2, 5.5)
  static constexpr double kHaaLowerRad = -0.61;
  static constexpr double kHaaUpperRad = +0.61;
  static constexpr double kHfeLowerRad = -0.70;
  static constexpr double kHfeUpperRad = +1.57;
  static constexpr double kKfeLowerRad = -2.53;
  static constexpr double kKfeUpperRad = -0.52;

  static constexpr double kVelocityLimitRads = 7.87;
  static constexpr double kPeakTorqueNm = 3.68;
  static constexpr double kContinuousTorqueNm = 1.57;
  static constexpr double kThermalWarningC = 65.0;
  // Midpoint of KFE servo shaft span [-4.824, -0.264] rad so full 261.3 deg ROM maps cleanly
  // inside the 12-bit [0..4095] absolute encoder window centered at tick 2048.
  static constexpr double kKfeServoCenterRad = -2.544335;

  static constexpr std::array<const char *, kNumJoints> kCanonicalJointNames = {
    "fl_haa_joint", "fl_hfe_joint", "fl_kfe_joint",
    "fr_haa_joint", "fr_hfe_joint", "fr_kfe_joint",
    "rl_haa_joint", "rl_hfe_joint", "rl_kfe_joint",
    "rr_haa_joint", "rr_hfe_joint", "rr_kfe_joint"
  };

  static constexpr std::array<uint8_t, kNumJoints> kCanonicalServoIds = {
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12
  };

  static constexpr std::array<double, kNumJoints> kNominalStandRad = {
    0.0, 0.7503, -1.4470,
    0.0, 0.7503, -1.4470,
    0.0, 0.7503, -1.4470,
    0.0, 0.7503, -1.4470
  };

  DingoXHardwareInterface();
  ~DingoXHardwareInterface() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // Read-only telemetry & diagnostic accessors
  bool mock_hardware() const noexcept { return mock_hardware_; }
  bool estop_active() const noexcept { return estop_active_; }
  bool torque_enabled() const noexcept { return torque_enabled_; }
  void set_estop(bool active) noexcept { estop_active_ = active; }

  const std::array<double, kNumJoints> & hw_positions() const noexcept { return hw_positions_; }
  const std::array<double, kNumJoints> & hw_velocities() const noexcept { return hw_velocities_; }
  const std::array<double, kNumJoints> & hw_efforts() const noexcept { return hw_efforts_; }
  const std::array<double, kNumJoints> & hw_commands() const noexcept { return hw_commands_; }
  const std::array<double, kNumJoints> & servo_angles_cmd() const noexcept
  {
    return servo_angles_cmd_;
  }
  const std::array<double, kNumJoints> & temperatures_c() const noexcept { return temperatures_c_; }
  const std::array<double, kNumJoints> & voltages_v() const noexcept { return voltages_v_; }
  const std::array<bool, kNumJoints> & thermal_warnings() const noexcept
  {
    return thermal_warnings_;
  }
  bool any_thermal_warning() const noexcept;

  // Mock telemetry injection helpers (for deterministic CI / unit testing)
  void set_mock_temperature(std::size_t joint_index, double temp_c);
  void set_mock_torque(std::size_t joint_index, double torque_nm);
  void attach_bus_fds_for_test(int left_fd, int right_fd) noexcept;

private:
  static double clamp_joint_rom(std::size_t joint_index, double angle_rad) noexcept;
  void update_thermal_flags() noexcept;

  // Linux POSIX termios UART helpers (only used when mock_hardware_ == false)
  int open_uart_port(const std::string & port_path, int baud_rate);
  void close_uart_ports() noexcept;
  bool write_uart_frame(int fd, const std::vector<uint8_t> & frame);
  bool read_uart_status_packet(int fd, sts3250::StatusPacket & out_pkt);

  FourBarCpp four_bar_;

  // Configuration parameters
  bool mock_hardware_ = true;
  std::string left_port_ = "/dev/ttyAMA1";
  std::string right_port_ = "/dev/ttyAMA2";
  int baud_rate_ = 1000000;
  bool active_ = false;
  bool estop_active_ = false;
  bool torque_enabled_ = false;

  // Dual UART file descriptors (-1 when closed or in mock mode)
  int left_fd_ = -1;
  int right_fd_ = -1;

  // Exported ros2_control state & command buffers (canonical 12-joint order)
  std::array<double, kNumJoints> hw_positions_{};
  std::array<double, kNumJoints> hw_velocities_{};
  std::array<double, kNumJoints> hw_efforts_{};
  std::array<double, kNumJoints> hw_commands_{};
  std::array<double, kNumJoints> prev_clamped_commands_{};

  // Internal servo-space & telemetry buffers
  std::array<double, kNumJoints> servo_angles_cmd_{};
  std::array<double, kNumJoints> servo_angles_state_{};
  std::array<double, kNumJoints> servo_velocities_state_{};
  std::array<double, kNumJoints> servo_efforts_state_{};
  std::array<double, kNumJoints> temperatures_c_{};
  std::array<double, kNumJoints> voltages_v_{};
  std::array<double, kNumJoints> currents_a_{};
  std::array<bool, kNumJoints> thermal_warnings_{};
};

}  // namespace quadruped_hardware_interface

#endif  // QUADRUPED_HARDWARE_INTERFACE__DINGO_X_HARDWARE_INTERFACE_HPP_
