#include "quadruped_hardware_interface/dingo_x_hardware_interface.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace quadruped_hardware_interface
{

namespace
{
constexpr const char * kLoggerName = "DingoXHardwareInterface";

// Left bus: FL (indices 0,1,2 -> IDs 1,2,3) and RL (indices 6,7,8 -> IDs 7,8,9)
constexpr std::array<std::size_t, 6> kLeftBusIndices = {0, 1, 2, 6, 7, 8};
// Right bus: FR (indices 3,4,5 -> IDs 4,5,6) and RR (indices 9,10,11 -> IDs 10,11,12)
constexpr std::array<std::size_t, 6> kRightBusIndices = {3, 4, 5, 9, 10, 11};

bool parse_bool_param(const std::string & value, bool default_val)
{
  if (value == "true" || value == "True" || value == "TRUE" || value == "1") {
    return true;
  }
  if (value == "false" || value == "False" || value == "FALSE" || value == "0") {
    return false;
  }
  return default_val;
}

speed_t baud_to_speed_t(int baud_rate) noexcept
{
  switch (baud_rate) {
    case 115200:
      return B115200;
    case 500000:
      return B500000;
    case 1000000:
    default:
      return B1000000;
  }
}

}  // namespace

DingoXHardwareInterface::DingoXHardwareInterface()
{
  hw_positions_ = kNominalStandRad;
  hw_commands_ = kNominalStandRad;
  prev_clamped_commands_ = kNominalStandRad;
  hw_velocities_.fill(0.0);
  hw_efforts_.fill(0.0);
  servo_velocities_state_.fill(0.0);
  servo_efforts_state_.fill(0.0);
  temperatures_c_.fill(32.0);
  voltages_v_.fill(12.0);
  currents_a_.fill(0.0);
  thermal_warnings_.fill(false);

  for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
    const std::size_t base = leg * kJointsPerLeg;
    const std::array<double, 3> q_leg = {
      hw_positions_[base], hw_positions_[base + 1], hw_positions_[base + 2]};
    const auto th_leg = four_bar_.joint_to_servo(q_leg);
    for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
      servo_angles_cmd_[base + j] = th_leg[j];
      servo_angles_state_[base + j] = th_leg[j];
    }
  }
}

DingoXHardwareInterface::~DingoXHardwareInterface()
{
  close_uart_ports();
}

hardware_interface::CallbackReturn DingoXHardwareInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Parse hardware parameters (safe default: mock_hardware = true)
  const auto & params = info_.hardware_parameters;
  if (auto it = params.find("mock_hardware"); it != params.end()) {
    mock_hardware_ = parse_bool_param(it->second, true);
  } else {
    mock_hardware_ = true;
  }

  if (auto it = params.find("left_port"); it != params.end()) {
    left_port_ = it->second;
  } else if (auto it2 = params.find("left_uart_port"); it2 != params.end()) {
    left_port_ = it2->second;
  }

  if (auto it = params.find("right_port"); it != params.end()) {
    right_port_ = it->second;
  } else if (auto it2 = params.find("right_uart_port"); it2 != params.end()) {
    right_port_ = it2->second;
  }

  if (auto it = params.find("baud_rate"); it != params.end()) {
    try {
      baud_rate_ = std::stoi(it->second);
    } catch (const std::exception &) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName), "Invalid baud_rate parameter: '%s'", it->second.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // Enforce exact canonical 12-joint ordering
  if (info_.joints.size() != kNumJoints) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLoggerName),
      "Expected exactly %zu joints in canonical order, got %zu.",
      kNumJoints, info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (std::size_t i = 0; i < kNumJoints; ++i) {
    const auto & joint = info_.joints[i];
    if (joint.name != kCanonicalJointNames[i]) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Canonical joint order mismatch at index %zu: expected '%s', got '%s'.",
        i, kCanonicalJointNames[i], joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Joint '%s' must expose exactly one '%s' command interface.",
        joint.name.c_str(), hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }

    bool has_pos = false;
    bool has_vel = false;
    bool has_eff = false;
    for (const auto & si : joint.state_interfaces) {
      if (si.name == hardware_interface::HW_IF_POSITION) {
        has_pos = true;
      } else if (si.name == hardware_interface::HW_IF_VELOCITY) {
        has_vel = true;
      } else if (si.name == hardware_interface::HW_IF_EFFORT) {
        has_eff = true;
      }
    }
    if (!has_pos || !has_vel || !has_eff) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Joint '%s' must expose position, velocity, and effort state interfaces.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  hw_positions_ = kNominalStandRad;
  hw_commands_ = kNominalStandRad;
  prev_clamped_commands_ = kNominalStandRad;
  hw_velocities_.fill(0.0);
  hw_efforts_.fill(0.0);
  servo_velocities_state_.fill(0.0);
  servo_efforts_state_.fill(0.0);
  temperatures_c_.fill(32.0);
  voltages_v_.fill(12.0);
  currents_a_.fill(0.0);
  thermal_warnings_.fill(false);

  for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
    const std::size_t base = leg * kJointsPerLeg;
    const auto th_leg = four_bar_.joint_to_servo(
      {hw_positions_[base], hw_positions_[base + 1], hw_positions_[base + 2]});
    for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
      servo_angles_cmd_[base + j] = th_leg[j];
      servo_angles_state_[base + j] = th_leg[j];
    }
  }

  RCLCPP_INFO(
    rclcpp::get_logger(kLoggerName),
    "Initialized DingoXHardwareInterface (mock_hardware=%s, left_port=%s, right_port=%s, baud=%d).",
    mock_hardware_ ? "true" : "false", left_port_.c_str(), right_port_.c_str(), baud_rate_);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DingoXHardwareInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (mock_hardware_) {
    RCLCPP_INFO(
      rclcpp::get_logger(kLoggerName),
      "Configured DingoXHardwareInterface in safe mock_hardware mode.");
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  left_fd_ = open_uart_port(left_port_, baud_rate_);
  if (left_fd_ < 0) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLoggerName),
      "Failed to open left UART port '%s': %s", left_port_.c_str(), std::strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  right_fd_ = open_uart_port(right_port_, baud_rate_);
  if (right_fd_ < 0) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLoggerName),
      "Failed to open right UART port '%s': %s", right_port_.c_str(), std::strerror(errno));
    close_uart_ports();
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DingoXHardwareInterface::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  close_uart_ports();
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
DingoXHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  state_interfaces.reserve(kNumJoints * 3U);

  for (std::size_t i = 0; i < kNumJoints; ++i) {
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_efforts_[i]);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
DingoXHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  command_interfaces.reserve(kNumJoints);

  for (std::size_t i = 0; i < kNumJoints; ++i) {
    command_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_[i]);
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn DingoXHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    hw_positions_[i] = clamp_joint_rom(i, hw_positions_[i]);
    hw_commands_[i] = hw_positions_[i];
    prev_clamped_commands_[i] = hw_positions_[i];
  }
  active_ = true;
  estop_active_ = false;
  torque_enabled_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DingoXHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  torque_enabled_ = false;

  if (!mock_hardware_) {
    auto disable_bus = [this](int fd, const std::array<std::size_t, 6> & indices) -> bool {
      if (fd < 0) {
        return false;
      }
      std::vector<uint8_t> ids;
      ids.reserve(indices.size());
      for (std::size_t idx : indices) {
        ids.push_back(kCanonicalServoIds[idx]);
      }
      const auto frame = sts3250::build_sync_write_torque_enable(ids, false);
      return write_uart_frame(fd, frame);
    };

    if (!disable_bus(left_fd_, kLeftBusIndices)) {
      RCLCPP_WARN(
        rclcpp::get_logger(kLoggerName),
        "Failed to transmit torque-disable SYNC_WRITE on left UART bus during deactivate.");
    }
    if (!disable_bus(right_fd_, kRightBusIndices)) {
      RCLCPP_WARN(
        rclcpp::get_logger(kLoggerName),
        "Failed to transmit torque-disable SYNC_WRITE on right UART bus during deactivate.");
    }
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DingoXHardwareInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  const double dt = period.seconds();

  if (mock_hardware_) {
    // Convert simulated servo-shaft state back into serial joint space via FourBarCpp::servo_to_joint
    for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
      const std::size_t base = leg * kJointsPerLeg;
      const std::array<double, 3> th_state = {
        servo_angles_state_[base], servo_angles_state_[base + 1], servo_angles_state_[base + 2]};
      const std::array<double, 3> q_meas = four_bar_.servo_to_joint(th_state);

      for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
        const std::size_t idx = base + j;
        const double prev_pos = hw_positions_[idx];
        hw_positions_[idx] = clamp_joint_rom(idx, q_meas[j]);
        hw_velocities_[idx] = (dt > 1e-6) ? ((hw_positions_[idx] - prev_pos) / dt) : 0.0;
        hw_efforts_[idx] = std::clamp(hw_efforts_[idx], -kPeakTorqueNm, kPeakTorqueNm);
      }
    }
    update_thermal_flags();
    return hardware_interface::return_type::OK;
  }

  // Real hardware path: dual 1 Mbps UART SYNC_READ (0x82)
  auto poll_bus = [this](int fd, const std::array<std::size_t, 6> & indices) -> bool {
    if (fd < 0) {
      return false;
    }
    std::vector<uint8_t> ids;
    ids.reserve(indices.size());
    for (std::size_t idx : indices) {
      ids.push_back(kCanonicalServoIds[idx]);
    }
    const auto req = sts3250::build_sync_read_telemetry(ids);
    if (!write_uart_frame(fd, req)) {
      return false;
    }

    for (std::size_t n = 0; n < indices.size(); ++n) {
      sts3250::StatusPacket pkt;
      if (!read_uart_status_packet(fd, pkt) || !pkt.valid) {
        break;
      }

      const auto id_it = std::find(
        kCanonicalServoIds.begin(), kCanonicalServoIds.end(), pkt.id);
      if (id_it == kCanonicalServoIds.end()) {
        continue;
      }
      const std::size_t joint_idx =
        static_cast<std::size_t>(id_it - kCanonicalServoIds.begin());
      if (std::find(indices.begin(), indices.end(), joint_idx) == indices.end()) {
        continue;
      }

      const double center_rad = (joint_idx % kJointsPerLeg == 2U) ? kKfeServoCenterRad : 0.0;
      const auto sample = sts3250::decode_telemetry(pkt, sts3250::kCenterTick, center_rad);
      if (sample.valid) {
        servo_angles_state_[joint_idx] = sample.position_rad;
        servo_velocities_state_[joint_idx] = sample.velocity_rads;
        servo_efforts_state_[joint_idx] = sample.torque_nm;
        voltages_v_[joint_idx] = sample.voltage_v;
        temperatures_c_[joint_idx] = sample.temperature_c;
        currents_a_[joint_idx] = sample.current_a;
      }
    }
    return true;
  };

  if (!poll_bus(left_fd_, kLeftBusIndices) || !poll_bus(right_fd_, kRightBusIndices)) {
    return hardware_interface::return_type::ERROR;
  }

  for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
    const std::size_t base = leg * kJointsPerLeg;
    const auto q_meas = four_bar_.servo_to_joint(
      {servo_angles_state_[base], servo_angles_state_[base + 1], servo_angles_state_[base + 2]});

    std::array<double, 3> q_clamped{};
    for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
      q_clamped[j] = clamp_joint_rom(base + j, q_meas[j]);
      hw_positions_[base + j] = q_clamped[j];
    }

    const auto q_dot = four_bar_.servo_velocity_to_joint_velocity(
      q_clamped,
      {servo_velocities_state_[base],
       servo_velocities_state_[base + 1],
       servo_velocities_state_[base + 2]});
    const auto tau_joint = four_bar_.servo_torque_to_joint_torque(
      q_clamped,
      {servo_efforts_state_[base],
       servo_efforts_state_[base + 1],
       servo_efforts_state_[base + 2]});

    for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
      hw_velocities_[base + j] = q_dot[j];
      hw_efforts_[base + j] = std::clamp(tau_joint[j], -kPeakTorqueNm, kPeakTorqueNm);
    }
  }

  update_thermal_flags();
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DingoXHardwareInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!active_) {
    return hardware_interface::return_type::OK;
  }

  const double dt = period.seconds();
  const double max_step = (dt > 1e-6) ? (kVelocityLimitRads * dt) : kVelocityLimitRads;

  std::array<double, kNumJoints> clamped_cmd{};
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    double target = estop_active_ ? prev_clamped_commands_[i] : hw_commands_[i];
    if (!std::isfinite(target)) {
      target = prev_clamped_commands_[i];
    }
    target = clamp_joint_rom(i, target);
    const double delta = std::clamp(target - prev_clamped_commands_[i], -max_step, max_step);
    clamped_cmd[i] = clamp_joint_rom(i, prev_clamped_commands_[i] + delta);
    prev_clamped_commands_[i] = clamped_cmd[i];
  }

  // Apply exact coaxial 28T:32T + planar 4-bar linkage mapping per leg
  std::array<uint16_t, kNumJoints> raw_ticks{};
  for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
    const std::size_t base = leg * kJointsPerLeg;
    const auto th_leg = four_bar_.joint_to_servo(
      {clamped_cmd[base], clamped_cmd[base + 1], clamped_cmd[base + 2]});
    for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
      const std::size_t idx = base + j;
      const double center_rad = (j == 2U) ? kKfeServoCenterRad : 0.0;
      servo_angles_cmd_[idx] = th_leg[j];
      raw_ticks[idx] = sts3250::rad_to_ticks(th_leg[j], sts3250::kCenterTick, center_rad);
    }
  }

  if (mock_hardware_) {
    // Track quantized 12-bit servo ticks cleanly in mock mode
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      const double center_rad = (i % kJointsPerLeg == 2U) ? kKfeServoCenterRad : 0.0;
      servo_angles_state_[i] =
        sts3250::ticks_to_rad(raw_ticks[i], sts3250::kCenterTick, center_rad);
    }
    return hardware_interface::return_type::OK;
  }

  // Real hardware path: dual 1 Mbps UART SYNC_WRITE (0x83)
  auto send_bus = [this, &raw_ticks](int fd, const std::array<std::size_t, 6> & indices) -> bool {
    if (fd < 0) {
      return false;
    }
    std::vector<uint8_t> ids;
    std::vector<uint16_t> ticks;
    ids.reserve(indices.size());
    ticks.reserve(indices.size());
    for (std::size_t idx : indices) {
      ids.push_back(kCanonicalServoIds[idx]);
      ticks.push_back(raw_ticks[idx]);
    }
    const auto frame = sts3250::build_sync_write_positions(ids, ticks);
    return write_uart_frame(fd, frame);
  };

  if (!send_bus(left_fd_, kLeftBusIndices) || !send_bus(right_fd_, kRightBusIndices)) {
    return hardware_interface::return_type::ERROR;
  }

  return hardware_interface::return_type::OK;
}

bool DingoXHardwareInterface::any_thermal_warning() const noexcept
{
  return std::any_of(
    thermal_warnings_.begin(), thermal_warnings_.end(), [](bool flag) { return flag; });
}

void DingoXHardwareInterface::set_mock_temperature(std::size_t joint_index, double temp_c)
{
  if (joint_index < kNumJoints && std::isfinite(temp_c)) {
    temperatures_c_[joint_index] = temp_c;
    update_thermal_flags();
  }
}

void DingoXHardwareInterface::set_mock_torque(std::size_t joint_index, double torque_nm)
{
  if (joint_index < kNumJoints && std::isfinite(torque_nm)) {
    hw_efforts_[joint_index] = std::clamp(torque_nm, -kPeakTorqueNm, kPeakTorqueNm);
    update_thermal_flags();
  }
}

void DingoXHardwareInterface::attach_bus_fds_for_test(int left_fd, int right_fd) noexcept
{
  close_uart_ports();
  left_fd_ = left_fd;
  right_fd_ = right_fd;
}

double DingoXHardwareInterface::clamp_joint_rom(std::size_t joint_index, double angle_rad) noexcept
{
  switch (joint_index % kJointsPerLeg) {
    case 0:
      return std::clamp(angle_rad, kHaaLowerRad, kHaaUpperRad);
    case 1:
      return std::clamp(angle_rad, kHfeLowerRad, kHfeUpperRad);
    case 2:
    default:
      return std::clamp(angle_rad, kKfeLowerRad, kKfeUpperRad);
  }
}

void DingoXHardwareInterface::update_thermal_flags() noexcept
{
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    thermal_warnings_[i] =
      (temperatures_c_[i] > kThermalWarningC) ||
      (std::abs(hw_efforts_[i]) > kContinuousTorqueNm);
  }
}

int DingoXHardwareInterface::open_uart_port(const std::string & port_path, int baud_rate)
{
  const int fd = ::open(port_path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    return -1;
  }

  struct termios tty{};
  if (::tcgetattr(fd, &tty) != 0) {
    ::close(fd);
    return -1;
  }

  ::cfmakeraw(&tty);
  const speed_t speed = baud_to_speed_t(baud_rate);
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);

  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
    ::close(fd);
    return -1;
  }

  ::tcflush(fd, TCIOFLUSH);
  return fd;
}

void DingoXHardwareInterface::close_uart_ports() noexcept
{
  if (left_fd_ >= 0) {
    ::close(left_fd_);
    left_fd_ = -1;
  }
  if (right_fd_ >= 0) {
    ::close(right_fd_);
    right_fd_ = -1;
  }
}

bool DingoXHardwareInterface::write_uart_frame(int fd, const std::vector<uint8_t> & frame)
{
  std::size_t written = 0;
  while (written < frame.size()) {
    const ssize_t n = ::write(fd, frame.data() + written, frame.size() - written);
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      return false;
    }
    written += static_cast<std::size_t>(n);
  }
  return true;
}

bool DingoXHardwareInterface::read_uart_status_packet(int fd, sts3250::StatusPacket & out_pkt)
{
  std::vector<uint8_t> buf;
  buf.reserve(32U);

  auto read_byte = [fd](uint8_t & byte) -> bool {
    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(fd, &rfds);
    struct timeval tv{};
    tv.tv_sec = 0;
    tv.tv_usec = 2000;  // 2 ms per-byte timeout for 1 Mbps half-duplex bus
    const int ret = ::select(fd + 1, &rfds, nullptr, nullptr, &tv);
    if (ret <= 0) {
      return false;
    }
    const ssize_t n = ::read(fd, &byte, 1);
    return n == 1;
  };

  // Synchronize on 0xFF 0xFF header
  uint8_t b = 0;
  int synced = 0;
  for (int tries = 0; tries < 64 && synced < 2; ++tries) {
    if (!read_byte(b)) {
      return false;
    }
    if (b == sts3250::kHeader0) {
      ++synced;
    } else {
      synced = 0;
    }
  }
  if (synced < 2) {
    return false;
  }

  buf.push_back(sts3250::kHeader0);
  buf.push_back(sts3250::kHeader1);

  uint8_t id = 0;
  uint8_t len = 0;
  if (!read_byte(id) || !read_byte(len) || len < 2U) {
    return false;
  }
  buf.push_back(id);
  buf.push_back(len);

  for (uint8_t i = 0; i < len; ++i) {
    if (!read_byte(b)) {
      return false;
    }
    buf.push_back(b);
  }

  out_pkt = sts3250::parse_status_packet(buf);
  return out_pkt.valid;
}

}  // namespace quadruped_hardware_interface

PLUGINLIB_EXPORT_CLASS(
  quadruped_hardware_interface::DingoXHardwareInterface,
  hardware_interface::SystemInterface)
