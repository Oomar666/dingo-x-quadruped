#include <gtest/gtest.h>

#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "quadruped_hardware_interface/dingo_x_hardware_interface.hpp"
#include "quadruped_hardware_interface/four_bar_cpp.hpp"
#include "quadruped_hardware_interface/sts3250_protocol.hpp"

namespace
{

using quadruped_hardware_interface::DingoXHardwareInterface;
using quadruped_hardware_interface::FourBarCpp;
using quadruped_hardware_interface::kPi;

hardware_interface::HardwareInfo make_canonical_hardware_info(bool mock_hardware = true)
{
  hardware_interface::HardwareInfo info;
  info.name = "DingoXSystem";
  info.type = "system";
  info.hardware_parameters["mock_hardware"] = mock_hardware ? "true" : "false";
  info.hardware_parameters["left_port"] = "/dev/ttyAMA1";
  info.hardware_parameters["right_port"] = "/dev/ttyAMA2";
  info.hardware_parameters["baud_rate"] = "1000000";

  for (const char * name : DingoXHardwareInterface::kCanonicalJointNames) {
    hardware_interface::ComponentInfo joint;
    joint.name = name;

    hardware_interface::InterfaceInfo pos_cmd;
    pos_cmd.name = hardware_interface::HW_IF_POSITION;
    joint.command_interfaces.push_back(pos_cmd);

    for (const char * si_name : {
        hardware_interface::HW_IF_POSITION,
        hardware_interface::HW_IF_VELOCITY,
        hardware_interface::HW_IF_EFFORT})
    {
      hardware_interface::InterfaceInfo si;
      si.name = si_name;
      joint.state_interfaces.push_back(si);
    }

    info.joints.push_back(joint);
  }
  return info;
}

TEST(FourBarCppTest, NominalStandMatchesLockedSpec)
{
  FourBarCpp fb;
  const std::array<double, 3> q_nom = {0.0, 0.750316, -1.447027};
  const auto theta_srv = fb.joint_to_servo(q_nom);

  EXPECT_NEAR(theta_srv[0], 0.0, 1e-12);
  EXPECT_NEAR(theta_srv[1], 0.750316, 1e-12);
  EXPECT_NEAR(theta_srv[2], -2.878255, 1e-5);

  const double gamma_deg = fb.transmission_angle(q_nom[2]) * 180.0 / kPi;
  EXPECT_NEAR(gamma_deg, 93.23, 0.02);

  const auto q_recovered = fb.servo_to_joint(theta_srv);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR(q_recovered[i], q_nom[i], 1e-12);
  }
}

TEST(FourBarCppTest, FullRomRoundTripSubPicoradian)
{
  FourBarCpp fb;
  double max_err = 0.0;

  for (int i = 0; i <= 20; ++i) {
    const double q2 = -0.70 + (1.57 - (-0.70)) * static_cast<double>(i) / 20.0;
    for (int j = 0; j <= 20; ++j) {
      const double q3 = -2.53 + (-0.52 - (-2.53)) * static_cast<double>(j) / 20.0;
      const std::array<double, 3> q = {0.15, q2, q3};
      const auto th = fb.joint_to_servo(q);
      const auto q_rec = fb.servo_to_joint(th);
      for (std::size_t k = 0; k < 3; ++k) {
        max_err = std::max(max_err, std::abs(q_rec[k] - q[k]));
      }
    }
  }

  EXPECT_LT(max_err, 1e-12);
}

TEST(Sts3250ProtocolTest, SyncWriteAndSyncReadFramingAndChecksum)
{
  namespace proto = quadruped_hardware_interface::sts3250;

  // SYNC_WRITE (0x83)
  const std::vector<uint8_t> ids = {1, 2, 3};
  const std::vector<uint16_t> ticks = {2048, 2537, 172};
  const auto sw = proto::build_sync_write_positions(ids, ticks);

  // Header + ID + LEN + INST + ADDR + DATA_LEN + 3*(ID+2B) + CSUM = 7 + 9 + 1 = 17
  ASSERT_EQ(sw.size(), 17U);
  EXPECT_EQ(sw[0], 0xFF);
  EXPECT_EQ(sw[1], 0xFF);
  EXPECT_EQ(sw[2], 0xFE);
  EXPECT_EQ(sw[3], 13U);  // 3 * 3 + 4
  EXPECT_EQ(sw[4], 0x83);
  EXPECT_EQ(sw[5], proto::kRegGoalPositionL);
  EXPECT_EQ(sw[6], 0x02);
  // First servo: ID=1, 2048 = 0x0800 -> [0x00, 0x08]
  EXPECT_EQ(sw[7], 1U);
  EXPECT_EQ(sw[8], 0x00);
  EXPECT_EQ(sw[9], 0x08);
  EXPECT_EQ(sw.back(), proto::compute_checksum(sw.data() + 2, sw.size() - 3));

  // SYNC_READ (0x82)
  const auto sr = proto::build_sync_read_telemetry(ids);
  ASSERT_EQ(sr.size(), 11U);
  EXPECT_EQ(sr[0], 0xFF);
  EXPECT_EQ(sr[1], 0xFF);
  EXPECT_EQ(sr[2], 0xFE);
  EXPECT_EQ(sr[3], 7U);  // 3 + 4
  EXPECT_EQ(sr[4], 0x82);
  EXPECT_EQ(sr[5], proto::kRegPresentPositionL);
  EXPECT_EQ(sr[6], proto::kTelemetryFullLen);
  EXPECT_EQ(sr[7], 1U);
  EXPECT_EQ(sr[8], 2U);
  EXPECT_EQ(sr[9], 3U);
  EXPECT_EQ(sr.back(), proto::compute_checksum(sr.data() + 2, sr.size() - 3));
}

TEST(Sts3250ProtocolTest, TickConversionAndStatusPacketParsing)
{
  namespace proto = quadruped_hardware_interface::sts3250;

  EXPECT_EQ(proto::rad_to_ticks(0.0), 2048U);
  EXPECT_NEAR(proto::ticks_to_rad(2048U), 0.0, 1e-12);
  EXPECT_EQ(proto::rad_to_ticks(100.0), 4095U);
  EXPECT_EQ(proto::rad_to_ticks(-100.0), 0U);

  // Build synthetic valid 8-byte telemetry status packet for ID=3
  std::vector<uint8_t> pkt = {
    0xFF, 0xFF, 0x03, 0x0A, 0x00,
    0x00, 0x08,  // Pos = 2048 -> 0.0 rad
    0x00, 0x00,  // Speed = 0
    0x64, 0x00,  // Load = 100 (10% stall = 0.49 N*m)
    0x78,        // Voltage = 120 -> 12.0 V
    0x2D         // Temp = 45 C
  };
  pkt.push_back(proto::compute_checksum(pkt.data() + 2, pkt.size() - 2));

  const auto parsed = proto::parse_status_packet(pkt);
  ASSERT_TRUE(parsed.valid);
  EXPECT_EQ(parsed.id, 3U);
  EXPECT_EQ(parsed.error, 0U);

  const auto telem = proto::decode_telemetry(parsed);
  ASSERT_TRUE(telem.valid);
  EXPECT_NEAR(telem.position_rad, 0.0, 1e-12);
  EXPECT_NEAR(telem.torque_nm, 0.49, 1e-6);
  EXPECT_NEAR(telem.voltage_v, 12.0, 1e-6);
  EXPECT_NEAR(telem.temperature_c, 45.0, 1e-6);

  // Corrupt checksum -> must be rejected
  pkt.back() ^= 0xFF;
  EXPECT_FALSE(proto::parse_status_packet(pkt).valid);
}

TEST(DingoXHardwareInterfaceTest, MockLifecycleRomClampingAndThermalWarning)
{
  DingoXHardwareInterface hw;
  const auto info = make_canonical_hardware_info(true);

  ASSERT_EQ(hw.on_init(info), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_configure(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);

  auto state_ifs = hw.export_state_interfaces();
  auto cmd_ifs = hw.export_command_interfaces();
  ASSERT_EQ(state_ifs.size(), 36U);
  ASSERT_EQ(cmd_ifs.size(), 12U);

  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_TRUE(hw.torque_enabled());

  // Command out-of-ROM values on FL leg and step with large enough dt to reach clamped targets
  cmd_ifs[0].set_value(2.0);    // HAA upper clamp = +0.61
  cmd_ifs[1].set_value(3.0);    // HFE upper clamp = +1.57
  cmd_ifs[2].set_value(-4.0);   // KFE lower clamp = -2.53

  const rclcpp::Time t0(0, 0);
  const rclcpp::Duration dt_large = rclcpp::Duration::from_seconds(1.0);
  ASSERT_EQ(hw.write(t0, dt_large), hardware_interface::return_type::OK);
  ASSERT_EQ(hw.read(t0, dt_large), hardware_interface::return_type::OK);

  // Verify ROM clamping (within 12-bit encoder quantization ~0.002 rad)
  EXPECT_NEAR(hw.hw_positions()[0], DingoXHardwareInterface::kHaaUpperRad, 0.005);
  EXPECT_NEAR(hw.hw_positions()[1], DingoXHardwareInterface::kHfeUpperRad, 0.005);
  EXPECT_NEAR(hw.hw_positions()[2], DingoXHardwareInterface::kKfeLowerRad, 0.005);

  // Verify 4-bar linkage mapping was applied in write()
  FourBarCpp fb;
  const auto expected_srv = fb.joint_to_servo(
    {DingoXHardwareInterface::kHaaUpperRad,
     DingoXHardwareInterface::kHfeUpperRad,
     DingoXHardwareInterface::kKfeLowerRad});
  EXPECT_NEAR(hw.servo_angles_cmd()[2], expected_srv[2], 1e-9);

  // Verify thermal warning detection (> 65 C or > 1.57 N*m)
  EXPECT_FALSE(hw.any_thermal_warning());
  hw.set_mock_temperature(2, 68.5);
  EXPECT_TRUE(hw.thermal_warnings()[2]);
  EXPECT_TRUE(hw.any_thermal_warning());

  hw.set_mock_temperature(2, 40.0);
  EXPECT_FALSE(hw.any_thermal_warning());

  hw.set_mock_torque(5, 2.10);
  EXPECT_TRUE(hw.thermal_warnings()[5]);
  EXPECT_TRUE(hw.any_thermal_warning());

  ASSERT_EQ(hw.on_deactivate(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_FALSE(hw.torque_enabled());
}

TEST(DingoXHardwareInterfaceTest, RejectsNonCanonicalJointOrder)
{
  DingoXHardwareInterface hw;
  auto info = make_canonical_hardware_info(true);
  std::swap(info.joints[0], info.joints[3]);

  EXPECT_EQ(hw.on_init(info), hardware_interface::CallbackReturn::ERROR);
}

std::vector<uint8_t> make_status_packet(
  uint8_t servo_id,
  double pos_rad,
  double vel_rads,
  double torque_nm,
  double temp_c,
  double center_rad)
{
  namespace proto = quadruped_hardware_interface::sts3250;

  const uint16_t pos_ticks = proto::rad_to_ticks(pos_rad, proto::kCenterTick, center_rad);

  const uint16_t spd_mag = static_cast<uint16_t>(
    std::clamp(std::llround(std::abs(vel_rads) * proto::kTicksPerRad), 0LL, 0x7FFFLL));
  const uint16_t spd_raw = (vel_rads < 0.0) ? static_cast<uint16_t>(spd_mag | 0x8000u) : spd_mag;

  const uint16_t load_mag = static_cast<uint16_t>(
    std::clamp(
      std::llround((std::abs(torque_nm) / proto::kStallTorqueNm) * 1000.0), 0LL, 1000LL));
  const uint16_t load_raw =
    (torque_nm < 0.0) ? static_cast<uint16_t>(load_mag | 0x0400u) : load_mag;

  std::vector<uint8_t> pkt = {
    proto::kHeader0, proto::kHeader1,
    servo_id,
    0x0A,  // LEN = 8 telemetry bytes + 2 (ERR + CSUM)
    0x00,  // ERR = 0
    static_cast<uint8_t>(pos_ticks & 0xFFu),
    static_cast<uint8_t>((pos_ticks >> 8U) & 0xFFu),
    static_cast<uint8_t>(spd_raw & 0xFFu),
    static_cast<uint8_t>((spd_raw >> 8U) & 0xFFu),
    static_cast<uint8_t>(load_raw & 0xFFu),
    static_cast<uint8_t>((load_raw >> 8U) & 0xFFu),
    120U,  // 12.0 V
    static_cast<uint8_t>(std::clamp(std::llround(temp_c), 0LL, 120LL))
  };
  pkt.push_back(proto::compute_checksum(pkt.data() + 2, pkt.size() - 2));
  return pkt;
}

void write_all_fd(int fd, const std::vector<uint8_t> & data)
{
  std::size_t written = 0;
  while (written < data.size()) {
    const ssize_t n = ::write(fd, data.data() + written, data.size() - written);
    ASSERT_GT(n, 0);
    written += static_cast<std::size_t>(n);
  }
}

TEST(DingoXHardwareInterfaceTest, FourBarJacobianVelocityAndEffortRoundTripInRead)
{
  DingoXHardwareInterface hw;
  const auto info = make_canonical_hardware_info(false);
  ASSERT_EQ(hw.on_init(info), hardware_interface::CallbackReturn::SUCCESS);

  int left_sv[2] = {-1, -1};
  int right_sv[2] = {-1, -1};
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_STREAM, 0, left_sv), 0);
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_STREAM, 0, right_sv), 0);
  hw.attach_bus_fds_for_test(left_sv[0], right_sv[0]);

  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);

  FourBarCpp fb;
  const std::array<double, 3> q_fl = {0.12, 0.750316, -1.447027};
  const std::array<double, 3> q_dot_fl = {0.25, -0.40, 0.85};
  const std::array<double, 3> tau_srv_fl = {0.22, -0.35, 0.45};

  const auto th_fl = fb.joint_to_servo(q_fl);
  const auto th_dot_fl = fb.joint_velocity_to_servo_velocity(q_fl, q_dot_fl);
  const auto tau_joint_fl_expected = fb.servo_torque_to_joint_torque(q_fl, tau_srv_fl);

  // Sanity-check that KFE servo velocity & torque differ from serial coordinates
  EXPECT_NE(std::signbit(th_dot_fl[2]), std::signbit(q_dot_fl[2]));
  EXPECT_NE(std::signbit(tau_joint_fl_expected[2]), std::signbit(tau_srv_fl[2]));

  // Nominal stand servo angles for the other 3 legs
  const std::array<double, 3> q_nom = {0.0, 0.7503, -1.4470};
  const auto th_nom = fb.joint_to_servo(q_nom);

  const std::array<std::size_t, 6> left_indices = {0, 1, 2, 6, 7, 8};
  const std::array<std::size_t, 6> right_indices = {3, 4, 5, 9, 10, 11};

  for (std::size_t idx : left_indices) {
    const std::size_t j = idx % 3U;
    const double center_rad = (j == 2U) ? DingoXHardwareInterface::kKfeServoCenterRad : 0.0;
    const bool is_fl = (idx < 3U);
    const auto pkt = make_status_packet(
      DingoXHardwareInterface::kCanonicalServoIds[idx],
      is_fl ? th_fl[j] : th_nom[j],
      is_fl ? th_dot_fl[j] : 0.0,
      is_fl ? tau_srv_fl[j] : 0.0,
      38.0,
      center_rad);
    write_all_fd(left_sv[1], pkt);
  }
  for (std::size_t idx : right_indices) {
    const std::size_t j = idx % 3U;
    const double center_rad = (j == 2U) ? DingoXHardwareInterface::kKfeServoCenterRad : 0.0;
    const auto pkt = make_status_packet(
      DingoXHardwareInterface::kCanonicalServoIds[idx],
      th_nom[j], 0.0, 0.0, 36.0, center_rad);
    write_all_fd(right_sv[1], pkt);
  }

  ASSERT_EQ(
    hw.read(rclcpp::Time(0, 0), rclcpp::Duration::from_seconds(0.005)),
    hardware_interface::return_type::OK);

  for (std::size_t j = 0; j < 3U; ++j) {
    EXPECT_NEAR(hw.hw_positions()[j], q_fl[j], 0.005);
    EXPECT_NEAR(hw.hw_velocities()[j], q_dot_fl[j], 0.01);
    EXPECT_NEAR(hw.hw_efforts()[j], tau_joint_fl_expected[j], 0.02);
  }

  ::close(left_sv[1]);
  ::close(right_sv[1]);
}

TEST(DingoXHardwareInterfaceTest, OutOfOrderAndMissingIdPacketDemuxSafety)
{
  DingoXHardwareInterface hw;
  const auto info = make_canonical_hardware_info(false);
  ASSERT_EQ(hw.on_init(info), hardware_interface::CallbackReturn::SUCCESS);

  int left_sv[2] = {-1, -1};
  int right_sv[2] = {-1, -1};
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_STREAM, 0, left_sv), 0);
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_STREAM, 0, right_sv), 0);
  hw.attach_bus_fds_for_test(left_sv[0], right_sv[0]);

  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);

  FourBarCpp fb;
  const std::array<double, 3> q_nom = {0.0, 0.7503, -1.4470};
  const auto th_nom = fb.joint_to_servo(q_nom);

  // Left bus: scramble order and DROP servo ID 2 (joint index 1: fl_hfe_joint)
  const std::vector<std::size_t> left_scrambled_missing_id2 = {8, 2, 6, 0, 7};
  for (std::size_t idx : left_scrambled_missing_id2) {
    const std::size_t j = idx % 3U;
    const double center_rad = (j == 2U) ? DingoXHardwareInterface::kKfeServoCenterRad : 0.0;
    const uint8_t sid = DingoXHardwareInterface::kCanonicalServoIds[idx];
    const auto pkt = make_status_packet(
      sid, th_nom[j], 0.0, 0.0, 30.0 + static_cast<double>(sid), center_rad);
    write_all_fd(left_sv[1], pkt);
  }

  // Right bus: reverse order
  const std::vector<std::size_t> right_reversed = {11, 10, 9, 5, 4, 3};
  for (std::size_t idx : right_reversed) {
    const std::size_t j = idx % 3U;
    const double center_rad = (j == 2U) ? DingoXHardwareInterface::kKfeServoCenterRad : 0.0;
    const uint8_t sid = DingoXHardwareInterface::kCanonicalServoIds[idx];
    const auto pkt = make_status_packet(
      sid, th_nom[j], 0.0, 0.0, 30.0 + static_cast<double>(sid), center_rad);
    write_all_fd(right_sv[1], pkt);
  }

  ASSERT_EQ(
    hw.read(rclcpp::Time(0, 0), rclcpp::Duration::from_seconds(0.005)),
    hardware_interface::return_type::OK);

  // Every replying servo must map to its exact canonical index (no channel shift)
  for (std::size_t idx = 0; idx < DingoXHardwareInterface::kNumJoints; ++idx) {
    if (idx == 1U) {
      // Dropped ID 2 retains initial 32.0 C and was NOT overwritten by ID 3 (33.0 C)
      EXPECT_NEAR(hw.temperatures_c()[idx], 32.0, 1e-6);
    } else {
      const double expected_temp =
        30.0 + static_cast<double>(DingoXHardwareInterface::kCanonicalServoIds[idx]);
      EXPECT_NEAR(hw.temperatures_c()[idx], expected_temp, 1e-6);
    }
  }

  ::close(left_sv[1]);
  ::close(right_sv[1]);
}

TEST(DingoXHardwareInterfaceTest, OnDeactivateEmitsTorqueDisableSyncWriteOnBothBuses)
{
  namespace proto = quadruped_hardware_interface::sts3250;

  DingoXHardwareInterface hw;
  const auto info = make_canonical_hardware_info(false);
  ASSERT_EQ(hw.on_init(info), hardware_interface::CallbackReturn::SUCCESS);

  int left_sv[2] = {-1, -1};
  int right_sv[2] = {-1, -1};
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_STREAM, 0, left_sv), 0);
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_STREAM, 0, right_sv), 0);
  hw.attach_bus_fds_for_test(left_sv[0], right_sv[0]);

  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_TRUE(hw.torque_enabled());

  ASSERT_EQ(hw.on_deactivate(rclcpp_lifecycle::State{}), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_FALSE(hw.torque_enabled());

  // Expected 20-byte SYNC_WRITE torque-disable frame: 7 header + 6*(ID, 0x00) + 1 csum = 20
  auto verify_bus_torque_disable = [](int peer_fd, const std::vector<uint8_t> & expected_ids) {
      std::vector<uint8_t> rx(20U, 0U);
      const ssize_t n = ::read(peer_fd, rx.data(), rx.size());
      ASSERT_EQ(n, static_cast<ssize_t>(rx.size()));
      EXPECT_EQ(rx[0], proto::kHeader0);
      EXPECT_EQ(rx[1], proto::kHeader1);
      EXPECT_EQ(rx[2], proto::kBroadcastId);
      EXPECT_EQ(rx[3], static_cast<uint8_t>(2U * expected_ids.size() + 4U));
      EXPECT_EQ(rx[4], proto::kInstSyncWrite);
      EXPECT_EQ(rx[5], proto::kRegTorqueEnable);
      EXPECT_EQ(rx[6], 0x01);
      for (std::size_t i = 0; i < expected_ids.size(); ++i) {
        EXPECT_EQ(rx[7U + 2U * i], expected_ids[i]);
        EXPECT_EQ(rx[8U + 2U * i], 0x00);
      }
      EXPECT_EQ(rx.back(), proto::compute_checksum(rx.data() + 2, rx.size() - 3U));
    };

  verify_bus_torque_disable(left_sv[1], {1, 2, 3, 7, 8, 9});
  verify_bus_torque_disable(right_sv[1], {4, 5, 6, 10, 11, 12});

  ::close(left_sv[1]);
  ::close(right_sv[1]);
}

}  // namespace
