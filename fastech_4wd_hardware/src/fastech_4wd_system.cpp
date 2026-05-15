#include "fastech_4wd_hardware/fastech_4wd_system.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <unistd.h>   // usleep

using namespace PE;

namespace fastech_4wd_hardware
{

static constexpr int DIR_CW  = 1;
static constexpr int DIR_CCW = 0;
static constexpr double PI_VALUE = 3.14159265358979323846;

// FASTECH SDK sometimes returns 133 while the axis is already motioning.
// If SERVOON=1, ERRORALL=0, MOTIONING=1, we treat 133 as non-fatal.
static constexpr int FASTECH_ALREADY_MOVING_OR_BUSY = 133;

static void log_axis_bits(const std::string & joint, int bd_id, uint32_t status_dw)
{
  EZISERVO2_AXISSTATUS st{};
  st.dwValue = status_dw;

  RCLCPP_WARN(
    rclcpp::get_logger("fastech_4wd"),
    "AxisStatus joint=%s bd_id=%d dw=0x%08X "
    "SERVOON=%d ERRORALL=%d MOTIONING=%d",
    joint.c_str(),
    bd_id,
    status_dw,
    static_cast<int>(st.FFLAG_SERVOON),
    static_cast<int>(st.FFLAG_ERRORALL),
    static_cast<int>(st.FFLAG_MOTIONING)
  );
}

uint64_t Fastech4WDSystem::steady_ms()
{
  using namespace std::chrono;
  return duration_cast<milliseconds>(
    steady_clock::now().time_since_epoch()
  ).count();
}

bool Fastech4WDSystem::should_log(uint64_t & last_ms, uint64_t period_ms)
{
  const uint64_t now = steady_ms();

  if (last_ms == 0 || (now - last_ms) >= period_ms) {
    last_ms = now;
    return true;
  }

  return false;
}

bool Fastech4WDSystem::parse_ip4(const std::string & ip, int out[4])
{
  int a = 0;
  int b = 0;
  int c = 0;
  int d = 0;
  char dot = 0;

  std::stringstream ss(ip);

  if (!(ss >> a >> dot) || dot != '.') return false;
  if (!(ss >> b >> dot) || dot != '.') return false;
  if (!(ss >> c >> dot) || dot != '.') return false;
  if (!(ss >> d)) return false;

  if (a < 0 || a > 255 ||
      b < 0 || b > 255 ||
      c < 0 || c > 255 ||
      d < 0 || d > 255) {
    return false;
  }

  out[0] = a;
  out[1] = b;
  out[2] = c;
  out[3] = d;

  return true;
}

hardware_interface::CallbackReturn Fastech4WDSystem::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  joints_.clear();
  joints_.reserve(info_.joints.size());

  auto get_hw_param = [&](const std::string & key,
                          const std::string & def) -> std::string {
    auto it = info_.hardware_parameters.find(key);
    return (it == info_.hardware_parameters.end()) ? def : it->second;
  };

  rear_drive_mode_ = get_hw_param("rear_drive_mode", "mirror_front");

  std::transform(
    rear_drive_mode_.begin(),
    rear_drive_mode_.end(),
    rear_drive_mode_.begin(),
    [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    }
  );

  if (rear_drive_mode_ != "mirror_front" &&
      rear_drive_mode_ != "independent" &&
      rear_drive_mode_ != "passive") {
    RCLCPP_WARN(
      rclcpp::get_logger("fastech_4wd"),
      "Unknown rear_drive_mode='%s'. Using mirror_front.",
      rear_drive_mode_.c_str()
    );
    rear_drive_mode_ = "mirror_front";
  }

  for (const auto & ji : info_.joints) {
    JointCfg j;
    j.name = ji.name;

    auto get_j = [&](const std::string & key,
                     const std::string & def) -> std::string {
      auto it = ji.parameters.find(key);
      return (it == ji.parameters.end()) ? def : it->second;
    };

    j.ip = get_j("ip", "");
    j.bd_id = std::stoi(get_j("bd_id", get_j("axis_id", "0")));
    j.comm_type = get_j("comm_type", "tcp");

    std::transform(
      j.comm_type.begin(),
      j.comm_type.end(),
      j.comm_type.begin(),
      [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
      }
    );

    j.abspos_velocity_pps =
      std::stoi(get_j("abspos_velocity_pps", get_j("velocity_pps", "500000")));

    j.dir_sign = std::stoi(get_j("dir_sign", "1"));
    j.pulses_per_rev = std::stod(get_j("pulses_per_rev", "4000"));

    const std::string deg_str = get_j("travel_deg_per_motor_rev", "");
    const std::string mm_str  = get_j("travel_mm_per_motor_rev", "");

    if (!mm_str.empty()) {
      j.is_linear = true;
      j.travel_mm_per_motor_rev = std::stod(mm_str);

      if (j.travel_mm_per_motor_rev <= 0.0) {
        RCLCPP_ERROR(
          rclcpp::get_logger("fastech_4wd"),
          "Invalid travel_mm_per_motor_rev for joint=%s",
          j.name.c_str()
        );
        return hardware_interface::CallbackReturn::ERROR;
      }

      j.pulses_per_unit =
        j.pulses_per_rev * 1000.0 / j.travel_mm_per_motor_rev;

    } else {
      j.is_linear = false;
      j.travel_deg_per_motor_rev =
        deg_str.empty() ? 360.0 : std::stod(deg_str);

      if (j.travel_deg_per_motor_rev <= 0.0) {
        RCLCPP_ERROR(
          rclcpp::get_logger("fastech_4wd"),
          "Invalid travel_deg_per_motor_rev for joint=%s",
          j.name.c_str()
        );
        return hardware_interface::CallbackReturn::ERROR;
      }

      const double rad_per_rev =
        j.travel_deg_per_motor_rev * PI_VALUE / 180.0;

      j.pulses_per_unit = j.pulses_per_rev / rad_per_rev;
    }

    bool has_vel_cmd = false;
    bool has_pos_cmd = false;

    for (const auto & ci : ji.command_interfaces) {
      if (ci.name == hardware_interface::HW_IF_VELOCITY) {
        has_vel_cmd = true;
      }

      if (ci.name == hardware_interface::HW_IF_POSITION) {
        has_pos_cmd = true;
      }
    }

    j.cmd_mode = has_vel_cmd ? CmdMode::VELOCITY : CmdMode::POSITION;

    if (!has_vel_cmd && !has_pos_cmd) {
      RCLCPP_ERROR(
        rclcpp::get_logger("fastech_4wd"),
        "Joint %s has no velocity or position command interface.",
        j.name.c_str()
      );
      return hardware_interface::CallbackReturn::ERROR;
    }

    j.deadband_pulse = std::stoi(get_j("deadband_pulse", "0"));
    j.deadband_pps   = std::stoi(get_j("deadband_pps", "0"));

    if (j.ip.empty()) {
      RCLCPP_ERROR(
        rclcpp::get_logger("fastech_4wd"),
        "Joint %s has empty IP address.",
        j.name.c_str()
      );
      return hardware_interface::CallbackReturn::ERROR;
    }

    j.connected = false;
    j.servo_enabled = false;
    j.need_servo_enable = true;

    j.hw_pos = 0.0;
    j.hw_vel = 0.0;
    j.cmd_pos = 0.0;
    j.cmd_vel = 0.0;

    j.last_cmd_pulse = std::numeric_limits<int>::min();
    j.last_cmd_pps = 0;
    j.last_cmd_dir = DIR_CW;
    j.last_was_stopped = true;
    j.last_warn_ms = 0;

    joints_.push_back(j);
  }

  RCLCPP_INFO(
    rclcpp::get_logger("fastech_4wd"),
    "Configured Fastech 4WD joints=%zu, rear_drive_mode=%s",
    joints_.size(),
    rear_drive_mode_.c_str()
  );

  for (const auto & j : joints_) {
    RCLCPP_INFO(
      rclcpp::get_logger("fastech_4wd"),
      "  joint=%s ip=%s bd_id=%d comm=%s cmd_mode=%s pulses_per_unit=%.3f dir_sign=%d",
      j.name.c_str(),
      j.ip.c_str(),
      j.bd_id,
      j.comm_type.c_str(),
      (j.cmd_mode == CmdMode::VELOCITY ? "velocity" : "position"),
      j.pulses_per_unit,
      j.dir_sign
    );
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
Fastech4WDSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  out.reserve(joints_.size() * 2);

  for (auto & j : joints_) {
    out.emplace_back(j.name, hardware_interface::HW_IF_POSITION, &j.hw_pos);
    out.emplace_back(j.name, hardware_interface::HW_IF_VELOCITY, &j.hw_vel);
  }

  return out;
}

std::vector<hardware_interface::CommandInterface>
Fastech4WDSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  out.reserve(joints_.size());

  for (auto & j : joints_) {
    if (j.cmd_mode == CmdMode::VELOCITY) {
      out.emplace_back(j.name, hardware_interface::HW_IF_VELOCITY, &j.cmd_vel);
    } else {
      out.emplace_back(j.name, hardware_interface::HW_IF_POSITION, &j.cmd_pos);
    }
  }

  return out;
}

bool Fastech4WDSystem::connect_all_locked()
{
  for (auto & j : joints_) {
    if (j.connected) {
      continue;
    }

    int ipb[4]{0, 0, 0, 0};

    if (!parse_ip4(j.ip, ipb)) {
      RCLCPP_ERROR(
        rclcpp::get_logger("fastech_4wd"),
        "Invalid IP address joint=%s ip=%s",
        j.name.c_str(),
        j.ip.c_str()
      );
      return false;
    }

    int ok = 0;

    if (j.comm_type == "udp") {
      ok = FAS_Connect(ipb[0], ipb[1], ipb[2], ipb[3], j.bd_id);
    } else {
      ok = FAS_ConnectTCP(ipb[0], ipb[1], ipb[2], ipb[3], j.bd_id);
    }

    if (ok == 0) {
      RCLCPP_ERROR(
        rclcpp::get_logger("fastech_4wd"),
        "Connect failed joint=%s ip=%s bd_id=%d comm=%s",
        j.name.c_str(),
        j.ip.c_str(),
        j.bd_id,
        j.comm_type.c_str()
      );
      return false;
    }

    j.connected = true;
    j.need_servo_enable = true;
    j.servo_enabled = false;
    j.last_was_stopped = true;
    j.last_cmd_pps = 0;
    j.last_cmd_dir = DIR_CW;

    RCLCPP_INFO(
      rclcpp::get_logger("fastech_4wd"),
      "Connected joint=%s ip=%s bd_id=%d comm=%s",
      j.name.c_str(),
      j.ip.c_str(),
      j.bd_id,
      j.comm_type.c_str()
    );
  }

  return true;
}

void Fastech4WDSystem::close_all_locked()
{
  for (auto & j : joints_) {
    if (j.connected) {
      FAS_Close(j.bd_id);
      j.connected = false;
      j.servo_enabled = false;
      j.need_servo_enable = true;
    }
  }
}

bool Fastech4WDSystem::clear_alarm_if_any_locked(JointCfg & j)
{
  EZISERVO2_AXISSTATUS st{};
  const int rs = FAS_GetAxisStatus(j.bd_id, &st.dwValue);

  if (rs != FMM_OK) {
    RCLCPP_WARN(
      rclcpp::get_logger("fastech_4wd"),
      "FAS_GetAxisStatus failed before alarm reset joint=%s bd_id=%d ret=%d",
      j.name.c_str(),
      j.bd_id,
      rs
    );
    return false;
  }

  if (st.FFLAG_ERRORALL) {
    RCLCPP_WARN(
      rclcpp::get_logger("fastech_4wd"),
      "Alarm detected before reset joint=%s bd_id=%d status=0x%08X",
      j.name.c_str(),
      j.bd_id,
      static_cast<unsigned>(st.dwValue)
    );

    const int rr = FAS_ServoAlarmReset(j.bd_id);

    if (rr != FMM_OK) {
      RCLCPP_WARN(
        rclcpp::get_logger("fastech_4wd"),
        "ServoAlarmReset failed joint=%s bd_id=%d ret=%d status=0x%08X",
        j.name.c_str(),
        j.bd_id,
        rr,
        static_cast<unsigned>(st.dwValue)
      );
      return false;
    }

    usleep(100 * 1000);
  }

  return true;
}

bool Fastech4WDSystem::ensure_servo_on_locked(JointCfg & j)
{
  EZISERVO2_AXISSTATUS st{};

  int rs = FAS_GetAxisStatus(j.bd_id, &st.dwValue);
  if (rs != FMM_OK) {
    RCLCPP_WARN(
      rclcpp::get_logger("fastech_4wd"),
      "FAS_GetAxisStatus failed joint=%s bd_id=%d ret=%d",
      j.name.c_str(),
      j.bd_id,
      rs
    );
    return false;
  }

  if (st.FFLAG_SERVOON) {
    j.servo_enabled = true;
    j.need_servo_enable = false;
    return true;
  }

  (void)clear_alarm_if_any_locked(j);

  // Only used during servo enable sequence, not direction changes.
  (void)FAS_MoveStop(j.bd_id);
  usleep(50 * 1000);

  const int enable_ret = FAS_ServoEnable(j.bd_id, 1);

  if (enable_ret != FMM_OK) {
    RCLCPP_WARN(
      rclcpp::get_logger("fastech_4wd"),
      "FAS_ServoEnable failed joint=%s bd_id=%d ret=%d",
      j.name.c_str(),
      j.bd_id,
      enable_ret
    );
  }

  for (int i = 0; i < 2000; ++i) {
    usleep(1000);

    rs = FAS_GetAxisStatus(j.bd_id, &st.dwValue);

    if (rs == FMM_OK && st.FFLAG_SERVOON) {
      j.servo_enabled = true;
      j.need_servo_enable = false;

      RCLCPP_INFO(
        rclcpp::get_logger("fastech_4wd"),
        "Servo ON confirmed joint=%s bd_id=%d status=0x%08X",
        j.name.c_str(),
        j.bd_id,
        static_cast<unsigned>(st.dwValue)
      );

      return true;
    }
  }

  RCLCPP_ERROR(
    rclcpp::get_logger("fastech_4wd"),
    "Servo did not turn ON joint=%s bd_id=%d status=0x%08X",
    j.name.c_str(),
    j.bd_id,
    static_cast<unsigned>(st.dwValue)
  );

  log_axis_bits(j.name, j.bd_id, st.dwValue);

  j.servo_enabled = false;
  j.need_servo_enable = true;

  return false;
}

int Fastech4WDSystem::pos_to_pulse(const JointCfg & j, double pos_si) const
{
  long long p = llround(pos_si * j.pulses_per_unit);

  if (p > std::numeric_limits<int>::max()) {
    p = std::numeric_limits<int>::max();
  }

  if (p < std::numeric_limits<int>::min()) {
    p = std::numeric_limits<int>::min();
  }

  return static_cast<int>(p);
}

double Fastech4WDSystem::pulse_to_pos(const JointCfg & j, int pulse) const
{
  return static_cast<double>(pulse) / j.pulses_per_unit;
}

int Fastech4WDSystem::vel_to_pps(const JointCfg & j, double vel_si) const
{
  const double pps_f = std::abs(vel_si) * j.pulses_per_unit;

  const double clamped = std::min(
    pps_f,
    static_cast<double>(std::numeric_limits<int>::max())
  );

  return static_cast<int>(llround(clamped));
}

bool Fastech4WDSystem::cmd_position_locked(JointCfg & j, int target_pulse)
{
  if (!ensure_servo_on_locked(j)) {
    return false;
  }

  int ret = FAS_PositionAbsOverride(j.bd_id, target_pulse);

  if (ret == FMM_OK) {
    return true;
  }

  MOTION_OPTION_EX opt{};
  ret = FAS_MoveSingleAxisAbsPosEx(
    j.bd_id,
    target_pulse,
    j.abspos_velocity_pps,
    &opt
  );

  return ret == FMM_OK;
}

bool Fastech4WDSystem::cmd_velocity_locked(JointCfg & j, int pps, int dir)
{
  auto get_status = [&](EZISERVO2_AXISSTATUS & st) -> int {
    st.dwValue = 0;
    return FAS_GetAxisStatus(j.bd_id, &st.dwValue);
  };

  auto log_status = [&](const char * where, int ret) {
    if (!should_log(j.last_warn_ms, 1000)) {
      return;
    }

    EZISERVO2_AXISSTATUS st{};
    const int rs = get_status(st);

    RCLCPP_WARN(
      rclcpp::get_logger("fastech_4wd"),
      "%s failed joint=%s bd_id=%d pps=%d dir=%d ret=%d axis_ret=%d status=0x%08X "
      "SERVOON=%d ERRORALL=%d MOTIONING=%d",
      where,
      j.name.c_str(),
      j.bd_id,
      pps,
      dir,
      ret,
      rs,
      static_cast<unsigned>(st.dwValue),
      static_cast<int>(st.FFLAG_SERVOON),
      static_cast<int>(st.FFLAG_ERRORALL),
      static_cast<int>(st.FFLAG_MOTIONING)
    );

    log_axis_bits(j.name, j.bd_id, st.dwValue);
  };

  if (!ensure_servo_on_locked(j)) {
    RCLCPP_WARN(
      rclcpp::get_logger("fastech_4wd"),
      "Skipping velocity command because servo is not ON joint=%s bd_id=%d",
      j.name.c_str(),
      j.bd_id
    );
    return false;
  }

  // ------------------------------------------------------------
  // Zero command.
  // This is the only normal stop path.
  // It is reached when GUI STOP ramps to zero or command timeout sends zero.
  // ------------------------------------------------------------
  if (pps <= 0) {
    EZISERVO2_AXISSTATUS st_zero{};
    const int status_ret = get_status(st_zero);

    int ret = FMM_OK;

    if (status_ret == FMM_OK && st_zero.FFLAG_MOTIONING) {
      // Try smooth zero-speed override first.
      ret = FAS_VelocityOverride(j.bd_id, 0);

      if (ret != FMM_OK) {
        // Fallback to actual stop if zero override is not supported.
        ret = FAS_MoveStop(j.bd_id);
      }
    }

    if (ret != FMM_OK) {
      log_status("Zero velocity stop", ret);
    }

    j.last_was_stopped = true;
    j.last_cmd_pps = 0;
    j.last_cmd_dir = dir;

    return ret == FMM_OK;
  }

  if (pps < 1) {
    pps = 1;
  }

  EZISERVO2_AXISSTATUS st_before{};
  const int status_ret = get_status(st_before);

  const bool servo_on =
    (status_ret == FMM_OK && st_before.FFLAG_SERVOON);

  const bool motioning =
    (status_ret == FMM_OK && st_before.FFLAG_MOTIONING);

  const bool error_all =
    (status_ret == FMM_OK && st_before.FFLAG_ERRORALL);

  if (!servo_on || error_all) {
    log_status("Axis not ready before velocity command", status_ret);
    return false;
  }

  // ------------------------------------------------------------
  // If axis is already moving in same direction, use override.
  // ------------------------------------------------------------
  if (motioning && !j.last_was_stopped && dir == j.last_cmd_dir) {
    const int ret = FAS_VelocityOverride(j.bd_id, pps);

    if (ret == FMM_OK) {
      j.last_cmd_pps = pps;
      j.last_cmd_dir = dir;
      j.last_was_stopped = false;
      return true;
    }

    EZISERVO2_AXISSTATUS st_after{};
    const int rs = get_status(st_after);

    if (ret == FASTECH_ALREADY_MOVING_OR_BUSY &&
        rs == FMM_OK &&
        st_after.FFLAG_SERVOON &&
        !st_after.FFLAG_ERRORALL &&
        st_after.FFLAG_MOTIONING) {
      j.last_cmd_pps = pps;
      j.last_cmd_dir = dir;
      j.last_was_stopped = false;
      return true;
    }

    log_status("VelocityOverride", ret);
    return false;
  }

  // ------------------------------------------------------------
  // Direction change without forced stop.
  // We do not call FAS_MoveStop() here.
  // The GUI ramps velocity smoothly, so direction changes are commanded directly.
  // ------------------------------------------------------------
  if (motioning && dir != j.last_cmd_dir) {
    const int ret = FAS_MoveVelocity(j.bd_id, pps, dir);

    if (ret == FMM_OK) {
      j.last_was_stopped = false;
      j.last_cmd_pps = pps;
      j.last_cmd_dir = dir;
      return true;
    }

    EZISERVO2_AXISSTATUS st_after{};
    const int rs = get_status(st_after);

    if (ret == FASTECH_ALREADY_MOVING_OR_BUSY &&
        rs == FMM_OK &&
        st_after.FFLAG_SERVOON &&
        !st_after.FFLAG_ERRORALL &&
        st_after.FFLAG_MOTIONING) {
      j.last_was_stopped = false;
      j.last_cmd_pps = pps;
      j.last_cmd_dir = dir;

      if (should_log(j.last_warn_ms, 2000)) {
        RCLCPP_WARN(
          rclcpp::get_logger("fastech_4wd"),
          "Direction change returned 133 but axis is motioning. Treating as active. "
          "joint=%s bd_id=%d pps=%d dir=%d status=0x%08X",
          j.name.c_str(),
          j.bd_id,
          pps,
          dir,
          static_cast<unsigned>(st_after.dwValue)
        );
      }

      return true;
    }

    log_status("MoveVelocity direction change", ret);
    return false;
  }

  // ------------------------------------------------------------
  // Start velocity move.
  // ------------------------------------------------------------
  const int ret = FAS_MoveVelocity(j.bd_id, pps, dir);

  if (ret == FMM_OK) {
    j.last_was_stopped = false;
    j.last_cmd_pps = pps;
    j.last_cmd_dir = dir;
    return true;
  }

  EZISERVO2_AXISSTATUS st_after{};
  const int rs = get_status(st_after);

  if (ret == FASTECH_ALREADY_MOVING_OR_BUSY &&
      rs == FMM_OK &&
      st_after.FFLAG_SERVOON &&
      !st_after.FFLAG_ERRORALL &&
      st_after.FFLAG_MOTIONING) {
    j.last_was_stopped = false;
    j.last_cmd_pps = pps;
    j.last_cmd_dir = dir;

    if (should_log(j.last_warn_ms, 2000)) {
      RCLCPP_WARN(
        rclcpp::get_logger("fastech_4wd"),
        "MoveVelocity returned 133 but axis is motioning. Treating as active. "
        "joint=%s bd_id=%d pps=%d dir=%d status=0x%08X",
        j.name.c_str(),
        j.bd_id,
        pps,
        dir,
        static_cast<unsigned>(st_after.dwValue)
      );
    }

    return true;
  }

  log_status("MoveVelocity", ret);
  return false;
}

void Fastech4WDSystem::apply_rear_drive_mode_locked()
{
  if (rear_drive_mode_ != "mirror_front") {
    return;
  }

  JointCfg * front_left  = nullptr;
  JointCfg * front_right = nullptr;
  JointCfg * rear_left   = nullptr;
  JointCfg * rear_right  = nullptr;

  for (auto & j : joints_) {
    if (j.name == "front_left_wheel_joint") {
      front_left = &j;
    } else if (j.name == "front_right_wheel_joint") {
      front_right = &j;
    } else if (j.name == "rear_left_wheel_joint") {
      rear_left = &j;
    } else if (j.name == "rear_right_wheel_joint") {
      rear_right = &j;
    }
  }

  if (!front_left || !front_right || !rear_left || !rear_right) {
    return;
  }

  if (front_left->cmd_mode != CmdMode::VELOCITY ||
      front_right->cmd_mode != CmdMode::VELOCITY ||
      rear_left->cmd_mode != CmdMode::VELOCITY ||
      rear_right->cmd_mode != CmdMode::VELOCITY) {
    return;
  }

  const double fl = front_left->cmd_vel;
  const double fr = front_right->cmd_vel;

  /*
   * Rear slip reduction algorithm.
   */
  const double eps = 1e-6;
  const double sum_abs = std::abs(fl) + std::abs(fr) + eps;

  double turn_intensity = std::abs(fr - fl) / sum_abs;
  turn_intensity = std::min(1.0, std::max(0.0, turn_intensity));

  /*
   * Tune this value:
   *   1.00 = rear fully mirrors front
   *   0.80 = mild rear slip reduction
   *   0.65 = recommended starting point
   *   0.50 = stronger rear slip reduction
   */
  const double min_rear_gain = 0.65;

  const double rear_gain =
    1.0 - (1.0 - min_rear_gain) * turn_intensity;

  rear_left->cmd_vel = fl * rear_gain;
  rear_right->cmd_vel = fr * rear_gain;

  static uint64_t last_log_ms = 0;
  if (should_log(last_log_ms, 1000)) {
    RCLCPP_INFO(
      rclcpp::get_logger("fastech_4wd"),
      "Rear mirror slip reduction: fl=%.4f fr=%.4f rear_gain=%.3f "
      "rl=%.4f rr=%.4f turn_intensity=%.3f",
      fl,
      fr,
      rear_gain,
      rear_left->cmd_vel,
      rear_right->cmd_vel,
      turn_intensity
    );
  }
}

hardware_interface::CallbackReturn Fastech4WDSystem::on_configure(
  const rclcpp_lifecycle::State &)
{
  std::scoped_lock lk(mtx_);

  if (!connect_all_locked()) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (auto & j : joints_) {
    int p = 0;
    int v = 0;

    (void)FAS_GetActualPos(j.bd_id, &p);
    (void)FAS_GetActualVel(j.bd_id, &v);

    j.hw_pos = pulse_to_pos(j, p);
    j.hw_vel = static_cast<double>(v) / j.pulses_per_unit;

    j.last_cmd_pulse = p;

    if (j.cmd_mode == CmdMode::POSITION) {
      j.cmd_pos = j.hw_pos;
    }

    if (j.cmd_mode == CmdMode::VELOCITY) {
      j.cmd_vel = 0.0;
    }

    j.need_servo_enable = true;
    j.servo_enabled = false;
    j.last_was_stopped = true;
    j.last_cmd_pps = 0;
    j.last_cmd_dir = DIR_CW;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Fastech4WDSystem::on_activate(
  const rclcpp_lifecycle::State &)
{
  std::scoped_lock lk(mtx_);

  if (!connect_all_locked()) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  bool all_servo_on = true;

  for (auto & j : joints_) {
    j.need_servo_enable = true;
    j.servo_enabled = false;
    j.last_was_stopped = true;
    j.last_cmd_pps = 0;
    j.last_cmd_dir = DIR_CW;

    RCLCPP_INFO(
      rclcpp::get_logger("fastech_4wd"),
      "Activating servo joint=%s bd_id=%d",
      j.name.c_str(),
      j.bd_id
    );

    if (!ensure_servo_on_locked(j)) {
      all_servo_on = false;
      RCLCPP_ERROR(
        rclcpp::get_logger("fastech_4wd"),
        "Activation failed because servo is not ON joint=%s bd_id=%d",
        j.name.c_str(),
        j.bd_id
      );
    }
  }

  if (!all_servo_on) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(
    rclcpp::get_logger("fastech_4wd"),
    "All FASTECH servos are ON."
  );

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Fastech4WDSystem::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  std::scoped_lock lk(mtx_);

  for (auto & j : joints_) {
    if (j.connected) {
      (void)FAS_MoveStop(j.bd_id);
      usleep(50 * 1000);

      (void)FAS_ServoEnable(j.bd_id, 0);

      j.servo_enabled = false;
      j.need_servo_enable = true;
      j.last_was_stopped = true;
      j.last_cmd_pps = 0;
    }
  }

  close_all_locked();

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Fastech4WDSystem::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  std::scoped_lock lk(mtx_);
  close_all_locked();

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type Fastech4WDSystem::read(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  std::scoped_lock lk(mtx_);

  for (auto & j : joints_) {
    if (!j.connected) {
      continue;
    }

    int p = 0;
    int v = 0;

    const int r1 = FAS_GetActualPos(j.bd_id, &p);
    const int r2 = FAS_GetActualVel(j.bd_id, &v);

    if (r1 == FMM_OK) {
      j.hw_pos = pulse_to_pos(j, p);
    }

    if (r2 == FMM_OK) {
      j.hw_vel = static_cast<double>(v) / j.pulses_per_unit;
    }

    if ((r1 != FMM_OK || r2 != FMM_OK) &&
        should_log(j.last_warn_ms, 2000)) {
      RCLCPP_WARN(
        rclcpp::get_logger("fastech_4wd"),
        "Read warning joint=%s bd_id=%d pos_ret=%d vel_ret=%d",
        j.name.c_str(),
        j.bd_id,
        r1,
        r2
      );
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Fastech4WDSystem::write(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  std::scoped_lock lk(mtx_);

  apply_rear_drive_mode_locked();

  for (auto & j : joints_) {
    if (!j.connected) {
      continue;
    }

    if (rear_drive_mode_ == "passive") {
      if (j.name == "rear_left_wheel_joint" ||
          j.name == "rear_right_wheel_joint") {
        if (!j.last_was_stopped) {
          (void)cmd_velocity_locked(j, 0, DIR_CW);
        }
        continue;
      }
    }

    if (j.cmd_mode == CmdMode::POSITION) {
      const int target = pos_to_pulse(j, j.cmd_pos);

      if (j.last_cmd_pulse != std::numeric_limits<int>::min()) {
        const int delta = std::abs(target - j.last_cmd_pulse);

        if ((j.deadband_pulse > 0 && delta < j.deadband_pulse) ||
            (j.deadband_pulse == 0 && target == j.last_cmd_pulse)) {
          continue;
        }
      }

      if (cmd_position_locked(j, target)) {
        j.last_cmd_pulse = target;
      }

    } else {
      const double signed_vel =
        j.cmd_vel * static_cast<double>(j.dir_sign);

      const int pps = vel_to_pps(j, signed_vel);
      const int dir = (signed_vel >= 0.0) ? DIR_CW : DIR_CCW;

      const int dpps = std::abs(pps - j.last_cmd_pps);

      if (j.deadband_pps > 0 &&
          dpps < j.deadband_pps &&
          dir == j.last_cmd_dir) {
        continue;
      }

      (void)cmd_velocity_locked(j, pps, dir);
    }
  }

  return hardware_interface::return_type::OK;
}

}  // namespace fastech_4wd_hardware

PLUGINLIB_EXPORT_CLASS(
  fastech_4wd_hardware::Fastech4WDSystem,
  hardware_interface::SystemInterface
)