#ifndef FASTECH_4WD_HARDWARE__FASTECH_4WD_SYSTEM_HPP_
#define FASTECH_4WD_HARDWARE__FASTECH_4WD_SYSTEM_HPP_

#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <cstdint>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

// FASTECH Plus-E SDK header
// Expected location:
// include/fastech_4wd_hardware/Include/FAS_EziMOTIONPlusE.h
#include "FAS_EziMOTIONPlusE.h"

namespace fastech_4wd_hardware
{

class Fastech4WDSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(Fastech4WDSystem)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  enum class CmdMode
  {
    VELOCITY,
    POSITION
  };


  // Below Configuration values are dummy and not used by Actual controller
  // URDF xacro file values are used 
  // Just used for initialization of motor drivers
  struct JointCfg
  {
    std::string name;
    std::string ip;
    std::string comm_type{"tcp"};

    int bd_id{0};
    int abspos_velocity_pps{5000};
    int dir_sign{1};

    bool is_linear{false};

    double pulses_per_rev{4000.0};
    double travel_deg_per_motor_rev{360.0};
    double travel_mm_per_motor_rev{0.0};
    double pulses_per_unit{1.0};

    CmdMode cmd_mode{CmdMode::VELOCITY};

    int deadband_pulse{0};
    int deadband_pps{0};

    bool connected{false};
    bool servo_enabled{false};
    bool need_servo_enable{true};

    double hw_pos{0.0};
    double hw_vel{0.0};

    double cmd_pos{0.0};
    double cmd_vel{0.0};

    int last_cmd_pulse{std::numeric_limits<int>::min()};
    int last_cmd_pps{0};
    int last_cmd_dir{1};

    bool last_was_stopped{true};

    uint64_t last_warn_ms{0};
  };

private:
  static uint64_t steady_ms();

  static bool should_log(
    uint64_t & last_ms,
    uint64_t period_ms);

  static bool parse_ip4(
    const std::string & ip,
    int out[4]);

  bool connect_all_locked();

  void close_all_locked();

  bool clear_alarm_if_any_locked(
    JointCfg & j);

  bool ensure_servo_on_locked(
    JointCfg & j);

  int pos_to_pulse(
    const JointCfg & j,
    double pos_si) const;

  double pulse_to_pos(
    const JointCfg & j,
    int pulse) const;

  int vel_to_pps(
    const JointCfg & j,
    double vel_si) const;

  bool cmd_position_locked(
    JointCfg & j,
    int target_pulse);

  bool cmd_velocity_locked(
    JointCfg & j,
    int pps,
    int dir);

  void apply_rear_drive_mode_locked();

private:
  std::mutex mtx_;
  std::vector<JointCfg> joints_;
  std::string rear_drive_mode_{"mirror_front"};
};

}  // namespace fastech_4wd_hardware

#endif  // FASTECH_4WD_HARDWARE__FASTECH_4WD_SYSTEM_HPP_