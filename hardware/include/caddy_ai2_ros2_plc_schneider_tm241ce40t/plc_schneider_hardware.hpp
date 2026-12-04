// Copyright 2026 Rafael Carbonell Lázaro
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef CADDY_AI2_ROS2_PLC_SCHNEIDER_TM241CE40T__PLC_SCHNEIDER_HARDWARE_HPP_
#define CADDY_AI2_ROS2_PLC_SCHNEIDER_TM241CE40T__PLC_SCHNEIDER_HARDWARE_HPP_

#include <array>
#include <cstdint>
#include <string>

#include <modbus.h>
#undef TRUE
#undef FALSE

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace caddy_ai2_ros2_plc_schneider_tm241ce40t
{

/// Modbus TCP holding-register map exposed by the M241 embedded server, as
/// defined in GVL_MODBUS of project_machine_expert/
/// PLC_Machine_Expert_Basic_Caddy_AI2-Application.xml. Register addresses
/// are 0-based and must stay in sync with that PLC program.
///
/// PC -> PLC (command_interfaces, written in a single transaction):
///   0: heartbeat counter      -- managed internally by this hardware
///                                 interface, NOT exposed as a ros2_control
///                                 interface (see write()).
///   1: control_request
///   2: velocity                (mm/s, signed)
///   3: req_low_light
///   4: req_high_light
///   5: req_position
///   6: req_hazard
///   7: req_blinker_l
///   8: req_blinker_r
///
/// PLC -> PC (state_interfaces, read in a single transaction):
///   9:  plc_heartbeat
///   10: plc_state              (signed: -1 OFF .. 5 AUTO_SELECTOR_FAULT)
///   11: interlock               (reflects Q_Interlock as commanded by the
///                                 PLC program, NOT the physical relay --
///                                 see HOW_IT_WORKS.md)
///   12: estop_active
class PlcSchneiderHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(PlcSchneiderHardware)

  ~PlcSchneiderHardware() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr std::size_t kGpioSize = 1;
  static constexpr std::size_t kCommandInterfacesSize = 8;
  static constexpr std::size_t kStateInterfacesSize = 4;

  // Modbus register layout. Index 0 of the command block is reserved for
  // the internally-managed heartbeat; command interface i (0-based) maps
  // to register (kCommandBaseAddress + 1 + i).
  static constexpr int kCommandBaseAddress = 0;
  static constexpr int kCommandRegisterCount =
    static_cast<int>(1 + kCommandInterfacesSize);  // + heartbeat
  static constexpr int kStateBaseAddress = 9;
  static constexpr int kStateRegisterCount = static_cast<int>(kStateInterfacesSize);

  // Fixed order matching the GVL_MODBUS register layout 1:1 (registers
  // 1..8 and 9..12 respectively) -- do not reorder, the index IS the
  // Modbus address offset.
  static const std::array<std::string, kCommandInterfacesSize> kCommandInterfaceNames;
  static const std::array<std::string, kStateInterfacesSize> kStateInterfaceNames;

  bool write_safe_defaults();

  std::string ip_address_;
  int port_ = 502;
  modbus_t * mb_ = nullptr;

  std::array<uint16_t, 1 + kCommandInterfacesSize> write_regs_{};
  std::array<uint16_t, kStateInterfacesSize> read_regs_{};

  // Incremented once per write() call. 16-bit: must match MB_IN_Heartbeat_Counter,
  // which is INT (16 bit) in the PLC even though FB_HeartbeatWatchdog widens it
  // to DINT internally -- the wrap-around at 65535 is harmless, the PLC only
  // checks for "changed since last cycle".
  uint16_t pc_heartbeat_counter_ = 0;
};

}  // namespace caddy_ai2_ros2_plc_schneider_tm241ce40t

#endif  // CADDY_AI2_ROS2_PLC_SCHNEIDER_TM241CE40T__PLC_SCHNEIDER_HARDWARE_HPP_
