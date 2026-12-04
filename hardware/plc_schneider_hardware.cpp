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

#include "caddy_ai2_ros2_plc_schneider_tm241ce40t/plc_schneider_hardware.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <limits>
#include <stdexcept>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace caddy_ai2_ros2_plc_schneider_tm241ce40t
{

namespace
{
// get_command() returns a double; clamp before the narrowing cast to
// int16_t -- casting an out-of-range double to an integer type is
// undefined behavior in C++, not just a truncation.
int16_t clamp_to_int16(double value)
{
  const double clamped = std::clamp(
    value, static_cast<double>(std::numeric_limits<int16_t>::min()),
    static_cast<double>(std::numeric_limits<int16_t>::max()));
  return static_cast<int16_t>(clamped);
}
}  // namespace

// Order matches GVL_MODBUS registers 1..8 (PC -> PLC).
const std::array<std::string, PlcSchneiderHardware::kCommandInterfacesSize>
  PlcSchneiderHardware::kCommandInterfaceNames = {{
    "control_request",
    "velocity",
    "req_low_light",
    "req_high_light",
    "req_position",
    "req_hazard",
    "req_blinker_l",
    "req_blinker_r",
}};

// Order matches GVL_MODBUS registers 9..12 (PLC -> PC).
const std::array<std::string, PlcSchneiderHardware::kStateInterfacesSize>
  PlcSchneiderHardware::kStateInterfaceNames = {{
    "plc_heartbeat",
    "plc_state",
    "interlock",
    "estop_active",
}};

PlcSchneiderHardware::~PlcSchneiderHardware()
{
  if (mb_ != nullptr)
  {
    modbus_close(mb_);
    modbus_free(mb_);
  }
}

hardware_interface::CallbackReturn PlcSchneiderHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (
    hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  auto it = info_.hardware_parameters.find("ip_address");
  if (it == info_.hardware_parameters.end())
  {
    RCLCPP_ERROR(get_logger(), "Missing required 'ip_address' hardware parameter.");
    return hardware_interface::CallbackReturn::ERROR;
  }
  ip_address_ = it->second;

  it = info_.hardware_parameters.find("port");
  if (it != info_.hardware_parameters.end())
  {
    try
    {
      port_ = std::stoi(it->second);
    }
    catch (const std::exception & e)
    {
      RCLCPP_ERROR(get_logger(), "Invalid 'port' hardware parameter '%s': %s",
        it->second.c_str(), e.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  if (info_.gpios.size() != kGpioSize)
  {
    RCLCPP_ERROR(
      get_logger(), "PlcSchneiderHardware has '%zu' gpio components, '%zu' expected.",
      info_.gpios.size(), kGpioSize);
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.gpios[0].command_interfaces.size() != kCommandInterfacesSize)
  {
    RCLCPP_ERROR(
      get_logger(), "Gpio '%s' has '%zu' command interfaces, '%zu' expected.",
      info_.gpios[0].name.c_str(), info_.gpios[0].command_interfaces.size(),
      kCommandInterfacesSize);
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.gpios[0].state_interfaces.size() != kStateInterfacesSize)
  {
    RCLCPP_ERROR(
      get_logger(), "Gpio '%s' has '%zu' state interfaces, '%zu' expected.",
      info_.gpios[0].name.c_str(), info_.gpios[0].state_interfaces.size(),
      kStateInterfacesSize);
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Every name in kCommandInterfaceNames/kStateInterfaceNames must actually
  // be declared in the URDF, in any order -- fail fast at startup rather
  // than silently reading/writing 0.0 for a typo'd interface name later.
  for (const auto & name : kCommandInterfaceNames)
  {
    if (gpio_command_interfaces_.find(name) == gpio_command_interfaces_.end())
    {
      RCLCPP_ERROR(
        get_logger(), "Gpio '%s' is missing required command interface '%s'.",
        info_.gpios[0].name.c_str(), name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  for (const auto & name : kStateInterfaceNames)
  {
    if (gpio_state_interfaces_.find(name) == gpio_state_interfaces_.end())
    {
      RCLCPP_ERROR(
        get_logger(), "Gpio '%s' is missing required state interface '%s'.",
        info_.gpios[0].name.c_str(), name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  mb_ = modbus_new_tcp(ip_address_.c_str(), port_);
  if (mb_ == nullptr)
  {
    RCLCPP_ERROR(get_logger(), "Unable to allocate modbus context: %s", modbus_strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

bool PlcSchneiderHardware::write_safe_defaults()
{
  // control_request=0, velocity=0, and every light/blinker/hazard request=0:
  // this forces the PLC's Auto_State back out of AUTO (ST_ENTERING_MANUAL ->
  // ST_MANUAL) and relinquishes any light request, instead of leaving stale
  // (possibly AUTO-only) requests latched in GVL_MODBUS when ros2_control
  // deactivates this hardware interface.
  write_regs_.fill(0);
  if (modbus_write_registers(mb_, kCommandBaseAddress, kCommandRegisterCount, write_regs_.data()) == -1)
  {
    RCLCPP_ERROR(get_logger(), "Error writing safe-default registers: %s", modbus_strerror(errno));
    return false;
  }
  return true;
}

hardware_interface::CallbackReturn PlcSchneiderHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (modbus_connect(mb_) == -1)
  {
    RCLCPP_ERROR(
      get_logger(), "Error connecting to the PLC Modbus server at %s:%d: %s",
      ip_address_.c_str(), port_, modbus_strerror(errno));
    return hardware_interface::CallbackReturn::FAILURE;
  }

  pc_heartbeat_counter_ = 0;
  for (const auto & name : kCommandInterfaceNames)
  {
    set_command(name, 0.0);
  }
  for (const auto & name : kStateInterfaceNames)
  {
    set_state(name, 0.0);
  }

  if (!write_safe_defaults())
  {
    modbus_close(mb_);
    return hardware_interface::CallbackReturn::FAILURE;
  }

  RCLCPP_INFO(
    get_logger(), "Connected to PLC Modbus server at %s:%d", ip_address_.c_str(), port_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PlcSchneiderHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Best-effort: fall back to a safe PLC state even if the write fails
  // (e.g. the link is already down) -- there's nothing more useful this
  // hardware interface can do at that point.
  write_safe_defaults();
  modbus_close(mb_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type PlcSchneiderHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (modbus_read_registers(mb_, kStateBaseAddress, kStateRegisterCount, read_regs_.data()) == -1)
  {
    RCLCPP_ERROR(get_logger(), "Error reading PLC state registers: %s", modbus_strerror(errno));
    return hardware_interface::return_type::ERROR;
  }

  for (std::size_t i = 0; i < kStateInterfacesSize; ++i)
  {
    // plc_state (index 1) is the only signed register on read; reinterpret
    // its bit pattern as int16_t before converting to double.
    const double value = (kStateInterfaceNames[i] == "plc_state")
                            ? static_cast<double>(static_cast<int16_t>(read_regs_[i]))
                            : static_cast<double>(read_regs_[i]);
    set_state(kStateInterfaceNames[i], value);
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type PlcSchneiderHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Register 0: heartbeat, managed internally -- see plc_schneider_hardware.hpp.
  write_regs_[0] = pc_heartbeat_counter_++;

  for (std::size_t i = 0; i < kCommandInterfacesSize; ++i)
  {
    // velocity (mm/s, signed) is the only command written as a signed value.
    write_regs_[1 + i] = (kCommandInterfaceNames[i] == "velocity")
                            ? static_cast<uint16_t>(clamp_to_int16(get_command(kCommandInterfaceNames[i])))
                            : static_cast<uint16_t>(get_command(kCommandInterfaceNames[i]) != 0.0 ? 1 : 0);
  }

  if (modbus_write_registers(mb_, kCommandBaseAddress, kCommandRegisterCount, write_regs_.data()) == -1)
  {
    RCLCPP_ERROR(get_logger(), "Error writing PLC command registers: %s", modbus_strerror(errno));
    return hardware_interface::return_type::ERROR;
  }

  return hardware_interface::return_type::OK;
}

}  // namespace caddy_ai2_ros2_plc_schneider_tm241ce40t

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  caddy_ai2_ros2_plc_schneider_tm241ce40t::PlcSchneiderHardware,
  hardware_interface::SystemInterface)
