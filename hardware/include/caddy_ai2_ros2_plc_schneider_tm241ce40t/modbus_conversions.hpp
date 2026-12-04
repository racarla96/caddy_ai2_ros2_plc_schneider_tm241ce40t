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

#ifndef CADDY_AI2_ROS2_PLC_SCHNEIDER_TM241CE40T__MODBUS_CONVERSIONS_HPP_
#define CADDY_AI2_ROS2_PLC_SCHNEIDER_TM241CE40T__MODBUS_CONVERSIONS_HPP_

// Pure, header-only conversions between ros2_control's double-valued
// interfaces and the GVL_MODBUS INT holding registers. Split out from
// plc_schneider_hardware.cpp (which needs libmodbus/hardware_interface)
// so they can be unit-tested without a PLC, a Modbus link, or a
// controller_manager -- see test/test_modbus_conversions.cpp.

#include <algorithm>
#include <cstdint>
#include <limits>

namespace caddy_ai2_ros2_plc_schneider_tm241ce40t
{

/// get_command() returns a double; clamp before the narrowing cast to
/// int16_t -- casting an out-of-range double to an integer type is
/// undefined behavior in C++, not just a truncation. Used for `velocity`,
/// the only signed command register (MW_IN_Velocity, mm/s).
inline int16_t clamp_to_int16(double value)
{
  const double clamped = std::clamp(
    value, static_cast<double>(std::numeric_limits<int16_t>::min()),
    static_cast<double>(std::numeric_limits<int16_t>::max()));
  return static_cast<int16_t>(clamped);
}

/// Encodes a boolean-ish ROS 2 command (nominally 0.0/1.0, but any
/// nonzero value counts as true) as a Modbus holding register, matching
/// GVL_MODBUS's "INT as BOOL: 0=FALSE, anything else=TRUE" convention for
/// every PC->PLC register except `velocity`.
inline uint16_t bool_command_to_register(double value)
{
  return value != 0.0 ? 1 : 0;
}

/// Reinterprets a holding register's bit pattern as a signed 16-bit
/// value and widens it to double. Used for `plc_state`
/// (MW_PLC_State), the only signed register on the PLC->PC side
/// (documented range -1..5, see HOW_IT_WORKS.md).
inline double signed_register_to_double(uint16_t reg)
{
  return static_cast<double>(static_cast<int16_t>(reg));
}

}  // namespace caddy_ai2_ros2_plc_schneider_tm241ce40t

#endif  // CADDY_AI2_ROS2_PLC_SCHNEIDER_TM241CE40T__MODBUS_CONVERSIONS_HPP_
