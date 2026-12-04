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

// Pure unit tests for the GVL_MODBUS <-> ros2_control double conversions
// (modbus_conversions.hpp). No PLC, no Modbus link, no controller_manager
// involved -- see HOW_IT_WORKS.md for why these conversions exist at all
// (GVL_MODBUS encodes everything as INT because a BOOL can't be localized
// at %MW on the M241).

#include <cstdint>
#include <limits>

#include "caddy_ai2_ros2_plc_schneider_tm241ce40t/modbus_conversions.hpp"
#include "gtest/gtest.h"

using caddy_ai2_ros2_plc_schneider_tm241ce40t::bool_command_to_register;
using caddy_ai2_ros2_plc_schneider_tm241ce40t::clamp_to_int16;
using caddy_ai2_ros2_plc_schneider_tm241ce40t::signed_register_to_double;

TEST(ClampToInt16, PassesThroughInRangeValues)
{
  EXPECT_EQ(clamp_to_int16(0.0), 0);
  EXPECT_EQ(clamp_to_int16(1234.0), 1234);
  EXPECT_EQ(clamp_to_int16(-1234.0), -1234);
}

TEST(ClampToInt16, ClampsAtInt16Bounds)
{
  EXPECT_EQ(clamp_to_int16(32767.0), std::numeric_limits<int16_t>::max());
  EXPECT_EQ(clamp_to_int16(-32768.0), std::numeric_limits<int16_t>::min());
}

TEST(ClampToInt16, ClampsValuesBeyondInt16Range)
{
  // Guards against the undefined behavior a direct double->int16_t cast
  // would hit for an out-of-range velocity command (e.g. a bad reference
  // from an upstream node) -- must saturate, not wrap or crash.
  EXPECT_EQ(clamp_to_int16(1.0e9), std::numeric_limits<int16_t>::max());
  EXPECT_EQ(clamp_to_int16(-1.0e9), std::numeric_limits<int16_t>::min());
}

TEST(ClampToInt16, TruncatesFractionalValuesTowardZero)
{
  EXPECT_EQ(clamp_to_int16(10.9), 10);
  EXPECT_EQ(clamp_to_int16(-10.9), -10);
}

TEST(BoolCommandToRegister, MapsZeroToZero)
{
  EXPECT_EQ(bool_command_to_register(0.0), 0);
}

TEST(BoolCommandToRegister, MapsAnyNonzeroToOne)
{
  // GVL_MODBUS's convention is "0=FALSE, anything else=TRUE" -- a
  // command of 2.0 or -1.0 must still encode as 1, not pass through.
  EXPECT_EQ(bool_command_to_register(1.0), 1);
  EXPECT_EQ(bool_command_to_register(2.0), 1);
  EXPECT_EQ(bool_command_to_register(-1.0), 1);
}

TEST(SignedRegisterToDouble, PassesThroughSmallPositiveValues)
{
  EXPECT_DOUBLE_EQ(signed_register_to_double(0), 0.0);
  EXPECT_DOUBLE_EQ(signed_register_to_double(2), 2.0);  // ST_AUTO
}

TEST(SignedRegisterToDouble, ReinterpretsHighBitsAsNegative)
{
  // ST_OFF (-1) and ST_AUTO_SELECTOR_FAULT-adjacent negative values are
  // documented as signed on the wire (MW_PLC_State); on a 16-bit holding
  // register -1 arrives as the bit pattern 0xFFFF.
  EXPECT_DOUBLE_EQ(signed_register_to_double(0xFFFF), -1.0);
  EXPECT_DOUBLE_EQ(signed_register_to_double(static_cast<uint16_t>(-5)), -5.0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
