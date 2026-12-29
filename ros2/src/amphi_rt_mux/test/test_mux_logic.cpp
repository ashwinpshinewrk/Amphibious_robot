#include "amphibot_rt_mux/mux_logic.hpp"
#include <gtest/gtest.h>

using namespace std::chrono_literals;
using namespace amphibot_rt_mux;
using SystemState = amphi_interfaces::msg::SystemState;

class MuxLogicTest : public ::testing::Test {
protected:
  SteadyTime t0{100s};
  MuxTimeouts timeouts{};

  MuxInputs make_healthy_base() {
    MuxInputs in;
    in.now = t0;
    in.state_stamp = t0 - 50ms;
    in.control_mode = SystemState::MODE_MANUAL;
    in.medium = SystemState::MEDIUM_LAND;
    in.estop_latched = false;

    in.stop_stamp = t0 - 50ms;
    in.stop_active = false;

    in.manual_stamp = t0 - 50ms;
    in.manual_cmd = {0.5f, 0.2f};

    in.nav_stamp = t0 - 50ms;
    in.nav_cmd = {0.8f, -0.3f};

    in.water_stamp = t0 - 50ms;
    in.water_cmd = {0.6f, 0.1f};
    return in;
  }
};

TEST_F(MuxLogicTest, DisarmsWhenStopStreamMissingOrStaleOrTrue) {
  auto in = make_healthy_base();
  in.stop_stamp = std::nullopt;
  auto cmd = compute_mux_command(in, timeouts, 1);
  EXPECT_FALSE(cmd.armed);
  EXPECT_FLOAT_EQ(cmd.linear_speed, 0.0f);

  // Stale stop (> 1.0s)
  in.stop_stamp = t0 - 1100ms;
  cmd = compute_mux_command(in, timeouts, 2);
  EXPECT_FALSE(cmd.armed);

  // Fresh stop = true
  in.stop_stamp = t0 - 10ms;
  in.stop_active = true;
  cmd = compute_mux_command(in, timeouts, 3);
  EXPECT_FALSE(cmd.armed);
}

TEST_F(MuxLogicTest, DisarmsWhenSystemStateStaleOrEstopLatched) {
  auto in = make_healthy_base();
  in.control_mode = SystemState::MODE_AUTO;

  // Stale state (> 1.0s) forces disarmed even if last mode was AUTO
  in.state_stamp = t0 - 1050ms;
  auto cmd = compute_mux_command(in, timeouts, 1);
  EXPECT_FALSE(cmd.armed);
  EXPECT_FLOAT_EQ(cmd.linear_speed, 0.0f);

  // Fresh state with estop_latched = true
  in.state_stamp = t0 - 20ms;
  in.estop_latched = true;
  cmd = compute_mux_command(in, timeouts, 2);
  EXPECT_FALSE(cmd.armed);
}

TEST_F(MuxLogicTest, UnknownAndStoppedModesStayDisarmed) {
  auto in = make_healthy_base();
  in.control_mode = SystemState::MODE_STOPPED;
  EXPECT_FALSE(compute_mux_command(in, timeouts, 1).armed);

  // Arbitrary unknown mode value (e.g., 99) must not arm
  in.control_mode = 99;
  auto cmd = compute_mux_command(in, timeouts, 2);
  EXPECT_FALSE(cmd.armed);
  EXPECT_FLOAT_EQ(cmd.linear_speed, 0.0f);
  EXPECT_FLOAT_EQ(cmd.angular_speed, 0.0f);
}

TEST_F(MuxLogicTest, ManualModeRoutesManualAndZeroesOnManualTimeout) {
  auto in = make_healthy_base();
  in.control_mode = SystemState::MODE_MANUAL;

  auto cmd = compute_mux_command(in, timeouts, 1);
  EXPECT_TRUE(cmd.armed);
  EXPECT_FLOAT_EQ(cmd.linear_speed, 0.5f);
  EXPECT_FLOAT_EQ(cmd.angular_speed, 0.2f);

  // Manual timeout (> 300ms): stays armed per mode, outputs zero velocity
  in.manual_stamp = t0 - 350ms;
  cmd = compute_mux_command(in, timeouts, 2);
  EXPECT_TRUE(cmd.armed);
  EXPECT_FLOAT_EQ(cmd.linear_speed, 0.0f);
  EXPECT_FLOAT_EQ(cmd.angular_speed, 0.0f);
}

TEST_F(MuxLogicTest, AutoModeRoutesByMedium) {
  auto in = make_healthy_base();
  in.control_mode = SystemState::MODE_AUTO;

  // Land -> nav_safe
  in.medium = SystemState::MEDIUM_LAND;
  auto cmd_land = compute_mux_command(in, timeouts, 1);
  EXPECT_TRUE(cmd_land.armed);
  EXPECT_FLOAT_EQ(cmd_land.linear_speed, 0.8f);
  EXPECT_FLOAT_EQ(cmd_land.angular_speed, -0.3f);

  // Water -> water_controller
  in.medium = SystemState::MEDIUM_WATER;
  auto cmd_water = compute_mux_command(in, timeouts, 2);
  EXPECT_TRUE(cmd_water.armed);
  EXPECT_FLOAT_EQ(cmd_water.linear_speed, 0.6f);
  EXPECT_FLOAT_EQ(cmd_water.angular_speed, 0.1f);
}

TEST_F(MuxLogicTest, NegativeAgeFromClockJumpRejected) {
  auto in = make_healthy_base();
  in.manual_stamp = t0 + 100ms; // Future timestamp
  auto cmd = compute_mux_command(in, timeouts, 1);
  EXPECT_TRUE(cmd.armed);
  EXPECT_FLOAT_EQ(cmd.linear_speed, 0.0f);
}
