// The digital output and projector commands of Pr2EthercatSystem.
#include <gtest/gtest.h>

#include <limits>

#include "pr2_ros2_control/output_commands.hpp"

using namespace pr2_ros2_control;

const double NaN = std::numeric_limits<double>::quiet_NaN();

TEST(OutputCommands, DigitalOut)
{
  pr2_hardware_interface::DigitalOut out;
  applyDigitalOut(out, 14.0);
  EXPECT_EQ(out.command_.data_, 14);
  applyDigitalOut(out, NaN);
  EXPECT_EQ(out.command_.data_, 14);
  applyDigitalOut(out, -3.0);
  EXPECT_EQ(out.command_.data_, 0);
  applyDigitalOut(out, 1000.0);
  EXPECT_EQ(out.command_.data_, 255);
}

TEST(OutputCommands, Projector)
{
  pr2_hardware_interface::DigitalOut a, b, i, m, l0, l1;
  pr2_hardware_interface::Projector projector(a, b, i, m, l0, l1);
  stopProjector(projector);
  applyProjector(projector, 1.0, NaN, 0.0);  // incomplete: stays off
  EXPECT_FALSE(projector.command_.enable_);
  applyProjector(projector, 1.0, 27.0, 0.0);
  EXPECT_TRUE(projector.command_.enable_);
  EXPECT_EQ(projector.command_.current_, 27.0);
  EXPECT_FALSE(projector.command_.pulse_replicator_);
  stopProjector(projector);
  EXPECT_FALSE(projector.command_.enable_);
  EXPECT_EQ(projector.command_.current_, 0.0);
  EXPECT_TRUE(projector.command_.pulse_replicator_);
}
