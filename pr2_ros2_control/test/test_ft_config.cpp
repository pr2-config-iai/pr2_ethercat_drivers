// config/ft.yaml (D48), as the pr2_ethercat hardware node gets it: a --params-file of the process,
// read by ethercat_hardware's WG06 code (getParam, FTParamsInternal::getRosParams). The values must
// be ROS 1's /etc/ros/noetic/ft.launch: ft12396_params.yaml and wg035_revF_params.yaml.
#include <gtest/gtest.h>

#include <ethercat_hardware/ros_helpers.h>
#include <ethercat_hardware/wg06.h>
#include <rclcpp/rclcpp.hpp>

TEST(FtConfig, LeftGripperMotorAsInRos1)
{
  // As ros2_control creates the hardware component's node: only __node is remapped locally.
  auto node = std::make_shared<rclcpp::Node>(
    "x", rclcpp::NodeOptions().arguments({"--ros-args", "-r", "__node:=pr2_ethercat"}));

  bool enable_ft = false, enable_pressure = true, r_enable_ft = true;
  ASSERT_TRUE(ethercat_hardware::getParam(node, "l_gripper_motor.enable_ft_sensor", enable_ft));
  ASSERT_TRUE(ethercat_hardware::getParam(node, "l_gripper_motor.enable_pressure_sensor", enable_pressure));
  EXPECT_TRUE(enable_ft);
  EXPECT_FALSE(enable_pressure);
  // The right gripper keeps the defaults (ROS 1: no F/T sensor there).
  EXPECT_FALSE(ethercat_hardware::getParam(node, "r_gripper_motor.enable_ft_sensor", r_enable_ft));

  FTParamsInternal ft;
  ASSERT_TRUE(ft.getRosParams(node, "l_gripper_motor.ft_params."));
  for (unsigned i = 0; i < 6; ++i)
  {
    EXPECT_EQ(ft.offset(i), 0.0);
    EXPECT_EQ(ft.gain(i), 50.34);
  }
  // Corners and the diagonal of ft12396's 6x6 matrix (row, column as in the yaml).
  EXPECT_EQ(ft.calibration_coeff(0, 0), 41.779886183613797);
  EXPECT_EQ(ft.calibration_coeff(0, 5), 23703.001918315);
  EXPECT_EQ(ft.calibration_coeff(2, 0), 37400.285923140698);
  EXPECT_EQ(ft.calibration_coeff(3, 3), -109.33741491621601);
  EXPECT_EQ(ft.calibration_coeff(5, 0), -8.4227875254759503);
  EXPECT_EQ(ft.calibration_coeff(5, 5), -355.21393324010802);
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  std::vector<const char *> args(argv, argv + argc);
  args.insert(args.end(), {"--ros-args", "--params-file", FT_YAML});
  rclcpp::init(static_cast<int>(args.size()), args.data());
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
