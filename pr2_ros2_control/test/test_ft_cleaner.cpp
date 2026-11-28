// The F/T cleaner's math (D50): estimate, its identifiability check, zeroing, tare, the parameter
// file, and the chain base_link -> l_force_torque_link of the PR2 description.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "pr2_ros2_control/ft_cleaner_core.hpp"

using pr2_ros2_control::FtLoad;
using pr2_ros2_control::FtLoadEstimator;
using pr2_ros2_control::GravityInSensorFrame;
using pr2_ros2_control::Wrench;

namespace
{
FtLoad robotLoad()
{
  FtLoad l;  // about the robot's params.yaml
  l.offset << -5.85, -11.87, 12.43, -0.634, -0.401, 0.090;
  l.mass = 1.067;
  l.center_of_mass << 0.00147, 0.00257, -0.0856;
  return l;
}

Wrench measure(const FtLoad &l, const Eigen::Vector3d &a)
{
  Wrench w;
  w.head<3>() = l.offset.head<3>() + l.mass * a;
  w.tail<3>() = l.offset.tail<3>() + (l.mass * l.center_of_mass).cross(a);
  return w;
}

std::vector<Eigen::Vector3d> orientations(int n)
{
  std::mt19937 rng(1);
  std::normal_distribution<double> d;
  std::vector<Eigen::Vector3d> out;
  for (int i = 0; i < n; ++i)
  {
    Eigen::Vector3d v(d(rng), d(rng), d(rng));
    out.push_back(9.8 * v.normalized());
  }
  return out;
}
}  // namespace

TEST(FtCleanerCore, EstimatesTheLoad)
{
  const FtLoad truth = robotLoad();
  FtLoadEstimator e;
  for (const auto &a : orientations(6)) e.add(a, measure(truth, a));
  const auto r = e.solve();
  ASSERT_TRUE(r.determined);
  EXPECT_EQ(r.rank, 10);
  EXPECT_LT(r.condition, 100.0);
  EXPECT_LT(r.rms_force, 1e-9);
  EXPECT_LT(r.rms_torque, 1e-9);
  EXPECT_LT((r.load.offset - truth.offset).norm(), 1e-9);
  EXPECT_NEAR(r.load.mass, truth.mass, 1e-9);
  EXPECT_LT((r.load.center_of_mass - truth.center_of_mass).norm(), 1e-9);
}

TEST(FtCleanerCore, TwoOrientationsAreNotEnough)
{
  // ROS 1 returned sklearn's minimum-norm solution here: the centre of mass along the gravity
  // directions cannot be told apart from the torque offset.
  const FtLoad truth = robotLoad();
  FtLoadEstimator e;
  const auto as = orientations(2);
  for (const auto &a : as) e.add(a, measure(truth, a));
  const auto r = e.solve();
  EXPECT_FALSE(r.determined);
  EXPECT_LT(r.rank, 10);
  // The same two orientations again do not help either.
  for (const auto &a : as) e.add(a, measure(truth, a));
  EXPECT_FALSE(e.solve().determined);
  e.add(orientations(3)[2], measure(truth, orientations(3)[2]));
  EXPECT_TRUE(e.solve().determined);
}

TEST(FtCleanerCore, NearlyEqualOrientationsAreRejected)
{
  const FtLoad truth = robotLoad();
  FtLoadEstimator e(100.0);
  const Eigen::Vector3d base(0.0, 0.0, 9.8);
  for (double t : {0.0, 0.01, 0.02, 0.03})
  {
    const Eigen::Vector3d a = 9.8 * Eigen::Vector3d(std::sin(t), std::sin(2 * t), std::cos(t)).normalized();
    e.add(a, measure(truth, a));
  }
  const auto r = e.solve();
  EXPECT_FALSE(r.determined);
  EXPECT_GT(r.condition, 100.0);
}

TEST(FtCleanerCore, ZeroedAndTare)
{
  const FtLoad l = robotLoad();
  const Eigen::Vector3d a(1.0, -2.0, 9.5);
  const Wrench raw = measure(l, a);
  EXPECT_LT(pr2_ros2_control::zeroedWrench(raw, l, a).norm(), 1e-12);  // exact: no m*c in the force
  EXPECT_LT((pr2_ros2_control::cleanWrench(raw, l) - (raw - l.offset)).norm(), 1e-12);

  // The offset drifted: the tare finds it again and zeroed is 0 afterwards.
  FtLoad drifted = l;
  drifted.offset(2) += 1.3;
  const Wrench raw2 = measure(drifted, a);
  FtLoad tared = l;
  tared.offset = pr2_ros2_control::tareOffset(raw2, l, a);
  EXPECT_LT((tared.offset - drifted.offset).norm(), 1e-12);
  EXPECT_LT(pr2_ros2_control::zeroedWrench(raw2, tared, a).norm(), 1e-12);
}

TEST(FtCleanerCore, ParameterFile)
{
  // ROS 1's file, as in config/ft_cleaner_params.yaml.
  const std::string ros1 = ::testing::TempDir() + "ft_cleaner_ros1.yaml";
  std::ofstream(ros1) << "center_of_mass:\n- 0.001470929449264333\n- 0.0025735241351434795\n- -0.08559509924722795\n"
                         "mass: 1.0668858542829067\noffset:\n  force:\n  - -5.846930749302519\n"
                         "  - -11.872361555665952\n  - 12.427723478387726\n  torque:\n  - -0.6336088827837179\n"
                         "  - -0.4010788280134482\n  - 0.09040390948502544\n";
  FtLoad l;
  std::string error;
  ASSERT_TRUE(pr2_ros2_control::loadFtLoad(ros1, l, error)) << error;
  EXPECT_EQ(l.mass, 1.0668858542829067);
  EXPECT_EQ(l.offset(2), 12.427723478387726);
  EXPECT_EQ(l.offset(5), 0.09040390948502544);
  EXPECT_EQ(l.center_of_mass(2), -0.08559509924722795);

  const std::string out = ::testing::TempDir() + "ft_cleaner_out.yaml";
  ASSERT_TRUE(pr2_ros2_control::saveFtLoad(out, l, error)) << error;
  FtLoad back;
  ASSERT_TRUE(pr2_ros2_control::loadFtLoad(out, back, error)) << error;
  EXPECT_EQ(back.offset, l.offset);  // 17 digits: exact
  EXPECT_EQ(back.mass, l.mass);
  EXPECT_EQ(back.center_of_mass, l.center_of_mass);
  EXPECT_FALSE(pr2_ros2_control::loadFtLoad(::testing::TempDir() + "missing.yaml", back, error));
  std::remove(ros1.c_str());
  std::remove(out.c_str());
}

TEST(FtCleanerCore, PR2Chain)
{
  std::ifstream f(TEST_URDF);
  std::stringstream ss;
  ss << f.rdbuf();
  GravityInSensorFrame g;
  std::string error;
  ASSERT_TRUE(g.init(ss.str(), "base_link", "l_force_torque_link", Eigen::Vector3d(0, 0, 9.8), error)) << error;
  const std::vector<std::string> expected = {"torso_lift_joint", "l_shoulder_pan_joint", "l_shoulder_lift_joint",
                                             "l_upper_arm_roll_joint", "l_elbow_flex_joint", "l_forearm_roll_joint",
                                             "l_wrist_flex_joint", "l_wrist_roll_joint"};
  EXPECT_EQ(g.jointNames(), expected);
  Eigen::Vector3d a;
  std::vector<double> q(expected.size(), 0.0);
  ASSERT_TRUE(g.compute(q, a));
  EXPECT_NEAR(a.norm(), 9.8, 1e-9);
  // The torso is prismatic along z: it does not change the direction.
  Eigen::Vector3d a2;
  q[0] = 0.2;
  ASSERT_TRUE(g.compute(q, a2));
  EXPECT_LT((a2 - a).norm(), 1e-9);
  // Turning the wrist roll turns gravity about the roll axis: the component along it stays.
  q[7] = 1.0;
  ASSERT_TRUE(g.compute(q, a2));
  EXPECT_NEAR(a2.norm(), 9.8, 1e-9);
  EXPECT_GT((a2 - a).norm(), 0.1);
  EXPECT_FALSE(g.compute(std::vector<double>(3, 0.0), a2));
}
