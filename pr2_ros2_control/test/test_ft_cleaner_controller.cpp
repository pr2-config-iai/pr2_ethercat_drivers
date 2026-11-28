// The FtCleaner controller (D50) with fake state interfaces and the PR2 description: the zeroed
// wrench it publishes (~/wrench), the tare (~/tare, not saved, D52) and a recalibration in four
// poses (saved).
#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "pr2_ros2_control/ft_cleaner.hpp"
#include "pr2_ros2_control/ft_cleaner_core.hpp"

using lifecycle_msgs::msg::State;
using pr2_ros2_control::FtLoad;
using pr2_ros2_control::Wrench;

namespace
{
class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};
const auto *const rclcpp_environment = ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

std::string readFile(const std::string &path)
{
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

hardware_interface::StateInterface::SharedPtr makeState(const std::string &prefix, const std::string &name)
{
  hardware_interface::InterfaceInfo info;
  info.name = name;
  info.initial_value = "0.0";
  return std::make_shared<hardware_interface::StateInterface>(hardware_interface::InterfaceDescription(prefix, info));
}

FtLoad trueLoad()
{
  FtLoad l;
  l.offset << -4.6, -11.5, 13.4, -0.62, -0.42, 0.11;
  l.mass = 1.05;
  l.center_of_mass << 0.002, 0.003, -0.088;
  return l;
}
}  // namespace

class FtCleanerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    urdf_ = readFile(TEST_URDF);
    params_file_ = ::testing::TempDir() + "ft_cleaner_test_params.yaml";
    FtLoad initial = trueLoad();
    initial.offset(2) -= 1.3;  // as on the robot: the stored offset has drifted
    std::string error;
    ASSERT_TRUE(pr2_ros2_control::saveFtLoad(params_file_, initial, error)) << error;

    controller_ = std::make_shared<pr2_ros2_control::FtCleaner>();
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "l_wrist_ft";
    params.robot_description = urdf_;
    params.update_rate = 1000;
    params.controller_manager_update_rate = 1000;
    params.node_options = rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("params_file", params_file_),
      rclcpp::Parameter("measurement_samples", 200)});
    ASSERT_EQ(controller_->init(params), controller_interface::return_type::OK);
    ASSERT_EQ(controller_->configure().id(), State::PRIMARY_STATE_INACTIVE);

    std::string err;
    ASSERT_TRUE(gravity_.init(urdf_, "base_link", "l_force_torque_link", Eigen::Vector3d(0, 0, 9.8), err)) << err;
    const auto names = controller_->state_interface_configuration().names;
    ASSERT_EQ(names.size(), 6u + 2 * gravity_.jointNames().size());
    std::vector<hardware_interface::LoanedStateInterface> loaned;
    for (const auto &n : names)
    {
      const auto slash = n.rfind('/');
      states_.push_back(makeState(n.substr(0, slash), n.substr(slash + 1)));
      loaned.emplace_back(states_.back());
    }
    controller_->assign_interfaces({}, std::move(loaned));
    ASSERT_EQ(controller_->get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(controller_->get_node()->get_node_base_interface());
    client_node_ = std::make_shared<rclcpp::Node>("ft_cleaner_test_client");
    executor_->add_node(client_node_);
    sub_ = client_node_->create_subscription<geometry_msgs::msg::WrenchStamped>(
      "/l_wrist_ft/wrench", 10, [this](const geometry_msgs::msg::WrenchStamped &m) { zeroed_ = m; ++received_; });
  }

  void TearDown() override
  {
    executor_->remove_node(client_node_);
    executor_->remove_node(controller_->get_node()->get_node_base_interface());
    std::remove(params_file_.c_str());
  }

  // Joint positions and velocities, and the sensor reading of the true load in that pose.
  void pose(const std::vector<double> &q, double velocity)
  {
    const size_t n = q.size();
    for (size_t i = 0; i < n; ++i)
    {
      ASSERT_TRUE(states_[6 + i]->set_value(q[i]));
      ASSERT_TRUE(states_[6 + n + i]->set_value(velocity));
    }
    Eigen::Vector3d a;
    ASSERT_TRUE(gravity_.compute(q, a));
    const FtLoad l = trueLoad();
    Wrench w;
    w.head<3>() = l.offset.head<3>() + l.mass * a;
    w.tail<3>() = l.offset.tail<3>() + (l.mass * l.center_of_mass).cross(a);
    for (int i = 0; i < 6; ++i) ASSERT_TRUE(states_[i]->set_value(w(i)));
  }

  void run(double seconds)
  {
    for (int k = 0; k < static_cast<int>(seconds * 1000); ++k)
    {
      t_ += 0.001;
      ASSERT_EQ(controller_->update(rclcpp::Time(static_cast<int64_t>(t_ * 1e9), RCL_ROS_TIME),
                                    rclcpp::Duration::from_seconds(0.001)),
                controller_interface::return_type::OK);
    }
  }

  void spinFor(double seconds)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end)
    {
      executor_->spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  bool call(const std::string &service, std::string *message = nullptr)
  {
    auto client = client_node_->create_client<std_srvs::srv::Trigger>(service);
    if (!client->wait_for_service(std::chrono::seconds(5))) return false;
    auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    executor_->spin_until_future_complete(future, std::chrono::seconds(5));
    const auto res = future.get();
    if (message) *message = res->message;
    return res->success;
  }

  double zeroedNorm()
  {
    // Publish once more and wait for that message.
    const int before = received_;
    for (int k = 0; k < 100 && received_ == before; ++k)
    {
      run(0.001);
      spinFor(0.01);
    }
    const auto &w = zeroed_.wrench;
    return Eigen::Matrix<double, 6, 1>(w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z).norm();
  }

  std::string urdf_, params_file_;
  pr2_ros2_control::GravityInSensorFrame gravity_;
  std::shared_ptr<pr2_ros2_control::FtCleaner> controller_;
  std::vector<hardware_interface::StateInterface::SharedPtr> states_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_;
  geometry_msgs::msg::WrenchStamped zeroed_;
  int received_ = 0;
  double t_ = 100.0;
};

TEST_F(FtCleanerTest, TareMakesZeroedZeroAndIsNotSaved)
{
  const std::string before = readFile(params_file_);
  const std::vector<double> q = {0.27, 0.38, 0.15, 1.85, -1.96, 4.21, 0.08, -0.01};
  pose(q, 0.0);
  run(0.1);
  EXPECT_NEAR(zeroedNorm(), 1.3, 1e-6);  // the drifted offset, as the robot showed

  ASSERT_TRUE(call("/l_wrist_ft/tare"));
  pose(q, 0.5);  // moving: no tare yet
  run(0.5);
  spinFor(0.2);
  EXPECT_NEAR(zeroedNorm(), 1.3, 1e-6);
  pose(q, 0.0);
  run(0.2);
  spinFor(0.2);  // the timer takes the measurement
  EXPECT_LT(zeroedNorm(), 1e-6);

  EXPECT_EQ(readFile(params_file_), before);  // the tare is not saved (D52)

  // A calibration that is not determined restores the tared offset, not the file's.
  ASSERT_TRUE(call("/l_wrist_ft/calibration_start"));
  run(1.3);
  spinFor(0.15);
  EXPECT_FALSE(call("/l_wrist_ft/calibration_stop"));
  EXPECT_LT(zeroedNorm(), 1e-6);
}

TEST_F(FtCleanerTest, RecalibrationInFourPoses)
{
  ASSERT_TRUE(call("/l_wrist_ft/calibration_start"));
  EXPECT_FALSE(call("/l_wrist_ft/calibration_start"));  // already running
  EXPECT_FALSE(call("/l_wrist_ft/tare"));        // not while recalibrating
  const std::vector<std::vector<double>> poses = {
    {0.2, 0.0, 0.0, 0.0, -0.5, 0.0, -0.5, 0.0},
    {0.2, 0.5, 0.8, 1.0, -1.2, 1.5, -1.0, 1.2},
    {0.2, -0.3, -0.2, 2.5, -0.3, -2.0, -1.5, 2.4},
    {0.2, 1.0, 0.3, -1.5, -1.8, 0.7, -0.2, -1.6}};
  for (const auto &q : poses)
  {
    pose(q, 1.0);  // moving there
    run(0.1);
    pose(q, 0.0);
    run(1.3);  // 1 s still, then 200 samples
    spinFor(0.15);
  }
  std::string message;
  ASSERT_TRUE(call("/l_wrist_ft/calibration_stop", &message)) << message;
  EXPECT_NE(message.find("4 measurements"), std::string::npos) << message;
  FtLoad saved;
  std::string error;
  ASSERT_TRUE(pr2_ros2_control::loadFtLoad(params_file_, saved, error)) << error;
  const FtLoad truth = trueLoad();
  EXPECT_LT((saved.offset - truth.offset).norm(), 1e-6);
  EXPECT_NEAR(saved.mass, truth.mass, 1e-6);
  EXPECT_LT((saved.center_of_mass - truth.center_of_mass).norm(), 1e-6);
  EXPECT_LT(zeroedNorm(), 1e-6);
}

TEST(FtCleanerNames, SensorNameMustDifferFromTheControllerName)
{
  // The controller manager would take l_wrist_ft/force.x for an interface the controller exports.
  auto controller = std::make_shared<pr2_ros2_control::FtCleaner>();
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "l_wrist_ft";
  params.robot_description = readFile(TEST_URDF);
  params.update_rate = 1000;
  params.controller_manager_update_rate = 1000;
  params.node_options = rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("sensor_name", "l_wrist_ft")});
  ASSERT_EQ(controller->init(params), controller_interface::return_type::OK);
  EXPECT_NE(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(FtCleanerTest, UndeterminedRecalibrationKeepsTheFile)
{
  const std::string before = readFile(params_file_);
  ASSERT_TRUE(call("/l_wrist_ft/calibration_start"));
  const std::vector<double> q = {0.2, 0.0, 0.0, 0.0, -0.5, 0.0, -0.5, 0.0};
  pose(q, 0.0);
  run(1.3);
  spinFor(0.15);
  std::string message;
  EXPECT_FALSE(call("/l_wrist_ft/calibration_stop", &message));
  EXPECT_NE(message.find("Not determined"), std::string::npos) << message;
  EXPECT_EQ(readFile(params_file_), before);
}
