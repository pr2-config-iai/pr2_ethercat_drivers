#include "pr2_ros2_control/ft_cleaner.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>

#include <pluginlib/class_list_macros.hpp>

namespace pr2_ros2_control
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;

namespace
{
const char *const FT_AXES[6] = {"force.x", "force.y", "force.z", "torque.x", "torque.y", "torque.z"};
}

CallbackReturn FtCleaner::on_init()
{
  try
  {
    auto_declare<std::string>("sensor_name", "l_wrist_ft_sensor");
    auto_declare<std::string>("root_link", "base_link");
    auto_declare<std::string>("sensor_frame", "l_force_torque_link");
    // ROS 1: the reaction to gravity ("acceleration"), [0, 0, 9.8] in base_link.
    auto_declare<std::vector<double>>("gravity_vector", {0.0, 0.0, 9.8});
    auto_declare<std::string>("params_file", "");
    auto_declare<double>("time_till_record", 1.0);
    auto_declare<double>("not_moving_threshold", 0.2);
    auto_declare<int>("measurement_samples", 500);
    auto_declare<int>("offset_samples", 100);
    auto_declare<double>("max_condition", 100.0);
    auto_declare<bool>("fit_force_correction", true);  // D65
  }
  catch (const std::exception &e)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception while declaring parameters: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration FtCleaner::command_interface_configuration() const
{
  return {interface_configuration_type::NONE, {}};
}

InterfaceConfiguration FtCleaner::state_interface_configuration() const
{
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const char *axis : FT_AXES)
  {
    config.names.push_back(sensor_name_ + "/" + axis);
  }
  for (const auto &j : gravity_.jointNames()) config.names.push_back(j + "/position");
  for (const auto &j : gravity_.jointNames()) config.names.push_back(j + "/velocity");
  return config;
}

CallbackReturn FtCleaner::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  const auto logger = node->get_logger();
  sensor_name_ = node->get_parameter("sensor_name").as_string();
  root_link_ = node->get_parameter("root_link").as_string();
  sensor_frame_ = node->get_parameter("sensor_frame").as_string();
  params_file_ = node->get_parameter("params_file").as_string();
  time_till_record_ = node->get_parameter("time_till_record").as_double();
  not_moving_threshold_ = node->get_parameter("not_moving_threshold").as_double();
  measurement_samples_ = static_cast<int>(node->get_parameter("measurement_samples").as_int());
  offset_samples_ = static_cast<int>(node->get_parameter("offset_samples").as_int());
  const double max_condition = node->get_parameter("max_condition").as_double();
  const bool fit_force_correction = node->get_parameter("fit_force_correction").as_bool();
  const auto g = node->get_parameter("gravity_vector").as_double_array();
  if (sensor_name_ == get_node()->get_name())
  {
    // The controller manager takes "<name>/..." for the interfaces a controller of that name exports
    // and would refuse to activate (D51).
    RCLCPP_ERROR(logger, "sensor_name '%s' must differ from the controller's name", sensor_name_.c_str());
    return CallbackReturn::ERROR;
  }
  if (g.size() != 3 || measurement_samples_ < 1 || offset_samples_ < 1)
  {
    RCLCPP_ERROR(logger, "gravity_vector needs 3 values, measurement_samples and offset_samples at least 1");
    return CallbackReturn::ERROR;
  }

  std::string error;
  if (!gravity_.init(get_robot_description(), root_link_, sensor_frame_, Eigen::Vector3d(g[0], g[1], g[2]), error))
  {
    RCLCPP_ERROR(logger, "%s", error.c_str());
    return CallbackReturn::ERROR;
  }
  n_joints_ = gravity_.jointNames().size();
  positions_.assign(n_joints_, 0.0);

  {
    std::lock_guard<std::mutex> lock(mutex_);
    estimator_ = FtLoadEstimator(max_condition, fit_force_correction);
    if (params_file_.empty())
    {
      RCLCPP_WARN(logger, "No params_file: offset, mass and centre of mass are 0 until a calibration "
                  "(which then cannot be saved).");
      current_load_ = FtLoad();
    }
    else if (!loadFtLoad(params_file_, current_load_, error))
    {
      RCLCPP_WARN(logger, "%s; offset, mass and centre of mass are 0, please calibrate the sensor.", error.c_str());
      current_load_ = FtLoad();
    }
    else
    {
      logLoad("Parameters loaded from " + params_file_, current_load_);
    }
    load_.writeFromNonRT(current_load_);
  }

  clean_pub_ = node->create_publisher<WrenchMsg>("~/wrench_unbiased", rclcpp::SystemDefaultsQoS());
  zeroed_pub_ = node->create_publisher<WrenchMsg>("~/wrench", rclcpp::SystemDefaultsQoS());
  clean_rt_ = std::make_unique<realtime_tools::RealtimePublisher<WrenchMsg>>(clean_pub_);
  zeroed_rt_ = std::make_unique<realtime_tools::RealtimePublisher<WrenchMsg>>(zeroed_pub_);
  clean_msg_.header.frame_id = sensor_frame_;
  zeroed_msg_.header.frame_id = sensor_frame_;

  using std::placeholders::_1;
  using std::placeholders::_2;
  update_offset_srv_ = node->create_service<std_srvs::srv::Trigger>(
    "~/tare", std::bind(&FtCleaner::onUpdateOffset, this, _1, _2));
  start_srv_ = node->create_service<std_srvs::srv::Trigger>(
    "~/calibration_start", std::bind(&FtCleaner::onRecalibrationStart, this, _1, _2));
  stop_srv_ = node->create_service<std_srvs::srv::Trigger>(
    "~/calibration_stop", std::bind(&FtCleaner::onRecalibrationStop, this, _1, _2));
  timer_ = node->create_wall_timer(std::chrono::milliseconds(50), [this]() { processMeasurement(); });

  std::string joints;
  for (const auto &j : gravity_.jointNames()) joints += " " + j;
  RCLCPP_INFO(logger, "F/T cleaner for %s (%s), gravity from the chain %s ->%s; publishes %s and %s.",
              sensor_name_.c_str(), sensor_frame_.c_str(), root_link_.c_str(), joints.c_str(),
              zeroed_pub_->get_topic_name(), clean_pub_->get_topic_name());
  return CallbackReturn::SUCCESS;
}

CallbackReturn FtCleaner::on_activate(const rclcpp_lifecycle::State &)
{
  setMode(IDLE);
  seen_generation_ = generation_.load();
  last_motion_ = -std::numeric_limits<double>::infinity();
  recorded_ = false;
  accumulating_ = Measurement();
  return CallbackReturn::SUCCESS;
}

CallbackReturn FtCleaner::on_deactivate(const rclcpp_lifecycle::State &)
{
  setMode(IDLE);
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type FtCleaner::update(const rclcpp::Time &time, const rclcpp::Duration &)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  Wrench raw;
  for (int i = 0; i < 6; ++i)
  {
    raw(i) = state_interfaces_[i].get_optional().value_or(nan);
  }
  double speed2 = 0.0;
  for (size_t i = 0; i < n_joints_; ++i)
  {
    positions_[i] = state_interfaces_[6 + i].get_optional().value_or(nan);
    const double v = state_interfaces_[6 + n_joints_ + i].get_optional().value_or(nan);
    speed2 += v * v;
  }
  Eigen::Vector3d a;
  if (!raw.allFinite() || !gravity_.compute(positions_, a) || !a.allFinite())
  {
    return controller_interface::return_type::OK;  // no sensor data (yet)
  }

  const FtLoad &load = *load_.readFromRT();
  const Wrench clean = cleanWrench(raw, load);
  const Wrench zeroed = zeroedWrench(raw, load, a);
  auto fill = [&time](WrenchMsg &msg, const Wrench &w) {
    msg.header.stamp = time;
    msg.wrench.force.x = w(0);
    msg.wrench.force.y = w(1);
    msg.wrench.force.z = w(2);
    msg.wrench.torque.x = w(3);
    msg.wrench.torque.y = w(4);
    msg.wrench.torque.z = w(5);
  };
  fill(clean_msg_, clean);
  fill(zeroed_msg_, zeroed);
  clean_rt_->try_publish(clean_msg_);
  zeroed_rt_->try_publish(zeroed_msg_);

  // Measurements for the tare and the recalibration: averaged while the chain is still.
  const int mode = mode_.load();
  const unsigned generation = generation_.load();
  const double now = time.seconds();
  if (generation != seen_generation_)
  {
    seen_generation_ = generation;
    recorded_ = false;
    accumulating_ = Measurement();
  }
  const bool moving = !std::isfinite(speed2) || std::sqrt(speed2) > not_moving_threshold_;
  if (moving)
  {
    last_motion_ = now;
    recorded_ = false;
    accumulating_ = Measurement();
    return controller_interface::return_type::OK;
  }
  if (mode == IDLE || recorded_)
  {
    return controller_interface::return_type::OK;
  }
  // The tare starts as soon as the chain is still (as ROS 1's update_offset, here ~/tare); a recalibration
  // measurement after time_till_record of stillness (ROS 1: one sample after 1 s).
  if (mode == RECALIBRATE && now - last_motion_ <= time_till_record_)
  {
    return controller_interface::return_type::OK;
  }
  accumulating_.mode = mode;
  accumulating_.a += a;
  accumulating_.ft += raw;
  ++accumulating_.samples;
  const int needed = (mode == TARE) ? offset_samples_ : measurement_samples_;
  if (accumulating_.samples >= needed && !slot_full_.load(std::memory_order_acquire))
  {
    slot_ = accumulating_;
    slot_.a /= slot_.samples;
    slot_.ft /= slot_.samples;
    slot_full_.store(true, std::memory_order_release);
    recorded_ = true;  // one measurement per still period
    accumulating_ = Measurement();
  }
  return controller_interface::return_type::OK;
}

void FtCleaner::setMode(Mode mode)
{
  mode_.store(mode);
  generation_.fetch_add(1);
}

void FtCleaner::processMeasurement()
{
  if (!slot_full_.load(std::memory_order_acquire))
  {
    return;
  }
  const Measurement m = slot_;
  slot_full_.store(false, std::memory_order_release);
  const auto logger = get_node()->get_logger();
  std::lock_guard<std::mutex> lock(mutex_);
  if (m.mode != mode_.load())
  {
    return;  // the mode changed meanwhile
  }
  if (m.mode == TARE)
  {
    current_load_.offset = tareOffset(m.ft, current_load_, m.a);
    load_.writeFromNonRT(current_load_);
    // Not saved (D52): the offset drifts, the next use tares again; the file keeps mass and centre
    // of mass and the calibration's offset as a start value.
    logLoad("Offset updated from " + std::to_string(m.samples) + " samples at rest (not saved)", current_load_);
    setMode(IDLE);
    return;
  }
  // RECALIBRATE
  estimator_.add(m.a, m.ft);
  last_result_ = estimator_.solve();
  if (last_result_.determined)
  {
    current_load_ = last_result_.load;
    load_.writeFromNonRT(current_load_);
    RCLCPP_INFO(logger, "Measurement %zu: condition %.1f, residual %.3f N, %.4f Nm.", estimator_.size(),
                last_result_.condition, last_result_.rms_force, last_result_.rms_torque);
    logLoad("Estimate", current_load_);
  }
  else
  {
    RCLCPP_INFO(logger, "Measurement %zu recorded; not determined yet (rank %d of %d, condition %.1f): move the "
                "gripper to a clearly different orientation and hold it still.",
                estimator_.size(), last_result_.rank, estimator_.unknowns(), last_result_.condition);
  }
}

void FtCleaner::onUpdateOffset(const std_srvs::srv::Trigger::Request::SharedPtr,
                               std_srvs::srv::Trigger::Response::SharedPtr res)
{
  if (mode_.load() == RECALIBRATE)
  {
    res->success = false;
    res->message = "In recalibration mode.";
    return;
  }
  setMode(TARE);
  res->success = true;
  res->message = "The offset is updated once the arm is still.";
}

void FtCleaner::onRecalibrationStart(const std_srvs::srv::Trigger::Request::SharedPtr,
                                     std_srvs::srv::Trigger::Response::SharedPtr res)
{
  if (mode_.load() == RECALIBRATE)
  {
    RCLCPP_WARN(get_node()->get_logger(), "Already in recalibration mode.");
    res->success = false;
    res->message = "Already in recalibration mode.";
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    estimator_.clear();
    last_result_ = FtLoadEstimator::Result();
    before_calibration_ = current_load_;
  }
  setMode(RECALIBRATE);
  RCLCPP_INFO(get_node()->get_logger(), "recalibration started: hold the gripper still in at least %d clearly "
              "different orientations, %.1f s each.", estimator_.unknowns() == 18 ? 4 : 3,
              time_till_record_ + measurement_samples_ / 1000.0);
  res->success = true;
}

void FtCleaner::onRecalibrationStop(const std_srvs::srv::Trigger::Request::SharedPtr,
                                    std_srvs::srv::Trigger::Response::SharedPtr res)
{
  if (mode_.load() != RECALIBRATE)
  {
    res->success = false;
    res->message = "Not in recalibration mode.";
    return;
  }
  setMode(IDLE);
  std::lock_guard<std::mutex> lock(mutex_);
  const auto logger = get_node()->get_logger();
  if (!last_result_.determined)
  {
    current_load_ = before_calibration_;
    load_.writeFromNonRT(current_load_);
    res->success = false;
    res->message = "Not determined from " + std::to_string(estimator_.size()) +
                   " measurements (need clearly different orientations); the previous parameters are kept.";
    RCLCPP_WARN(logger, "recalibration stopped: %s", res->message.c_str());
    return;
  }
  std::string message;
  res->success = save(current_load_, message);
  std::ostringstream ss;
  ss << estimator_.size() << " measurements, condition " << last_result_.condition << ", residual "
     << last_result_.rms_force << " N, " << last_result_.rms_torque << " Nm" << (message.empty() ? "" : "; ") << message;
  res->message = ss.str();
  logLoad("recalibration stopped (" + res->message + ")", current_load_);
}

bool FtCleaner::save(const FtLoad &load, std::string &message)
{
  if (params_file_.empty())
  {
    message = "not saved: no params_file";
    return false;
  }
  std::string error;
  if (!saveFtLoad(params_file_, load, error))
  {
    message = "not saved: " + error;
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error.c_str());
    return false;
  }
  message = "saved to " + params_file_;
  return true;
}

void FtCleaner::logLoad(const std::string &what, const FtLoad &l)
{
  RCLCPP_INFO(get_node()->get_logger(),
              "%s: force offset [%.4f, %.4f, %.4f] N, torque offset [%.5f, %.5f, %.5f] Nm, mass %.4f kg, "
              "centre of mass [%.5f, %.5f, %.5f] m, force correction [%.4f %.4f %.4f; %.4f %.4f %.4f; %.4f %.4f %.4f]",
              what.c_str(), l.offset(0), l.offset(1), l.offset(2), l.offset(3), l.offset(4), l.offset(5), l.mass,
              l.center_of_mass(0), l.center_of_mass(1), l.center_of_mass(2),
              l.force_correction(0, 0), l.force_correction(0, 1), l.force_correction(0, 2),
              l.force_correction(1, 0), l.force_correction(1, 1), l.force_correction(1, 2),
              l.force_correction(2, 0), l.force_correction(2, 1), l.force_correction(2, 2));
}

}  // namespace pr2_ros2_control

PLUGINLIB_EXPORT_CLASS(pr2_ros2_control::FtCleaner, controller_interface::ControllerInterface)
