// FtCleaner (D50): the wrist F/T cleaner of ROS 1's wrist_ft_sensor_cleaner as a ros2_control
// controller, in C++, in the realtime loop. It claims no command interfaces.
//
// Every cycle (realtime): the sensor's wrench from the hardware's <sensor> state interfaces, the
// gravity direction in the sensor frame from the joint positions of the chain (KDL, same cycle),
// ~/wrench (raw - offset - the load's weight: the external wrench; ROS 1's _zeroed) and
// ~/wrench_unbiased (raw - offset; ROS 1's _clean), geometry_msgs/WrenchStamped in the sensor frame.
// Spawned as l_wrist_ft: /l_wrist_ft/wrench.
//
// Services (Trigger, ROS 1's ft_cleaner services renamed, on the controller's node):
//   ~/tare                 (update_offset) once the chain is still, averages offset_samples and sets the
//                          offset so that zeroed is 0; keeps mass and centre of mass. Not saved
//                          (D52): the offset drifts, tare before each use.
//   ~/calibration_start    (recalibration_start) estimate offset, mass and centre of mass: every time the chain has
//                          been still for time_till_record, measurement_samples are averaged into
//                          one measurement. Move the arm to different orientations between them.
//   ~/calibration_stop     (recalibration_stop) saves the estimate (mass, centre of mass and the
//                          offset as a start value) if it is determined, otherwise keeps the
//                          previous parameters.
#ifndef PR2_ROS2_CONTROL__FT_CLEANER_HPP_
#define PR2_ROS2_CONTROL__FT_CLEANER_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "pr2_ros2_control/ft_cleaner_core.hpp"

namespace pr2_ros2_control
{

class FtCleaner : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::return_type update(const rclcpp::Time &time, const rclcpp::Duration &period) override;

private:
  enum Mode : int { IDLE = 0, TARE = 1, RECALIBRATE = 2 };
  // A measurement averaged in the realtime loop, handed to the non-realtime side.
  struct Measurement
  {
    int mode = IDLE;
    Eigen::Vector3d a = Eigen::Vector3d::Zero();
    Wrench ft = Wrench::Zero();
    int samples = 0;
  };

  void processMeasurement();  // non-realtime (timer)
  void onUpdateOffset(const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res);
  void onRecalibrationStart(const std_srvs::srv::Trigger::Request::SharedPtr,
                            std_srvs::srv::Trigger::Response::SharedPtr res);
  void onRecalibrationStop(const std_srvs::srv::Trigger::Request::SharedPtr,
                           std_srvs::srv::Trigger::Response::SharedPtr res);
  void setMode(Mode mode);
  bool save(const FtLoad &load, std::string &message);
  void logLoad(const std::string &what, const FtLoad &load);

  // Parameters
  std::string sensor_name_;
  std::string root_link_;
  std::string sensor_frame_;
  std::string params_file_;
  double time_till_record_ = 1.0;
  double not_moving_threshold_ = 0.2;
  int measurement_samples_ = 500;
  int offset_samples_ = 100;

  GravityInSensorFrame gravity_;
  std::vector<double> positions_;  // preallocated, chain order
  size_t n_joints_ = 0;            // state interfaces: 6 F/T, then n positions, then n velocities

  // The load the realtime loop uses; written from the non-realtime side.
  realtime_tools::RealtimeBuffer<FtLoad> load_;

  // Mode requested by the services; the generation tells the loop to restart its averaging.
  std::atomic<int> mode_{IDLE};
  std::atomic<unsigned> generation_{0};
  // Realtime loop state
  unsigned seen_generation_ = 0;
  double last_motion_ = 0.0;
  bool recorded_ = false;
  Measurement accumulating_;
  // Hand-off slot: the loop fills it when empty, the timer empties it.
  Measurement slot_;
  std::atomic<bool> slot_full_{false};

  // Non-realtime state (services and timer run in the controller manager's executor threads)
  std::mutex mutex_;
  FtLoad before_calibration_;  // restored if a calibration is not determined
  FtLoad current_load_;   // the load in use
  FtLoadEstimator estimator_;
  FtLoadEstimator::Result last_result_;

  using WrenchMsg = geometry_msgs::msg::WrenchStamped;
  rclcpp::Publisher<WrenchMsg>::SharedPtr clean_pub_, zeroed_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<WrenchMsg>> clean_rt_, zeroed_rt_;
  WrenchMsg clean_msg_, zeroed_msg_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr update_offset_srv_, start_srv_, stop_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace pr2_ros2_control

#endif  // PR2_ROS2_CONTROL__FT_CLEANER_HPP_
