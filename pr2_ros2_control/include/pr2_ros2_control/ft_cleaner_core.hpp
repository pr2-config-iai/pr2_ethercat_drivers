// The math of the wrist F/T cleaner (D50), without ROS: the load model, its least-squares estimate,
// the tare, the parameter file and the gravity direction in the sensor frame from the joint
// positions. The controller (ft_cleaner.hpp) runs it in the realtime loop.
//
// The model is the one of ROS 1's wrist_ft_sensor_cleaner. With a the "acceleration" in the sensor
// frame, i.e. the reaction to gravity (pointing up, |a| = 9.8):
//   force  = offset_force  + m a
//   torque = offset_torque + (m c) x a
// with m the mass and c the centre of mass of the load (the gripper) in the sensor frame.
// clean = raw - offset; zeroed = clean - [m a, (m c) x a].
#ifndef PR2_ROS2_CONTROL__FT_CLEANER_CORE_HPP_
#define PR2_ROS2_CONTROL__FT_CLEANER_CORE_HPP_

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>  // cross()

namespace KDL
{
class ChainFkSolverPos_recursive;
class JntArray;
}

namespace pr2_ros2_control
{

using Wrench = Eigen::Matrix<double, 6, 1>;  // force x, y, z, torque x, y, z

struct FtLoad
{
  Wrench offset = Wrench::Zero();
  double mass = 0.0;
  Eigen::Vector3d center_of_mass = Eigen::Vector3d::Zero();
};

/// raw - offset
Wrench cleanWrench(const Wrench &raw, const FtLoad &load);
/// raw - offset - the load's weight [m a, (m c) x a]
Wrench zeroedWrench(const Wrench &raw, const FtLoad &load, const Eigen::Vector3d &a);
/// The offset that makes zeroedWrench(raw, ...) zero, keeping mass and centre of mass (the tare).
Wrench tareOffset(const Wrench &raw, const FtLoad &load, const Eigen::Vector3d &a);

/// Least-squares estimate of offset, mass and centre of mass from measurements at rest in
/// different orientations. The ten unknowns are [offset (6), m, m c (3)].
class FtLoadEstimator
{
public:
  struct Result
  {
    bool determined = false;  // enough different orientations (condition <= max_condition)
    int rank = 0;             // of the 6n x 10 regression matrix (10 when determined)
    double condition = 0.0;   // largest / smallest singular value (inf when rank < 10)
    double rms_force = 0.0;   // residual of the fit [N]
    double rms_torque = 0.0;  // [Nm]
    FtLoad load;              // only valid when determined
  };

  explicit FtLoadEstimator(double max_condition = 100.0) : max_condition_(max_condition) {}
  void clear() { a_.clear(); ft_.clear(); }
  void add(const Eigen::Vector3d &a, const Wrench &ft);
  size_t size() const { return a_.size(); }
  Result solve() const;

private:
  double max_condition_;
  std::vector<Eigen::Vector3d> a_;
  std::vector<Wrench> ft_;
};

/// The parameter file of ROS 1's ft_cleaner (offset: force, torque; mass; center_of_mass).
bool loadFtLoad(const std::string &path, FtLoad &load, std::string &error);
bool saveFtLoad(const std::string &path, const FtLoad &load, std::string &error);

/// a in the sensor frame, from the joint positions of the chain root -> sensor and the
/// "acceleration" given in the root frame (ROS 1: [0, 0, 9.8] in base_link).
class GravityInSensorFrame
{
public:
  GravityInSensorFrame();
  ~GravityInSensorFrame();
  bool init(const std::string &urdf, const std::string &root, const std::string &tip,
            const Eigen::Vector3d &acceleration_in_root, std::string &error);
  /// The moving joints of the chain, root to tip; positions are passed in this order.
  const std::vector<std::string> &jointNames() const { return joint_names_; }
  /// Realtime safe (no allocation). positions.size() must equal jointNames().size().
  bool compute(const std::vector<double> &positions, Eigen::Vector3d &a);

private:
  std::vector<std::string> joint_names_;
  Eigen::Vector3d acceleration_in_root_ = Eigen::Vector3d::Zero();
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> solver_;
  std::unique_ptr<KDL::JntArray> q_;
  struct ChainHolder;
  std::unique_ptr<ChainHolder> chain_;
};

}  // namespace pr2_ros2_control

#endif  // PR2_ROS2_CONTROL__FT_CLEANER_CORE_HPP_
