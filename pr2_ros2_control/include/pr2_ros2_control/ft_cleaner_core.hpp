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
//
// The force correction C (D65): the robot's sensor mixes about a quarter of its x force into z and
// reads x some 7 % low, already in ROS 1. The force is taken as C f_raw before the model above; C is
// the identity unless a calibration with fit_force_correction fits it (the file's force_correction).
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
  Eigen::Matrix3d force_correction = Eigen::Matrix3d::Identity();  // applied to the raw force (D65)
};

/// The raw wrench with the force correction applied: [C f_raw, t_raw].
Wrench correctedWrench(const Wrench &raw, const FtLoad &load);

/// corrected - offset
Wrench cleanWrench(const Wrench &raw, const FtLoad &load);
/// corrected - offset - the load's weight [m a, (m c) x a]
Wrench zeroedWrench(const Wrench &raw, const FtLoad &load, const Eigen::Vector3d &a);
/// The offset that makes zeroedWrench(raw, ...) zero, keeping mass and centre of mass (the tare).
Wrench tareOffset(const Wrench &raw, const FtLoad &load, const Eigen::Vector3d &a);

/// Least-squares estimate of offset, mass and centre of mass from raw measurements at rest in
/// different orientations. The ten unknowns are [offset (6), m, m c (3)].
///
/// With fit_force_correction (D65), the force's response to a is a full 3x3 matrix A instead of m I:
/// eighteen unknowns [force offset b (3), A (9), torque offset (3), m c (3)], at least four
/// orientations not in one plane. Then m = trace(A) / 3 (the scale C leaves unchanged on average),
/// C = m A^-1 and the force offset C b, so that C f_raw = offset + m a.
class FtLoadEstimator
{
public:
  struct Result
  {
    bool determined = false;  // enough different orientations (condition <= max_condition)
    int rank = 0;             // of the regression matrix (unknowns() when determined)
    double condition = 0.0;   // largest / smallest singular value (inf when rank < unknowns())
    double rms_force = 0.0;   // residual of the fit [N], of the raw force
    double rms_torque = 0.0;  // [Nm]
    FtLoad load;              // only valid when determined
  };

  explicit FtLoadEstimator(double max_condition = 100.0, bool fit_force_correction = false)
    : max_condition_(max_condition), fit_force_correction_(fit_force_correction) {}
  void clear() { a_.clear(); ft_.clear(); }
  void add(const Eigen::Vector3d &a, const Wrench &ft);
  size_t size() const { return a_.size(); }
  int unknowns() const { return fit_force_correction_ ? 18 : 10; }
  Result solve() const;

private:
  double max_condition_;
  bool fit_force_correction_;
  std::vector<Eigen::Vector3d> a_;
  std::vector<Wrench> ft_;
};

/// The parameter file of ROS 1's ft_cleaner (offset: force, torque; mass; center_of_mass), and
/// force_correction (D65: 9 values, row-major; optional, the identity without it).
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
