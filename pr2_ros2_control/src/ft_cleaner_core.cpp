#include "pr2_ros2_control/ft_cleaner_core.hpp"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>

#include <Eigen/LU>
#include <Eigen/SVD>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <yaml-cpp/yaml.h>

namespace pr2_ros2_control
{

namespace
{
Wrench loadWrench(const FtLoad &load, const Eigen::Vector3d &a)
{
  Wrench w;
  w.head<3>() = load.mass * a;
  w.tail<3>() = (load.mass * load.center_of_mass).cross(a);
  return w;
}
}  // namespace

Wrench correctedWrench(const Wrench &raw, const FtLoad &load)
{
  Wrench w;
  w.head<3>() = load.force_correction * raw.head<3>();
  w.tail<3>() = raw.tail<3>();
  return w;
}

Wrench cleanWrench(const Wrench &raw, const FtLoad &load)
{
  return correctedWrench(raw, load) - load.offset;
}

Wrench zeroedWrench(const Wrench &raw, const FtLoad &load, const Eigen::Vector3d &a)
{
  return correctedWrench(raw, load) - load.offset - loadWrench(load, a);
}

Wrench tareOffset(const Wrench &raw, const FtLoad &load, const Eigen::Vector3d &a)
{
  return correctedWrench(raw, load) - loadWrench(load, a);
}

void FtLoadEstimator::add(const Eigen::Vector3d &a, const Wrench &ft)
{
  a_.push_back(a);
  ft_.push_back(ft);
}

FtLoadEstimator::Result FtLoadEstimator::solve() const
{
  Result r;
  const Eigen::Index n = static_cast<Eigen::Index>(a_.size());
  if (n == 0)
  {
    r.condition = std::numeric_limits<double>::infinity();
    return r;
  }
  const int k = unknowns();
  // Columns: [force offset (3), torque offset (3), m c (3), then m (1) or A row-major (9)].
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(6 * n, k);
  Eigen::VectorXd y(6 * n);
  for (Eigen::Index i = 0; i < n; ++i)
  {
    const Eigen::Vector3d &g = a_[i];
    auto block = A.block(6 * i, 0, 6, k);
    block.block<6, 6>(0, 0).setIdentity();
    // (m c) x g = -[g]x (m c)
    block.block<3, 3>(3, 6) << 0.0, g.z(), -g.y(),
                               -g.z(), 0.0, g.x(),
                               g.y(), -g.x(), 0.0;
    if (fit_force_correction_)
    {
      for (int row = 0; row < 3; ++row) block.block<1, 3>(row, 9 + 3 * row) = g.transpose();
    }
    else
    {
      block.block<3, 1>(0, 9) = g;
    }
    y.segment<6>(6 * i) = ft_[i];
  }
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinU | Eigen::ComputeThinV);
  const auto &s = svd.singularValues();
  const double tolerance = 1e-9 * s(0);
  r.rank = 0;
  for (Eigen::Index i = 0; i < s.size(); ++i)
  {
    if (s(i) > tolerance) ++r.rank;
  }
  r.condition = (r.rank < k) ? std::numeric_limits<double>::infinity() : s(0) / s(k - 1);
  r.determined = r.rank == k && r.condition <= max_condition_;
  if (!r.determined)
  {
    return r;
  }
  const Eigen::VectorXd x = svd.solve(y);
  const Eigen::VectorXd residual = A * x - y;
  double sf = 0.0, st = 0.0;
  for (Eigen::Index i = 0; i < n; ++i)
  {
    sf += residual.segment<3>(6 * i).squaredNorm();
    st += residual.segment<3>(6 * i + 3).squaredNorm();
  }
  r.rms_force = std::sqrt(sf / (3.0 * n));
  r.rms_torque = std::sqrt(st / (3.0 * n));
  r.load.offset = x.head<6>();
  if (fit_force_correction_)
  {
    Eigen::Matrix3d response;
    for (int row = 0; row < 3; ++row) response.row(row) = x.segment<3>(9 + 3 * row).transpose();
    const double mass = response.trace() / 3.0;
    Eigen::FullPivLU<Eigen::Matrix3d> lu(response);
    if (!(mass > 1e-6) || !lu.isInvertible())
    {
      r.determined = false;  // no load, or a response that does not see some direction
      return r;
    }
    r.load.mass = mass;
    r.load.force_correction = mass * lu.inverse();
    r.load.offset.head<3>() = r.load.force_correction * x.head<3>();
  }
  else
  {
    r.load.mass = x(9);
  }
  r.load.center_of_mass = (std::abs(r.load.mass) > 1e-9) ? Eigen::Vector3d(x.segment<3>(6) / r.load.mass)
                                                         : Eigen::Vector3d::Zero();
  return r;
}

bool loadFtLoad(const std::string &path, FtLoad &load, std::string &error)
{
  try
  {
    const YAML::Node root = YAML::LoadFile(path);
    const auto force = root["offset"]["force"].as<std::vector<double>>();
    const auto torque = root["offset"]["torque"].as<std::vector<double>>();
    const auto com = root["center_of_mass"].as<std::vector<double>>();
    if (force.size() != 3 || torque.size() != 3 || com.size() != 3)
    {
      error = path + ": offset.force, offset.torque and center_of_mass must have 3 values";
      return false;
    }
    FtLoad l;
    l.offset << force[0], force[1], force[2], torque[0], torque[1], torque[2];
    l.mass = root["mass"].as<double>();
    l.center_of_mass << com[0], com[1], com[2];
    if (root["force_correction"])
    {
      const auto c = root["force_correction"].as<std::vector<double>>();
      if (c.size() != 9)
      {
        error = path + ": force_correction must have 9 values (row-major)";
        return false;
      }
      for (int i = 0; i < 9; ++i) l.force_correction(i / 3, i % 3) = c[i];
    }
    load = l;
    return true;
  }
  catch (const std::exception &e)
  {
    error = path + ": " + e.what();
    return false;
  }
}

bool saveFtLoad(const std::string &path, const FtLoad &load, std::string &error)
{
  // The layout ROS 1's yaml.dump wrote, so that the file stays readable by both.
  std::ostringstream ss;
  ss << std::setprecision(17);
  ss << "center_of_mass:\n";
  for (int i = 0; i < 3; ++i) ss << "- " << load.center_of_mass(i) << "\n";
  // D65, not in ROS 1's file. Row-major.
  ss << "force_correction:\n";
  for (int i = 0; i < 9; ++i) ss << "- " << load.force_correction(i / 3, i % 3) << "\n";
  ss << "mass: " << load.mass << "\n";
  ss << "offset:\n  force:\n";
  for (int i = 0; i < 3; ++i) ss << "  - " << load.offset(i) << "\n";
  ss << "  torque:\n";
  for (int i = 3; i < 6; ++i) ss << "  - " << load.offset(i) << "\n";
  std::ofstream f(path);
  if (!f)
  {
    error = "cannot write " + path;
    return false;
  }
  f << ss.str();
  if (!f)
  {
    error = "writing " + path + " failed";
    return false;
  }
  return true;
}

struct GravityInSensorFrame::ChainHolder
{
  KDL::Chain chain;
};

GravityInSensorFrame::GravityInSensorFrame() = default;
GravityInSensorFrame::~GravityInSensorFrame() = default;

bool GravityInSensorFrame::init(const std::string &urdf, const std::string &root, const std::string &tip,
                                const Eigen::Vector3d &acceleration_in_root, std::string &error)
{
  KDL::Tree tree;
  if (!kdl_parser::treeFromString(urdf, tree))
  {
    error = "cannot parse the robot description into a KDL tree";
    return false;
  }
  chain_ = std::make_unique<ChainHolder>();
  if (!tree.getChain(root, tip, chain_->chain))
  {
    error = "no chain from " + root + " to " + tip + " in the robot description";
    return false;
  }
  joint_names_.clear();
  for (const auto &segment : chain_->chain.segments)
  {
    if (segment.getJoint().getType() != KDL::Joint::Fixed)
    {
      joint_names_.push_back(segment.getJoint().getName());
    }
  }
  solver_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_->chain);
  q_ = std::make_unique<KDL::JntArray>(chain_->chain.getNrOfJoints());
  acceleration_in_root_ = acceleration_in_root;
  return true;
}

bool GravityInSensorFrame::compute(const std::vector<double> &positions, Eigen::Vector3d &a)
{
  if (!solver_ || positions.size() != joint_names_.size())
  {
    return false;
  }
  for (size_t i = 0; i < positions.size(); ++i)
  {
    (*q_)(static_cast<unsigned>(i)) = positions[i];
  }
  KDL::Frame sensor_in_root;
  if (solver_->JntToCart(*q_, sensor_in_root) < 0)
  {
    return false;
  }
  // The vector given in the root frame, expressed in the sensor frame: R^T v.
  const KDL::Vector v = sensor_in_root.M.Inverse(
    KDL::Vector(acceleration_in_root_.x(), acceleration_in_root_.y(), acceleration_in_root_.z()));
  a << v.x(), v.y(), v.z();
  return true;
}

}  // namespace pr2_ros2_control
