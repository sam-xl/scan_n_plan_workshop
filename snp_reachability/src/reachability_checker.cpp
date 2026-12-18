#include "snp_reachability/reachability_checker.hpp"
#include <tesseract_motion_planners/descartes/descartes_utils.h>

#include <algorithm>
#include <stdexcept>
#include <vector>
#include <utility>

namespace snp_reachability
{
namespace
{
// Matches createDescartesPlanProfile in snp_motion_planning
const double SAMPLE_RESOLUTION = 10.0 * M_PI / 180.0;
const double SAMPLE_MIN = -M_PI;
const double SAMPLE_MAX = M_PI - SAMPLE_RESOLUTION;

bool contains(const std::vector<std::string>& v, const std::string& s)
{
  return std::find(v.begin(), v.end(), s) != v.end();
}

std::string join(const std::vector<std::string>& v)
{
  std::string out;
  for (const std::string& s : v)
    out += (out.empty() ? "" : ", ") + s;
  return out;
}
}  // namespace

ReachabilityChecker::ReachabilityChecker(std::shared_ptr<const tesseract_environment::Environment> env)
  : env_(std::move(env))
{
  if (!env_)
    throw std::invalid_argument("ReachabilityChecker: environment is null");
}

IKTargets ReachabilityChecker::createIKTargets(const std::string& motion_group, const std::string& tcp_frame,
                                               const std::string& working_frame, const Eigen::Isometry3d& tcp_offset,
                                               const tesseract_common::VectorIsometry3d& poses,
                                               bool sample_tool_axis) const
{
  if (motion_group.empty())
    throw std::runtime_error("motion_group is empty");

  // Throws for an unknown group; nullptr means no IK solver
  auto group = env_->getKinematicGroup(motion_group);
  if (group == nullptr)
    throw std::runtime_error("Motion group '" + motion_group + "' has no inverse kinematics solver");

  if (tcp_frame.empty())
    throw std::runtime_error("tcp_frame is empty");

  // calcInvKin does not check these in release builds
  const std::vector<std::string> tip_links = group->getAllPossibleTipLinkNames();
  if (!contains(tip_links, tcp_frame))
    throw std::runtime_error("Invalid tcp_frame '" + tcp_frame + "' for group '" + motion_group +
                             "'. Valid: " + join(tip_links));

  const std::vector<std::string> working_frames = group->getAllValidWorkingFrames();
  if (!contains(working_frames, working_frame))
    throw std::runtime_error("Invalid working frame '" + working_frame + "' for group '" + motion_group +
                             "'. Valid: " + join(working_frames));

  IKTargets ik_targets;
  ik_targets.group = group;
  ik_targets.working_frame = working_frame;
  ik_targets.tip_link = tcp_frame;

  // The offset is in the TCP frame, so it is removed on the right
  const Eigen::Isometry3d tcp_offset_inv = tcp_offset.inverse();

  ik_targets.targets.reserve(poses.size());
  for (const Eigen::Isometry3d& pose : poses)
  {
    auto samples = sample_tool_axis ?
                       tesseract_planning::sampleToolZAxis(pose, SAMPLE_RESOLUTION, SAMPLE_MIN, SAMPLE_MAX) :
                       tesseract_planning::sampleFixed(pose);
    for (Eigen::Isometry3d& sample : samples)
      sample = sample * tcp_offset_inv;
    ik_targets.targets.push_back(std::move(samples));
  }

  return ik_targets;
}

tesseract_kinematics::IKSolutions ReachabilityChecker::solveIK(const IKTargets& targets, std::size_t index,
                                                               const Eigen::VectorXd& seed) const
{
  tesseract_kinematics::IKSolutions solutions;
  for (const Eigen::Isometry3d& sample : targets.targets.at(index))
  {
    const tesseract_kinematics::KinGroupIKInput input(sample, targets.working_frame, targets.tip_link);
    const tesseract_kinematics::IKSolutions sample_solutions = targets.group->calcInvKin(input, seed);
    solutions.insert(solutions.end(), sample_solutions.begin(), sample_solutions.end());
  }
  return solutions;
}

}  // namespace snp_reachability
