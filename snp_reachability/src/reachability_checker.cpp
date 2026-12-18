#include "snp_reachability/reachability_checker.hpp"

#include <algorithm>
#include <stdexcept>
#include <vector>
#include <utility>

namespace snp_reachability
{
namespace
{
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
                                               const tesseract_common::VectorIsometry3d& poses) const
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
    ik_targets.targets.push_back(pose * tcp_offset_inv);

  return ik_targets;
}

tesseract_kinematics::IKSolutions ReachabilityChecker::solveIK(const IKTargets& targets, std::size_t index,
                                                               const Eigen::VectorXd& seed) const
{
  const tesseract_kinematics::KinGroupIKInput input(targets.targets.at(index), targets.working_frame, targets.tip_link);
  return targets.group->calcInvKin(input, seed);
}

}  // namespace snp_reachability
