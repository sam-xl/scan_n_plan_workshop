#pragma once

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <tesseract_common/eigen_types.h>
#include <tesseract_environment/environment.h>
#include <tesseract_kinematics/core/kinematic_group.h>

namespace snp_reachability
{
/** @brief Validated IK inputs for one request */
struct IKTargets
{
  tesseract_kinematics::KinematicGroup::ConstPtr group;
  std::string working_frame;
  std::string tip_link;
  /** @brief Sampled tip-link poses in working_frame, one set per request pose in request order */
  std::vector<tesseract_common::VectorIsometry3d> targets;
};

class ReachabilityChecker
{
public:
  explicit ReachabilityChecker(std::shared_ptr<const tesseract_environment::Environment> env);

  /**
   * @brief Validates the request and returns tip-link targets (pose * tcp_offset^-1)
   * @param working_frame Frame of the poses; must be a valid working frame of the group
   * @param sample_tool_axis Sample each target about its Z axis
   * @throws std::runtime_error on an invalid group, TCP frame or working frame
   */
  IKTargets createIKTargets(const std::string& motion_group, const std::string& tcp_frame,
                            const std::string& working_frame, const Eigen::Isometry3d& tcp_offset,
                            const tesseract_common::VectorIsometry3d& poses, bool sample_tool_axis) const;
  /**
   * @brief Solves IK and returns all solutions within the joint limits
   * @param targets Validated IK inputs for one request
   * @param index Index of the request pose
   * @param seed Seed for the IK solver; must match the joint names of targets.group
   */
  tesseract_kinematics::IKSolutions solveIK(const IKTargets& targets, std::size_t index,
                                            const Eigen::VectorXd& seed) const;

private:
  std::shared_ptr<const tesseract_environment::Environment> env_;
};

}  // namespace snp_reachability
