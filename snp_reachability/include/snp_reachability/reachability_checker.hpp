#pragma once

#include <memory>
#include <string>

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
  /** @brief Tip-link poses in working_frame, in the same order as the request poses */
  tesseract_common::VectorIsometry3d targets;
};

class ReachabilityChecker
{
public:
  explicit ReachabilityChecker(std::shared_ptr<const tesseract_environment::Environment> env);

  /**
   * @brief Validates the request and computes the tip-link target for each pose (pose * tcp_offset^-1)
   * @param working_frame Frame the poses are expressed in; must be a valid working frame of the group
   * @throws std::runtime_error if the group, TCP frame or working frame is invalid
   */
  IKTargets resolveTargets(const std::string& motion_group, const std::string& tcp_frame,
                           const std::string& working_frame, const Eigen::Isometry3d& tcp_offset,
                           const tesseract_common::VectorIsometry3d& poses) const;

private:
  std::shared_ptr<const tesseract_environment::Environment> env_;
};

}  // namespace snp_reachability
