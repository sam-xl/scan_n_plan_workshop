#include <snp_reachability/reachability_checker.hpp>

#include <filesystem>
#include <gtest/gtest.h>
#include <stdexcept>
#include <tesseract_rosutils/utils.h>

using snp_reachability::IKTargets;
using snp_reachability::ReachabilityChecker;
using tesseract_common::VectorIsometry3d;

static const std::string GROUP = "manipulator";
static const std::string TCP = "tool0";
static const std::string BASE = "base_link";

/** @brief Uses the ABB IRB2400 from tesseract_support */
class ReachabilityCheckerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto locator = std::make_shared<tesseract_rosutils::ROSResourceLocator>();
    const std::filesystem::path urdf =
        locator->locateResource("package://tesseract_support/urdf/abb_irb2400.urdf")->getFilePath();
    const std::filesystem::path srdf =
        locator->locateResource("package://tesseract_support/urdf/abb_irb2400.srdf")->getFilePath();

    env_ = std::make_shared<tesseract_environment::Environment>();
    ASSERT_TRUE(env_->init(urdf, srdf, locator));
    checker_ = std::make_unique<ReachabilityChecker>(env_);

    joints_.resize(6);
    joints_ << 0.2, -0.3, 0.4, 0.5, 0.6, 0.7;
    reachable_pose_ = env_->getKinematicGroup(GROUP)->calcFwdKin(joints_).at(TCP);
  }

  IKTargets createTargets(const VectorIsometry3d& poses, bool sample_tool_axis,
                          const Eigen::Isometry3d& tcp_offset = Eigen::Isometry3d::Identity()) const
  {
    return checker_->createIKTargets(GROUP, TCP, BASE, tcp_offset, poses, sample_tool_axis);
  }

  std::shared_ptr<tesseract_environment::Environment> env_;
  std::unique_ptr<ReachabilityChecker> checker_;
  Eigen::VectorXd joints_;
  Eigen::Isometry3d reachable_pose_;
};

TEST_F(ReachabilityCheckerTest, ReachablePoseHasValidSolutions)
{
  const IKTargets targets = createTargets({ reachable_pose_ }, false);
  const auto solutions = checker_->solveIK(targets, 0, joints_);

  ASSERT_FALSE(solutions.empty());
  for (const Eigen::VectorXd& solution : solutions)
    EXPECT_TRUE(targets.group->calcFwdKin(solution).at(TCP).isApprox(reachable_pose_, 1e-6));
}

TEST_F(ReachabilityCheckerTest, DistantPoseHasNoSolutions)
{
  const Eigen::Isometry3d distant_pose = Eigen::Translation3d(10.0, 0.0, 0.0) * reachable_pose_;
  EXPECT_TRUE(checker_->solveIK(createTargets({ distant_pose }, true), 0, joints_).empty());
}

TEST_F(ReachabilityCheckerTest, ReturnsOneSampleSetPerPose)
{
  const VectorIsometry3d poses{ reachable_pose_, reachable_pose_ };
  for (const bool sample_tool_axis : { true, false })
  {
    const IKTargets targets = createTargets(poses, sample_tool_axis);
    ASSERT_EQ(targets.targets.size(), poses.size());
    for (const VectorIsometry3d& samples : targets.targets)
      EXPECT_EQ(samples.size(), sample_tool_axis ? 36u : 1u);
  }
}

TEST_F(ReachabilityCheckerTest, SamplingKeepsTcpPositionAndAxis)
{
  const Eigen::Isometry3d tcp_offset =
      Eigen::Translation3d(0.1, 0.05, 0.2) * Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX());

  const IKTargets targets = createTargets({ reachable_pose_ }, true, tcp_offset);
  for (const Eigen::Isometry3d& sample : targets.targets.at(0))
  {
    const Eigen::Isometry3d tcp = sample * tcp_offset;
    EXPECT_TRUE(tcp.translation().isApprox(reachable_pose_.translation(), 1e-9));
    EXPECT_TRUE(tcp.linear().col(2).isApprox(reachable_pose_.linear().col(2), 1e-9));
  }
}

TEST_F(ReachabilityCheckerTest, InvalidRequestThrows)
{
  const Eigen::Isometry3d offset = Eigen::Isometry3d::Identity();
  const VectorIsometry3d poses{ reachable_pose_ };

  EXPECT_THROW(checker_->createIKTargets("", TCP, BASE, offset, poses, true), std::runtime_error);
  EXPECT_THROW(checker_->createIKTargets("unknown", TCP, BASE, offset, poses, true), std::runtime_error);
  EXPECT_THROW(checker_->createIKTargets(GROUP, "", BASE, offset, poses, true), std::runtime_error);
  EXPECT_THROW(checker_->createIKTargets(GROUP, "unknown", BASE, offset, poses, true), std::runtime_error);
  EXPECT_THROW(checker_->createIKTargets(GROUP, TCP, "unknown", offset, poses, true), std::runtime_error);
}
