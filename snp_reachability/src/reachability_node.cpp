#include <snp_reachability/reachability_checker.hpp>

#include <cmath>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <snp_msgs/srv/check_reachability.hpp>
#include <tesseract_environment/environment.h>
#include <tesseract_monitoring/constants.h>
#include <tesseract_monitoring/environment_monitor.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#if __has_include(<tf2_eigen/tf2_eigen.hpp>)
#include <tf2_eigen/tf2_eigen.hpp>
#else
#include <tf2_eigen/tf2_eigen.h>
#endif

// Must differ from the monitored namespace
static const std::string MONITOR_NAMESPACE = "snp_reachability_environment";
// Must match planning_server.cpp
static const std::string MONITORED_NAMESPACE = "snp_environment";
static const std::string SCAN_LINK_NAME = "scan";

static const std::string TF_TIMEOUT_PARAM = "tf_timeout";
static const std::string CHECK_REACHABILITY_SERVICE = "check_reachability";

/** @brief Throws on a non-unit quaternion, which tf2::fromMsg would not normalize */
static Eigen::Isometry3d toIsometry(const geometry_msgs::msg::Pose& pose, const std::string& what)
{
  const auto& q = pose.orientation;
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (std::abs(norm - 1.0) > 1e-3)
    throw std::runtime_error(what + " has a non-unit quaternion (norm " + std::to_string(norm) + ")");

  Eigen::Isometry3d iso;
  tf2::fromMsg(pose, iso);
  return iso;
}

class ReachabilityServer
{
public:
  explicit ReachabilityServer(rclcpp::Node::SharedPtr node)
    : node_(std::move(node))
    , env_(std::make_shared<tesseract_environment::Environment>())
    , checker_(std::make_shared<snp_reachability::ReachabilityChecker>(env_))
    , tf_buffer_(std::make_unique<tf2_ros::Buffer>(node_->get_clock()))
    , tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_))
  {
    node_->declare_parameter<double>(TF_TIMEOUT_PARAM, 0.5);

    // Left uninitialized so the monitor copies it from the SNP server; logs one warning at startup
    monitor_ = std::make_shared<tesseract_monitoring::ROSEnvironmentMonitor>(node_, env_, MONITOR_NAMESPACE);
    monitor_->startMonitoringEnvironment(MONITORED_NAMESPACE);

    timer_ = node_->create_wall_timer(std::chrono::seconds(1), [this]() { checkEnvironment(); });

    server_ = node_->create_service<snp_msgs::srv::CheckReachability>(
        CHECK_REACHABILITY_SERVICE,
        std::bind(&ReachabilityServer::checkReachabilityCallback, this, std::placeholders::_1, std::placeholders::_2));
  }

private:
  /** @brief Returns frame_id if it is an environment link; otherwise transforms poses to the root link via TF */
  std::string resolveWorkingFrame(const std::string& frame_id, tesseract_common::VectorIsometry3d& poses) const
  {
    if (frame_id.empty())
      throw std::runtime_error("poses.header.frame_id is empty");

    if (env_->getLink(frame_id))
      return frame_id;

    const std::string root = env_->getRootLinkName();
    geometry_msgs::msg::TransformStamped tf;
    try
    {
      const double timeout = node_->get_parameter(TF_TIMEOUT_PARAM).as_double();
      tf = tf_buffer_->lookupTransform(root, frame_id, tf2::TimePointZero, tf2::durationFromSec(timeout));
    }
    catch (const tf2::TransformException& ex)
    {
      throw std::runtime_error("Frame '" + frame_id + "' is not in the environment or TF: " + ex.what());
    }

    const Eigen::Isometry3d root_to_frame = tf2::transformToEigen(tf);
    for (Eigen::Isometry3d& pose : poses)
      pose = root_to_frame * pose;

    return root;
  }

  void checkReachabilityCallback(const snp_msgs::srv::CheckReachability::Request::SharedPtr req,
                                 snp_msgs::srv::CheckReachability::Response::SharedPtr res)
  {
    try
    {
      if (!env_->isInitialized())
        throw std::runtime_error("Environment not ready: waiting for '" + MONITORED_NAMESPACE + "'");

      if (req->poses.poses.empty())
        throw std::runtime_error("Request contains no poses");

      tesseract_common::VectorIsometry3d poses;
      poses.reserve(req->poses.poses.size());
      for (std::size_t i = 0; i < req->poses.poses.size(); ++i)
        poses.push_back(toIsometry(req->poses.poses[i], "Pose " + std::to_string(i)));

      const Eigen::Isometry3d tcp_offset = toIsometry(req->tcp_offset, "tcp_offset");
      const std::string working_frame = resolveWorkingFrame(req->poses.header.frame_id, poses);

      const snp_reachability::IKTargets targets =
          checker_->resolveTargets(req->motion_group, req->tcp_frame, working_frame, tcp_offset, poses);

      // TODO: solve IK, check collisions, fill reachabilities and reachable_fraction
      res->joint_names = targets.group->getJointNames();
      res->success = true;
      res->message = "Resolved " + std::to_string(targets.targets.size()) + " target(s) in '" +
                     targets.working_frame + "'; reachability not computed yet";
    }
    catch (const std::exception& ex)
    {
      res->success = false;
      res->message = ex.what();
    }

    RCLCPP_INFO_STREAM(node_->get_logger(), "check_reachability: " << (res->success ? "OK: " : "FAILED: ")
                                                                   << res->message);
  }

  void checkEnvironment()
  {
    if (!env_->isInitialized())
    {
      RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "Waiting for environment from '%s'",
                           MONITORED_NAMESPACE.c_str());
      return;
    }

    // Monitoring syncs environment changes only, not joint states
    if (!state_monitor_started_)
    {
      monitor_->startStateMonitor(tesseract_monitoring::DEFAULT_JOINT_STATES_TOPIC, false);
      state_monitor_started_ = true;
    }

    const int revision = env_->getRevision();
    if (revision == last_revision_)
      return;

    last_revision_ = revision;
    RCLCPP_INFO(node_->get_logger(), "Environment revision %d, scan link %s", revision,
                env_->getLink(SCAN_LINK_NAME) ? "present" : "absent");
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tesseract_environment::Environment> env_;
  std::shared_ptr<snp_reachability::ReachabilityChecker> checker_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tesseract_monitoring::ROSEnvironmentMonitor> monitor_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<snp_msgs::srv::CheckReachability>::SharedPtr server_;
  bool state_monitor_started_{ false };
  int last_revision_{ -1 };
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("snp_reachability");
  ReachabilityServer server(node);
  RCLCPP_INFO(node->get_logger(), "Reachability node started");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
