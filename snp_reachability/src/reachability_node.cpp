#include <rclcpp/rclcpp.hpp>
#include <tesseract_environment/environment.h>
#include <tesseract_monitoring/constants.h>
#include <tesseract_monitoring/environment_monitor.h>

// Name of this node's own monitor; must differ from the one it follows
static const std::string MONITOR_NAMESPACE = "snp_reachability_environment";
// Namespace of the SNP planning server's monitor (TESSERACT_MONITOR_NAMESPACE in planning_server.cpp)
static const std::string MONITORED_NAMESPACE = "snp_environment";
// Name of the scan link added by the SNP planning server (SCAN_LINK_NAME in planning_server.cpp)
static const std::string SCAN_LINK_NAME = "scan";

class ReachabilityServer
{
public:
  explicit ReachabilityServer(rclcpp::Node::SharedPtr node)
    : node_(std::move(node)), env_(std::make_shared<tesseract_environment::Environment>())
  {
    // The environment is left uninitialized on purpose: the monitor initializes it from the SNP server's
    // command history, so it always matches the server. Expect one "did not initialize" warning at startup.
    monitor_ = std::make_shared<tesseract_monitoring::ROSEnvironmentMonitor>(node_, env_, MONITOR_NAMESPACE);
    monitor_->startMonitoringEnvironment(MONITORED_NAMESPACE);

    timer_ = node_->create_wall_timer(std::chrono::seconds(1), [this]() { checkEnvironment(); });
  }

private:
  void checkEnvironment()
  {
    if (!env_->isInitialized())
    {
      RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "Waiting for environment from '%s'",
                           MONITORED_NAMESPACE.c_str());
      return;
    }

    // Joint positions are not synced by startMonitoringEnvironment; subscribe to /joint_states once the
    // environment exists
    if (!state_monitor_started_)
    {
      monitor_->startStateMonitor(tesseract_monitoring::DEFAULT_JOINT_STATES_TOPIC, false);
      state_monitor_started_ = true;
    }

    // Log only when the environment changes
    const int revision = env_->getRevision();
    if (revision == last_revision_)
      return;

    last_revision_ = revision;
    RCLCPP_INFO(node_->get_logger(), "Environment revision %d, scan link %s", revision,
                env_->getLink(SCAN_LINK_NAME) ? "present" : "absent");
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tesseract_environment::Environment> env_;
  std::shared_ptr<tesseract_monitoring::ROSEnvironmentMonitor> monitor_;
  rclcpp::TimerBase::SharedPtr timer_;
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
