#include <tesseract_task_composer/core/task_composer_context.h>
#include <tesseract_task_composer/core/task_composer_data_storage.h>
#include <tesseract_task_composer/core/task_composer_task.h>
#include <tesseract_task_composer/core/task_composer_plugin_factory.h>
#include <tesseract_task_composer/core/task_composer_plugin_factory_utils.h>
#include <tesseract_task_composer/core/task_composer_task_plugin_factory.h>

#include <tesseract_command_language/composite_instruction.h>
#include <tesseract_command_language/move_instruction.h>
#include <tesseract_command_language/cartesian_waypoint.h>
#include <tesseract_command_language/state_waypoint.h>
#include <tesseract_command_language/joint_waypoint.h>
#include <tesseract_command_language/utils.h>
#include <tesseract_environment/environment.h>
#include <tesseract_kinematics/core/joint_group.h>

#include <console_bridge/console.h>
#include <tesseract_common/macros.h>
#include <yaml-cpp/yaml.h>
#include <iostream>

static const std::string SYNC_CARTESIAN_WAYPOINTS_TO_SEED_TASK_NAME = "SyncCartesianWaypointsToSeedTask";

const std::string INOUT_PROGRAM_PORT = "program";
const std::string INPUT_ENVIRONMENT_PORT = "environment";

namespace snp_motion_planning
{

/** \brief Sync cartesian waypoints to their seeds
 *
 * Descartes provides a seed joint pose for cartesian waypoints.
 * It can sample different poses, which is mostly used for freedom of rotation around the Z axis.
 * This task will update the cartesian waypoints in a composite instruction to match their seed poses,
 * such that their orientations match. TrajOpt can then follow the updated waypoints.
 */
class SyncCartesianWaypointsToSeedTask : public tesseract_planning::TaskComposerTask
{
public:
  using Ptr = std::shared_ptr<SyncCartesianWaypointsToSeedTask>;
  using ConstPtr = std::shared_ptr<const SyncCartesianWaypointsToSeedTask>;
  using UPtr = std::unique_ptr<SyncCartesianWaypointsToSeedTask>;
  using ConstUPtr = std::unique_ptr<const SyncCartesianWaypointsToSeedTask>;

  static tesseract_planning::TaskComposerNodePorts ports()
  {
    tesseract_planning::TaskComposerNodePorts ports;
    ports.input_required[INOUT_PROGRAM_PORT] = tesseract_planning::TaskComposerNodePorts::SINGLE;
    ports.input_required[INPUT_ENVIRONMENT_PORT] = tesseract_planning::TaskComposerNodePorts::SINGLE;
    ports.output_required[INOUT_PROGRAM_PORT] = tesseract_planning::TaskComposerNodePorts::SINGLE;
    return ports;
  }

  SyncCartesianWaypointsToSeedTask()
    : tesseract_planning::TaskComposerTask(SYNC_CARTESIAN_WAYPOINTS_TO_SEED_TASK_NAME, ports(), true)
  {
  }

  explicit SyncCartesianWaypointsToSeedTask(std::string name, std::string input_program_key,
                                            std::string input_environment_key, std::string output_program_key,
                                            bool is_conditional = true)
    : tesseract_planning::TaskComposerTask(std::move(name), ports(), is_conditional)
  {
    input_keys_.add(INOUT_PROGRAM_PORT, std::move(input_program_key));
    input_keys_.add(INPUT_ENVIRONMENT_PORT, std::move(input_environment_key));
    output_keys_.add(INOUT_PROGRAM_PORT, std::move(output_program_key));
    validatePorts();
  }

  explicit SyncCartesianWaypointsToSeedTask(std::string name, const YAML::Node& config,
                                            const tesseract_planning::TaskComposerPluginFactory& /*plugin_factory*/)
    : tesseract_planning::TaskComposerTask(std::move(name), ports(), config)
  {
    validatePorts();
  }

  ~SyncCartesianWaypointsToSeedTask() override = default;
  SyncCartesianWaypointsToSeedTask(const SyncCartesianWaypointsToSeedTask&) = delete;
  SyncCartesianWaypointsToSeedTask& operator=(const SyncCartesianWaypointsToSeedTask&) = delete;
  SyncCartesianWaypointsToSeedTask(SyncCartesianWaypointsToSeedTask&&) = delete;
  SyncCartesianWaypointsToSeedTask& operator=(SyncCartesianWaypointsToSeedTask&&) = delete;

  bool operator==(const SyncCartesianWaypointsToSeedTask& rhs) const
  {
    return tesseract_planning::TaskComposerTask::operator==(rhs);
  }
  bool operator!=(const SyncCartesianWaypointsToSeedTask& rhs) const
  {
    return !operator==(rhs);
  }

protected:
  friend struct tesseract_common::Serialization;
  friend class boost::serialization::access;

  tesseract_planning::TaskComposerNodeInfo runImpl(tesseract_planning::TaskComposerContext& context,
                                                   OptionalTaskComposerExecutor /*executor*/) const override final
  {
    tesseract_planning::TaskComposerNodeInfo info(*this);
    info.return_value = 0;
    info.status_code = 0;

    if (context.isAborted())
    {
      info.status_message = "Aborted";
      return info;
    }

    // --------------------
    // Check that inputs are valid
    // --------------------
    auto env_poly = getData(*context.data_storage, INPUT_ENVIRONMENT_PORT);
    if (env_poly.getType() != std::type_index(typeid(std::shared_ptr<const tesseract_environment::Environment>)))
    {
      info.color = "red";
      info.status_message = "Input data '" + input_keys_.get(INPUT_ENVIRONMENT_PORT) + "' is not correct type";
      return info;
    }

    auto env = env_poly.as<std::shared_ptr<const tesseract_environment::Environment>>();

    auto input_data_poly = getData(*context.data_storage, INOUT_PROGRAM_PORT);
    if (input_data_poly.getType() != std::type_index(typeid(tesseract_planning::CompositeInstruction)))
    {
      info.color = "red";
      info.status_message = "Input to SyncCartesianWaypointsToSeedTask must be a composite instruction";
      return info;
    }

    auto program = input_data_poly.as<tesseract_planning::CompositeInstruction>();

    // Needed for forward kinematics
    const auto& manip_info = program.getManipulatorInfo();
    auto kin_group = env->getJointGroup(manip_info.manipulator);
    const std::string& tcp_frame = manip_info.tcp_frame;
    const Eigen::Isometry3d tcp_offset = env->findTCPOffset(manip_info);

    Eigen::Isometry3d offset;
    bool first = true;

    for (auto& instruction_ref : program.flatten(tesseract_planning::moveFilter))
    {
      auto& instruction = instruction_ref.get();

      auto& move_inst = instruction.as<tesseract_planning::MoveInstructionPoly>();
      if (!move_inst.getWaypoint().isCartesianWaypoint())
        continue;

      auto& cart_wp = move_inst.getWaypoint().as<tesseract_planning::CartesianWaypointPoly>();
      if (!cart_wp.hasSeed())
        continue;

      // Extract the joint positions from the seed
      Eigen::VectorXd joint_pos = cart_wp.getSeed().position;

      // Compute FK for the seed in the kinematic group's frame
      Eigen::Isometry3d fk_pose = kin_group->calcFwdKin(joint_pos).at(tcp_frame) * tcp_offset;
      if (!manip_info.working_frame.empty())
      {
        // Convert to working frame
        const Eigen::Isometry3d world_to_base = env->getLinkTransform(kin_group->getBaseLinkName());
        const Eigen::Isometry3d world_to_working = env->getLinkTransform(manip_info.working_frame);
        fk_pose = world_to_working.inverse() * world_to_base * fk_pose;
      }

      Eigen::Isometry3d cur_offset = cart_wp.getTransform().inverse() * fk_pose;

      if (first)
      {
        // Snap offset to grid to deal with imprecise IK
        Eigen::AngleAxisd angle_axis = Eigen::AngleAxisd(cur_offset.linear());
        angle_axis.axis() = angle_axis.axis().array().round();
        double scale = M_PI / 32;
        angle_axis.angle() = round(angle_axis.angle() / scale) * scale;

        {
          std::stringstream ss;
          ss << "Waypoint sync applying rotation offset " << angle_axis.axis().transpose() << " / "
             << angle_axis.angle();
          CONSOLE_BRIDGE_logDebug(ss.str().c_str());
        }

        // Only apply rotation
        offset = Eigen::Isometry3d(angle_axis);
        first = false;
      }

      if (displacement(cur_offset.inverse() * offset) > 0.01)
      {
        CONSOLE_BRIDGE_logInform(("Configuration change during motion (displacement " +
                                  std::to_string(displacement(cur_offset.inverse() * offset)) + ")")
                                     .c_str());
        info.color = "red";
        info.status_message = "Configuration change during motion";
        return info;
      }

      // Update cartesian waypoint
      cart_wp.setTransform(cart_wp.getTransform() * offset);
    }

    setData(*context.data_storage, INOUT_PROGRAM_PORT, program);

    info.status_code = 1;
    info.return_value = 1;
    info.status_message = "Synced CartesianWaypoint transforms to seed poses";
    return info;
  }

  double displacement(const Eigen::Isometry3d& pose) const
  {
    double linear_displacement = pose.translation().norm();
    double angular_displacement = Eigen::AngleAxisd(pose.linear()).angle();
    return std::max(linear_displacement, angular_displacement);
  }

  template <class Archive>
  void serialize(Archive& ar, const unsigned int /*version*/)
  {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(tesseract_planning::TaskComposerTask);
  }
};

using SyncCartesianWaypointsToSeedTaskFactory =
    tesseract_planning::TaskComposerTaskFactory<SyncCartesianWaypointsToSeedTask>;

}  // namespace snp_motion_planning

#include <tesseract_common/serialization.h>
TESSERACT_SERIALIZE_ARCHIVES_INSTANTIATE(snp_motion_planning::SyncCartesianWaypointsToSeedTask)
BOOST_CLASS_EXPORT_IMPLEMENT(snp_motion_planning::SyncCartesianWaypointsToSeedTask)

TESSERACT_ADD_TASK_COMPOSER_NODE_PLUGIN(snp_motion_planning::SyncCartesianWaypointsToSeedTaskFactory,
                                        SyncCartesianWaypointsToSeedTaskFactory)
