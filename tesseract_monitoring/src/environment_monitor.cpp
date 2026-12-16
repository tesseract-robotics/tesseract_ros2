/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2011, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Author: Ioan Sucan */

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <boost/algorithm/string.hpp>
#include <algorithm>
#include <optional>
#include <utility>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#ifdef BOOST_BIND_NO_PLACEHOLDERS
BOOST_BIND_NO_PLACEHOLDERS
#endif

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/types.h>

#include <tesseract/scene_graph/graph.h>

#include <tesseract/environment/environment.h>
#include <tesseract/environment/events.h>
#include <tesseract/state_solver/state_solver.h>
#include <tesseract/environment/command.h>
#include <tesseract/environment/commands.h>

#include <chrono>
#include <future>
#include <tesseract_monitoring/environment_monitor.h>
#include <tesseract_rosutils/internal_node.h>
#include <tesseract_rosutils/utils.h>

namespace tesseract_monitoring
{
namespace
{
/** @brief Check if two sets of joint transforms are exactly equal */
bool isIdentical(const tesseract::common::JointIdTransformMap& lhs, const tesseract::common::JointIdTransformMap& rhs)
{
  return lhs.size() == rhs.size() && std::all_of(lhs.begin(), lhs.end(), [&rhs](const auto& joint) {
           auto it = rhs.find(joint.first);
           return it != rhs.end() && it->second.matrix() == joint.second.matrix();
         });
}
}  // namespace

ROSEnvironmentMonitor::ROSEnvironmentMonitor(const rclcpp::Node::SharedPtr& node,
                                             std::string robot_description,
                                             std::string monitor_namespace)
  : ROSEnvironmentMonitor(node->get_node_base_interface(),
                          node->get_node_parameters_interface(),
                          std::move(robot_description),
                          std::move(monitor_namespace))
{
}

ROSEnvironmentMonitor::ROSEnvironmentMonitor(
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr& node_base_interface,
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr& node_parameters_interface,
    std::string robot_description,
    std::string monitor_namespace)
  : EnvironmentMonitor(std::move(monitor_namespace))
  , internal_node_(tesseract_rosutils::createInternalNode("ROSEnvironmentMonitor_internal",
                                                          node_base_interface->get_fully_qualified_name()))
  , robot_description_(std::move(robot_description))
  , cb_group_(internal_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive))
  , logger_{ internal_node_->get_logger().get_child(monitor_namespace_ + "_monitor") }
{
  // Initial setup
  rclcpp::Parameter urdf_xml;
  rclcpp::Parameter srdf_xml;
  if (!node_parameters_interface->get_parameter(robot_description_, urdf_xml))
  {
    RCLCPP_ERROR(logger_, "Failed to find parameter: %s", robot_description_.c_str());
    return;
  }
  if (!node_parameters_interface->get_parameter(robot_description_ + "_semantic", srdf_xml))
  {
    RCLCPP_ERROR(logger_, "Failed to find parameter: %s", (robot_description_ + "_semantic").c_str());
    return;
  }

  env_ = std::make_shared<tesseract::environment::Environment>();
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  if (!env_->init(urdf_xml.as_string(), srdf_xml.as_string(), locator))
    return;

  if (!initialize())
  {
    RCLCPP_WARN(logger_, "EnvironmentMonitor failed to initialize from URDF and SRDF");
  }

  internal_node_spinner_ = std::make_unique<tesseract_rosutils::NodeSpinner>(internal_node_);
}

ROSEnvironmentMonitor::ROSEnvironmentMonitor(const rclcpp::Node::SharedPtr& node,
                                             std::shared_ptr<tesseract::environment::Environment> env,
                                             std::string monitor_namespace)
  : ROSEnvironmentMonitor(node->get_node_base_interface(), std::move(env), std::move(monitor_namespace))
{
}

ROSEnvironmentMonitor::ROSEnvironmentMonitor(
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr& node_base_interface,
    std::shared_ptr<tesseract::environment::Environment> env,
    std::string monitor_namespace)
  : EnvironmentMonitor(std::move(env), std::move(monitor_namespace))
  , internal_node_(tesseract_rosutils::createInternalNode("ROSEnvironmentMonitor_internal",
                                                          node_base_interface->get_fully_qualified_name()))
  , cb_group_(internal_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive))
  , logger_{ internal_node_->get_logger().get_child(monitor_namespace_ + "_monitor") }
{
  if (!initialize())
  {
    RCLCPP_WARN(logger_, "ENV passed to ros env monitor did not initialize");
  }
  internal_node_spinner_ = std::make_unique<tesseract_rosutils::NodeSpinner>(internal_node_);
}

ROSEnvironmentMonitor::~ROSEnvironmentMonitor()
{
  stopPublishingEnvironment();
  stopStateMonitor();

  // Wait for running callbacks, before releasing what they use
  shutdown();

  current_state_monitor_.reset();
  if (env_ != nullptr)  // Not created if the robot description parameter is missing
    env_->removeEventCallback(std::hash<ROSEnvironmentMonitor*>()(this));
  env_ = nullptr;
}

const std::string& ROSEnvironmentMonitor::getURDFDescription() const { return robot_description_; }

bool ROSEnvironmentMonitor::waitForConnection(std::chrono::duration<double> duration) const
{
  const rclcpp::Time start_time = rclcpp::Clock().now();
  rclcpp::Duration wall_timeout(0, 0);
  if (std::chrono::duration_cast<std::chrono::seconds>(duration).count() == 0)
    wall_timeout = rclcpp::Duration(-1, 0);
  else
    wall_timeout = rclcpp::Duration(duration);

  bool is_connected{ false };
  while (rclcpp::ok())
  {
    is_connected = env_->isInitialized();
    if (is_connected)
      return true;

    if (wall_timeout >= rclcpp::Duration(0, 0))
    {
      const rclcpp::Time current_time = rclcpp::Clock().now();
      if ((current_time - start_time) >= wall_timeout)
        return false;
    }

    rclcpp::Rate(50).sleep();
  }

  return false;
}

void ROSEnvironmentMonitor::shutdown()
{
  // This drops requests in flight, otherwise stopping the spinner waits for the responses
  if (monitored_environment_subscriber_)
    stopMonitoringEnvironment();

  // Wait for running callbacks, before releasing what they use. The spinner is only created at the end of the
  // constructor, so it is null if construction bailed out early (e.g. the robot description parameter was missing, or
  // env_->init() failed because a package:// mesh could not be resolved).
  if (internal_node_spinner_)
    internal_node_spinner_->stop();

  modify_environment_service_.reset();
  get_environment_changes_service_.reset();
  get_environment_information_service_.reset();
  save_scene_graph_service_.reset();
}

bool ROSEnvironmentMonitor::initialize()
{
  if (monitor_namespace_.empty())
  {
    throw std::runtime_error("The monitor namespace cannot be empty!");
  }

  if (!env_->isInitialized())
  {
    RCLCPP_WARN(logger_, "Failed to initialize environment monitor, the tesseract is uninitialized!");
    return false;
  }

  last_update_time_ = last_robot_motion_time_ = internal_node_->now();
  last_robot_state_update_wall_time_ = rclcpp::Clock().now();

  state_update_pending_ = false;
  setStateUpdateFrequency(10);

  const auto& _ph1 = std::placeholders::_1;
  const auto& _ph2 = std::placeholders::_2;

  env_->addEventCallback(std::hash<ROSEnvironmentMonitor*>()(this),
                         std::bind(&ROSEnvironmentMonitor::sceneStateChangedCallback, this, _ph1));  // NOLINT

  // Shutdown current services
  modify_environment_service_.reset();
  get_environment_changes_service_.reset();
  get_environment_information_service_.reset();
  save_scene_graph_service_.reset();

  // Create new service
  std::string modify_environment_service = R"(/)" + monitor_namespace_ + DEFAULT_MODIFY_ENVIRONMENT_SERVICE;
  std::string get_environment_changes_service = R"(/)" + monitor_namespace_ + DEFAULT_GET_ENVIRONMENT_CHANGES_SERVICE;
  std::string get_environment_information_service =
      R"(/)" + monitor_namespace_ + DEFAULT_GET_ENVIRONMENT_INFORMATION_SERVICE;
  std::string save_scene_graph_service = R"(/)" + monitor_namespace_ + DEFAULT_SAVE_SCENE_GRAPH_SERVICE;

  modify_environment_service_ = internal_node_->create_service<tesseract_msgs::srv::ModifyEnvironment>(
      modify_environment_service,
      std::bind(&ROSEnvironmentMonitor::modifyEnvironmentCallback, this, _ph1, _ph2),  // NOLINT
#if RCLCPP_VERSION_GTE(28, 0, 0)
      rclcpp::ServicesQoS(),
#else
      rmw_qos_profile_services_default,
#endif
      cb_group_);

  get_environment_changes_service_ = internal_node_->create_service<tesseract_msgs::srv::GetEnvironmentChanges>(
      get_environment_changes_service,
      std::bind(&ROSEnvironmentMonitor::getEnvironmentChangesCallback, this, _ph1, _ph2),  // NOLINT
#if RCLCPP_VERSION_GTE(28, 0, 0)
      rclcpp::ServicesQoS(),
#else
      rmw_qos_profile_services_default,
#endif
      cb_group_);

  get_environment_information_service_ = internal_node_->create_service<tesseract_msgs::srv::GetEnvironmentInformation>(
      get_environment_information_service,
      std::bind(&ROSEnvironmentMonitor::getEnvironmentInformationCallback, this, _ph1, _ph2),  // NOLINT
#if RCLCPP_VERSION_GTE(28, 0, 0)
      rclcpp::ServicesQoS(),
#else
      rmw_qos_profile_services_default,
#endif
      cb_group_);

  save_scene_graph_service_ = internal_node_->create_service<tesseract_msgs::srv::SaveSceneGraph>(
      save_scene_graph_service,
      std::bind(&ROSEnvironmentMonitor::saveSceneGraphCallback, this, _ph1, _ph2),  // NOLINT
#if RCLCPP_VERSION_GTE(28, 0, 0)
      rclcpp::ServicesQoS(),
#else
      rmw_qos_profile_services_default,
#endif
      cb_group_);

  return true;
}

void ROSEnvironmentMonitor::sceneStateChangedCallback(const tesseract::environment::Event& event)
{
  if (!monitored_environment_subscriber_ && !current_state_monitor_ &&
      (typeid(event) == typeid(tesseract::environment::SceneStateChangedEvent)))
  {
    last_update_time_ = last_robot_motion_time_ = internal_node_->now();
  }
}

void ROSEnvironmentMonitor::stopPublishingEnvironment()
{
  if (publish_environment_)
  {
    std::unique_ptr<std::thread> copy;
    copy.swap(publish_environment_);
    copy->join();
    stopPublishingEnvironment();
    environment_publisher_.reset();
    RCLCPP_INFO(logger_, "Stopped publishing maintained environment.");
  }
}

void ROSEnvironmentMonitor::startPublishingEnvironment() { startPublishingEnvironment(false); }

void ROSEnvironmentMonitor::startPublishingEnvironment(bool publish_tf)
{
  publish_tf_ = publish_tf;

  if (publish_environment_)
  {
    RCLCPP_ERROR(logger_, "Environment publishing thread already exists!");
    return;
  }
  if (!env_->isInitialized())
  {
    RCLCPP_ERROR(logger_, "Tesseract environment not initialized, can't publish environment!");
    return;
  }

  if (publish_tf_)
  {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(internal_node_);
    static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(internal_node_);
  }
  std::string environment_topic = R"(/)" + monitor_namespace_ + DEFAULT_PUBLISH_ENVIRONMENT_TOPIC;
  environment_publisher_ =
      internal_node_->create_publisher<tesseract_msgs::msg::EnvironmentState>(environment_topic, rclcpp::QoS(100));
  RCLCPP_INFO(logger_, "Publishing maintained environment on '%s'", environment_topic.c_str());
  publish_environment_ = std::make_unique<std::thread>([this]() { environmentPublishingThread(); });
}

double ROSEnvironmentMonitor::getEnvironmentPublishingFrequency() const { return publish_environment_frequency_; }

void ROSEnvironmentMonitor::environmentPublishingThread()
{
  RCLCPP_INFO(logger_, "Starting environment state publishing thread.");

  // publish the full planning scene
  tesseract_msgs::msg::EnvironmentState start_msg;
  tesseract_rosutils::toMsg(start_msg, *(env_));

  environment_publisher_->publish(start_msg);
  rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.5)));
  environment_publisher_->publish(start_msg);

  RCLCPP_INFO(logger_, "Published the Tesseract Environment State for: '%s'", start_msg.id.c_str());

  // The time at which the robot was last known to be in the state of the environment
  rclcpp::Time robot_state_time = last_robot_motion_time_;
  rclcpp::Time previous_robot_motion_time = last_robot_motion_time_;

  // The environment revision and floating joint values for which the static transforms were last published
  std::optional<int> static_tf_revision;
  tesseract::common::JointIdTransformMap static_tf_floating_joints;

  do  // NOLINT(cppcoreguidelines-avoid-do-while)
  {
    rclcpp::Rate rate(publish_environment_frequency_);

    tesseract_msgs::msg::EnvironmentState msg;
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    std::vector<geometry_msgs::msg::TransformStamped> static_transforms;

    {
      std::scoped_lock robot_state_lock(robot_state_mutex_);

      // Get the latest joint state before locking the environment, because the state monitor locks in that order
      std::optional<std::pair<tesseract::scene_graph::SceneState, rclcpp::Time>> latest;
      if (publish_tf_ && current_state_monitor_)
        latest = current_state_monitor_->getCurrentStateAndTime();

      auto lock_read = env_->lockRead();

      tesseract_rosutils::toMsg(msg, *env_);
      // Also publish timestamp of this robot_state
      msg.joint_state.header.stamp = last_robot_motion_time_;

      if (publish_tf_)
      {
        const tesseract::scene_graph::SceneState env_state = env_->getState();

        // Compare nanoseconds, because comparing times of different clock types throws
        if (last_robot_motion_time_.nanoseconds() != previous_robot_motion_time.nanoseconds())
          robot_state_time = previous_robot_motion_time = last_robot_motion_time_;

        // While the robot stands still only the time of the joint states advances. Only use that time if the
        // environment is in that state, as joint states are applied to the environment at a limited rate.
        if (latest && latest->second.nanoseconds() > 0 && latest->first.joints == env_state.joints)
          robot_state_time = latest->second;

        tesseract_rosutils::toTransformMsgs(env_, robot_state_time, transforms, static_transforms);

        // Static transforms are latched, so only publish them on change. This includes floating joints, which can move
        // without changing the revision.
        if (static_tf_revision == env_->getRevision() &&
            isIdentical(static_tf_floating_joints, env_state.floating_joints))
        {
          static_transforms.clear();
        }
        else
        {
          static_tf_revision = env_->getRevision();
          static_tf_floating_joints = env_state.floating_joints;
        }
      }
    }

    environment_publisher_->publish(msg);

    // Publish transforms using the broadcasters
    if (!transforms.empty())
    {
      tf_broadcaster_->sendTransform(transforms);
    }
    if (!static_transforms.empty())
    {
      static_tf_broadcaster_->sendTransform(static_transforms);
    }

    rate.sleep();

  } while (publish_environment_);

  RCLCPP_INFO(logger_, "Stopped environment state publishing thread.");
}

void ROSEnvironmentMonitor::stopMonitoringEnvironment()
{
  monitored_environment_subscriber_.reset();
  {
    // A callback may be waiting for a response, which wakes up when its request is dropped
    std::scoped_lock lock(monitored_environment_mutex_);
    if (get_monitored_environment_changes_client_)
      get_monitored_environment_changes_client_->prune_pending_requests();
    if (modify_monitored_environment_client_)
      modify_monitored_environment_client_->prune_pending_requests();
    if (get_monitored_environment_information_client_)
      get_monitored_environment_information_client_->prune_pending_requests();
    get_monitored_environment_changes_client_.reset();
    modify_monitored_environment_client_.reset();
    get_monitored_environment_information_client_.reset();
  }
  RCLCPP_INFO(logger_, "Stopped monitoring environment.");
}

const CurrentStateMonitor& ROSEnvironmentMonitor::getStateMonitor() const { return *current_state_monitor_; }

CurrentStateMonitor& ROSEnvironmentMonitor::getStateMonitor() { return *current_state_monitor_; }

void ROSEnvironmentMonitor::startMonitoringEnvironment(const std::string& monitored_namespace,
                                                       tesseract::environment::MonitoredEnvironmentMode mode)
{
  mode_ = mode;
  std::string monitored_environment_topic = R"(/)" + monitored_namespace + DEFAULT_PUBLISH_ENVIRONMENT_TOPIC;
  std::string monitored_environment_changes_service =
      R"(/)" + monitored_namespace + DEFAULT_GET_ENVIRONMENT_CHANGES_SERVICE;
  std::string monitored_environment_modify_service = R"(/)" + monitored_namespace + DEFAULT_MODIFY_ENVIRONMENT_SERVICE;
  std::string monitored_environment_information_service =
      R"(/)" + monitored_namespace + DEFAULT_GET_ENVIRONMENT_INFORMATION_SERVICE;

  stopMonitoringEnvironment();

  {
    std::scoped_lock lock(monitored_environment_mutex_);
    get_monitored_environment_changes_client_ =
        internal_node_->create_client<tesseract_msgs::srv::GetEnvironmentChanges>(monitored_environment_changes_service,
#if RCLCPP_VERSION_GTE(28, 0, 0)
                                                                                  rclcpp::ServicesQoS(),
#else
                                                                                  rmw_qos_profile_services_default,
#endif
                                                                                  cb_group_);
    modify_monitored_environment_client_ =
        internal_node_->create_client<tesseract_msgs::srv::ModifyEnvironment>(monitored_environment_modify_service,
#if RCLCPP_VERSION_GTE(28, 0, 0)
                                                                              rclcpp::ServicesQoS(),
#else
                                                                              rmw_qos_profile_services_default,
#endif
                                                                              cb_group_);
    get_monitored_environment_information_client_ =
        internal_node_->create_client<tesseract_msgs::srv::GetEnvironmentInformation>(
            monitored_environment_information_service,
#if RCLCPP_VERSION_GTE(28, 0, 0)
            rclcpp::ServicesQoS(),
#else
            rmw_qos_profile_services_default,
#endif
            cb_group_);
  }

  monitored_environment_subscriber_ = internal_node_->create_subscription<tesseract_msgs::msg::EnvironmentState>(
      monitored_environment_topic,
      rclcpp::ParameterEventsQoS(),
      [this](const tesseract_msgs::msg::EnvironmentState::ConstSharedPtr& env_msg) {
        try
        {
          newEnvironmentStateCallback(env_msg);
        }
        catch (const rclcpp::exceptions::RCLErrorBase&)
        {
          // ROS may be shut down during this callback, after which creating the services and the timer throws
          if (internal_node_->get_node_base_interface()->get_context()->is_valid())
            throw;
        }
      });

  RCLCPP_INFO(logger_, "Monitoring external environment on '%s'", monitored_environment_topic.c_str());
}

double ROSEnvironmentMonitor::getStateUpdateFrequency() const
{
  if (dt_state_update_.nanoseconds() > 0)
    return 1.0 / dt_state_update_.seconds();

  return 0.0;
}

/**
 * Bounded wait for the monitored-environment service calls below.
 *
 * These fetches used to block with future.wait(): if the monitored process
 * exits while a response is in flight (routine for a planner that runs one
 * plan and exits -- a full environment with SDF collision links is a
 * 100MB+ response taking tens of seconds), the future NEVER resolves and the
 * monitor's executor thread parks forever -- no error, no further syncs, the
 * displayed environment silently frozen. A generous timeout + pending-request
 * prune converts that hang into a logged retry on the next state message.
 */
static constexpr std::chrono::seconds MONITORED_ENV_SERVICE_TIMEOUT{ 60 };

template <typename ServiceT>
typename ServiceT::Response::SharedPtr
ROSEnvironmentMonitor::callMonitoredEnvironment(const typename rclcpp::Client<ServiceT>::SharedPtr& client,
                                                typename ServiceT::Request::SharedPtr request,
                                                const std::string& description)
{
  typename rclcpp::Client<ServiceT>::SharedPtr client_copy;

  // Send the request under the lock, so that stopMonitoringEnvironment either prevents it or drops it
  std::unique_lock lock(monitored_environment_mutex_);
  client_copy = client;
  if (client_copy == nullptr)
    return nullptr;

  // A request that is sent before the service is discovered gets lost. The next state message tries again.
  if (!client_copy->service_is_ready())
    return nullptr;

  auto future = client_copy->async_send_request(std::move(request));
  lock.unlock();

  if (future.wait_for(MONITORED_ENV_SERVICE_TIMEOUT) != std::future_status::ready)
  {
    client_copy->remove_pending_request(future);
    RCLCPP_ERROR(logger_,
                 "newEnvironmentStateCallback: Timed out waiting for monitored environment %s; will retry on the next "
                 "state message.",
                 description.c_str());
    return nullptr;
  }

  try
  {
    return future.get();
  }
  catch (const std::future_error& e)
  {
    // stopMonitoringEnvironment dropped the request
    if (e.code() != std::future_errc::broken_promise)
      throw;
    return nullptr;
  }
}

void ROSEnvironmentMonitor::newEnvironmentStateCallback(
    const tesseract_msgs::msg::EnvironmentState::ConstSharedPtr env_msg)  // NOLINT
{
  last_update_time_ = internal_node_->now();

  if (!env_->isInitialized())
  {
    auto get_env_info_req = std::make_shared<tesseract_msgs::srv::GetEnvironmentInformation::Request>();
    get_env_info_req->flags = tesseract_msgs::srv::GetEnvironmentInformation::Request::COMMAND_HISTORY |
                              tesseract_msgs::srv::GetEnvironmentInformation::Request::KINEMATICS_INFORMATION;

    auto gei_res = callMonitoredEnvironment<tesseract_msgs::srv::GetEnvironmentInformation>(
        get_monitored_environment_information_client_, get_env_info_req, "information");
    if (gei_res == nullptr)
      return;
    if (!gei_res->success)
    {
      RCLCPP_ERROR_STREAM(logger_, "newEnvironmentStateCallback: Failed to get monitor environment information!");
      return;
    }

    tesseract::environment::Commands commands;
    try
    {
      commands = tesseract_rosutils::fromMsg(gei_res->command_history);
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(logger_, "newEnvironmentStateCallback: Failed to convert command history message, %s!", e.what());
      return;
    }

    if (!env_->init(commands))
    {
      RCLCPP_ERROR_STREAM(logger_, "newEnvironmentStateCallback: Failed to initialize environment!");
      return;
    }

    if (!initialize())
    {
      RCLCPP_WARN(logger_, "newEnvironmentStateCallback: EnvironmentMonitor Failed to initialize!");
    }
  }
  else
  {
    // If the monitored environment has changed then request the changes and apply
    if (static_cast<int>(env_msg->revision) > env_->getRevision())
    {
      auto get_env_changes_req = std::make_shared<tesseract_msgs::srv::GetEnvironmentChanges::Request>();
      get_env_changes_req->revision = static_cast<unsigned long>(env_->getRevision());

      auto gec_res = callMonitoredEnvironment<tesseract_msgs::srv::GetEnvironmentChanges>(
          get_monitored_environment_changes_client_, get_env_changes_req, "changes");
      if (gec_res == nullptr)
        return;
      if (gec_res->success)
      {
        if (!tesseract_rosutils::processMsg(*env_, gec_res->commands))
        {
          RCLCPP_ERROR_STREAM(logger_, "newEnvironmentStateCallback: Failed to apply monitored environments changes.");
        }
      }
      else
      {
        RCLCPP_ERROR_STREAM(logger_, "newEnvironmentStateCallback: Failed to get monitored environments changes.");
      }
    }
    else if (static_cast<int>(env_msg->revision) < env_->getRevision())
    {
      if (mode_ == tesseract::environment::MonitoredEnvironmentMode::DEFAULT)
      {
        // If the monitored environment has a lower revision it is reset and additional changes are requested and
        // applied.
        if (env_->reset())
        {
          if (static_cast<int>(env_msg->revision) > env_->getRevision())
          {
            auto get_env_changes_req = std::make_shared<tesseract_msgs::srv::GetEnvironmentChanges::Request>();
            get_env_changes_req->revision = static_cast<unsigned long>(env_->getRevision());

            auto gec_res = callMonitoredEnvironment<tesseract_msgs::srv::GetEnvironmentChanges>(
                get_monitored_environment_changes_client_, get_env_changes_req, "changes");
            if (gec_res == nullptr)
              return;
            if (gec_res->success)
            {
              if (!tesseract_rosutils::processMsg(*env_, gec_res->commands))
              {
                RCLCPP_ERROR_STREAM(logger_,
                                    "newEnvironmentStateCallback: Failed to apply monitored environments "
                                    "changes.");
              }
            }
            else
            {
              RCLCPP_ERROR_STREAM(logger_,
                                  "newEnvironmentStateCallback: Failed to get monitored environments changes.");
            }
          }
        }
        else
        {
          RCLCPP_ERROR_STREAM(logger_, "newEnvironmentStateCallback: Failed to reset the tesseract object!");
        }
      }
      else if (mode_ == tesseract::environment::MonitoredEnvironmentMode::SYNCHRONIZED)
      {
        // If this has been modified it will push the changes to the monitored environment to keep them in sync
        auto modify_env_req = std::make_shared<tesseract_msgs::srv::ModifyEnvironment::Request>();
        modify_env_req->id = env_->getName();
        modify_env_req->revision = env_msg->revision;
        if (tesseract_rosutils::toMsg(modify_env_req->commands, env_->getCommandHistory(), env_msg->revision))
        {
          auto me_res = callMonitoredEnvironment<tesseract_msgs::srv::ModifyEnvironment>(
              modify_monitored_environment_client_, modify_env_req, "modify");
          if (me_res == nullptr)
            return;
          if (!me_res->success)
          {
            RCLCPP_ERROR_STREAM(logger_, "newEnvironmentStateCallback: Failed to update monitored environment!");
          }
        }
        else
        {
          RCLCPP_ERROR_STREAM(logger_,
                              "newEnvironmentStateCallback: Failed to convert latest changes to message and "
                              "update "
                              "monitored environment!");
        }
      }
      else
      {
        RCLCPP_ERROR_STREAM(logger_, "newEnvironmentStateCallback: Unsupported MonitoredEnvironmentMode!");
      }
    }
  }

  if (!tesseract_rosutils::isMsgEmpty(env_msg->joint_state) ||
      !tesseract_rosutils::isMsgEmpty(env_msg->floating_joint_states))
  {
    if (last_robot_motion_time_ != env_msg->joint_state.header.stamp)
    {
      tesseract_rosutils::processMsg(*env_, env_msg->joint_state, env_msg->floating_joint_states);
      last_robot_motion_time_ = env_msg->joint_state.header.stamp;
    }
  }

  RCLCPP_DEBUG_STREAM(logger_,
                      "environment update " << fmod(last_update_time_.seconds(), 10.)
                                            << " robot stamp: " << fmod(last_robot_motion_time_.seconds(), 10.));
}

bool ROSEnvironmentMonitor::applyEnvironmentCommandsMessage(
    const std::string& id,
    int revision,
    const std::vector<tesseract_msgs::msg::EnvironmentCommand>& commands)
{
  if (!env_ || id != env_->getName() || revision != env_->getRevision())
    return false;

  bool result = true;

  // Update joint state is not a tracked command so need to filter them out.
  std::vector<tesseract_msgs::msg::EnvironmentCommand> filtered_commands;
  std::vector<tesseract_msgs::msg::EnvironmentCommand> update_joint_state_commands;
  for (const auto& cmd : commands)
  {
    if (cmd.command == tesseract_msgs::msg::EnvironmentCommand::UPDATE_JOINT_STATE)
      update_joint_state_commands.push_back(cmd);
    else
      filtered_commands.push_back(cmd);
  }

  if (!filtered_commands.empty())
    result = tesseract_rosutils::processMsg(*env_, filtered_commands);

  if (result)
  {
    for (const auto& cmd : update_joint_state_commands)
    {
      if (tesseract_rosutils::processMsg(*env_, cmd.joint_state, cmd.floating_joint_states))
      {
        last_robot_motion_time_ = internal_node_->now();
      }
      else
      {
        RCLCPP_ERROR(logger_, "Failed to apply UPDATE_JOINT_STATE command!");
        result = false;
      }
    }
  }

  return result;
}

void ROSEnvironmentMonitor::saveSceneGraphCallback(
    tesseract_msgs::srv::SaveSceneGraph::Request::SharedPtr req,   // NOLINT
    tesseract_msgs::srv::SaveSceneGraph::Response::SharedPtr res)  // NOLINT
{
  res->success = false;
  if (env_ != nullptr)
  {
    auto lock = env_->lockRead();
    res->success = true;
    env_->getSceneGraph()->saveDOT(req->filepath);
    res->id = env_->getName();
    res->revision = static_cast<unsigned long>(env_->getRevision());
  }
}

bool ROSEnvironmentMonitor::waitForCurrentState(std::chrono::duration<double> duration)
{
  if (std::chrono::duration_cast<std::chrono::seconds>(duration).count() == 0)
    return false;

  rclcpp::Time t = internal_node_->now();
  rclcpp::Time start = rclcpp::Clock().now();
  auto timeout = rclcpp::Duration::from_seconds(duration.count());

  RCLCPP_DEBUG(logger_, "sync robot state to: %.3fs", fmod(duration.count(), 10.));

  if (current_state_monitor_)
  {
    // Wait for next robot update in state monitor. Those updates are only
    // passed to PSM when robot actually moved!
    enforce_next_state_update_ = true;  // enforce potential updates to be directly applied
    bool success = current_state_monitor_->waitForCurrentState(t, duration.count());
    enforce_next_state_update_ = false;  // back to normal throttling behavior,
                                         // not applying incoming updates
                                         // immediately

    /* If the robot doesn't move, we will never receive an update from CSM in
       planning scene.
       As we ensured that an update, if it is triggered by CSM, is directly
       passed to the scene,
       we can early return true here (if we successfully received a CSM update).
       Otherwise return false. */
    if (success)
      return true;

    RCLCPP_WARN(logger_, "Failed to fetch current robot state.");
    return false;
  }

  // Sometimes there is no state monitor. In this case state updates are
  // received as part of scene updates only.
  // However, scene updates are only published if the robot actually moves.
  // Hence we need a timeout!
  // As publishing planning scene updates is throttled (2Hz by default), a 1s
  // timeout is a suitable default.
  rclcpp::Time prev_robot_motion_time = last_robot_motion_time_;
  while (last_robot_motion_time_ < t &&  // Wait until the state update actually reaches the scene.
         timeout > rclcpp::Duration(0, 0))
  {
    RCLCPP_DEBUG_STREAM(logger_, "last robot motion: " << (t - last_robot_motion_time_).seconds() << " ago");
    timeout = timeout - (rclcpp::Clock().now() - start);  // compute remaining wait_time
  }
  bool success = last_robot_motion_time_ >= t;
  // suppress warning if we received an update at all
  if (!success && prev_robot_motion_time != last_robot_motion_time_)
    RCLCPP_WARN(
        logger_, "Maybe failed to update robot state, time diff: %.3fs", (start - last_robot_motion_time_).seconds());

  RCLCPP_DEBUG_STREAM(logger_,
                      "sync done: robot motion: " << (t - last_robot_motion_time_).seconds()
                                                  << " scene update: " << (t - last_update_time_).seconds());
  return success;
}

void ROSEnvironmentMonitor::startStateMonitor(const std::string& joint_states_topic, bool /*publish_tf*/)
{
  stopStateMonitor();
  if (env_)
  {
    if (!current_state_monitor_)
    {
      std::scoped_lock lock(robot_state_mutex_);
      current_state_monitor_ = std::make_unique<CurrentStateMonitor>(env_, internal_node_);

      // Only once, because the state monitor may be calling its update callbacks when it is started again
      current_state_monitor_->addUpdateCallback(
          std::bind(&ROSEnvironmentMonitor::onJointStateUpdate, this, std::placeholders::_1));  // NOLINT
    }
    current_state_monitor_->startStateMonitor(joint_states_topic);

    {
      std::scoped_lock lock(state_pending_mutex_);
      if (dt_state_update_.nanoseconds() > 0)
        publish_ = true;
    }

    // Was cancelled by stopStateMonitor, without it a pending state update is only applied when the robot moves again
    if (publish_ && state_update_timer_)
      state_update_timer_->reset();
  }
  else
  {
    RCLCPP_ERROR(logger_, "Cannot monitor robot state because planning scene is not configured");
  }
}

void ROSEnvironmentMonitor::stopStateMonitor()
{
  if (current_state_monitor_)
    current_state_monitor_->stopStateMonitor();

  // stop must be called with state_pending_mutex_ unlocked to avoid deadlock
  if (state_update_timer_)
    state_update_timer_->cancel();

  publish_ = false;
  {
    std::scoped_lock lock(state_pending_mutex_);
    state_update_pending_ = false;
  }
}

void ROSEnvironmentMonitor::onJointStateUpdate(
    const sensor_msgs::msg::JointState::ConstSharedPtr /* joint_state */)  // NOLINT
{
  rclcpp::Time n = rclcpp::Clock().now();
  rclcpp::Duration dt = n - last_robot_state_update_wall_time_;

  bool update = enforce_next_state_update_;
  {
    std::scoped_lock lock(state_pending_mutex_);

    if (dt < dt_state_update_ && !update)
    {
      state_update_pending_ = true;
    }
    else
    {
      state_update_pending_ = false;
      last_robot_state_update_wall_time_ = n;
      update = true;
    }
  }
  // run the state update with state_pending_mutex_ unlocked
  if (update)
    updateEnvironmentWithCurrentState();
}

void ROSEnvironmentMonitor::updateJointStateTimerCallback()
{
  if (state_update_pending_ && publish_)
  {
    bool update = false;

    rclcpp::Duration dt = rclcpp::Clock().now() - last_robot_state_update_wall_time_;

    {
      // lock for access to dt_state_update_ and state_update_pending_
      std::scoped_lock lock(state_pending_mutex_);
      if (state_update_pending_ && dt >= dt_state_update_)
      {
        state_update_pending_ = false;
        last_robot_state_update_wall_time_ = rclcpp::Clock().now();
        update = true;
        RCLCPP_DEBUG_STREAM(logger_,
                            "performPendingStateUpdate: " << fmod(last_robot_state_update_wall_time_.seconds(), 10));
      }
    }

    // run the state update with state_pending_mutex_ unlocked
    if (update)
    {
      updateEnvironmentWithCurrentState();
      RCLCPP_DEBUG(logger_, "performPendingStateUpdate done");
    }
  }
}

void ROSEnvironmentMonitor::setStateUpdateFrequency(double hz)
{
  // stop must be called with state_pending_mutex_ unlocked to avoid deadlock
  if (state_update_timer_)
    state_update_timer_->cancel();

  bool update = false;
  if (hz > std::numeric_limits<double>::epsilon())
  {
    std::scoped_lock lock(state_pending_mutex_);
    dt_state_update_ = rclcpp::Duration::from_seconds(1.0 / hz);
    state_update_timer_ = internal_node_->create_wall_timer(dt_state_update_.to_chrono<std::chrono::duration<double>>(),
                                                            [this]() { updateJointStateTimerCallback(); });
    publish_ = true;
  }
  else
  {
    publish_ = false;
    std::scoped_lock lock(state_pending_mutex_);
    dt_state_update_ = rclcpp::Duration(0, 0);
    if (state_update_pending_)
      update = true;
  }
  RCLCPP_INFO(logger_, "Updating internal planning scene state at most every %lf seconds", dt_state_update_.seconds());

  if (update)
    updateEnvironmentWithCurrentState();
}

void ROSEnvironmentMonitor::updateEnvironmentWithCurrentState()
{
  if (current_state_monitor_)
  {
    std::vector<tesseract::common::JointId> missing;
    if (!current_state_monitor_->haveCompleteState(missing) &&
        (internal_node_->now() - current_state_monitor_->getMonitorStartTime()).seconds() > 1.0)
    {
      std::string missing_str = boost::algorithm::join(tesseract::common::toNames(missing), ", ");
      RCLCPP_WARN_THROTTLE(logger_,
                           *internal_node_->get_clock(),
                           1.0,
                           "The complete state of the robot is not yet known. Missing %s",
                           missing_str.c_str());
    }

    std::scoped_lock lock(robot_state_mutex_);
    const auto [env_state, env_state_time] = current_state_monitor_->getCurrentStateAndTime();
    last_update_time_ = last_robot_motion_time_ = env_state_time;
    RCLCPP_DEBUG_STREAM(logger_, "robot state update " << fmod(last_robot_motion_time_.seconds(), 10.));

    env_->setState(env_state.joints, env_state.floating_joints);
  }
  else
    RCLCPP_ERROR_THROTTLE(logger_,
                          *internal_node_->get_clock(),
                          1.0,
                          "State monitor is not active. Unable to set the planning scene state");
}

void ROSEnvironmentMonitor::setEnvironmentPublishingFrequency(double hz)
{
  publish_environment_frequency_ = hz;
  RCLCPP_DEBUG(
      logger_, "Maximum frequency for publishing an environment is now %lf Hz", publish_environment_frequency_);
}

void ROSEnvironmentMonitor::modifyEnvironmentCallback(
    tesseract_msgs::srv::ModifyEnvironment::Request::SharedPtr req,   // NOLINT
    tesseract_msgs::srv::ModifyEnvironment::Response::SharedPtr res)  // NOLINT
{
  if (req->append)
    res->success = applyEnvironmentCommandsMessage(req->id, env_->getRevision(), req->commands);
  else
    res->success = applyEnvironmentCommandsMessage(req->id, static_cast<int>(req->revision), req->commands);

  res->revision = static_cast<unsigned long>(env_->getRevision());
}

void ROSEnvironmentMonitor::getEnvironmentChangesCallback(
    tesseract_msgs::srv::GetEnvironmentChanges::Request::SharedPtr req,   // NOLINT
    tesseract_msgs::srv::GetEnvironmentChanges::Response::SharedPtr res)  // NOLINT
{
  auto lock_read = env_->lockRead();

  if (static_cast<int>(req->revision) > env_->getRevision())
  {
    res->success = false;
    return;
  }

  res->id = env_->getName();
  res->revision = static_cast<unsigned long>(env_->getRevision());
  if (!tesseract_rosutils::toMsg(res->commands, env_->getCommandHistory(), req->revision))
  {
    res->success = false;
    return;
  }

  res->success = true;
}

void ROSEnvironmentMonitor::getEnvironmentInformationCallback(
    tesseract_msgs::srv::GetEnvironmentInformation::Request::SharedPtr req,   // NOLINT
    tesseract_msgs::srv::GetEnvironmentInformation::Response::SharedPtr res)  // NOLINT
{
  auto lock_read = env_->lockRead();

  if (!env_->isInitialized())
  {
    res->success = false;
    return;
  }

  res->id = env_->getName();
  res->revision = static_cast<unsigned long>(env_->getRevision());

  if (req->flags & tesseract_msgs::srv::GetEnvironmentInformation::Request::COMMAND_HISTORY)  // NOLINT
  {
    if (!tesseract_rosutils::toMsg(res->command_history, env_->getCommandHistory(), 0))
    {
      res->success = false;
      return;
    }
  }

  if (req->flags & tesseract_msgs::srv::GetEnvironmentInformation::Request::LINK_LIST)  // NOLINT
  {
    for (const auto& link : env_->getSceneGraph()->getLinks())
    {
      tesseract_msgs::msg::Link msg;
      if (!tesseract_rosutils::toMsg(msg, *link))
      {
        res->success = false;
        return;
      }
      res->links.push_back(msg);
    }
  }

  if (req->flags & tesseract_msgs::srv::GetEnvironmentInformation::Request::JOINT_LIST)  // NOLINT
  {
    for (const auto& joint : env_->getSceneGraph()->getJoints())
    {
      tesseract_msgs::msg::Joint msg;
      if (!tesseract_rosutils::toMsg(msg, *joint))
      {
        res->success = false;
        return;
      }
      res->joints.push_back(msg);
    }
  }

  if (req->flags & tesseract_msgs::srv::GetEnvironmentInformation::Request::LINK_NAMES)  // NOLINT
  {
    for (const auto& id : env_->getLinkIds())
    {
      res->link_names.push_back(id.name());
    }
  }

  if (req->flags & tesseract_msgs::srv::GetEnvironmentInformation::Request::JOINT_NAMES)  // NOLINT
  {
    for (const auto& id : env_->getJointIds())
    {
      res->joint_names.push_back(id.name());
    }
  }

  if (req->flags & tesseract_msgs::srv::GetEnvironmentInformation::Request::ACTIVE_LINK_NAMES)  // NOLINT
  {
    for (const auto& id : env_->getActiveLinkIds())
    {
      res->active_link_names.push_back(id.name());
    }
  }

  if (req->flags & tesseract_msgs::srv::GetEnvironmentInformation::Request::ACTIVE_JOINT_NAMES)  // NOLINT
  {
    for (const auto& id : env_->getActiveJointIds())
    {
      res->active_joint_names.push_back(id.name());
    }
  }

  tesseract::scene_graph::SceneState state = env_->getState();
  if (req->flags & tesseract_msgs::srv::GetEnvironmentInformation::Request::LINK_TRANSFORMS)  // NOLINT
  {
    if (!tesseract_rosutils::toMsg(res->link_transforms, state.link_transforms))
    {
      res->success = false;
      return;
    }
  }

  if (req->flags & tesseract_msgs::srv::GetEnvironmentInformation::Request::JOINT_TRANSFORMS)  // NOLINT
  {
    if (!tesseract_rosutils::toMsg(res->joint_transforms, state.joint_transforms))
    {
      res->success = false;
      return;
    }
  }

  if (req->flags & tesseract_msgs::srv::GetEnvironmentInformation::Request::ALLOWED_COLLISION_MATRIX)  // NOLINT
  {
    if (!tesseract_rosutils::toMsg(res->allowed_collision_matrix, *env_->getAllowedCollisionMatrix()))
    {
      res->success = false;
      return;
    }
  }

  if (req->flags & tesseract_msgs::srv::GetEnvironmentInformation::Request::KINEMATICS_INFORMATION)  // NOLINT
  {
    if (!tesseract_rosutils::toMsg(res->kinematics_information, env_->getKinematicsInformation()))
    {
      res->success = false;
      return;
    }
  }

  if (req->flags & tesseract_msgs::srv::GetEnvironmentInformation::Request::JOINT_STATES)  // NOLINT
  {
    if (!tesseract_rosutils::toMsg(res->joint_states, state.joints))
    {
      res->success = false;
      return;
    }

    if (!tesseract_rosutils::toMsg(res->floating_joint_states, state.floating_joints))
    {
      res->success = false;
      return;
    }
  }

  res->success = true;
}

}  // namespace tesseract_monitoring
