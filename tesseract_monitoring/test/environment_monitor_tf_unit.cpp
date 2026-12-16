#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/resource_locator.h>
#include <tesseract/environment/commands/add_link_command.h>
#include <tesseract/environment/environment.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/scene_graph/link.h>
#include <tesseract_monitoring/environment_monitor.h>

using namespace std::chrono_literals;

namespace
{
const std::string JOINT_STATES_TOPIC = "/tf_unit_joint_states";  // Absolute, the monitor node has a namespace
constexpr double MOVED_POSITION = 0.5;                           // rad
constexpr double HALF_ANGLE_TOLERANCE = 1e-6;                    // Quaternion component, unitless

geometry_msgs::msg::TransformStamped::ConstSharedPtr findChild(const tf2_msgs::msg::TFMessage& msg,
                                                               const std::string& child)
{
  auto it = std::find_if(
      msg.transforms.begin(), msg.transforms.end(), [&](const auto& t) { return t.child_frame_id == child; });
  return (it == msg.transforms.end()) ? nullptr : std::make_shared<geometry_msgs::msg::TransformStamped>(*it);
}
}  // namespace

class EnvironmentMonitorTFUnit : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
    env_ = std::make_shared<tesseract::environment::Environment>();
    const std::filesystem::path urdf(
        locator->locateResource("package://tesseract/support/urdf/abb_irb2400.urdf")->getFilePath());
    const std::filesystem::path srdf(
        locator->locateResource("package://tesseract/support/urdf/abb_irb2400.srdf")->getFilePath());
    ASSERT_TRUE(env_->init(urdf, srdf, locator));

    node_ = std::make_shared<rclcpp::Node>("environment_monitor_tf_unit");
    executor_.add_node(node_);
    joint_state_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(JOINT_STATES_TOPIC, rclcpp::QoS(20));
    tf_sub_ = node_->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", rclcpp::QoS(100), [this](const tf2_msgs::msg::TFMessage::ConstSharedPtr& msg) { tf_.push_back(*msg); });
    tf_static_sub_ = node_->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(100).transient_local(), [this](const tf2_msgs::msg::TFMessage::ConstSharedPtr& msg) {
          tf_static_.push_back(*msg);
        });

    monitor_ = std::make_unique<tesseract_monitoring::ROSEnvironmentMonitor>(node_, env_, "tf_unit");
  }

  void TearDown() override
  {
    monitor_.reset();
    executor_.remove_node(node_);
  }

  bool spinUntil(const std::function<bool()>& done, std::chrono::milliseconds timeout = 10s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!done())
    {
      if (std::chrono::steady_clock::now() > deadline)
        return false;
      executor_.spin_once(10ms);
    }
    return true;
  }

  void spinFor(std::chrono::milliseconds duration)
  {
    spinUntil([] { return false; }, duration);
  }

  void startMonitor()
  {
    monitor_->startStateMonitor(JOINT_STATES_TOPIC);
    monitor_->startPublishingEnvironment(true);
    ASSERT_TRUE(spinUntil([this] { return joint_state_pub_->get_subscription_count() > 0; }));
    ASSERT_TRUE(spinUntil([this] { return !tf_.empty() && !tf_static_.empty(); }));
  }

  rclcpp::Time publishJointState(double joint_1)
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = node_->now();
    msg.name = { "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6" };
    msg.position = { joint_1, 0, 0, 0, 0, 0 };
    joint_state_pub_->publish(msg);
    return msg.header.stamp;
  }

  bool receivedStamp(const rclcpp::Time& stamp) const
  {
    return std::any_of(tf_.begin(), tf_.end(), [&](const auto& msg) {
      return !msg.transforms.empty() && rclcpp::Time(msg.transforms.front().header.stamp) == stamp;
    });
  }

  tesseract::environment::Environment::Ptr env_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
  std::unique_ptr<tesseract_monitoring::ROSEnvironmentMonitor> monitor_;
  std::vector<tf2_msgs::msg::TFMessage> tf_;
  std::vector<tf2_msgs::msg::TFMessage> tf_static_;
};

TEST_F(EnvironmentMonitorTFUnit, StationaryRobotKeepsTFStampCurrent)  // NOLINT
{
  startMonitor();

  for (int i = 0; i < 3; ++i)
  {
    const rclcpp::Time stamp = publishJointState(0);
    EXPECT_TRUE(spinUntil([&] { return receivedStamp(stamp); }, 2s)) << "joint state " << i;
  }
}

TEST_F(EnvironmentMonitorTFUnit, StampNeverRunsAheadOfThePose)  // NOLINT
{
  // Throttle state updates so that a joint state stays pending while the environment is still at the previous one
  monitor_->setStateUpdateFrequency(1);
  startMonitor();

  publishJointState(MOVED_POSITION / 2);
  spinFor(200ms);
  const rclcpp::Time moved_stamp = publishJointState(MOVED_POSITION);
  ASSERT_TRUE(spinUntil([&] { return receivedStamp(moved_stamp); }));
  spinFor(200ms);

  rclcpp::Time previous(0, 0, RCL_ROS_TIME);
  for (const auto& msg : tf_)
  {
    auto link_1 = findChild(msg, "link_1");
    ASSERT_NE(link_1, nullptr);
    const rclcpp::Time stamp(link_1->header.stamp);
    EXPECT_GE(stamp, previous);
    previous = stamp;
    if (stamp >= moved_stamp)
    {
      EXPECT_NEAR(std::abs(link_1->transform.rotation.z), std::sin(MOVED_POSITION / 2), HALF_ANGLE_TOLERANCE);
    }
  }
}

TEST_F(EnvironmentMonitorTFUnit, StaticTransformsArePublishedOnlyOnChange)  // NOLINT
{
  startMonitor();

  // Moving the robot does not change the static transforms
  for (int i = 0; i < 10; ++i)
  {
    publishJointState(0.1 * i);
    spinFor(100ms);
  }
  EXPECT_EQ(tf_static_.size(), 1U);

  // Adding a fixed link does
  tesseract::scene_graph::Joint joint("fixed_joint");
  joint.parent_link_id = "base_link";
  joint.child_link_id = "fixed_link";
  joint.type = tesseract::scene_graph::JointType::FIXED;
  ASSERT_TRUE(env_->applyCommand(
      std::make_shared<tesseract::environment::AddLinkCommand>(tesseract::scene_graph::Link("fixed_link"), joint)));
  EXPECT_TRUE(spinUntil([this] { return findChild(tf_static_.back(), "fixed_link") != nullptr; }, 2s));
  spinFor(500ms);
  EXPECT_EQ(tf_static_.size(), 2U);

  // A late subscriber receives all of them
  tf2_msgs::msg::TFMessage::ConstSharedPtr late;
  auto late_sub = node_->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(1).transient_local(), [&late](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
        late = std::move(msg);
      });
  ASSERT_TRUE(spinUntil([&late] { return late != nullptr; }));
  EXPECT_EQ(late->transforms.size(), tf_static_.back().transforms.size());
}

TEST_F(EnvironmentMonitorTFUnit, MovedFloatingJointIsRepublished)  // NOLINT
{
  tesseract::scene_graph::Joint joint("floating_joint");
  joint.parent_link_id = "base_link";
  joint.child_link_id = "floating_link";
  joint.type = tesseract::scene_graph::JointType::FLOATING;
  ASSERT_TRUE(env_->applyCommand(
      std::make_shared<tesseract::environment::AddLinkCommand>(tesseract::scene_graph::Link("floating_link"), joint)));
  startMonitor();

  // Moves the link without changing the environment revision
  tesseract::common::JointIdTransformMap floating_joints;
  floating_joints["floating_joint"] = Eigen::Isometry3d(Eigen::Translation3d(1, 2, 3));
  env_->setState(floating_joints);

  EXPECT_TRUE(spinUntil(
      [this] {
        auto link = findChild(tf_static_.back(), "floating_link");
        return link != nullptr && link->transform.translation.x == 1.0;
      },
      2s));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
