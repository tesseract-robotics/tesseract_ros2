#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/resource_locator.h>
#include <tesseract/environment/environment.h>
#include <tesseract_monitoring/constants.h>
#include <tesseract_monitoring/environment_monitor.h>
#include <tesseract_msgs/msg/environment_state.hpp>
#include <tesseract_msgs/srv/get_environment_information.hpp>
#include <tesseract_rosutils/utils.h>

using namespace std::chrono_literals;
using tesseract_monitoring::ROSEnvironmentMonitor;

namespace
{
const std::string JOINT_STATES_TOPIC = "/lifecycle_unit_joint_states";  // Absolute, the monitor node has a namespace
constexpr auto EVENT_TIMEOUT = 30s;     // Discovery and the first message, on a loaded machine
constexpr auto SHUTDOWN_TIMEOUT = 10s;  // Well below the 60 s the monitor waits for a service response
constexpr auto PUBLISH_PERIOD = 2ms;
constexpr int LIFECYCLE_REPEATS = 100;

bool waitUntil(const std::function<bool()>& done, std::chrono::milliseconds timeout = EVENT_TIMEOUT)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!done())
  {
    if (std::chrono::steady_clock::now() > deadline)
      return false;
    std::this_thread::sleep_for(1ms);
  }
  return true;
}
}  // namespace

class EnvironmentMonitorLifecycleUnit : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override { node_ = std::make_shared<rclcpp::Node>("environment_monitor_lifecycle_unit"); }

  static tesseract::environment::Environment::Ptr createEnvironment()
  {
    auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
    auto env = std::make_shared<tesseract::environment::Environment>();
    const std::filesystem::path urdf(
        locator->locateResource("package://tesseract/support/urdf/abb_irb2400.urdf")->getFilePath());
    const std::filesystem::path srdf(
        locator->locateResource("package://tesseract/support/urdf/abb_irb2400.srdf")->getFilePath());
    EXPECT_TRUE(env->init(urdf, srdf, locator));
    return env;
  }

  std::unique_ptr<ROSEnvironmentMonitor> createMonitor(const std::string& ns)
  {
    return std::make_unique<ROSEnvironmentMonitor>(node_, std::make_shared<tesseract::environment::Environment>(), ns);
  }

  /** Publishes joint states from its own thread for as long as it exists */
  class JointStateSource
  {
  public:
    explicit JointStateSource(rclcpp::Node& node)
      : publisher_(node.create_publisher<sensor_msgs::msg::JointState>(JOINT_STATES_TOPIC, rclcpp::QoS(20)))
      , thread_([this, clock = node.get_clock()] {
        sensor_msgs::msg::JointState msg;
        msg.name = { "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6" };
        for (int i = 0; !stop_; ++i)
        {
          msg.header.stamp = clock->now();
          msg.position = { 1e-3 * (i % 1000), 0, 0, 0, 0, 0 };
          publisher_->publish(msg);
          std::this_thread::sleep_for(PUBLISH_PERIOD);
        }
      })
    {
    }
    ~JointStateSource()
    {
      stop_ = true;
      thread_.join();
    }
    JointStateSource(const JointStateSource&) = delete;
    JointStateSource& operator=(const JointStateSource&) = delete;
    JointStateSource(JointStateSource&&) = delete;
    JointStateSource& operator=(JointStateSource&&) = delete;

  private:
    std::atomic<bool> stop_{ false };
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
    std::thread thread_;
  };

  rclcpp::Node::SharedPtr node_;
};

/** The monitored process has received the request for its environment but has not answered it yet */
TEST_F(EnvironmentMonitorLifecycleUnit, ShutdownWhileRequestIsInFlight)  // NOLINT
{
  using tesseract_msgs::srv::GetEnvironmentInformation;

  std::atomic<bool> requested{ false };
  auto service = node_->create_service<GetEnvironmentInformation>(
      "/silent" + tesseract_monitoring::DEFAULT_GET_ENVIRONMENT_INFORMATION_SERVICE,
      [&requested](const std::shared_ptr<rclcpp::Service<GetEnvironmentInformation>>& /*service*/,
                   const std::shared_ptr<rmw_request_id_t>& /*header*/,
                   const std::shared_ptr<GetEnvironmentInformation::Request>& /*request*/) { requested = true; });
  auto publisher = node_->create_publisher<tesseract_msgs::msg::EnvironmentState>(
      "/silent" + tesseract_monitoring::DEFAULT_PUBLISH_ENVIRONMENT_TOPIC, rclcpp::QoS(100));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  auto monitor = createMonitor("lifecycle_unit");
  monitor->startMonitoringEnvironment("silent");
  ASSERT_TRUE(waitUntil([&] {
    publisher->publish(tesseract_msgs::msg::EnvironmentState());
    executor.spin_some();
    return requested.load();
  }));

  const auto start = std::chrono::steady_clock::now();
  monitor->shutdown();
  monitor.reset();
  EXPECT_LT(std::chrono::steady_clock::now() - start, SHUTDOWN_TIMEOUT);
}

/** The spinner thread may not have reached the executor's spin() yet */
TEST_F(EnvironmentMonitorLifecycleUnit, ShutdownRightAfterConstruction)  // NOLINT
{
  for (int i = 0; i < LIFECYCLE_REPEATS; ++i)
  {
    auto monitor = createMonitor("lifecycle_unit");
    monitor->shutdown();
  }
}

/** What the RViz displays do on every change of mode or topic, at different points of the connection */
TEST_F(EnvironmentMonitorLifecycleUnit, RepeatedlyMonitorLiveEnvironment)  // NOLINT
{
  ROSEnvironmentMonitor source(node_, createEnvironment(), "lifecycle_source");
  source.startPublishingEnvironment();

  const JointStateSource joint_states(*node_);

  int initialized{ 0 };
  for (int i = 0; i < LIFECYCLE_REPEATS; ++i)
  {
    auto monitor = createMonitor("lifecycle_unit");
    monitor->startMonitoringEnvironment("lifecycle_source");
    monitor->startStateMonitor(JOINT_STATES_TOPIC);
    if (i % 4 == 0)
      waitUntil([&] { return monitor->environment().isInitialized(); });
    else
      std::this_thread::sleep_for(std::chrono::milliseconds(5 * (i % 40)));
    monitor->startStateMonitor(JOINT_STATES_TOPIC);
    initialized += static_cast<int>(monitor->environment().isInitialized());
    monitor->shutdown();
  }
  EXPECT_GE(initialized, LIFECYCLE_REPEATS / 4);
}

/** The user changes the joint state topic while joint states arrive */
TEST_F(EnvironmentMonitorLifecycleUnit, RestartStateMonitorWhileReceiving)  // NOLINT
{
  const JointStateSource joint_states(*node_);
  ROSEnvironmentMonitor monitor(node_, createEnvironment(), "lifecycle_unit");
  for (int i = 0; i < 10 * LIFECYCLE_REPEATS; ++i)
  {
    monitor.startStateMonitor(JOINT_STATES_TOPIC);
    std::this_thread::sleep_for(std::chrono::milliseconds(i % 20));
  }
}

/** Nothing requires a call to shutdown() before the destructor */
TEST_F(EnvironmentMonitorLifecycleUnit, DestroyWhileReceiving)  // NOLINT
{
  const JointStateSource joint_states(*node_);
  auto env = createEnvironment();
  for (int i = 0; i < LIFECYCLE_REPEATS; ++i)
  {
    ROSEnvironmentMonitor monitor(node_, env, "lifecycle_unit");
    const rclcpp::Time start = node_->now();
    monitor.startStateMonitor(JOINT_STATES_TOPIC);
    EXPECT_TRUE(
        waitUntil([&] { return monitor.getStateMonitor().getCurrentStateTime().nanoseconds() > start.nanoseconds(); }));
  }
}

/** Construction fails when the robot description parameter is missing */
TEST_F(EnvironmentMonitorLifecycleUnit, DestroyAfterFailedConstruction)  // NOLINT
{
  const ROSEnvironmentMonitor monitor(node_, "missing_description", "lifecycle_unit");
}

/** RViz shuts down ROS before it destroys its displays, which may still be connecting to the monitored environment */
TEST_F(EnvironmentMonitorLifecycleUnit, ROSShutdownWhileConnecting)  // NOLINT
{
  using tesseract_msgs::srv::GetEnvironmentInformation;

  // The monitored process has its own context, because it outlives the one that is shut down
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  auto source = std::make_shared<rclcpp::Node>("lifecycle_source", rclcpp::NodeOptions().context(context));

  std::atomic<bool> responded{ false };
  auto env = createEnvironment();
  auto service = source->create_service<GetEnvironmentInformation>(
      "/shutdown" + tesseract_monitoring::DEFAULT_GET_ENVIRONMENT_INFORMATION_SERVICE,
      [&](const std::shared_ptr<GetEnvironmentInformation::Request>& /*request*/,
          const std::shared_ptr<GetEnvironmentInformation::Response>& response) {
        response->success = tesseract_rosutils::toMsg(response->command_history, env->getCommandHistory(), 0);
        responded = true;
      });
  auto publisher = source->create_publisher<tesseract_msgs::msg::EnvironmentState>(
      "/shutdown" + tesseract_monitoring::DEFAULT_PUBLISH_ENVIRONMENT_TOPIC, rclcpp::QoS(100));

  rclcpp::ExecutorOptions options;
  options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(options);
  executor.add_node(source);

  for (int i = 0; i < LIFECYCLE_REPEATS; ++i)
  {
    responded = false;
    auto monitor = createMonitor("lifecycle_unit");
    monitor->startMonitoringEnvironment("shutdown");
    ASSERT_TRUE(waitUntil([&] {
      publisher->publish(tesseract_msgs::msg::EnvironmentState());
      executor.spin_some();
      return responded.load();
    }));

    // Loading the environment from the response takes some milliseconds
    std::this_thread::sleep_for(std::chrono::milliseconds(i % 50));
    rclcpp::shutdown();
    monitor.reset();
    node_.reset();

    rclcpp::init(0, nullptr);
    SetUp();
  }

  executor.remove_node(source);
  context->shutdown("test finished");
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
