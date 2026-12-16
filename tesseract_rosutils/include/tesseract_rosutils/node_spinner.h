#ifndef TESSERACT_ROSUTILS_NODE_SPINNER_H
#define TESSERACT_ROSUTILS_NODE_SPINNER_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <atomic>
#include <memory>
#include <thread>
#include <rclcpp/executor.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/node.hpp>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

namespace tesseract_rosutils
{
/**
 * @brief Spins a node in its own thread, from construction until stop() or destruction
 * @details rclcpp::Executor::cancel() has no effect on an executor that is not spinning yet. Cancelling right after
 * starting the thread can therefore be lost, after which joining the thread never returns. This waits for the executor
 * to spin before it cancels.
 */
class NodeSpinner
{
public:
  explicit NodeSpinner(
      rclcpp::Node::SharedPtr node,
      std::unique_ptr<rclcpp::Executor> executor = std::make_unique<rclcpp::executors::MultiThreadedExecutor>());
  ~NodeSpinner();
  NodeSpinner(const NodeSpinner&) = delete;
  NodeSpinner& operator=(const NodeSpinner&) = delete;
  NodeSpinner(NodeSpinner&&) = delete;
  NodeSpinner& operator=(NodeSpinner&&) = delete;

  /**
   * @brief Stop spinning and wait for running callbacks to finish
   * @details Calling this again has no effect. It must not be called from a callback of the node.
   */
  void stop();

private:
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::Executor> executor_;
  std::atomic<bool> finished_{ false }; /**< Also set when spinning ended by itself, because ROS was shut down */
  std::thread thread_;
};
}  // namespace tesseract_rosutils

#endif  // TESSERACT_ROSUTILS_NODE_SPINNER_H
