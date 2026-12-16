#include <tesseract_rosutils/node_spinner.h>

#include <utility>

namespace tesseract_rosutils
{
NodeSpinner::NodeSpinner(rclcpp::Node::SharedPtr node, std::unique_ptr<rclcpp::Executor> executor)
  : node_(std::move(node)), executor_(std::move(executor))
{
  executor_->add_node(node_);
  thread_ = std::thread([this]() {
    executor_->spin();
    finished_ = true;
  });
}

NodeSpinner::~NodeSpinner() { stop(); }

void NodeSpinner::stop()
{
  if (!thread_.joinable())
    return;

  while (!executor_->is_spinning() && !finished_)
    std::this_thread::yield();

  executor_->cancel();
  thread_.join();
  executor_->remove_node(node_);
}
}  // namespace tesseract_rosutils
