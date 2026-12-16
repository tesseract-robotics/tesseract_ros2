#include <tesseract_rosutils/internal_node.h>

namespace tesseract_rosutils
{
rclcpp::Node::SharedPtr createInternalNode(const std::string& name, const std::string& ns)
{
  // The arguments of a node take precedence over the global arguments
  const auto options = rclcpp::NodeOptions().arguments({ "--ros-args", "-r", "__node:=" + name });
  return std::make_shared<rclcpp::Node>(name, ns, options);
}
}  // namespace tesseract_rosutils
