#ifndef TESSERACT_ROSUTILS_INTERNAL_NODE_H
#define TESSERACT_ROSUTILS_INTERNAL_NODE_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <rclcpp/node.hpp>
#include <string>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

namespace tesseract_rosutils
{
/**
 * @brief Create a node that is an implementation detail of another node or plugin
 * @details Setting the name of a node in a launch file renames every node in the process. This node keeps its own name,
 * because nodes that share a name also share a logger. Other global arguments, such as topic remappings, still apply.
 * @param name The name of the node
 * @param ns The namespace of the node
 * @return The node
 */
rclcpp::Node::SharedPtr createInternalNode(const std::string& name, const std::string& ns = "");
}  // namespace tesseract_rosutils

#endif  // TESSERACT_ROSUTILS_INTERNAL_NODE_H
