#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <chrono>
#include <memory>
#include <Eigen/Eigen>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract_rosutils/conversions.h>
#include <tesseract_rosutils/internal_node.h>
#include <tesseract_rosutils/plotting.h>
#include <tesseract_rosutils/utils.h>

#include <tesseract/common/types.h>
#include <tesseract/common/joint_state.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/srdf/kinematics_information.h>
#include <tesseract/scene_graph/link.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/scene_graph/scene_state.h>
#include <tesseract/environment/environment.h>
#include <tesseract/environment/command.h>
#include <tesseract/environment/commands/add_link_command.h>

#include <tesseract_msgs/msg/environment.h>
#include <tesseract_msgs/msg/environment_state.h>
#include <tesseract_msgs/msg/joint_trajectory.h>
#include <tesseract_msgs/msg/transform_map.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include <rclcpp/rclcpp.hpp>

#include <tesseract/visualization/markers/axis_marker.h>

using namespace tesseract::environment;
using namespace tesseract::scene_graph;
using namespace tesseract_rosutils;

class TesseractROSUtilsUnit : public ::testing::Test
{
protected:
  Environment::Ptr env_;

  void SetUp() override
  {
    auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
    env_ = std::make_shared<Environment>();
    std::filesystem::path urdf_path(
        locator->locateResource("package://tesseract/support/urdf/abb_irb2400.urdf")->getFilePath());
    std::filesystem::path srdf_path(
        locator->locateResource("package://tesseract/support/urdf/abb_irb2400.srdf")->getFilePath());
    EXPECT_TRUE(env_->init(urdf_path, srdf_path, locator));
  }
};

TEST_F(TesseractROSUtilsUnit, Instantiation)  // NOLINT
{
  using namespace tesseract_rosutils;
}

TEST_F(TesseractROSUtilsUnit, processEnvironmentStateMsg)  // NOLINT
{
  // ros::Time::init();

  tesseract_msgs::msg::EnvironmentState environment_state_msg;

  toMsg(environment_state_msg, *env_);

  EXPECT_EQ(environment_state_msg.id, env_->getName());
  EXPECT_EQ(environment_state_msg.revision, env_->getRevision());

  const std::string link_name1 = "link_n1";
  const std::string joint_name1 = "joint_n1";
  Link link_1(link_name1);

  Joint joint_1(joint_name1);
  joint_1.parent_to_joint_origin_transform.translation()(0) = 1.25;
  joint_1.parent_link_id = "base_link";
  joint_1.child_link_id = link_name1;
  joint_1.type = JointType::FIXED;
  auto cmd = std::make_shared<AddLinkCommand>(link_1, joint_1);

  Commands commands;
  commands.push_back(cmd);

  env_->applyCommands(commands);

  tesseract_msgs::msg::EnvironmentState environment_state_msg2;
  toMsg(environment_state_msg2, *env_);

  EXPECT_EQ(environment_state_msg2.id, env_->getName());
  EXPECT_EQ(environment_state_msg2.revision, env_->getRevision());
  EXPECT_EQ(environment_state_msg.revision + 1, environment_state_msg2.revision);
}

TEST_F(TesseractROSUtilsUnit, processJointStateMsg)  // NOLINT
{
  const std::vector<std::string> joint_names = tesseract::common::toNames(env_->getActiveJointIds());
  ASSERT_FALSE(joint_names.empty());

  sensor_msgs::msg::JointState joint_state_msg;
  joint_state_msg.name = joint_names;
  joint_state_msg.position.resize(joint_names.size());
  for (std::size_t i = 0; i < joint_names.size(); ++i)
    joint_state_msg.position[i] = 0.1 * static_cast<double>(i + 1);

  const tesseract_msgs::msg::TransformMap floating_joint_state_msg;

  EXPECT_TRUE(processMsg(*env_, joint_state_msg, floating_joint_state_msg));

  const tesseract::scene_graph::SceneState state = env_->getState();
  for (std::size_t i = 0; i < joint_names.size(); ++i)
  {
    auto it = state.joints.find(tesseract::common::JointId(joint_names[i]));
    ASSERT_NE(it, state.joints.end());
    EXPECT_NEAR(it->second, joint_state_msg.position[i], 1e-12);
  }

  // A message whose name and position arrays disagree is malformed: it must be rejected, not applied.
  sensor_msgs::msg::JointState mismatched_msg;
  mismatched_msg.name = joint_names;
  mismatched_msg.position.resize(joint_names.size() - 1, 0.0);

  EXPECT_FALSE(processMsg(*env_, mismatched_msg, floating_joint_state_msg));

  const tesseract::scene_graph::SceneState unchanged_state = env_->getState();
  for (std::size_t i = 0; i < joint_names.size(); ++i)
  {
    auto it = unchanged_state.joints.find(tesseract::common::JointId(joint_names[i]));
    ASSERT_NE(it, unchanged_state.joints.end());
    EXPECT_NEAR(it->second, joint_state_msg.position[i], 1e-12);
  }
}

TEST_F(TesseractROSUtilsUnit, toFromMsgTesseract)  // NOLINT
{
  tesseract_msgs::msg::Environment tesseract_msg;
  EXPECT_TRUE(toMsg(tesseract_msg, env_));

  std::string filepath = "/tmp/tesseract.bin";
  EXPECT_TRUE(toFile<tesseract_msgs::msg::Environment>(filepath, tesseract_msg));

  auto new_tesseract_msg = fromFile<tesseract_msgs::msg::Environment>(filepath);

  auto new_tesseract = fromMsg(tesseract_msg);
  EXPECT_TRUE(new_tesseract);
}

TEST_F(TesseractROSUtilsUnit, toTransformMsgs)  // NOLINT
{
  // Create timestamp for the transforms
  auto sec = 1234;
  auto nanosec = 5678;
  rclcpp::Time stamp(sec, nanosec);

  // Call the function to generate transform messages
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  std::vector<geometry_msgs::msg::TransformStamped> static_transforms;
  toTransformMsgs(env_, stamp, transforms, static_transforms);

  // Verify that transforms were generated
  EXPECT_FALSE(transforms.empty());
  EXPECT_FALSE(static_transforms.empty());

  // The environment loaded from abb_irb2400.urdf and abb_irb2400.srdf should have several transforms
  // Check some attributes of the transforms
  for (const auto& transform : transforms)
  {
    // All transforms should have the correct timestamp
    EXPECT_EQ(transform.header.stamp.sec, sec);
    EXPECT_EQ(transform.header.stamp.nanosec, nanosec);

    // Frame IDs should not be empty
    EXPECT_FALSE(transform.header.frame_id.empty());
    EXPECT_FALSE(transform.child_frame_id.empty());
  }

  for (const auto& transform : static_transforms)
  {
    // All static transforms should have the correct timestamp
    EXPECT_EQ(transform.header.stamp.sec, sec);
    EXPECT_EQ(transform.header.stamp.nanosec, nanosec);

    // Frame IDs should not be empty
    EXPECT_FALSE(transform.header.frame_id.empty());
    EXPECT_FALSE(transform.child_frame_id.empty());
  }

  // Since the ABB IRB2400 is a 6-DOF robot, we expect 6 non-static transforms
  EXPECT_EQ(transforms.size(), 6);
  // The URDF also has two fixed joints
  EXPECT_EQ(static_transforms.size(), 2);

  // Verify that the static and dynamic transforms are properly categorized
  // by checking specific known joints in the ABB IRB2400 model
  bool found_joint_1 = false;
  bool found_link_6_to_tool0 = false;

  for (const auto& transform : transforms)
  {
    if (transform.child_frame_id == "link_1")
    {
      found_joint_1 = true;
    }
  }

  for (const auto& transform : static_transforms)
  {
    if (transform.header.frame_id == "link_6" && transform.child_frame_id == "tool0")
    {
      found_link_6_to_tool0 = true;
    }
  }

  // Joint 1 should be a moving joint, so it should be in the transforms array
  EXPECT_TRUE(found_joint_1);

  // The tool0 frame is typically attached via a fixed joint to link_6, so should be static
  EXPECT_TRUE(found_link_6_to_tool0);
}

TEST_F(TesseractROSUtilsUnit, fromMsgJointIdTransformMap)  // NOLINT
{
  using tesseract::common::JointId;

  // Round-trip: populate a JointIdTransformMap, convert to msg, convert back, compare.
  tesseract::common::JointIdTransformMap original;
  Eigen::Isometry3d pose_a{ Eigen::Isometry3d::Identity() };
  pose_a.translation() << 1.0, 2.0, 3.0;
  Eigen::Isometry3d pose_b{ Eigen::Isometry3d::Identity() };
  pose_b.translation() << -4.5, 0.25, 7.125;
  original["joint_a"] = pose_a;
  original["joint_b"] = pose_b;

  tesseract_msgs::msg::TransformMap msg;
  EXPECT_TRUE(toMsg(msg, original));
  EXPECT_EQ(msg.names.size(), original.size());
  EXPECT_EQ(msg.transforms.size(), original.size());

  tesseract::common::JointIdTransformMap round_trip;
  EXPECT_TRUE(fromMsg(round_trip, msg));
  ASSERT_EQ(round_trip.size(), original.size());
  for (const auto& [id, tf] : original)
  {
    auto it = round_trip.find(id);
    ASSERT_NE(it, round_trip.end());
    EXPECT_TRUE(tf.isApprox(it->second));
  }

  // Failure: size mismatch between names and transforms must return false without populating the map.
  tesseract_msgs::msg::TransformMap bad_msg;
  bad_msg.names = { "joint_a", "joint_b" };
  bad_msg.transforms.resize(1);
  tesseract::common::JointIdTransformMap bad_result;
  EXPECT_FALSE(fromMsg(bad_result, bad_msg));
  EXPECT_TRUE(bad_result.empty());
}

TEST_F(TesseractROSUtilsUnit, fromMsgLinkIdTransformMap)  // NOLINT
{
  using tesseract::common::LinkId;

  // Round-trip: populate a LinkIdTransformMap, convert to msg, convert back, compare.
  tesseract::common::LinkIdTransformMap original;
  Eigen::Isometry3d pose_a{ Eigen::Isometry3d::Identity() };
  pose_a.translation() << 1.0, 2.0, 3.0;
  Eigen::Isometry3d pose_b{ Eigen::Isometry3d::Identity() };
  pose_b.translation() << -4.5, 0.25, 7.125;
  original["link_a"] = pose_a;
  original["link_b"] = pose_b;

  tesseract_msgs::msg::TransformMap msg;
  EXPECT_TRUE(toMsg(msg, original));
  EXPECT_EQ(msg.names.size(), original.size());
  EXPECT_EQ(msg.transforms.size(), original.size());

  tesseract::common::LinkIdTransformMap round_trip;
  EXPECT_TRUE(fromMsg(round_trip, msg));
  ASSERT_EQ(round_trip.size(), original.size());
  for (const auto& [id, tf] : original)
  {
    auto it = round_trip.find(id);
    ASSERT_NE(it, round_trip.end());
    EXPECT_TRUE(tf.isApprox(it->second));
  }

  // Failure: size mismatch between names and transforms must return false without populating the map.
  tesseract_msgs::msg::TransformMap bad_msg;
  bad_msg.names = { "link_a", "link_b" };
  bad_msg.transforms.resize(1);
  tesseract::common::LinkIdTransformMap bad_result;
  EXPECT_FALSE(fromMsg(bad_result, bad_msg));
  EXPECT_TRUE(bad_result.empty());
}

TEST_F(TesseractROSUtilsUnit, toMsgEmitsPairNamesAlphabetically)  // NOLINT
{
  // A LinkIdPair stores its two ids ordered by hash value, which is a runtime property that varies
  // between standard library implementations. A ROS message is a format boundary, so the two names
  // must leave in alphabetical order no matter how they hashed.
  std::vector<tesseract_msgs::msg::AllowedCollisionEntry> acm_msg;
  ASSERT_TRUE(toMsg(acm_msg, *env_->getAllowedCollisionMatrix()));
  ASSERT_FALSE(acm_msg.empty());
  for (const auto& entry : acm_msg)
    EXPECT_LE(entry.link_1, entry.link_2);

  tesseract::common::PairsCollisionMarginData margins;
  for (const auto& entry : env_->getAllowedCollisionMatrix()->getAllAllowedCollisions())
    margins[entry.first] = 0.025;
  ASSERT_FALSE(margins.empty());

  for (const auto& cmp : toMsg(margins))
    EXPECT_LE(cmp.first.first, cmp.first.second);

  const tesseract::common::CollisionMarginData margin_data(0.01, tesseract::common::CollisionMarginPairData(margins));
  for (const auto& cmp : toMsg(margin_data).margin_pairs)
    EXPECT_LE(cmp.first.first, cmp.first.second);
}

TEST_F(TesseractROSUtilsUnit, toFromFile)  // NOLINT
{
  std_msgs::msg::ColorRGBA msg;
  msg.r = 1.1F;
  msg.g = 2.2F;
  msg.b = 3.3F;
  msg.a = 4.4F;

  std::string filepath = "/tmp/rgb_a_msg.bin";
  EXPECT_TRUE(toFile<std_msgs::msg::ColorRGBA>(filepath, msg));

  auto new_msg = fromFile<std_msgs::msg::ColorRGBA>(filepath);
  EXPECT_DOUBLE_EQ(msg.r, new_msg.r);
  EXPECT_DOUBLE_EQ(msg.g, new_msg.g);
  EXPECT_DOUBLE_EQ(msg.b, new_msg.b);
  EXPECT_DOUBLE_EQ(msg.a, new_msg.a);
}

TEST_F(TesseractROSUtilsUnit, KinematicsInformation)  // NOLINT
{
  tesseract::srdf::KinematicsInformation kin_info;
  kin_info.group_names = { "manipulator1", "manipulator2", "manipulator3" };
  kin_info.chain_groups["manipulator1"] = { std::make_pair("base_link", "tip_link") };
  kin_info.joint_groups["manipulator2"] = { "joint_1", "joint_2", "joint_3" };
  kin_info.link_groups["manipulator3"] = { "base_link", "link_1", "link_2" };
  tesseract::srdf::GroupsJointState js;
  js["joint_0"] = 1.1;
  js["joint_1"] = 2.1;
  tesseract::srdf::GroupsJointStates jss;
  jss["home"] = js;
  kin_info.group_states["manipulator1"] = jss;

  tesseract::srdf::GroupsTCPs gts;
  Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
  gts["sander"] = p;
  kin_info.group_tcps["manipulator1"] = gts;

  kin_info.kinematics_plugin_info.search_paths.emplace_back("/usr/local/lib");
  kin_info.kinematics_plugin_info.search_libraries.emplace_back("tesseract_kdl_factories");

  {
    tesseract::common::PluginInfo info;
    info.class_name = "KDLFwdKinChainFactory";
    info.config["base_link"] = "base_link";
    info.config["tip_link"] = "tool0";
    kin_info.kinematics_plugin_info.fwd_plugin_infos["manipulator1"].default_plugin = "KDLFwdKinChain";
    kin_info.kinematics_plugin_info.fwd_plugin_infos["manipulator1"].plugins["KDLFwdKinChain"] = info;
  }

  {
    tesseract::common::PluginInfo info;
    info.class_name = "KDLInvKinChainLMAFactory";
    info.config["base_link"] = "base_link";
    info.config["tip_link"] = "tool0";
    kin_info.kinematics_plugin_info.inv_plugin_infos["manipulator2"].default_plugin = "KDLInvKinChainLMA";
    kin_info.kinematics_plugin_info.inv_plugin_infos["manipulator2"].plugins["KDLInvKinChainLMA"] = info;
  }

  {
    tesseract::common::PluginInfo info;
    info.class_name = "KDLInvKinChainNRFactory";
    info.config["base_link"] = "base_link";
    info.config["tip_link"] = "tool0";
    kin_info.kinematics_plugin_info.inv_plugin_infos["manipulator2"].plugins["KDLInvKinChainNR"] = info;
  }

  tesseract_msgs::msg::KinematicsInformation kin_info_msg;
  tesseract_rosutils::toMsg(kin_info_msg, kin_info);

  EXPECT_EQ(kin_info.group_names.size(), kin_info_msg.group_names.size());
  EXPECT_EQ(std::vector<std::string>(kin_info.group_names.begin(), kin_info.group_names.end()),
            kin_info_msg.group_names);

  EXPECT_EQ(kin_info.chain_groups.size(), kin_info_msg.chain_groups.size());
  EXPECT_EQ(kin_info_msg.chain_groups[0].name, "manipulator1");

  EXPECT_EQ(kin_info.joint_groups.size(), kin_info_msg.joint_groups.size());
  EXPECT_EQ(kin_info_msg.joint_groups[0].name, "manipulator2");

  EXPECT_EQ(kin_info.link_groups.size(), kin_info_msg.link_groups.size());
  EXPECT_EQ(kin_info_msg.link_groups[0].name, "manipulator3");

  EXPECT_EQ(kin_info.group_states.size(), kin_info_msg.group_joint_states.size());
  EXPECT_EQ(kin_info_msg.group_joint_states[0].name, "manipulator1");

  EXPECT_EQ(kin_info.group_tcps.size(), kin_info_msg.group_tcps.size());
  EXPECT_EQ(kin_info_msg.group_tcps[0].name, "manipulator1");
  EXPECT_EQ(kin_info_msg.group_tcps[0].tcps.size(), 1);
  EXPECT_EQ(kin_info_msg.group_tcps[0].tcps[0].name, "sander");

  EXPECT_EQ(kin_info.kinematics_plugin_info.search_paths.size(),
            kin_info_msg.kinematics_plugin_info.search_paths.size());
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.search_paths[0], "/usr/local/lib");

  EXPECT_EQ(kin_info.kinematics_plugin_info.search_libraries.size(),
            kin_info_msg.kinematics_plugin_info.search_libraries.size());
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.search_libraries[0], "tesseract_kdl_factories");

  EXPECT_EQ(kin_info.kinematics_plugin_info.fwd_plugin_infos.size(),
            kin_info_msg.kinematics_plugin_info.group_fwd_plugins.size());
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_fwd_plugins[0].group, "manipulator1");
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_fwd_plugins[0].plugin_container.plugins.size(), 1);
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_fwd_plugins[0].plugin_container.plugins[0].first,
            "KDLFwdKinChain");
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_fwd_plugins[0].plugin_container.plugins[0].second.class_name,
            "KDLFwdKinChainFactory");
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_fwd_plugins[0].plugin_container.default_plugin, "KDLFwdKinChain");
  EXPECT_FALSE(
      kin_info_msg.kinematics_plugin_info.group_fwd_plugins[0].plugin_container.plugins[0].second.config.empty());

  EXPECT_EQ(kin_info.kinematics_plugin_info.inv_plugin_infos.size(),
            kin_info_msg.kinematics_plugin_info.group_inv_plugins.size());
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_inv_plugins[0].group, "manipulator2");
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_inv_plugins[0].plugin_container.plugins.size(), 2);
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_inv_plugins[0].plugin_container.plugins[0].first,
            "KDLInvKinChainLMA");
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_inv_plugins[0].plugin_container.plugins[0].second.class_name,
            "KDLInvKinChainLMAFactory");
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_inv_plugins[0].plugin_container.default_plugin,
            "KDLInvKinChainLMA");
  EXPECT_FALSE(
      kin_info_msg.kinematics_plugin_info.group_inv_plugins[0].plugin_container.plugins[0].second.config.empty());

  EXPECT_EQ(kin_info.kinematics_plugin_info.inv_plugin_infos.size(),
            kin_info_msg.kinematics_plugin_info.group_inv_plugins.size());
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_inv_plugins[0].group, "manipulator2");
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_inv_plugins[0].plugin_container.plugins.size(), 2);
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_inv_plugins[0].plugin_container.plugins[1].first,
            "KDLInvKinChainNR");
  EXPECT_EQ(kin_info_msg.kinematics_plugin_info.group_inv_plugins[0].plugin_container.plugins[1].second.class_name,
            "KDLInvKinChainNRFactory");
  EXPECT_FALSE(
      kin_info_msg.kinematics_plugin_info.group_inv_plugins[0].plugin_container.plugins[1].second.config.empty());

  tesseract::srdf::KinematicsInformation kin_info2;
  tesseract_rosutils::fromMsg(kin_info2, kin_info_msg);

  EXPECT_EQ(kin_info2.group_names.size(), kin_info_msg.group_names.size());
  EXPECT_EQ(std::vector<std::string>(kin_info.group_names.begin(), kin_info.group_names.end()),
            kin_info_msg.group_names);

  EXPECT_EQ(kin_info2.chain_groups.size(), kin_info_msg.chain_groups.size());
  EXPECT_TRUE(kin_info2.chain_groups.find("manipulator1") != kin_info2.chain_groups.end());

  EXPECT_EQ(kin_info2.joint_groups.size(), kin_info_msg.joint_groups.size());
  EXPECT_TRUE(kin_info2.joint_groups.find("manipulator2") != kin_info2.joint_groups.end());

  EXPECT_EQ(kin_info2.link_groups.size(), kin_info_msg.link_groups.size());
  EXPECT_TRUE(kin_info2.link_groups.find("manipulator3") != kin_info2.link_groups.end());

  EXPECT_EQ(kin_info2.group_states.size(), kin_info_msg.group_joint_states.size());
  EXPECT_TRUE(kin_info2.group_states.find("manipulator1") != kin_info2.group_states.end());

  EXPECT_EQ(kin_info2.group_tcps.size(), kin_info_msg.group_tcps.size());
  EXPECT_TRUE(kin_info2.group_tcps.find("manipulator1") != kin_info2.group_tcps.end());

  EXPECT_EQ(kin_info2.kinematics_plugin_info.search_paths.size(),
            kin_info_msg.kinematics_plugin_info.search_paths.size());
  EXPECT_EQ(*kin_info2.kinematics_plugin_info.search_paths.begin(), "/usr/local/lib");

  EXPECT_EQ(kin_info2.kinematics_plugin_info.search_libraries.size(),
            kin_info_msg.kinematics_plugin_info.search_libraries.size());
  EXPECT_EQ(*kin_info2.kinematics_plugin_info.search_libraries.begin(), "tesseract_kdl_factories");

  EXPECT_EQ(kin_info2.kinematics_plugin_info.fwd_plugin_infos.size(),
            kin_info_msg.kinematics_plugin_info.group_fwd_plugins.size());
  EXPECT_NO_THROW(kin_info2.kinematics_plugin_info.fwd_plugin_infos.at("manipulator1"));
  EXPECT_EQ(kin_info2.kinematics_plugin_info.fwd_plugin_infos.at("manipulator1").plugins.size(), 1);
  EXPECT_NO_THROW(kin_info2.kinematics_plugin_info.fwd_plugin_infos.at("manipulator1").plugins.at("KDLFwdKinChain"));
  EXPECT_EQ(
      kin_info2.kinematics_plugin_info.fwd_plugin_infos.at("manipulator1").plugins.at("KDLFwdKinChain").class_name,
      "KDLFwdKinChainFactory");
  EXPECT_EQ(kin_info2.kinematics_plugin_info.fwd_plugin_infos.at("manipulator1").default_plugin, "KDLFwdKinChain");
  EXPECT_TRUE(kin_info2.kinematics_plugin_info.fwd_plugin_infos.at("manipulator1").plugins.at("KDLFwdKinChain").config);

  EXPECT_EQ(kin_info2.kinematics_plugin_info.inv_plugin_infos.size(),
            kin_info_msg.kinematics_plugin_info.group_inv_plugins.size());
  EXPECT_NO_THROW(kin_info2.kinematics_plugin_info.inv_plugin_infos.at("manipulator2"));
  EXPECT_EQ(kin_info2.kinematics_plugin_info.inv_plugin_infos.at("manipulator2").plugins.size(), 2);
  EXPECT_NO_THROW(kin_info2.kinematics_plugin_info.inv_plugin_infos.at("manipulator2").plugins.at("KDLInvKinChainLMA"));
  EXPECT_EQ(
      kin_info2.kinematics_plugin_info.inv_plugin_infos.at("manipulator2").plugins.at("KDLInvKinChainLMA").class_name,
      "KDLInvKinChainLMAFactory");
  EXPECT_EQ(kin_info2.kinematics_plugin_info.inv_plugin_infos.at("manipulator2").default_plugin, "KDLInvKinChainLMA");
  EXPECT_TRUE(
      kin_info2.kinematics_plugin_info.inv_plugin_infos.at("manipulator2").plugins.at("KDLInvKinChainLMA").config);

  EXPECT_EQ(kin_info2.kinematics_plugin_info.inv_plugin_infos.size(),
            kin_info_msg.kinematics_plugin_info.group_inv_plugins.size());
  EXPECT_NO_THROW(kin_info2.kinematics_plugin_info.inv_plugin_infos.at("manipulator2"));
  EXPECT_EQ(kin_info2.kinematics_plugin_info.inv_plugin_infos.at("manipulator2").plugins.size(), 2);
  EXPECT_NO_THROW(kin_info2.kinematics_plugin_info.inv_plugin_infos.at("manipulator2").plugins.at("KDLInvKinChainNR"));
  EXPECT_EQ(
      kin_info2.kinematics_plugin_info.inv_plugin_infos.at("manipulator2").plugins.at("KDLInvKinChainNR").class_name,
      "KDLInvKinChainNRFactory");
  EXPECT_TRUE(
      kin_info2.kinematics_plugin_info.inv_plugin_infos.at("manipulator2").plugins.at("KDLInvKinChainNR").config);
}

TEST_F(TesseractROSUtilsUnit, toRosJointTrajectory)  // NOLINT
{
  std::vector<std::string> joint_names{ "joint1", "joint2", "joint3", "joint4" };
  std::vector<tesseract::common::JointState> tesseract_joint_trajectory;
  tesseract::common::JointState tesseract_joint_state;

  trajectory_msgs::msg::JointTrajectory ros_joint_trajectory;
  trajectory_msgs::msg::JointTrajectoryPoint ros_joint_state;
  ros_joint_trajectory.joint_names = joint_names;

  tesseract::scene_graph::SceneState env_state;
  env_state.joints[joint_names[0]] = 0;
  env_state.joints[joint_names[1]] = 0;
  env_state.joints[joint_names[2]] = 1;
  env_state.joints[joint_names[3]] = 1;

  // point 1
  ros_joint_state.positions = std::vector<double>{ 40, 40, 2, 1 };
  ros_joint_state.velocities = std::vector<double>{ 0, 0, 0, 0 };
  ros_joint_state.accelerations = std::vector<double>{ 0, 0, 0, 0 };
  ros_joint_state.effort = std::vector<double>{ 0, 0, 0, 0 };

  tesseract_joint_state.joint_ids = { "joint1", "joint2", "joint3" };
  tesseract_joint_state.position.resize(3);
  tesseract_joint_state.position << 40, 40, 2;
  ros_joint_trajectory.points.push_back(ros_joint_state);
  tesseract_joint_trajectory.push_back(tesseract_joint_state);

  // point 2
  ros_joint_state.positions = std::vector<double>{ 40, 10, 2, 40.1 };
  ros_joint_state.velocities = std::vector<double>{ 0, 1, 0, 1 };
  ros_joint_state.accelerations = std::vector<double>{ 0, 1, 0, 1 };
  ros_joint_state.effort = std::vector<double>{ 0, 1, 0, 1 };

  tesseract_joint_state.joint_ids = { "joint2", "joint4" };
  tesseract_joint_state.position.resize(2);
  tesseract_joint_state.position << 10, 40.1;
  tesseract_joint_state.velocity.resize(2);
  tesseract_joint_state.velocity << 1, 1;
  tesseract_joint_state.acceleration.resize(2);
  tesseract_joint_state.acceleration << 1, 1;
  tesseract_joint_state.effort.resize(2);
  tesseract_joint_state.effort << 1, 1;
  ros_joint_trajectory.points.push_back(ros_joint_state);
  tesseract_joint_trajectory.push_back(tesseract_joint_state);

  trajectory_msgs::msg::JointTrajectory calculated_trajectory =
      tesseract_rosutils::toMsg(tesseract_joint_trajectory, env_state);

  EXPECT_EQ(ros_joint_trajectory, calculated_trajectory);
}

TEST_F(TesseractROSUtilsUnit, toRosJointTrajectoryOmitsMissingQuantities)  // NOLINT
{
  tesseract::scene_graph::SceneState env_state;
  env_state.joints["joint1"] = 0;
  env_state.joints["joint2"] = 0;

  tesseract::common::JointState state;
  state.joint_ids = { "joint1", "joint2" };
  state.position.resize(2);
  state.position << 1, 2;

  // Position only
  tesseract::common::JointTrajectory trajectory;
  trajectory.push_back(state);
  trajectory.push_back(state);

  trajectory_msgs::msg::JointTrajectory msg = tesseract_rosutils::toMsg(trajectory, env_state);
  ASSERT_EQ(msg.points.size(), 2U);
  for (const auto& point : msg.points)
  {
    EXPECT_EQ(point.positions, (std::vector<double>{ 1, 2 }));
    EXPECT_TRUE(point.velocities.empty());
    EXPECT_TRUE(point.accelerations.empty());
    EXPECT_TRUE(point.effort.empty());
  }

  // Velocity on the last state only: every point gets velocities, the other quantities stay empty
  state.velocity.resize(2);
  state.velocity << 3, 4;
  trajectory.push_back(state);

  msg = tesseract_rosutils::toMsg(trajectory, env_state);
  ASSERT_EQ(msg.points.size(), 3U);
  EXPECT_EQ(msg.points[0].velocities, (std::vector<double>{ 0, 0 }));
  EXPECT_EQ(msg.points[1].velocities, (std::vector<double>{ 0, 0 }));
  EXPECT_EQ(msg.points[2].velocities, (std::vector<double>{ 3, 4 }));
  for (const auto& point : msg.points)
  {
    EXPECT_TRUE(point.accelerations.empty());
    EXPECT_TRUE(point.effort.empty());
  }
}

TEST_F(TesseractROSUtilsUnit, FromMsgJointStateToJointValues)  // NOLINT
{
  sensor_msgs::msg::JointState msg;
  msg.name = { "joint_1", "joint_2" };
  msg.position = { 1.5, -0.25 };

  tesseract::scene_graph::SceneState::JointValues joints;
  EXPECT_TRUE(tesseract_rosutils::fromMsg(joints, msg));
  ASSERT_EQ(joints.size(), 2U);
  EXPECT_DOUBLE_EQ(joints.at("joint_1"), 1.5);
  EXPECT_DOUBLE_EQ(joints.at("joint_2"), -0.25);

  // A name/position size mismatch is rejected rather than silently truncated.
  sensor_msgs::msg::JointState bad_msg;
  bad_msg.name = { "joint_1", "joint_2" };
  bad_msg.position = { 1.5 };

  tesseract::scene_graph::SceneState::JointValues bad_joints;
  EXPECT_FALSE(tesseract_rosutils::fromMsg(bad_joints, bad_msg));
}

TEST_F(TesseractROSUtilsUnit, FromMsgStringDoublePairToJointValues)  // NOLINT
{
  std::vector<tesseract_msgs::msg::StringDoublePair> msg(2);
  msg[0].first = "joint_1";
  msg[0].second = 1.5;
  msg[1].first = "joint_2";
  msg[1].second = -0.25;

  tesseract::scene_graph::SceneState::JointValues joints;
  EXPECT_TRUE(tesseract_rosutils::fromMsg(joints, msg));
  ASSERT_EQ(joints.size(), 2U);
  EXPECT_DOUBLE_EQ(joints.at("joint_1"), 1.5);
  EXPECT_DOUBLE_EQ(joints.at("joint_2"), -0.25);
}

TEST_F(TesseractROSUtilsUnit, ToEigenOrdersByJointId)  // NOLINT
{
  sensor_msgs::msg::JointState msg;
  msg.name = { "joint_1", "joint_2", "joint_3" };
  msg.position = { 1.0, 2.0, 3.0 };

  const std::vector<tesseract::common::JointId> joint_ids{ "joint_3", "joint_1" };

  const Eigen::VectorXd position = tesseract_rosutils::toEigen(msg, joint_ids);
  ASSERT_EQ(position.size(), 2);
  EXPECT_DOUBLE_EQ(position[0], 3.0);
  EXPECT_DOUBLE_EQ(position[1], 1.0);
}

TEST(TesseractROSPlottingUnit, MarkersReachLateSubscribersWithLatestTFStamp)  // NOLINT
{
  rclcpp::init(0, nullptr);
  {
    tesseract_rosutils::ROSPlotting plotter("base_link", "plotting_unit");
    plotter.plotMarker(tesseract::visualization::AxisMarker(Eigen::Isometry3d::Identity()));

    // Subscribe only after the marker was published
    auto node = std::make_shared<rclcpp::Node>("plotting_unit_subscriber");
    visualization_msgs::msg::MarkerArray::ConstSharedPtr received;
    auto subscription = node->create_subscription<visualization_msgs::msg::MarkerArray>(
        "plotting_unit/display_axes",
        rclcpp::QoS(20).transient_local(),
        [&received](visualization_msgs::msg::MarkerArray::ConstSharedPtr msg) { received = std::move(msg); });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (received == nullptr && std::chrono::steady_clock::now() < deadline)
      executor.spin_once(std::chrono::milliseconds(100));

    EXPECT_NE(received, nullptr);
    if (received != nullptr)
    {
      EXPECT_EQ(received->markers.size(), 3U);
      for (const auto& marker : received->markers)
      {
        EXPECT_EQ(marker.header.stamp.sec, 0);
        EXPECT_EQ(marker.header.stamp.nanosec, 0U);
      }
    }
  }
  rclcpp::shutdown();
}

TEST(TesseractROSInternalNodeUnit, KeepsItsNameWhenTheProcessIsRenamed)  // NOLINT
{
  // This is what a launch file passes when it sets the name of a node and remaps a topic
  const std::vector<const char*> args{ "unit", "--ros-args", "-r", "__node:=renamed", "-r", "from:=to" };
  rclcpp::init(static_cast<int>(args.size()), args.data());
  {
    EXPECT_STREQ(std::make_shared<rclcpp::Node>("regular")->get_name(), "renamed");

    auto node_1 = tesseract_rosutils::createInternalNode("internal_1", "/ns");
    auto node_2 = tesseract_rosutils::createInternalNode("internal_2", "/ns");
    EXPECT_STREQ(node_1->get_fully_qualified_name(), "/ns/internal_1");
    EXPECT_STREQ(node_2->get_fully_qualified_name(), "/ns/internal_2");

    // Other remappings still apply
    auto publisher = node_1->create_publisher<visualization_msgs::msg::MarkerArray>("from", rclcpp::QoS(1));
    EXPECT_STREQ(publisher->get_topic_name(), "/ns/to");
  }
  rclcpp::shutdown();
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
