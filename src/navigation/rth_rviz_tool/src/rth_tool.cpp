#include "rth_rviz_tool/rth_tool.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/tool_manager.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace rth_rviz_tool
{

DocStationRthTool::DocStationRthTool()
{
  shortcut_key_ = 'h';
}

void DocStationRthTool::onInitialize()
{
  setName("Doc-station");

  auto node_abs = context_->getRosNodeAbstraction().lock();
  if (!node_abs) {
    return;
  }
  node_ = node_abs->get_raw_node();
  pub_ = node_->create_publisher<std_msgs::msg::Empty>(
    "/drone/goto/rth",
    rclcpp::QoS(1).reliable());
}

void DocStationRthTool::activate()
{
  if (pub_) {
    std_msgs::msg::Empty msg;
    pub_->publish(msg);
    if (node_) {
      RCLCPP_INFO(
        node_->get_logger(),
        "Doc-station toolbar button → /drone/goto/rth");
    }
  }
  // Momentary button — revert to default tool right after firing so the
  // cursor does not stay in "Doc-station mode".
  auto tm = context_->getToolManager();
  if (tm) {
    tm->setCurrentTool(tm->getDefaultTool());
  }
}

void DocStationRthTool::deactivate()
{
}

}  // namespace rth_rviz_tool

PLUGINLIB_EXPORT_CLASS(rth_rviz_tool::DocStationRthTool, rviz_common::Tool)
