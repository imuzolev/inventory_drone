#ifndef RTH_RVIZ_TOOL__RTH_TOOL_HPP_
#define RTH_RVIZ_TOOL__RTH_TOOL_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/tool.hpp>
#include <std_msgs/msg/empty.hpp>

namespace rth_rviz_tool
{

// One-click RViz2 toolbar button. Activation publishes std_msgs/Empty
// on /drone/goto/rth and immediately reverts to the default tool so the
// button behaves like a momentary push-button rather than a mode switch.
class DocStationRthTool : public rviz_common::Tool
{
  Q_OBJECT

public:
  DocStationRthTool();
  ~DocStationRthTool() override = default;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_;
};

}  // namespace rth_rviz_tool

#endif  // RTH_RVIZ_TOOL__RTH_TOOL_HPP_
