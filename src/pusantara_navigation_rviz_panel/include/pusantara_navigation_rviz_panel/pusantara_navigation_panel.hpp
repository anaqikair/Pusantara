#ifndef PUSANTARA_NAVIGATION_RVIZ_PANEL__PUSANTARA_NAVIGATION_PANEL_HPP_
#define PUSANTARA_NAVIGATION_RVIZ_PANEL__PUSANTARA_NAVIGATION_PANEL_HPP_

#include <memory>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

namespace pusantara_navigation_rviz_panel
{
class PusantaraNavigationPanel : public rviz_common::Panel
{
  Q_OBJECT
public:
  explicit PusantaraNavigationPanel(QWidget * parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void enableExploration();
  void disableExploration();

private:
  void publishExploration(bool enabled);
  QLabel * status_label_;
  QPushButton * enable_button_;
  QPushButton * disable_button_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr exploration_pub_;
};
}  // namespace pusantara_navigation_rviz_panel

#endif
