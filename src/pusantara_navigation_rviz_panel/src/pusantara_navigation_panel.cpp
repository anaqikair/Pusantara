#include "pusantara_navigation_rviz_panel/pusantara_navigation_panel.hpp"
#include <pluginlib/class_list_macros.hpp>

namespace pusantara_navigation_rviz_panel
{
PusantaraNavigationPanel::PusantaraNavigationPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * layout = new QVBoxLayout;
  status_label_ = new QLabel("Exploration command: not sent");
  enable_button_ = new QPushButton("Enable exploration");
  disable_button_ = new QPushButton("Disable exploration");
  layout->addWidget(status_label_);
  layout->addWidget(enable_button_);
  layout->addWidget(disable_button_);
  setLayout(layout);
  connect(enable_button_, SIGNAL(clicked()), this, SLOT(enableExploration()));
  connect(disable_button_, SIGNAL(clicked()), this, SLOT(disableExploration()));
}

void PusantaraNavigationPanel::onInitialize()
{
  node_ = std::make_shared<rclcpp::Node>("pusantara_rviz_navigation_panel");
  exploration_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/exploration/enable", 10);
}

void PusantaraNavigationPanel::publishExploration(bool enabled)
{
  if (!exploration_pub_) {
    status_label_->setText("ROS publisher is not initialized");
    return;
  }
  std_msgs::msg::Bool message;
  message.data = enabled;
  exploration_pub_->publish(message);
  status_label_->setText(enabled ? "Exploration enable requested" : "Exploration disable requested");
}

void PusantaraNavigationPanel::enableExploration() { publishExploration(true); }
void PusantaraNavigationPanel::disableExploration() { publishExploration(false); }
}  // namespace pusantara_navigation_rviz_panel

PLUGINLIB_EXPORT_CLASS(
  pusantara_navigation_rviz_panel::PusantaraNavigationPanel,
  rviz_common::Panel)
