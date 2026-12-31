#include <algorithm>
#include <cmath>
#include <memory>

#include <QGridLayout>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QDoubleSpinBox>
#include <QVBoxLayout>

#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rviz_common/panel.hpp>

namespace aiot_autocar_rviz_panel
{
class ControlPanel : public rviz_common::Panel
{
  Q_OBJECT
public:
  explicit ControlPanel(QWidget * parent = nullptr) : rviz_common::Panel(parent)
  {
    auto * root = new QVBoxLayout;
    auto * title = new QLabel("AIoT AutoCar controls");
    title->setStyleSheet("font-weight: 700; font-size: 16px;");
    root->addWidget(title);
    status_ = new QLabel("Waiting for Nav2 action server");
    root->addWidget(status_);

    auto * drive = new QGridLayout;
    auto * forward = new QPushButton("▲\nForward");
    auto * reverse = new QPushButton("▼\nReverse");
    auto * left = new QPushButton("◀\nLeft");
    auto * right = new QPushButton("▶\nRight");
    auto * stop = new QPushButton("STOP");
    stop->setStyleSheet("background:#a52a2a;color:white;font-weight:bold;");
    drive->addWidget(forward, 0, 1);
    drive->addWidget(left, 1, 0);
    drive->addWidget(stop, 1, 1);
    drive->addWidget(right, 1, 2);
    drive->addWidget(reverse, 2, 1);
    root->addLayout(drive);
    connect(forward, &QPushButton::pressed, this, [this]() { set_drive(1, 0); });
    connect(reverse, &QPushButton::pressed, this, [this]() { set_drive(-1, 0); });
    connect(left, &QPushButton::pressed, this, [this]() { set_drive(0, 1); });
    connect(right, &QPushButton::pressed, this, [this]() { set_drive(0, -1); });
    for (auto * button : {forward, reverse, left, right}) {
      connect(button, &QPushButton::released, this, [this]() { set_drive(0, 0); });
    }
    connect(stop, &QPushButton::clicked, this, [this]() {
      set_drive(0, 0);
      if (action_client_) action_client_->async_cancel_all_goals();
      status_->setText("Stopped; cancel requested");
    });

    auto * goal = new QGridLayout;
    goal->addWidget(new QLabel("Goal x (m)"), 0, 0);
    goal->addWidget(new QLabel("Goal y (m)"), 1, 0);
    goal->addWidget(new QLabel("Heading (deg)"), 2, 0);
    x_ = make_spin(-20, 20, 0.1, 2.0);
    y_ = make_spin(-20, 20, 0.1, -2.0);
    yaw_ = make_spin(-180, 180, 5, 0);
    goal->addWidget(x_, 0, 1); goal->addWidget(y_, 1, 1); goal->addWidget(yaw_, 2, 1);
    root->addLayout(goal);
    auto * send = new QPushButton("Navigate to goal");
    root->addWidget(send);
    connect(send, &QPushButton::clicked, this, [this]() { send_goal(); });
    root->addStretch(1);
    setLayout(root);

    node_ = std::make_shared<rclcpp::Node>("aiot_autocar_rviz_control_panel");
    velocity_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    action_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
      node_, "/navigate_to_pose");
    auto * ros_timer = new QTimer(this);
    connect(ros_timer, &QTimer::timeout, this, [this]() { rclcpp::spin_some(node_); });
    ros_timer->start(20);
    auto * drive_timer = new QTimer(this);
    connect(drive_timer, &QTimer::timeout, this, [this]() { publish_drive(); });
    drive_timer->start(100);
  }

private:
  static QDoubleSpinBox * make_spin(double min, double max, double step, double value)
  {
    auto * box = new QDoubleSpinBox;
    box->setRange(min, max); box->setSingleStep(step); box->setValue(value);
    box->setKeyboardTracking(false);
    return box;
  }
  void set_drive(double linear, double angular)
  {
    if (linear != 0.0 || angular != 0.0) action_client_->async_cancel_all_goals();
    linear_ = linear; angular_ = angular; publish_drive();
  }
  void publish_drive()
  {
    if (!velocity_pub_) return;
    geometry_msgs::msg::Twist msg;
    msg.linear.x = linear_ * 0.25;
    msg.angular.z = angular_ * 0.5;
    velocity_pub_->publish(msg);
  }
  void send_goal()
  {
    if (!action_client_->wait_for_action_server(std::chrono::milliseconds(100))) {
      status_->setText("Nav2 is not ready (/navigate_to_pose unavailable)"); return;
    }
    nav2_msgs::action::NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = node_->get_clock()->now();
    goal.pose.pose.position.x = x_->value();
    goal.pose.pose.position.y = y_->value();
    const double half = yaw_->value() * 3.141592653589793 / 360.0;
    goal.pose.pose.orientation.z = std::sin(half);
    goal.pose.pose.orientation.w = std::cos(half);
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions options;
    options.result_callback = [this](const auto & result) {
      if (result.code == rclcpp_action::ResultCode::SUCCEEDED) status_->setText("Goal reached");
      else status_->setText("Navigation ended; check Nav2 status");
    };
    action_client_->async_send_goal(goal, options);
    status_->setText("Goal sent to Nav2");
  }
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_pub_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr action_client_;
  QLabel * status_{};
  QDoubleSpinBox * x_{}; QDoubleSpinBox * y_{}; QDoubleSpinBox * yaw_{};
  double linear_{0}; double angular_{0};
};
}

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(aiot_autocar_rviz_panel::ControlPanel, rviz_common::Panel)

#include "control_panel.moc"
