#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_ros/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

namespace gazebo
{
class FlifltbotForkLift : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    ros_node_ = gazebo_ros::Node::Get(sdf);

    const std::string joint_name = sdf->HasElement("joint_name")
      ? sdf->GetElement("joint_name")->Get<std::string>() : "fork_lift_joint";
    command_topic_ = sdf->HasElement("command_topic")
      ? sdf->GetElement("command_topic")->Get<std::string>() : "/flifltbot/fork_height/command";
    state_topic_ = sdf->HasElement("state_topic")
      ? sdf->GetElement("state_topic")->Get<std::string>() : "/flifltbot/fork_height/state";
    kp_ = sdf->HasElement("kp") ? sdf->GetElement("kp")->Get<double>() : 6000.0;
    kd_ = sdf->HasElement("kd") ? sdf->GetElement("kd")->Get<double>() : 500.0;

    joint_ = model_->GetJoint(joint_name);
    if (!joint_) {
      gzerr << "FlifltbotForkLift: joint '" << joint_name << "' not found\n";
      return;
    }

    target_ = joint_->Position(0);

    command_sub_ = ros_node_->create_subscription<std_msgs::msg::Float64>(
      command_topic_, rclcpp::QoS(10),
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        if (!std::isfinite(msg->data)) {
          return;
        }
        target_ = std::clamp(msg->data, lower_limit_, upper_limit_);
      });

    state_pub_ = ros_node_->create_publisher<std_msgs::msg::Float64>(state_topic_, rclcpp::QoS(10));

    update_connection_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&FlifltbotForkLift::OnUpdate, this));
  }

private:
  void OnUpdate()
  {
    if (!joint_) {
      return;
    }

    const double q = joint_->Position(0);
    const double dq = joint_->GetVelocity(0);
    const double error = target_ - q;
    const double effort = std::clamp(kp_ * error - kd_ * dq, -12000.0, 12000.0);
    joint_->SetForce(0, effort);

    if (state_pub_ && ros_node_->get_clock()->now().nanoseconds() - last_pub_ns_ > 20000000) {
      std_msgs::msg::Float64 msg;
      msg.data = q;
      state_pub_->publish(msg);
      last_pub_ns_ = ros_node_->get_clock()->now().nanoseconds();
    }
  }

  physics::ModelPtr model_;
  physics::JointPtr joint_;
  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr command_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr state_pub_;
  event::ConnectionPtr update_connection_;

  std::string command_topic_;
  std::string state_topic_;
  double kp_{6000.0};
  double kd_{500.0};
  double lower_limit_{0.0};
  double upper_limit_{0.80};
  double target_{0.0};
  int64_t last_pub_ns_{0};
};

GZ_REGISTER_MODEL_PLUGIN(FlifltbotForkLift)
}  // namespace gazebo
