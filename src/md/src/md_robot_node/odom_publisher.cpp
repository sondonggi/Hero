#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Quaternion.h"
#include "md/msg/md_robot_msg1.hpp"
#include <cmath>

class OdomPublisher : public rclcpp::Node {
public:
    OdomPublisher()
    : Node("odom_publisher"), x_(0.0), y_(0.0), theta_(0.0),
      prev_left_ticks_(0), prev_right_ticks_(0),
      current_left_ticks_(0), current_right_ticks_(0),
      first_msg_received_(false)
    {
        //clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);

        // 파라미터 선언 및 읽기
        this->declare_parameter("wheel_radius", 0.09);
        this->declare_parameter("wheel_length", 0.584);
        this->declare_parameter("reduction", 4.33);
        this->declare_parameter("encoder_ppr", 1280);

        this->get_parameter("wheel_radius", wheel_radius_);
        this->get_parameter("wheel_length", wheel_base_);
        this->get_parameter("reduction", gear_ratio_);
        this->get_parameter("encoder_ppr", encoder_ppr_);

        tick_to_meter_ = 2 * M_PI * wheel_radius_ / (encoder_ppr_ * gear_ratio_);

	odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("wheel/odom", 10);

        sub_ = this->create_subscription<md::msg::MdRobotMsg1>(
            "/md_robot_message1", 10,
            std::bind(&OdomPublisher::msg_callback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(std::chrono::milliseconds(100),
            std::bind(&OdomPublisher::update_odom, this));

        //last_time_ = clock_->now();
        last_time_ = this->now();
    }

private:
    void msg_callback(const md::msg::MdRobotMsg1::SharedPtr msg) {
        current_left_ticks_ = msg->motor1_pos;
        current_right_ticks_ = msg->motor2_pos;
        //current_time_ = clock_->now();
        current_time_ = this->now();
        first_msg_received_ = true;

//        RCLCPP_INFO(this->get_logger(), "callback - L:%d R:%d", current_left_ticks_, current_right_ticks_);
    }

    void update_odom() {
        if (!first_msg_received_)
            return;

        double dt = (current_time_ - last_time_).seconds();
        if (dt <= 0.0) return;

        int delta_left_ticks = current_left_ticks_ - prev_left_ticks_;
        int delta_right_ticks = current_right_ticks_ - prev_right_ticks_;

        double delta_left = delta_left_ticks * tick_to_meter_;
        double delta_right = delta_right_ticks * tick_to_meter_;

        double delta_s = (delta_right + delta_left) / 2.0;
        double delta_theta = (delta_right - delta_left) / wheel_base_;

        x_ += delta_s * cos(theta_ + delta_theta / 2.0);
        y_ += delta_s * sin(theta_ + delta_theta / 2.0);
        theta_ += delta_theta;

        tf2::Quaternion q;
        q.setRPY(0, 0, theta_);

        auto now_time = this->now();
        
        auto odom_msg = nav_msgs::msg::Odometry();
        //odom_msg.header.stamp = current_time_;
        odom_msg.header.stamp = now_time;
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_link";

        odom_msg.pose.pose.position.x = x_;
        odom_msg.pose.pose.position.y = y_;
        odom_msg.pose.pose.orientation.x = q.x();
        odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z();
        odom_msg.pose.pose.orientation.w = q.w();

        odom_msg.twist.twist.linear.x = delta_s / dt;
        odom_msg.twist.twist.angular.z = delta_theta / dt;

        odom_pub_->publish(odom_msg);

        // odom->base_link TF is published by pcd_relocalization_node (FAST-LIO2 based)
        // geometry_msgs::msg::TransformStamped tf_msg;
        // tf_msg.header.stamp = now_time;
        // tf_msg.header.frame_id = "odom";
        // tf_msg.child_frame_id = "base_link";
        // tf_msg.transform.translation.x = x_;
        // tf_msg.transform.translation.y = y_;
        // tf_msg.transform.translation.z = 0.0;
        // tf_msg.transform.rotation = odom_msg.pose.pose.orientation;
        // if (!tf_broadcaster_)
        //     tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
        // tf_broadcaster_->sendTransform(tf_msg);

        // 상태 업데이트
        prev_left_ticks_ = current_left_ticks_;
        prev_right_ticks_ = current_right_ticks_;
        last_time_ = current_time_;
    }

    // 상태 변수
    double x_, y_, theta_;
    int prev_left_ticks_, prev_right_ticks_;
    int current_left_ticks_, current_right_ticks_;
    bool first_msg_received_;

    rclcpp::Time current_time_, last_time_;
    rclcpp::Clock::SharedPtr clock_;

    // 파라미터
    double wheel_radius_;
    double wheel_base_;
    double gear_ratio_;
    int encoder_ppr_;
    double tick_to_meter_;

    // ROS 객체
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Subscription<md::msg::MdRobotMsg1>::SharedPtr sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdomPublisher>());
    rclcpp::shutdown();
    return 0;
}

