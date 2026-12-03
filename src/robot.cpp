#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <random>
#include <cstdint>
#include <cmath>
#include <tf2_ros/static_transform_broadcaster.h>
#include <vector>
#include <string>

class RobotDriver : public rclcpp::Node
{
public:
    RobotDriver() : Node("robot_driver"), x_(0.0), y_(0.0), yaw_(0.0),
                                    vx_(0.0), wz_(0.0)
    {
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
        this->declare_parameter<double>("cmd_vel_timeout", 0.5);
        this->declare_parameter<int>("publish_time", 50);

        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
        publishStaticTF();

        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, std::bind(&RobotDriver::cmdCallback, this, std::placeholders::_1));

        /*timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50), std::bind(&RobotDriver::update, this));*/
        speed_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100), std::bind(&RobotDriver::move, this));

        tf.header.stamp        = this->now();
        tf.header.frame_id = "odom";
        tf.child_frame_id    = "base_link";
        auto quat = tf2::Quaternion();
        quat.setRPY(0, 0, 0);
        tf.transform.rotation.x = quat.x();
        tf.transform.rotation.y = quat.y();
        tf.transform.rotation.z = quat.z();
        tf.transform.rotation.w = quat.w();

        publishThread = new std::thread(&RobotDriver::update, this);
    }

private:
    void publishStaticTF() {
            auto make_static = [this](const std::string & parent,
                                const std::string & child,
                                double x, double y, double z,
                                double roll, double pitch, double yaw)
        {
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp    = this->now();
            t.header.frame_id = parent;
            t.child_frame_id  = child;

            t.transform.translation.x = x;
            t.transform.translation.y = y;
            t.transform.translation.z = z;

            tf2::Quaternion q;
            q.setRPY(roll, pitch, yaw);
            t.transform.rotation.x = q.x();
            t.transform.rotation.y = q.y();
            t.transform.rotation.z = q.z();
            t.transform.rotation.w = q.w();
            return t;
        };

        std::vector<geometry_msgs::msg::TransformStamped> statics;
        statics.push_back(make_static(
            "base_link", "lidar_link",
            lidar_x,
            lidar_y,
            lidar_z,
            0.0, 0.0, 0.0));

        statics.push_back(make_static(
            "base_link", "imu_link",
            imu_x,
            imu_y,
            imu_z,
            0.0, 0.0, 0.0));

        static_broadcaster_->sendTransform(statics);
    }

    double getRand() {
        bool isZheng = rand() % 2;
        if (isZheng)
        {
            return (rand() % 100) / 100.0 / 50;
        }
        return -(rand() % 100) / 100.0/ 50;
    }

    void cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        vx_ = msg->linear.x;
        wz_ = msg->angular.z;
        last_cmd_time_ = this->get_clock()->now();
    }

    void move()
    {
        const double dt = 0.05;

        const double timeout = this->get_parameter("cmd_vel_timeout").as_double();
        if ((this->get_clock()->now() - last_cmd_time_).seconds() > timeout) {
            vx_ = 0.0;
            wz_ = 0.0;
        }

        const double v = vx_;
        const double w = wz_;

        yaw_ += w * dt + getRand() / 10;
        if (v) {
            x_     += v * std::cos(yaw_) * dt + getRand();
            y_     += v * std::sin(yaw_) * dt + getRand();
        }
    }

    void update()
    {
        while(1) {
            const rclcpp::Time now = this->get_clock()->now();
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, yaw_);

            auto odom = nav_msgs::msg::Odometry();
            odom.header.stamp        = now;
            odom.header.frame_id = "odom";
            odom.child_frame_id    = "base_link";
            odom.pose.pose.position.x = x_;
            odom.pose.pose.position.y = y_;
            odom.pose.pose.position.z = 0.0;
            odom.pose.pose.orientation.x = q.x();
            odom.pose.pose.orientation.y = q.y();
            odom.pose.pose.orientation.z = q.z();
            odom.pose.pose.orientation.w = q.w();
            odom.twist.twist.linear.x    = vx_; 
            odom.twist.twist.angular.z = wz_;
            odom_pub_->publish(odom);

            
            tf.header.stamp = this->now();
            tf.transform.translation.x = x_;
            tf.transform.translation.y = y_;
            tf.transform.translation.z = 0.0;
            tf.transform.rotation.x = q.x();
            tf.transform.rotation.y = q.y();
            tf.transform.rotation.z = q.z();
            tf.transform.rotation.w = q.w();
            tf_broadcaster_->sendTransform(tf);
            std::this_thread::sleep_for(std::chrono::milliseconds(this->get_parameter("publish_time").as_int()));
        }
    }

    double x_, y_, yaw_;
    double vx_, wz_;
    std::thread *publishThread = NULL;
    geometry_msgs::msg::TransformStamped tf;
    rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr speed_timer_;
    double lidar_x = 0.15;
    double lidar_y = 0.0;
    double lidar_z = 0.2;
    double imu_x = 0.0;
    double imu_y = 0.0;
    double imu_z = 0.0;
};

int main(int argc, char * argv[])
{
    srand(time(0));
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotDriver>());
    rclcpp::shutdown();
    return 0;
}