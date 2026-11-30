#include <rclcpp/rclcpp.hpp>
#include <example_interfaces/srv/add_two_ints.hpp>
#include <string>
#include <vector>
#include <tf2/utils.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <chrono>
#include <thread>
#include <cmath>
#include <std_msgs/msg/string.hpp>

struct Position {
    double x;
    double y;
};

std::vector<Position> positionList;

class XiaDanServer : public rclcpp::Node {
public:
    XiaDanServer(std::string name) : Node(name) {
        this->declare_parameter("linear_speed", linear_speed);
        this->declare_parameter("angular_speed", angular_speed);
        srv_ = this->create_service<example_interfaces::srv::AddTwoInts>(
            "xiadan_srv",
                std::bind(&XiaDanServer::handleXiaDan, this,
                std::placeholders::_1, std::placeholders::_2));
        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        qianshou_pub_ = this->create_publisher<std_msgs::msg::String>("/qianshou", 10);

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", rclcpp::SensorDataQoS(),
            std::bind(&XiaDanServer::odomCallback, this, std::placeholders::_1)
        );

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100), std::bind(&XiaDanServer::timerCallback, this)
        );
        
    }

private:
    std::thread *worker = NULL;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr qianshou_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;  
    rclcpp::Service<example_interfaces::srv::AddTwoInts>::SharedPtr srv_;
    double angular;
    double yaw_;
    double angular_speed = 0.6;
    double linear_speed = 20;
    bool robotIsRun = false;
    Position current_position_{0, 0};
    Position mubiao_position_{0, 0};
    int subIndex = 0;
    int finishIndex = 0;

    bool detectYRight(double y) {
        return current_position_.y > y - 0.5 && current_position_.y < y + 0.5;
    }

    bool detectXRight(double x) {
        return current_position_.x > x - 0.5 && current_position_.x < x + 0.5;
    }

    void runRobot()
    {
        robotIsRun = true;
        while(positionList.size() != 0) {
            Position pos = positionList.at(0);
            RCLCPP_INFO(this->get_logger(), "aaaa");
            mubiao_position_.x = pos.x;
            mubiao_position_.y = pos.y;
            movePos(pos.x, pos.y);
            positionList.erase(positionList.begin());
            ++finishIndex;
            std_msgs::msg::String msg;
            msg.data = std::to_string((int)mubiao_position_.x)
                + "," 
                + std::to_string((int)mubiao_position_.y)
                + ","
                + std::to_string(finishIndex);
            qianshou_pub_->publish(msg);
            RCLCPP_INFO(this->get_logger(), "签收，剩余%ld个", positionList.size());
        }
        robotIsRun = false;
    }

    void moveXLine(int x) 
    {
        setVel(0, 0);
        rolling(0);
        while (!detectXRight(x))
        {
            double d = x - current_position_.x;
            if (d > 0) {
                setVel(linear_speed, 0);
            }
            else {
                setVel(-linear_speed, 0);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        
    }

    void movePos(int x, int y) 
    {
        while (!detectXRight(x) || !detectYRight(y))
        {
            moveXLine(x);
            moveYLine(y);
        }
        setVel(0, 0);
    }

    void moveYLine(double y) 
    {
        setVel(0, 0);
        rolling(90);
        while (!detectYRight(y))
        {   
            double d = y - current_position_.y;
            if (d > 0) {
                setVel(linear_speed, 0);
            }
            else {
                setVel(-linear_speed, 0);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        
    }

    void rolling(double angle)
    {
        double yaw = yaw_ / (2 * M_PI) * 360;
        while (yaw < angle - 0.5 || yaw > angle + 0.5)
        {
            if (angle > yaw) {
                if (std::abs(angle - yaw) > 10) {
                    setVel(0, angular_speed);
                }
                else {
                    setVel(0, angular_speed / 3);
                }
            }
            else {
                if (std::abs(angle - yaw) > 10) {
                    setVel(0, -angular_speed);
                }
                else {
                    setVel(0, -angular_speed / 3);
                }
            }
            
            yaw = yaw_ / (2 * M_PI) * 360;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    void timerCallback()
    {
        double new_linear_speed, new_angular_speed;
        this->get_parameter("linear_speed", new_linear_speed);
        this->get_parameter("angular_speed", new_angular_speed);
        if (new_linear_speed != linear_speed) {
            RCLCPP_INFO(this->get_logger(), "linear change: %.3f->%.3f", linear_speed, new_linear_speed);
            linear_speed = new_linear_speed;
            
        }
        if (new_angular_speed != angular_speed) {
            RCLCPP_INFO(this->get_logger(), "angular change: %.3f->%.3f", angular_speed, new_angular_speed);
            angular_speed = new_angular_speed;
        }
    }

    void setPos() 
    {
        
    }

    void setVel(double linear, double angular) 
    {
        geometry_msgs::msg::Twist msg;
        msg.linear.x  = linear;    
        msg.angular.z = angular;   
        cmd_pub_->publish(msg);
        double distance = std::pow(
            std::pow(current_position_.x - mubiao_position_.x, 2) 
            + std::pow(current_position_.y - mubiao_position_.y, 2), 
            0.5);
        RCLCPP_INFO(this->get_logger(), "x:%.3f, y:%.3f yaw_:%.3f distance: %.3f", current_position_.x, current_position_.y, yaw_ / (2 * M_PI) * 360, distance);
    }

    static double quat_to_yaw(double x, double y, double z, double w)
    {
        return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        double x = msg->pose.pose.position.x;
        double y = msg->pose.pose.position.y;
        const auto & o = msg->pose.pose.orientation;
        yaw_ = quat_to_yaw(o.x, o.y, o.z, o.w);
        current_position_.x = x;
        current_position_.y = y;
        //RCLCPP_INFO(this->get_logger(), "x:%.3f, y:%.3f yaw_:%.3f", x, y, yaw_ / (2 * M_PI) * 360);
    }

    // 服务回调函数：只负责更新目标位置
    void handleXiaDan(
        const std::shared_ptr<example_interfaces::srv::AddTwoInts::Request> request,
        std::shared_ptr<example_interfaces::srv::AddTwoInts::Response> response) {
        ++subIndex;

        RCLCPP_INFO(this->get_logger(), "收到下单请求: x=%ld, y=%ld id=%d", request->a, request->b, subIndex);

        Position pos;
        pos.x = static_cast<int>(request->a);
        pos.y = static_cast<int>(request->b);
        positionList.push_back(pos);
        
        
        RCLCPP_INFO(this->get_logger(), "已更新目标位置，队列数量：%ld", positionList.size());

        if (!robotIsRun) {
            if (worker) {
                if (worker->joinable()) {
                    worker->detach();
                }
                delete worker;
            }
            worker = new std::thread(&XiaDanServer::runRobot, this);
        }
        
        response->sum = subIndex;
    }
};
/*class XiaDanServer: public rclcpp::Node {
public:
    XiaDanServer(std::string name): Node(name) {
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
        xiaDanServer = this->create_service<example_interfaces::srv::AddTwoInts>(
            "xiadan_srv",
            std::bind(&XiaDanServer::handleXiaDan, 
                this,
                std::placeholders::_1, std::placeholders::_2));
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&XiaDanServer::publishTF, this));
        transform.header.stamp = this->now();
        transform.header.frame_id = "odom";
        transform.child_frame_id = "base_link";
        auto quat = tf2::Quaternion();
        quat.setRPY(0, 0, 0);
        transform.transform.rotation.x = quat.x();
        transform.transform.rotation.y = quat.y();
        transform.transform.rotation.z = quat.z();
        transform.transform.rotation.w = quat.w();
    }
private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Service<example_interfaces::srv::AddTwoInts>::SharedPtr xiaDanServer;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    geometry_msgs::msg::TransformStamped transform;
    Position current_position_{0, 0};

    void publishTF() {
        transform.header.stamp = this->now();
        transform.transform.translation.x = current_position_.x;
        transform.transform.translation.y = current_position_.y;
        transform.transform.translation.z = 0.0;
        tf_broadcaster_->sendTransform(transform);
    }

    void robotRun() {
        for (auto i: positionList) {
            transform.header.stamp = this->now();
            transform.transform.translation.x = i.x;
            transform.transform.translation.y = i.y;
            transform.transform.translation.z = 0.0;
            tf_broadcaster_->sendTransform(transform);
            std::cout << "x" << i.x << " y" << i.y << std::endl;
        }
    }

    void handleXiaDan(
        const std::shared_ptr<example_interfaces::srv::AddTwoInts::Request> request,
        std::shared_ptr<example_interfaces::srv::AddTwoInts::Response> response) {
            RCLCPP_INFO(this->get_logger(), "x: %ld y: %ld", request->a, request->b);
        current_position_.x = static_cast<int>(request->a);
        current_position_.y = static_cast<int>(request->b);
    }
};*/

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto xiaDanServerNode = std::make_shared<XiaDanServer>("xiadan_server");
    rclcpp::spin(xiaDanServerNode);
    rclcpp::shutdown();
    return 0;
}