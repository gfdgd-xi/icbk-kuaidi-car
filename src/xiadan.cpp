#include <rclcpp/rclcpp.hpp>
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
#include "kuaidi_cpp/srv/xia_dan.hpp"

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
        srv_ = this->create_service<kuaidi_cpp::srv::XiaDan>(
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
    rclcpp::Service<kuaidi_cpp::srv::XiaDan>::SharedPtr srv_;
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
        return current_position_.y > y - 0.05 && current_position_.y < y + 0.05;
    }

    bool detectXRight(double x) {
        return current_position_.x > x - 0.05 && current_position_.x < x + 0.05;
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
            msg.data = std::to_string((double)mubiao_position_.x)
                + "," 
                + std::to_string((double)mubiao_position_.y)
                + ","
                + std::to_string(finishIndex);
            qianshou_pub_->publish(msg);
            RCLCPP_INFO(this->get_logger(), "签收，剩余%ld个", positionList.size());
        }
        robotIsRun = false;
    }

    void move(double x, double y)
    {
        setVel(0, 0);
        while (!detectXRight(x) || !detectYRight(y))
        {
            double dx = x - current_position_.x;
            double dy = y - current_position_.y;
            double angle = 0;
            angle = std::atan2(dy, dx) * 180.0 / M_PI;
            double distance = calcDistance();
            double speed = linear_speed;
            double yaw = yaw_ / (2.0 * M_PI) * 360.0;
            double angular;
            // 处理目标在机器人正后方的情况
            /*if (((angle < 90 && angle > -90 && (yaw > 90 || yaw < -90))
                || (yaw < 90 && yaw> -90 && (angle > 90 || angle < -90))
            ) && std::abs(angle - yaw) > 90) {
                // 如果与目标方向的角度差的太多，则全部强制指定往一个方向转
                // 避免符号一直变化导致打架的问题
                angular = angular_speed;
            }
            else if (std::abs(angle - yaw) > 180) {
                angular = angular_speed;
            } else {
                angular = angular_speed / 180.0 * (angle - yaw);
            }*/
            if (std::abs(angle - yaw) >= 180) {
                angular = angular_speed / 180.0 * (yaw - angle);
            }
            else {
                angular = angular_speed / 180.0 * (angle - yaw);
            }
            RCLCPP_INFO(this->get_logger(), "now angle: %.3f yaw: %.3f", angle, yaw);
            if (distance < 1) {
                speed = linear_speed / 3;
            }
            setVel(speed, angular);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        
    }

    /*void move(double x, double y)
    {
        setVel(0, 0);
        double dx = x - current_position_.x;
        double dy = y - current_position_.y;
        double angle = std::atan2(dy, dx) * 180.0 / M_PI;
        bool detectX = (std::abs(dx) > std::abs(dy));
        bool symbolX = (x > current_position_.x);
        bool symbolY = (y > current_position_.y);
        rolling(angle);
        setVel(0, 0);
        while ((detectX && !detectXRight(x)) || (!detectX && !detectYRight(y)))
        {
            if (detectX) {
                double symbol = (x > current_position_.x);
                if (symbol == symbolX) {
                    setVel(linear_speed, 0);
                }
                else {
                    setVel(-linear_speed, 0);
                }
            }
            else {
                double symbol = (y > current_position_.y);
                if (symbol == symbolY) {
                    setVel(linear_speed, 0);
                }
                else {
                    setVel(-linear_speed, 0);
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        
    }*/

    void moveXLine(double x) 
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

    void movePos(double x, double y) 
    {
        while (!detectXRight(x) || !detectYRight(y))
        {
            /*moveXLine(x);
            moveYLine(y);*/
            move(x, y);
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
        double yaw = yaw_ / (2.0 * M_PI) * 360.0;
        RCLCPP_INFO(this->get_logger(), "angle: %.3f", yaw);
        setVel(0, angular_speed / 180.0 * (angle - yaw));
    }

    /*void rolling(double angle)
    {
        double yaw = yaw_ / (2.0 * M_PI) * 360.0;
        RCLCPP_INFO(this->get_logger(), "angle: %.3f", yaw);
        while (yaw < angle - 1 || yaw > angle + 1)
        {
            if (angle > yaw) {
                if (std::abs(angle - yaw) > 5) {
                    setVel(0, angular_speed);
                }
                else {
                    setVel(0, angular_speed / 5);
                }
            }
            else {
                if (std::abs(angle - yaw) > 5) {
                    setVel(0, -angular_speed);
                }
                else {
                    setVel(0, -angular_speed / 5);
                }
            }
            
            yaw = yaw_ / (2 * M_PI) * 360;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }*/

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

    double calcDistance()
    {
        return std::pow(
            std::pow(current_position_.x - mubiao_position_.x, 2) 
            + std::pow(current_position_.y - mubiao_position_.y, 2), 
            0.5);
    }

    void setVel(double linear, double angular) 
    {
        geometry_msgs::msg::Twist msg;
        msg.linear.x  = linear;    
        msg.angular.z = angular;   
        cmd_pub_->publish(msg);
        double distance = calcDistance();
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
        const std::shared_ptr<kuaidi_cpp::srv::XiaDan::Request> request,
        std::shared_ptr<kuaidi_cpp::srv::XiaDan::Response> response) {
        ++subIndex;

        RCLCPP_INFO(this->get_logger(), "收到下单请求: x=%.3f, y=%.3f id=%d", request->x, request->y, subIndex);

        Position pos;
        pos.x = static_cast<double>(request->x);
        pos.y = static_cast<double>(request->y);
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
        
        response->id = subIndex;
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto xiaDanServerNode = std::make_shared<XiaDanServer>("xiadan_server");
    rclcpp::spin(xiaDanServerNode);
    rclcpp::shutdown();
    return 0;
}