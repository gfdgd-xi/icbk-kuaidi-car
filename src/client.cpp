#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <example_interfaces/srv/add_two_ints.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <example_interfaces/srv/add_two_ints.hpp>
#include <std_msgs/msg/string.hpp>

class XiaDanClient : public rclcpp::Node {
public:
    XiaDanClient(std::string name) : Node(name) {
        client_ = this->create_client<example_interfaces::srv::AddTwoInts>("/xiadan_srv");
        qianshou_sub_ = this->create_subscription<std_msgs::msg::String>("/qianshou", 10, std::bind(&XiaDanClient::handleQianShou, this, std::placeholders::_1));
    }

    void send_request(int a, int b)
    {
        while(!client_->wait_for_service(std::chrono::seconds(1))) {
            if (!rclcpp::ok()) {
                return;
            }
            RCLCPP_INFO(this->get_logger(), "Waiting server...");
        }
        auto request = std::make_shared<example_interfaces::srv::AddTwoInts_Request>();
        request->a = a;
        request->b = b;
        sendA = a;
        sendB = b;
        client_->async_send_request(
            request, std::bind(&XiaDanClient::handleXiaDanServer, this,
                std::placeholders::_1)
        );
    }

private:
    int sendA, sendB;
    int index;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr qianshou_sub_;
    rclcpp::Client<example_interfaces::srv::AddTwoInts>::SharedPtr client_;

    void handleXiaDanServer(rclcpp::Client<example_interfaces::srv::AddTwoInts>::SharedFuture result)
    {
        index = result.get()->sum;
        RCLCPP_INFO(this->get_logger(), "已下单, id: %d", index);
    }

    void handleQianShou(const std_msgs::msg::String::SharedPtr msg)
    {
        std::stringstream ss(msg->data);
        int a = 0, b = 0, index = 0;
        char comma;
        ss >> a >> comma >> b >> comma >> index;
        if (this->index != index) {
            return;
        }
        RCLCPP_INFO(this->get_logger(), "[id: %d (%d, %d)]: 已签收", index, a, b);
        exit(0);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<XiaDanClient>("xiadan_client");
    node->send_request(atoi(argv[1]), atoi(argv[2]));
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}