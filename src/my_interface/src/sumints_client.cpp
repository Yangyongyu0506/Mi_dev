#include "rclcpp/rclcpp.hpp"
#include <vector>
#include "my_interface/srv/sum_ints.hpp"
#include <memory>

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("sumints_client");
    std::string srv_name = node->declare_parameter("srv_name", "sumints");
    auto client = node->create_client<my_interface::srv::SumInts>(srv_name);
    auto request = std::make_shared<my_interface::srv::SumInts::Request>();
    std::vector<long> data;
    for (int i = 0; i < argc - 1; ++i) {
        data.push_back(std::stol(argv[i + 1]));
    }
    request->data = data;
    while (!client->wait_for_service(std::chrono::seconds(1))) {
        RCLCPP_INFO(node->get_logger(), "Waiting for service to be available...");
    }
    auto future = client->async_send_request(request);
    rclcpp::spin_until_future_complete(node, future);
    auto response = future.get();
    RCLCPP_INFO(node->get_logger(), "Received response: sum=%d", response->sum);
    rclcpp::shutdown();
    return 0;
}