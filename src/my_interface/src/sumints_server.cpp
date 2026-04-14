#include "rclcpp/rclcpp.hpp"
#include "my_interface/srv/sum_ints.hpp"
#include <memory>

class SumIntsServer: public rclcpp::Node {
public:
    SumIntsServer(): Node("sumints_server") {
        std::string srv_name = this->declare_parameter("srv_name", "sumints");
        service_ = this->create_service<my_interface::srv::SumInts>(srv_name, std::bind(&SumIntsServer::handle_sumints, this, std::placeholders::_1, std::placeholders::_2));
    }
private:
    rclcpp::Service<my_interface::srv::SumInts>::SharedPtr service_;
    void handle_sumints(const std::shared_ptr<my_interface::srv::SumInts::Request> request, std::shared_ptr<my_interface::srv::SumInts::Response> response) {
        int sum = 0;
        for (int num : request->data) {
            sum += num;
        }
        response->sum = sum;
        RCLCPP_INFO(this->get_logger(), "Received request: sum=%d", response->sum);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SumIntsServer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}