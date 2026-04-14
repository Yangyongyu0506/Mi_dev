#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <string>
#include <chrono>
#include <vector>
#include "protocol/srv/motion_result_cmd.hpp"

class DanceClient: public rclcpp::Node {
public:
    DanceClient(int argc, char **argv): Node("dance_client") {
        namespace_ = this->declare_parameter<std::string>("namespace", "mi_desktop_48_b0_2d_60_11_f3");
        srvname_ = this->declare_parameter<std::string>("srvname", "motion_result_cmd");

        for (int i = 1; i < argc; ++i) {
            try {
                int motion_id = std::stoi(argv[i]);
                motion_id_list_.push_back(motion_id);
            } catch (const std::invalid_argument &e) {
                RCLCPP_WARN(this->get_logger(), "Invalid motion_id argument: %s. Skipping.", argv[i]);
            }
        }
        if (motion_id_list_.empty()) {
            motion_id_list_.push_back(default_motion_id);
            RCLCPP_INFO(this->get_logger(), "No valid motion_id provided. Using default motion_id: %d.", default_motion_id);
        }

        client_ = this->create_client<protocol::srv::MotionResultCmd>(namespace_ + "/" + srvname_);
        timer_ = this->create_wall_timer(std::chrono::seconds(5), std::bind(&DanceClient::timer_callback, this));
        RCLCPP_INFO(this->get_logger(), "DanceClient initialized.");
    }

private:
    std::string namespace_;
    std::string srvname_;
    std::vector<int> motion_id_list_;
    bool is_srv_busy_ = false;
    int motion_now_ = 0;
    const int default_motion_id = 141; // Default motion ID for dance
    rclcpp::Client<protocol::srv::MotionResultCmd>::SharedPtr client_;
    rclcpp::TimerBase::SharedPtr timer_;

    void timer_callback() {
        RCLCPP_DEBUG(this->get_logger(), "Timer triggered.");
        send_request(motion_id_list_[motion_now_]);
    }

    void send_request(int motion_id) {
        if (is_srv_busy_) {
            RCLCPP_WARN(this->get_logger(), "Service is currently busy. Please wait.");
            return;
        }
        is_srv_busy_ = true;
        auto request = std::make_shared<protocol::srv::MotionResultCmd::Request>();
        request->motion_id = motion_id;
        while (!client_->wait_for_service(std::chrono::seconds(2))) {
            if (!rclcpp::ok()) {
                RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
                is_srv_busy_ = false;
                return;
            }
            RCLCPP_INFO(this->get_logger(), "Service not available, waiting again...");
        }
        auto future = client_->async_send_request(request, [this](rclcpp::Client<protocol::srv::MotionResultCmd>::SharedFuture future) {
            try {
                auto response = future.get();
                RCLCPP_INFO(this->get_logger(), "Service called successfully");
            } catch (const std::exception &e) {
                RCLCPP_ERROR(this->get_logger(), "Service call failed for motion_id %d: %s", motion_id_list_[motion_now_], e.what());
            }
            motion_now_ = (motion_now_ + 1) % motion_id_list_.size(); // Move to the next motion ID in the list
            is_srv_busy_ = false;
        });
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DanceClient>(argc, argv);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
