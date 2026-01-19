#include <chrono>
#include <memory>
#include <string>
#include <functional>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_srvs/srv/empty.hpp"

class nusimulator : public rclcpp::Node
{
public:
    nusimulator()
    : Node("NuSimulator"), timestep_(0)
    {
        // Specify parameters
        this->declare_parameter<double>("rate", 100.0);
        this->declare_parameter<double>("x0, 0.0");
        this->declare_parameter<double>("y0, 0.0");
        this->declare_parameter<double>("theta0, 0.0");

        double Hz_ = this->get_parameter("rate").as_double();
        auto period = std::chrono::duration<double>(1.0 / Hz_);
        publisher_ = this->create_publisher<std_msgs::msg::UInt64>("~/timestep", 10);

        RCLCPP_INFO(this->get_logger(), "Time started");

        rate_timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            std::bind(&nusimulator::timer_callback, this));
        
        reset_srv_ = this->create_service<std_srvs::srv::Empty>(
            "~/reset_timestep",
            // Citation [1] - geeksforgeeks
            std::bind(
                &nusimulator::reset_service_callback, this,
                std::placeholders::_1,
                std::placeholders::_2,
                std::placeholders::_3
            )
        );
    }
private:
    void timer_callback()
    {
        std_msgs::msg::UInt64 msg;
        msg.data = timestep_++;
        publisher_->publish(msg);
    }
    void reset_service_callback(
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<std_srvs::srv::Empty::Request> request,
            const std::shared_ptr<std_srvs::srv::Empty::Response> response
        )
    {
        (void) request_header;
        (void) request;
        (void) response;
        timestep_ = 0;
        RCLCPP_INFO(this->get_logger(), "Timestep reset to 0");
    }
    rclcpp::TimerBase::SharedPtr rate_timer_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr publisher_;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_srv_;
    double Hz_;
    uint64_t timestep_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nusimulator>());
  rclcpp::shutdown();
  return 0;
}