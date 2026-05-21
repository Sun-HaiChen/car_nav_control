#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_srvs/srv/empty.hpp>

#include <future>

class CostmapClearer : public rclcpp::Node
{
public:
    CostmapClearer()
    : Node("costmap_cleaner")
    {
        setlocale(LC_ALL, "");
        this->declare_parameter<std::string>("clear_costmap_service", "/global_costmap/clear_entirely_global_costmap");
        const auto service_name = this->get_parameter("clear_costmap_service").as_string();

        initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/initialpose", 10,
            std::bind(&CostmapClearer::initialPoseCallback, this, std::placeholders::_1));
        clear_costmaps_client_ = this->create_client<std_srvs::srv::Empty>(service_name);
    }

private:
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr clear_costmaps_client_;

    void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
    {
        (void)msg;
        if (!clear_costmaps_client_->wait_for_service(std::chrono::seconds(1)))
        {
            RCLCPP_ERROR(this->get_logger(), "clear costmap service not available");
            return;
        }
        auto request = std::make_shared<std_srvs::srv::Empty::Request>();
        auto result = clear_costmaps_client_->async_send_request(request);
        if (result.wait_for(std::chrono::seconds(1)) == std::future_status::ready)
        {
            RCLCPP_INFO(this->get_logger(), "Successfully cleared costmaps");
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "Costmap clearing failed");
        }
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CostmapClearer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
