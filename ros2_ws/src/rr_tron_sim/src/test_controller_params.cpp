#include <rclcpp/rclcpp.hpp>
#include <controller_manager/controller_manager.hpp>
#include <memory>

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<rclcpp::Node>("test_controller_params");
    
    // Load parameters from the config file
    std::string config_file = "/home/whitney/the_refinery/ros2_ws/src/rr_tron_sim/config/pointfoot_gazebo.yaml";
    
    // Test parameter loading
    node->declare_parameter("wheelfoot_controller.PointfootCfg.stand_mode.stand_duration", 1.0);
    
    double stand_duration;
    if (node->get_parameter("wheelfoot_controller.PointfootCfg.stand_mode.stand_duration", stand_duration)) {
        RCLCPP_INFO(node->get_logger(), "Successfully loaded stand_duration: %f", stand_duration);
    } else {
        RCLCPP_ERROR(node->get_logger(), "Failed to load stand_duration parameter");
    }
    
    rclcpp::shutdown();
    return 0;
}
