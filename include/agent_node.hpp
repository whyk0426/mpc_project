#ifndef AGENT_NODE_HPP
#define AGENT_NODE_HPP

#include "rclcpp/rclcpp.hpp"
#include "struct.hpp"
#include <yaml-cpp/yaml.h>
#include <string>
#include <algorithm>
#include <visualization_msgs/msg/marker_array.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <filesystem>
#include <Eigen/Dense>
#include "model_predictive_controller.hpp"

typedef rclcpp::TimerBase::SharedPtr Timer;
typedef visualization_msgs::msg::MarkerArray MarkerArrayMsg;
typedef visualization_msgs::msg::Marker MarkerMsg;

class AgentNode : public rclcpp::Node
{
public:
    AgentNode();

private:
    const double arrival_distance_threshold = 0.05;
    const double arrival_angle_threshold = 0.05;
    const double P_rotate = M_PI / 2;

    void pose_timer_callback();

    void map_timer_callback();

    CmdVel agent_controller();

    Waypoint waypoint_creator(const int node_id);

    Edge edge_creator(Waypoint start, Waypoint end);

    void update_pose();

    void visualize_pose();

    void visualize_trajectory(const Eigen::VectorXd trajectory);

    YAML::Node map;
    int curr_waypoint_node_id;

    std::chrono::system_clock::time_point start_time;
    double prev_time = 0.0;

    ModelPredictiveController mpc;
    State robot_pose;

    Timer pose_timer, map_timer;
    rclcpp::Publisher<MarkerMsg>::SharedPtr pose_visualizer;
    rclcpp::Publisher<MarkerArrayMsg>::SharedPtr map_visualizer;
    rclcpp::Publisher<MarkerMsg>::SharedPtr trajectory_visualizer;
};

#endif