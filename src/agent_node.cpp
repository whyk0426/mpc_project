#include "agent_node.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

AgentNode::AgentNode() : Node("agent_node")
{
    std::string share = ament_index_cpp::get_package_share_directory("mpc_project");
    std::string map_path = share + "/config/map.yaml";

    try
    {
        map = YAML::LoadFile(map_path);
        RCLCPP_INFO(this->get_logger(), "map.yaml loaded: nodes=%zu, edges=%zu",
                    map["nodes"].size(), map["edges"].size());
    }
    catch (const YAML::BadFile &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load map.yaml: %s", e.what());
    }

    pose_timer = this->create_wall_timer(20ms, std::bind(&AgentNode::pose_timer_callback, this));
    map_timer = this->create_wall_timer(1000ms, std::bind(&AgentNode::map_timer_callback, this));

    pose_visualizer = this->create_publisher<MarkerMsg>("robot_pose", 10);
    map_visualizer = this->create_publisher<MarkerArrayMsg>("track", 10);
    trajectory_visualizer = this->create_publisher<MarkerMsg>("trajectory", 10);
}

void AgentNode::pose_timer_callback()
{
    update_pose();
    visualize_trajectory(mpc.get_trajectory());
    visualize_pose();
}

void AgentNode::update_pose()
{
    std::chrono::duration<double> chrono_current_time = std::chrono::system_clock::now() - start_time;

    double current_time = chrono_current_time.count();
    double dt = current_time - prev_time;

    if (prev_time == 0.0)
    {
        prev_time = current_time;
        return;
    }

    CmdVel cmd_vel = agent_controller();

    robot_pose.position.x = robot_pose.position.x + std::cos(robot_pose.theta) * cmd_vel.linear_velocity * dt;
    robot_pose.position.y = robot_pose.position.y + std::sin(robot_pose.theta) * cmd_vel.linear_velocity * dt;
    robot_pose.theta = robot_pose.theta + cmd_vel.angular_velocity * dt;
    while (robot_pose.theta > M_PI)
        robot_pose.theta -= 2.0 * M_PI;
    while (robot_pose.theta < -M_PI)
        robot_pose.theta += 2.0 * M_PI;

    // RCLCPP_INFO(this->get_logger(), "pose: (%f, %f, %f)", robot_pose.x, robot_pose.y, robot_pose.theta);

    prev_time = current_time;
}

CmdVel AgentNode::agent_controller()
{
    CmdVel cmd_vel;

    int next_waypoint_node_id = curr_waypoint_node_id != 21 ? curr_waypoint_node_id + 1 : 0;
    int after_next_waypoint_node_id = next_waypoint_node_id != 21 ? next_waypoint_node_id + 1 : 0; // 일단 하드 코딩

    Waypoint curr_waypoint = waypoint_creator(curr_waypoint_node_id);
    Waypoint next_waypoint = waypoint_creator(next_waypoint_node_id);
    Waypoint after_next_waypoint = waypoint_creator(after_next_waypoint_node_id);

    Edge curr_edge = edge_creator(curr_waypoint, next_waypoint);
    Edge next_edge = edge_creator(next_waypoint, after_next_waypoint);

    double dist_to_goal = std::sqrt((next_waypoint.pose.position.x - robot_pose.position.x) * (next_waypoint.pose.position.x - robot_pose.position.x) + (next_waypoint.pose.position.y - robot_pose.position.y) * (next_waypoint.pose.position.y - robot_pose.position.y));

    RCLCPP_INFO(this->get_logger(), "dist_to_goal: (%f)", dist_to_goal);
    if (dist_to_goal < arrival_distance_threshold)
    {
        double angle_diff = next_waypoint.pose.theta - robot_pose.theta;
        while (std::abs(angle_diff) > M_PI)
        {
            if (angle_diff > M_PI)
                angle_diff -= 2.0 * M_PI;
            else if (angle_diff < -M_PI)
                angle_diff += 2.0 * M_PI;
        }

        if (std::abs(angle_diff) > arrival_angle_threshold)
        {
            cmd_vel.linear_velocity = 0.0;
            cmd_vel.angular_velocity = P_rotate * angle_diff;

            return cmd_vel;
        }
        curr_waypoint_node_id = next_waypoint_node_id;
    }
    mpc.curr_edge = curr_edge;
    mpc.next_edge = next_edge;

    cmd_vel = mpc.optimal_velocity(robot_pose);
    // cmd_vel.angular_velocity = 0.5;
    // RCLCPP_INFO(this->get_logger(), "heading angle: %f", robot_pose.theta);
    RCLCPP_INFO(this->get_logger(), "opt_vel: (%f, %f), %d", cmd_vel.linear_velocity, cmd_vel.angular_velocity, curr_waypoint_node_id);

    return cmd_vel;
}

Waypoint AgentNode::waypoint_creator(const int node_id)
{
    auto node = map["nodes"][std::to_string(node_id)];
    State pose = {{node["x"].as<double>(),
                   node["y"].as<double>()},
                  node["theta"].as<double>()};

    Waypoint created_waypoint(node_id, pose);

    return created_waypoint;
}

Edge AgentNode::edge_creator(Waypoint start, Waypoint end)
{
    auto edge = map["edges"][std::to_string(start.node_id)];
    Position control0 = {start.pose.position.x, start.pose.position.y};
    Position control1 = {edge["control1"]["x"].as<double>(), edge["control1"]["y"].as<double>()};
    Position control2 = {edge["control2"]["x"].as<double>(), edge["control2"]["y"].as<double>()};
    Position control3 = {end.pose.position.x, end.pose.position.y};

    Edge created_edge(control0, control1, control2, control3);

    return created_edge;
}

void AgentNode::visualize_pose()
{
    MarkerMsg pose_marker;

    pose_marker.header.frame_id = "map";
    pose_marker.header.stamp = this->get_clock()->now();
    pose_marker.ns = "robot";
    pose_marker.id = 0;
    pose_marker.type = MarkerMsg::TRIANGLE_LIST;
    pose_marker.action = MarkerMsg::ADD;

    pose_marker.scale.x = 1.0;
    pose_marker.scale.y = 1.0;
    pose_marker.scale.z = 1.0;

    pose_marker.color.r = 0.0f;
    pose_marker.color.g = 0.0f;
    pose_marker.color.b = 1.0f;
    pose_marker.color.a = 1.0f;

    pose_marker.pose.position.x = robot_pose.position.x;
    pose_marker.pose.position.y = robot_pose.position.y;
    pose_marker.pose.position.z = 0.02;

    pose_marker.pose.orientation.x = 0.0;
    pose_marker.pose.orientation.y = 0.0;
    pose_marker.pose.orientation.z = std::sin(0.5 * robot_pose.theta);
    pose_marker.pose.orientation.w = std::cos(0.5 * robot_pose.theta);

    const double length = 0.2;
    const double width = 0.12;

    geometry_msgs::msg::Point tip, backL, backR;
    tip.x = 0.66 * length;
    tip.y = 0.0;
    tip.z = 0.0;

    backR.x = -0.33 * length;
    backR.y = 0.5 * width;
    backR.z = 0.0;

    backL.x = -0.33 * length;
    backL.y = -0.5 * width;
    backL.z = 0.0;

    pose_marker.points.push_back(tip);
    pose_marker.points.push_back(backR);
    pose_marker.points.push_back(backL);

    pose_visualizer->publish(pose_marker);
}

void AgentNode::visualize_trajectory(const Eigen::VectorXd trajectory)
{
    MarkerMsg trajectory_marker;
    trajectory_marker.header.frame_id = "map";
    trajectory_marker.header.stamp = rclcpp::Clock().now();
    trajectory_marker.ns = "mpc_traj";
    trajectory_marker.id = 0;
    trajectory_marker.type = MarkerMsg::LINE_STRIP;
    trajectory_marker.action = MarkerMsg::ADD;

    trajectory_marker.pose.orientation.w = 1.0;
    trajectory_marker.scale.x = 0.05; // 선 두께 (m)
    trajectory_marker.color.r = 0.0f;
    trajectory_marker.color.g = 1.0f;
    trajectory_marker.color.b = 0.0f;
    trajectory_marker.color.a = 0.8f;
    trajectory_marker.lifetime = rclcpp::Duration(0, 0);

    trajectory_marker.points.reserve(trajectory.rows() / 2);

    const int ny = 2;
    for (int i = 0; i < trajectory.size() / ny; i++)
    {
        geometry_msgs::msg::Point p;
        p.x = trajectory(i * ny + 0);
        p.y = trajectory(i * ny + 1);
        p.z = 0.02;
        trajectory_marker.points.push_back(p);
    }

    trajectory_visualizer->publish(trajectory_marker);
}

void AgentNode::map_timer_callback()
{
    if (!map || !map["nodes"] || !map["edges"])
        return;

    MarkerArrayMsg marker_array;
    MarkerMsg node_marker;

    node_marker.header.frame_id = "map";
    node_marker.header.stamp = this->get_clock()->now();
    node_marker.ns = "nodes";
    node_marker.id = 0;
    node_marker.type = MarkerMsg::CUBE_LIST;
    node_marker.action = MarkerMsg::ADD;

    node_marker.scale.x = 0.05;
    node_marker.scale.y = 0.05;
    node_marker.scale.z = 0.02;

    node_marker.color.r = 0.2f;
    node_marker.color.g = 0.2f;
    node_marker.color.b = 0.2f;
    node_marker.color.a = 0.6f;

    node_marker.pose.orientation.w = 1.0;

    for (auto i = map["nodes"].begin(); i != map["nodes"].end(); i++)
    {
        const auto &node = i->second;
        geometry_msgs::msg::Point p;
        p.x = node["x"].as<double>();
        p.y = node["y"].as<double>();
        p.z = 0.0;
        node_marker.points.push_back(p);
    }
    marker_array.markers.push_back(node_marker);

    const int edge_id_offset = 1000;

    for (auto i = map["edges"].begin(); i != map["edges"].end(); i++)
    {
        const auto &edge = i->second;

        MarkerMsg edge_marker;

        int edge_idx = 0;
        try
        {
            edge_idx = std::stoi(i->first.as<std::string>());
        }
        catch (...)
        {
            static int fallback_id = 0;
            edge_idx = fallback_id++;
        }

        edge_marker.header.frame_id = "map";
        edge_marker.header.stamp = this->get_clock()->now();
        edge_marker.ns = "edges";
        edge_marker.id = edge_id_offset + edge_idx;
        edge_marker.type = MarkerMsg::LINE_STRIP;
        edge_marker.action = MarkerMsg::ADD;

        edge_marker.scale.x = 0.02;

        edge_marker.color.r = 0.5f;
        edge_marker.color.g = 0.5f;
        edge_marker.color.b = 0.5f;
        edge_marker.color.a = 0.3f;

        edge_marker.pose.orientation.w = 1.0;

        Eigen::Vector2d p0 = {map["nodes"][std::to_string(edge["start"].as<int>())]["x"].as<double>(), map["nodes"][std::to_string(edge["start"].as<int>())]["y"].as<double>()};
        Eigen::Vector2d p1 = {edge["control1"]["x"].as<double>(), edge["control1"]["y"].as<double>()};
        Eigen::Vector2d p2 = {edge["control2"]["x"].as<double>(), edge["control2"]["y"].as<double>()};
        Eigen::Vector2d p3 = {map["nodes"][std::to_string(edge["end"].as<int>())]["x"].as<double>(), map["nodes"][std::to_string(edge["end"].as<int>())]["y"].as<double>()};

        for (double t = 0; t <= 1.0; t += 0.05)
        {
            Eigen::Vector2d point = std::pow(1 - t, 3) * p0 + 3 * std::pow(1 - t, 2) * t * p1 +
                                    3 * (1 - t) * std::pow(t, 2) * p2 + std::pow(t, 3) * p3;
            geometry_msgs::msg::Point p;
            p.x = point.x();
            p.y = point.y();
            p.z = 0;
            edge_marker.points.push_back(p);
        }
        marker_array.markers.push_back(edge_marker);
    }

    map_visualizer->publish(marker_array);
}

int main(int argc, const char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<AgentNode>());
    rclcpp::shutdown();
    return 0;
}
