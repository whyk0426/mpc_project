#ifndef MODEL_PREDICTIVE_CONTROLLER_HPP
#define MODEL_PREDICTIVE_CONTROLLER_HPP

#include "rclcpp/rclcpp.hpp"
#include "struct.hpp"
#include <ilcplex/ilocplex.h>
#include <Eigen/Dense>

ILOSTLBEGIN

class ModelPredictiveController
{
public:
    ModelPredictiveController();

    CmdVel optimal_velocity(State pose);

    Eigen::MatrixXd get_trajectory() const;

    Edge curr_edge = Edge({0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0});
    Edge next_edge = Edge({0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0});

private:
    const int N = 10;
    const double dt = 0.1;
    const double weight = 0.001;

    const double v_min = 0.0;
    const double v_max = 0.3;
    const double w_min = -1.5;
    const double w_max = 1.5;

    CmdVel prev_velocity = {0.0, 0.0};

    Eigen::MatrixXd best_trajectory;

    Eigen::MatrixXd matrix_A(double v, double theta);
    Eigen::MatrixXd matrix_B(double theta);
    Eigen::MatrixXd matrix_C();
    Eigen::MatrixXd matrix_D();

    Eigen::MatrixXd matrix_G(const Eigen::MatrixXd &A, const Eigen::MatrixXd &C);
    Eigen::MatrixXd matrix_H(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B, const Eigen::MatrixXd &C);
    Eigen::MatrixXd matrix_F(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B, const Eigen::MatrixXd &C);

    Eigen::MatrixXd matrix_X0(State pose);
    Eigen::MatrixXd matrix_u0(CmdVel cmd_vel);

    Eigen::MatrixXd matrix_ref(const State &pose);

    Eigen::Vector2d find_position_t(const Edge &edge, const double t);
    double find_closest_t(const State &pose, const Edge &edge);
};

#endif