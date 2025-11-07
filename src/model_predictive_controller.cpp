#include "model_predictive_controller.hpp"

#pragma GCC push_options
#pragma GCC optimize("O0")

ModelPredictiveController::ModelPredictiveController() {}

CmdVel ModelPredictiveController::optimal_velocity(State pose)
{
    CmdVel opt_vel;

    Eigen::MatrixXd A = matrix_A(prev_velocity.linear_velocity, pose.theta);
    Eigen::MatrixXd B = matrix_B(pose.theta);
    Eigen::MatrixXd C = matrix_C();
    Eigen::MatrixXd D = matrix_D();

    Eigen::MatrixXd G = matrix_G(A, C);
    Eigen::MatrixXd H = matrix_H(A, B, C);
    Eigen::MatrixXd F = matrix_F(A, B, C);

    // std::cout << "H max coeff: " << H.cwiseAbs().maxCoeff() << std::endl;

    Eigen::MatrixXd X0 = matrix_X0(pose);
    Eigen::MatrixXd u0 = matrix_u0(prev_velocity);

    // std::cout << X0 << std::endl;
    // std::cout << u0 << std::endl;

    Eigen::MatrixXd ref = matrix_ref(pose);

    // std::cout << ref << std::endl;

    // boundary 설정
    Eigen::VectorXd lb = Eigen::VectorXd::Constant(N * 2, -1e9);
    Eigen::VectorXd ub = Eigen::VectorXd::Constant(N * 2, 1e9);

    for (int i = 0; i < N; i++)
    {
        lb(i * 2 + 0) = v_min;
        ub(i * 2 + 0) = v_max;
        lb(i * 2 + 1) = w_min;
        ub(i * 2 + 1) = w_max;
    }

    Eigen::MatrixXd P = H.transpose() * H + weight * (D.transpose() * D);
    P = 0.5 * (P + P.transpose()); // Question 대칭화??
    P += 1e-8 * Eigen::MatrixXd::Identity(P.rows(), P.cols());

    Eigen::MatrixXd q = H.transpose() * (G * X0 + F * u0 - ref);

    // --------------------------------------------------------------------------------cplex-------------------------------------------------------
    const int dim = P.rows(); // = N * nu (제어 변수 개수)

    IloEnv env;
    try
    {
        IloModel model(env);

        // 1. 최적화 변수 U (Control Input) 정의 및 경계 조건 설정
        IloNumVarArray u(env, dim);
        for (int i = 0; i < dim; ++i)
        {
            u[i] = IloNumVar(env, lb(i), ub(i), ILOFLOAT);
        }

        // 2. 목적 함수 (Objective Function) 정의: min (0.5 * u^T * P * u + q^T * u)
        IloExpr obj(env); // IloExpr 사용 (ILOQUADEXPR 필요 없음)

        // 2-1) 2차 항: 0.5 * u^T * P * u
        for (int i = 0; i < dim; ++i)
        {
            for (int j = 0; j < dim; ++j)
            {
                double pij = P(i, j);
                // IloExpr은 2차 항을 +=로 추가할 때 IloNumVar * IloNumVar 형태를 사용합니다.
                // 0.5 * P(i, j) 계수를 곱하여 목적 함수에 추가합니다.
                if (std::abs(pij) > 1e-16)
                {
                    obj += 0.5 * pij * u[i] * u[j];
                }
            }
        }

        // 2-2) 1차 항: q^T * u
        for (int i = 0; i < dim; ++i)
        {
            // q(i) 계수와 IloNumVar u[i]를 곱하여 목적 함수에 추가합니다.
            obj += q(i) * u[i];
        }

        model.add(IloMinimize(env, obj));
        obj.end(); // IloExpr 사용 후 종료

        // 3. 솔버 설정 및 실행
        IloCplex cplex(model);
        cplex.setOut(env.getNullStream());
        cplex.setWarning(env.getNullStream());
        cplex.setParam(IloCplex::Param::TimeLimit, 0.01);
        cplex.setParam(IloCplex::Param::Threads, 1);

        bool ok = cplex.solve();
        if (!ok)
        {
            RCLCPP_WARN(rclcpp::get_logger("mpc"), "CPLEX infeasible/no solution. Keep previous.");
            env.end();
            return prev_velocity;
        }

        // 4. 해 추출 → 첫 스텝 입력 (v0, w0)
        Eigen::VectorXd u_hat(dim);
        for (int i = 0; i < dim; ++i)
            u_hat(i) = cplex.getValue(u[i]);

        // 5. 결과 처리
        Eigen::MatrixXd y_hat = G * X0 + H * u_hat + F * u0;
        best_trajectory = y_hat;

        opt_vel.linear_velocity = u_hat[0];  // v0
        opt_vel.angular_velocity = u_hat[1]; // w0

        env.end();
        prev_velocity = opt_vel;
        return opt_vel;
    }
    catch (IloException &e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("mpc"), "CPLEX IloException: %s", e.getMessage());
        env.end();
        return prev_velocity;
    }
    catch (std::exception &e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("mpc"), "CPLEX std::exception: %s", e.what());
        env.end();
        return prev_velocity;
    }
    // --------------------------------------------------------------------------------cplex-------------------------------------------------------
}

Eigen::MatrixXd ModelPredictiveController::matrix_A(double v, double theta)
{
    Eigen::MatrixXd matrix(3, 3);

    matrix << 1, 0, 0,
        -v * std::sin(theta) * dt, 1, 0,
        v * std::cos(theta) * dt, 0, 1;

    return matrix;
}

Eigen::MatrixXd ModelPredictiveController::matrix_B(double theta)
{
    Eigen::MatrixXd matrix(3, 2);

    matrix << 0, dt,
        std::cos(theta) * dt, 0,
        std::sin(theta) * dt, 0;

    return matrix;
}

Eigen::MatrixXd ModelPredictiveController::matrix_C()
{
    return Eigen::MatrixXd::Identity(3, 3);
}

Eigen::MatrixXd ModelPredictiveController::matrix_D()
{
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(N, N);

    for (int i = 0; i < N - 1; i++)
    {
        matrix(i, i) = 1.0;
        matrix(i, i + 1) = -1.0;
    }
    Eigen::MatrixXd multi_matrix = Eigen::MatrixXd::Zero(N * 2, N * 2);
    for (int j = 0; j < 2; j++)
    {
        multi_matrix.block(j * N, j * N, N, N) = matrix;
    }
    return multi_matrix;
}

Eigen::MatrixXd ModelPredictiveController::matrix_G(const Eigen::MatrixXd &A, const Eigen::MatrixXd &C)
{
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(N * C.rows(), A.cols());
    Eigen::MatrixXd A_power = Eigen::MatrixXd::Identity(A.rows(), A.cols());

    for (int i = 0; i < N; i++)
    {
        A_power = A_power * A;
        matrix.block(i * C.rows(), 0, C.rows(), A.cols()) = C * A_power;
    }
    return matrix;
}

Eigen::MatrixXd ModelPredictiveController::matrix_H(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B, const Eigen::MatrixXd &C)
{
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(N * C.rows(), N * B.cols());
    const Eigen::MatrixXd zero_matrix = Eigen::MatrixXd::Zero(C.rows(), B.cols());

    for (int j = 0; j < N; j++)
    {
        Eigen::MatrixXd A_power = Eigen::MatrixXd::Identity(A.rows(), A.cols());

        for (int i = 0; i < N; i++)
        {
            if (i > j)
            {
                matrix.block(i * C.rows(), j * B.cols(), C.rows(), B.cols()) = C * A_power * B;
                A_power = A_power * A;
            }
            else
                matrix.block(i * C.rows(), j * B.cols(), C.rows(), B.cols()) = zero_matrix;
        }
    }
    return matrix;
}

Eigen::MatrixXd ModelPredictiveController::matrix_F(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B, const Eigen::MatrixXd &C)
{
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(N * C.rows(), B.cols());
    Eigen::MatrixXd A_power = Eigen::MatrixXd::Identity(A.rows(), A.cols());

    for (int i = 0; i < N; i++)
    {
        matrix.block(i * C.rows(), 0, C.rows(), B.cols()) = C * A_power * B;
        A_power = A_power * A;
    }
    return matrix;
}

Eigen::MatrixXd ModelPredictiveController::matrix_X0(State pose)
{
    Eigen::MatrixXd matrix(3, 1);

    matrix << pose.theta,
        pose.position.x,
        pose.position.y;

    return matrix;
}

Eigen::MatrixXd ModelPredictiveController::matrix_u0(CmdVel cmd_vel)
{
    Eigen::MatrixXd matrix(2, 1);

    matrix << cmd_vel.linear_velocity,
        cmd_vel.angular_velocity;

    return matrix;
}

// Eigen::MatrixXd ModelPredictiveController::matrix_ref(const State &pose) // Question
// {
//     double closest_t = find_closest_t(pose, curr_edge); // 여기 일단 지금 엣지만 확인.

//     Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(N * 3, 1);

//     double theta = 0.0;

//     for (int i = 0; i < N; i++)
//     {
//         Eigen::Vector2d position_t = {curr_edge.control3.x, curr_edge.control3.y};
//         Eigen::Vector2d position_t_minus = find_position_t(curr_edge, 0.99);
//         Eigen::Vector2d position_d = position_t - position_t_minus;
//         theta = atan2(position_d.y(), position_d.x());

//         Eigen::MatrixXd r0(3, 1);
//         r0 << theta,
//             position_t[0],
//             position_t[1];

//         matrix.block(i * r0.rows(), 0, r0.rows(), r0.cols()) = r0;
//     }

//     return matrix;
// }

Eigen::MatrixXd ModelPredictiveController::matrix_ref(const State &pose) // Question
{
    double closest_t = find_closest_t(pose, curr_edge); // 여기 일단 지금 엣지만 확인.

    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(N * 3, 1);
    Eigen::Vector2d position_t = {0.0, 0.0};
    double theta = 0.0;

    for (int i = 0; i < N; i++)
    {
        double t_index = closest_t + i * 0.05;
        if (t_index < 1.0)
        {
            position_t = find_position_t(curr_edge, t_index);
            Eigen::Vector2d position_t_plus = find_position_t(curr_edge, t_index + 0.01);
            Eigen::Vector2d position_d = position_t_plus - position_t;
            theta = atan2(position_d.y(), position_d.x());
        }
        else
        {
            if (next_edge.control0 == next_edge.control3)
            {
                position_t = find_position_t(curr_edge, 0.95);
                Eigen::Vector2d position_t_plus = find_position_t(curr_edge, 0.96);
                Eigen::Vector2d position_d = position_t_plus - position_t;
                theta = atan2(position_d.y(), position_d.x());
            }
            else
            {
                position_t = find_position_t(next_edge, t_index - 1.0);
                Eigen::Vector2d position_t_plus = find_position_t(next_edge, t_index - 1.0 + 0.01);
                Eigen::Vector2d position_d = position_t_plus - position_t;
                theta = atan2(position_d.y(), position_d.x());
            }
        }
        Eigen::MatrixXd r0(3, 1);
        r0 << theta,
            position_t[0],
            position_t[1];

        matrix.block(i * r0.rows(), 0, r0.rows(), r0.cols()) = r0;
    }
    return matrix;
}

Eigen::Vector2d ModelPredictiveController::find_position_t(const Edge &edge, const double t)
{
    Eigen::Vector2d p0 = {edge.control0.x, edge.control0.y};
    Eigen::Vector2d p1 = {edge.control1.x, edge.control1.y};
    Eigen::Vector2d p2 = {edge.control2.x, edge.control2.y};
    Eigen::Vector2d p3 = {edge.control3.x, edge.control3.y};

    return std::pow(1 - t, 3) * p0 + 3 * std::pow(1 - t, 2) * t * p1 +
           3 * (1 - t) * std::pow(t, 2) * p2 + std::pow(t, 3) * p3;
}

double ModelPredictiveController::find_closest_t(const State &pose, const Edge &edge)
{
    double min_dist = std::numeric_limits<double>::max();
    double best_t = 0.0;
    const int steps = 20;

    for (int i = 0; i <= steps; ++i)
    {
        double t = static_cast<double>(i) / steps;
        Eigen::Vector2d pt = find_position_t(edge, t);
        double dist = (pose.position.x - pt[0]) * (pose.position.x - pt[0]) + (pose.position.y - pt[1]) * (pose.position.y - pt[1]);
        if (dist < min_dist)
        {
            min_dist = dist;
            best_t = t;
        }
    }
    return std::min(best_t, 0.99);
}

Eigen::MatrixXd ModelPredictiveController::get_trajectory() const
{
    return best_trajectory;
}

#pragma GCC pop_options