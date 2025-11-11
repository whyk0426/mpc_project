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

    std::cout << "v_bar" << prev_velocity.linear_velocity << "phi_bar" << pose.theta << std::endl;

    Eigen::MatrixXd G = matrix_G(A, C);
    Eigen::MatrixXd H = matrix_H(A, B, C);
    Eigen::MatrixXd F = matrix_F(A, B, C);

    Eigen::MatrixXd X0 = matrix_X0(pose);
    Eigen::MatrixXd u0 = matrix_u0(prev_velocity);

    Eigen::MatrixXd ref = matrix_ref(pose);

    Eigen::MatrixXd phi_weight = matrix_phi_weight(C.rows());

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

    Eigen::MatrixXd P = H.transpose() * phi_weight * H + mpc_weight * (D.transpose() * D);
    // Eigen::VectorXd q = H.transpose() * phi_weight * (G * X0 + F * u0 - ref);
    Eigen::VectorXd error = phi_normalize(G * X0 - ref);
    // Eigen::VectorXd error = phi_normalize(G * X0 + F * u0 - ref);
    Eigen::VectorXd q = H.transpose() * phi_weight * error;

    std::vector<OSQPFloat> q_vec(q.data(), q.data() + q.size());
    std::vector<OSQPFloat> l_vec(lb.data(), lb.data() + lb.size());
    std::vector<OSQPFloat> u_vec(ub.data(), ub.data() + ub.size());

    const int dim = P.rows(); // = N * nu (제어 변수 개수)

    Eigen::SparseMatrix<double> P_upper = dense_to_sparse(P);
    CSC P_csc = eigen_to_csc(P_upper);

    Eigen::SparseMatrix<double> A_sparse(dim, dim);
    A_sparse.setIdentity();
    A_sparse.makeCompressed();

    CSC A_csc = eigen_to_csc(A_sparse);

    OSQPInt exitflag = 0;

    /* solver: OSQP 솔버의 작업 공간(Workspace)을 가리킬 포인터 */
    OSQPSolver *solver;

    /* --- OSQP 데이터 구조체 생성 (C 예제 스타일) --- */

    /*
     * P_csc와 A_csc의 std::vector에서 C 배열 포인터(.data())를 가져와
     * OSQP가 관리하는 CSC 매트릭스 구조체로 포장합니다.
     */
    OSQPCscMatrix *P_csc_osqp = OSQPCscMatrix_new(P_csc.n_rows, P_csc.n_cols, P_csc.n_zero, P_csc.x.data(), P_csc.i.data(), P_csc.p.data());
    OSQPCscMatrix *A_csc_osqp = OSQPCscMatrix_new(A_csc.n_rows, A_csc.n_cols, A_csc.n_zero, A_csc.x.data(), A_csc.i.data(), A_csc.p.data());

    /* --- OSQP 설정 (C 예제 스타일) --- */

    OSQPSettings *settings = OSQPSettings_new();
    settings->verbose = 0;
    settings->alpha = 1.6; // over-relaxation
    settings->rho = 0.1;   // 박스제약에서 무난
    settings->polishing = true;
    settings->eps_abs = 1e-4;
    settings->eps_rel = 1e-4;

    /* --- OSQP 설정 (Setup) --- */

    /*
     * osqp_setup: 솔버 작업 공간(solver)을 초기화하고 메모리를 할당합니다.
     * q, l, u 벡터의 C 배열 포인터(.data())를 전달합니다.
     */
    exitflag = osqp_setup(&solver, P_csc_osqp, q_vec.data(), A_csc_osqp, l_vec.data(), u_vec.data(), dim, dim, settings);

    /* --- OSQP 문제 해결 (Solve) --- */

    if (!exitflag)
    {
        /* osqp_solve: 실제 최적화 문제를 풉니다. */
        exitflag = osqp_solve(solver);
    }

    /* --- 결과 추출 --- */

    if (solver && solver->info->status_val == OSQP_SOLVED)
    {
        opt_vel.linear_velocity = (double)solver->solution->x[0];
        opt_vel.angular_velocity = (double)solver->solution->x[1];

        Eigen::VectorXd u_solution(dim);
        for (int i = 0; i < dim; i++)
            u_solution[i] = static_cast<double>(solver->solution->x[i]);
        trajectory_update(pose, u_solution);

        prev_velocity = opt_vel;
    }
    else
    {
        /* 해결 실패 또는 오류 시 이전 속도 유지 또는 0으로 설정 */
        std::cout << "fail_fail_fail_fail_fail_fail_fail_fail_fail" << std::endl;
        opt_vel = prev_velocity;
    }

    osqp_cleanup(solver);
    OSQPCscMatrix_free(A_csc_osqp);
    OSQPCscMatrix_free(P_csc_osqp);
    OSQPSettings_free(settings);

    return opt_vel;
}

Eigen::SparseMatrix<double> ModelPredictiveController::dense_to_sparse(const Eigen::MatrixXd &P_dense)
{
    Eigen::MatrixXd P_sym = 0.5 * (P_dense + P_dense.transpose());         // 이론적으로는 대칭이어야 하지만 실수연산오차 때문에 약간 비대칭이 될 수 있음. 그래서 해주는거. ex) Pij = 1.00001, Pji = 0.999999
    P_sym += 1e-8 * Eigen::MatrixXd::Identity(P_sym.rows(), P_sym.cols()); // 마찬가지로 수치오차나 음수 고유값이 생길 수 있어서.

    Eigen::SparseMatrix<double> P_sparse = P_sym.sparseView(); // dense 행렬을 sparse 행렬로 변환

    Eigen::SparseMatrix<double> P_upper = P_sparse.triangularView<Eigen::Upper>(); // 상삼각 부분만 추출 (row <= col인 요소만)

    P_upper.makeCompressed();

    return P_upper;
}

CSC ModelPredictiveController::eigen_to_csc(const Eigen::SparseMatrix<double> &P_upper) // 솔직히 이 부분 하나도 모르겠음.
{
    CSC csc_matrix;

    csc_matrix.n_rows = static_cast<OSQPInt>(P_upper.rows());
    csc_matrix.n_cols = static_cast<OSQPInt>(P_upper.cols());
    csc_matrix.n_zero = static_cast<OSQPInt>(P_upper.nonZeros());

    csc_matrix.x.resize(csc_matrix.n_zero); // 특히 여기서 부터
    csc_matrix.i.resize(csc_matrix.n_zero);
    csc_matrix.p.resize(csc_matrix.n_cols + 1);

    const double *vx = P_upper.valuePtr();
    const int *vi = P_upper.innerIndexPtr();
    const int *vp = P_upper.outerIndexPtr();

    for (OSQPInt k = 0; k < csc_matrix.n_zero; ++k)
    {
        csc_matrix.x[k] = static_cast<OSQPFloat>(vx[k]);
        csc_matrix.i[k] = static_cast<OSQPInt>(vi[k]);
    }
    for (OSQPInt k = 0; k < csc_matrix.n_cols + 1; ++k)
    {
        csc_matrix.p[k] = static_cast<OSQPInt>(vp[k]);
    }

    return csc_matrix;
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
    // Eigen::MatrixXd matrix = Eigen::MatrixXd::Identity(3, 3);
    // matrix(0, 0) = 0.5;
    // return matrix;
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
        matrix.block(i * C.rows(), 0, C.rows(), A.cols()) = C * A_power;
        A_power = A_power * A;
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
//     Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(N * 3, 1);

//     double theta = 0.0;

//     for (int i = 0; i < N; i++)
//     {
//         Eigen::MatrixXd r0(3, 1);
//         r0 << theta,
//             curr_edge.control3.x,
//             curr_edge.control3.y;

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
        double t_index = closest_t + i * 0.03; // question
        if (t_index < 1.0)
        {
            position_t = find_position_t(curr_edge, t_index);
            Eigen::Vector2d position_t_plus = find_position_t(curr_edge, t_index + 0.01);
            Eigen::Vector2d position_d = position_t_plus - position_t;
            // theta = atan2(position_d.y(), position_d.x());
            theta = atan2(position_d.y(), position_d.x());
        }
        else
        {
            if (next_edge.control0 == next_edge.control3)
            {
                position_t = find_position_t(curr_edge, 0.99);
                Eigen::Vector2d position_t_plus = find_position_t(curr_edge, 1.0);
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

Eigen::MatrixXd ModelPredictiveController::matrix_phi_weight(const int rows)
{
    Eigen::MatrixXd matrix_weight = Eigen::MatrixXd::Identity(3, 3);
    matrix_weight(0, 0) = angle_weight;

    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(N * rows, N * rows);
    for (int i = 0; i < N; i++)
    {
        // matrix_weight(0, 0) = angle_weight - 0.1 * i;
        // matrix_weight(1, 1) = 2 - 0.1 * i;
        // matrix_weight(2, 2) = 2 - 0.1 * i;
        matrix.block(i * rows, i * rows, rows, rows) = matrix_weight;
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
    const int steps = 33;

    for (int i = 0; i <= steps; i++)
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

Eigen::VectorXd ModelPredictiveController::phi_normalize(Eigen::VectorXd vector)
{
    for (int i = 0; i < vector.size() / 3; i++)
    {
        vector(i * 3) = std::atan2(std::sin(vector(i * 3)), std::cos(vector(i * 3)));
    }
    return vector;
}

Eigen::VectorXd ModelPredictiveController::get_trajectory() const
{
    return best_trajectory;
}

void ModelPredictiveController::trajectory_update(const State &pose, const Eigen::VectorXd &u)
{
    Eigen::VectorXd trajectory(N * 2);
    double phi = pose.theta;
    double x = pose.position.x;
    double y = pose.position.y;

    for (int i = 0; i < N; i++)
    {
        const double v = u(i * 2 + 0);
        const double w = u(i * 2 + 1);

        phi += w * dt;
        phi = std::atan2(std::sin(phi), std::cos(phi));
        x += v * std::cos(phi) * dt;
        y += v * std::sin(phi) * dt;

        trajectory(i * 2 + 0) = x;
        trajectory(i * 2 + 1) = y;
    }
    best_trajectory = trajectory;
}

#pragma GCC pop_options