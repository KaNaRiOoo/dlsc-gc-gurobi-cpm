#include "traj_optimizer.hpp"

namespace MATP {

    TrajOptimizer::TrajOptimizer(const Param &_param, const Mission &_mission, const Eigen::MatrixXd &_B)
            : param(_param), mission(_mission), B(_B) {
        dim = param.world_dimension;
        M = param.M;
        n = param.n;
        phi = param.phi;
        dt = param.dt;

        buildQBase();
        buildAeqBase();
    }

    TrajOptResult TrajOptimizer::solve(const Agent &agent,
                                       const CollisionConstraints &constraints,
                                       const traj_t &initial_traj,
                                       bool use_primal_algorithm) {
        TrajOptResult result;
        result.desired_traj = traj_t(M, n, dt);

        std::string QPmodel_path = param.package_path + "/log/QPmodel_trajOpt.lp";
        std::string conflict_path = param.package_path + "/log/conflict_trajOpt.ilp";

        int offset_seg = n + 1;
        int offset_dim = M * (n + 1);
        int offset_slack_cont = dim * M * (n + 1);
        int offset_slack_col;

        if (param.slack_mode == SlackMode::CONTINUITY) {
            offset_slack_col = dim * M * (n + 1) + dim * 4;
        } else {
            offset_slack_col = offset_slack_cont;
        }

        try {
            GRBEnv env = GRBEnv(true);
            env.set(GRB_IntParam_Threads, 6);
            env.set(GRB_IntParam_OutputFlag, param.log_solver ? 1 : 0);

            // Gurobi barrier/simplex selection is left to default.
            // use_primal_algorithm is kept for interface compatibility.
            (void)use_primal_algorithm;

            env.start();

            GRBModel model(env);
            std::vector<GRBVar> var;

            populatebyrow(model, var, agent, constraints, initial_traj);

            if (param.log_solver) {
                model.write(QPmodel_path);
            }

            model.optimize();

            int status = model.get(GRB_IntAttr_Status);

            if (status != GRB_OPTIMAL && status != GRB_SUBOPTIMAL) {
                if (!param.log_solver) {
                    model.write(QPmodel_path);
                }

                if (status == GRB_INFEASIBLE || status == GRB_INF_OR_UNBD) {
                    ROS_ERROR_STREAM("[TrajOptimizer] Gurobi no solution at mav "
                                     << agent.id << ", computing IIS");

                    try {
                        model.computeIIS();
                        model.write(conflict_path);
                    } catch (...) {
                        ROS_ERROR_STREAM("[TrajOptimizer] Gurobi IIS could not be written");
                    }
                } else {
                    ROS_ERROR_STREAM("[TrajOptimizer] Gurobi failed at mav "
                                     << agent.id << ", status = " << status);
                }

                throw PlanningReport::QPFAILED;
            }

            for (int m = 0; m < M; m++) {
                for (int i = 0; i < n + 1; i++) {
                    if (dim == 3) {
                        result.desired_traj[m][i] = point3d(
                                var[0 * offset_dim + m * offset_seg + i].get(GRB_DoubleAttr_X),
                                var[1 * offset_dim + m * offset_seg + i].get(GRB_DoubleAttr_X),
                                var[2 * offset_dim + m * offset_seg + i].get(GRB_DoubleAttr_X)
                        );
                    } else {
                        result.desired_traj[m][i] = point3d(
                                var[0 * offset_dim + m * offset_seg + i].get(GRB_DoubleAttr_X),
                                var[1 * offset_dim + m * offset_seg + i].get(GRB_DoubleAttr_X),
                                param.world_z_2d
                        );
                    }
                }
            }

            int obs_slack_idx = 0;
            size_t N_obs = constraints.getObsSize();

            for (size_t oi = 0; oi < N_obs; oi++) {
                double slack_cost = 0.0;

                if (param.slack_mode == SlackMode::COLLISIONCONSTRAINT || constraints.isDynamicObstacle(oi)) {
                    for (int m = 0; m < M; m++) {
                        int idx = offset_slack_col + M * obs_slack_idx + m;

                        if (idx >= 0 && idx < static_cast<int>(var.size())) {
                            slack_cost += std::abs(var[idx].get(GRB_DoubleAttr_X));
                        }
                    }

                    obs_slack_idx++;
                } else {
                    continue;
                }

                if (slack_cost > param.slack_threshold) {
                    result.collision_alert.agent_position = agent.current_state.position;

                    Obstacle collision_alert_obstacle;
                    collision_alert_obstacle.id = oi;
                    collision_alert_obstacle.position = constraints.getObsPosition(oi);
                    result.collision_alert.obstacles.emplace_back(collision_alert_obstacle);
                }
            }

            result.total_qp_cost = model.get(GRB_DoubleAttr_ObjVal);
        } catch (GRBException &e) {
            ROS_ERROR_STREAM("[TrajOptimizer] Gurobi exception caught: "
                             << e.getErrorCode() << " " << e.getMessage());
            throw PlanningReport::QPFAILED;
        } catch (...) {
            ROS_ERROR_STREAM("[TrajOptimizer] Gurobi unknown exception caught");
            throw PlanningReport::QPFAILED;
        }

        return result;
    }

    void TrajOptimizer::updateParam(const Param &_param) {
        param = _param;
    }

    void TrajOptimizer::buildQBase() {
        Q_base = Eigen::MatrixXd::Zero(n + 1, n + 1);

        for (int k = phi; k > phi - param.phi_n; k--) {
            Eigen::MatrixXd Z = Eigen::MatrixXd::Zero(n + 1, n + 1);

            for (int i = 0; i < n + 1; i++) {
                for (int j = 0; j < n + 1; j++) {
                    if (i + j - 2 * k + 1 > 0) {
                        Z(i, j) = static_cast<double>(coef_derivative(i, k))
                                  * coef_derivative(j, k)
                                  / (i + j - 2 * k + 1);
                    }
                }
            }

            Z = B * Z * B.transpose();
            Z = Z * pow(dt, -2 * k + 1);
            Q_base += Z;
        }
    }

    void TrajOptimizer::buildAeqBase() {
        Eigen::MatrixXd A_0 = Eigen::MatrixXd::Zero(n + 1, n + 1);
        Eigen::MatrixXd A_T = Eigen::MatrixXd::Zero(n + 1, n + 1);

        if (n == 5 && phi == 3) {
            A_0 << 1, 0, 0, 0, 0, 0,
                    -1, 1, 0, 0, 0, 0,
                    1, -2, 1, 0, 0, 0,
                    -1, 3, -3, 1, 0, 0,
                    1, -4, 6, -4, 1, 0,
                    -1, 5, -10, 10, -5, 1;

            A_T << 0, 0, 0, 0, 0, 1,
                    0, 0, 0, 0, -1, 1,
                    0, 0, 0, 1, -2, 1,
                    0, 0, -1, 3, -3, 1,
                    0, 1, -4, 6, -4, 1,
                    -1, 5, -10, 10, -5, 1;
        } else {
            throw std::invalid_argument("[TrajOptimizer] Currently, only n=5, phi=3 is available");
        }

        Aeq_base = Eigen::MatrixXd::Zero((M - 2) * phi, M * (n + 1));

        for (int m = 2; m < M; m++) {
            int nn = 1;

            for (int j = 0; j < phi; j++) {
                Aeq_base.block(phi * (m - 2) + j,
                               (n + 1) * (m - 1),
                               1,
                               n + 1) = pow(dt, -j) * nn * A_T.row(j);

                Aeq_base.block(phi * (m - 2) + j,
                               (n + 1) * m,
                               1,
                               n + 1) = -pow(dt, -j) * nn * A_0.row(j);

                nn = nn * (n - j);
            }
        }
    }

    void TrajOptimizer::populatebyrow(GRBModel& model,
                                      std::vector<GRBVar>& x,
                                      const Agent &agent,
                                      const CollisionConstraints &constraints,
                                      const traj_t &initial_traj) {
        (void)initial_traj;

        size_t N_obs = constraints.getObsSize();

        int offset_seg = n + 1;
        int offset_dim = M * (n + 1);
        int offset_slack_col = dim * M * (n + 1);

        std::string name;
        double lower_bound;
        double upper_bound;

        x.reserve(dim * M * (n + 1) + static_cast<int>(N_obs) * M);

        // Control point variables
        for (int k = 0; k < dim; k++) {
            for (int m = 0; m < M; m++) {
                for (int i = 0; i < n + 1; i++) {
                    int row = k * offset_dim + m * offset_seg + i;

                    if (k == 0) {
                        name = "x_" + std::to_string(m) + "_" + std::to_string(i);
                    } else if (k == 1) {
                        name = "y_" + std::to_string(m) + "_" + std::to_string(i);
                    } else if (k == 2) {
                        name = "z_" + std::to_string(m) + "_" + std::to_string(i);
                    } else {
                        throw std::invalid_argument("[TrajOptimizer] Invalid output dimension, output_dim > 3");
                    }

                    lower_bound = mission.world_min(k);
                    upper_bound = mission.world_max(k);

                    if (k == 2 && m == 0 && param.planner_mode == PlannerMode::RECIPROCALRSFC) {
                        lower_bound = -100.0;
                        upper_bound = 100.0;
                    }

                    if (m == 0 && i < 3) {
                        x.push_back(model.addVar(-GRB_INFINITY,
                                                 GRB_INFINITY,
                                                 0.0,
                                                 GRB_CONTINUOUS,
                                                 name));
                    } else {
                        x.push_back(model.addVar(lower_bound,
                                                 upper_bound,
                                                 0.0,
                                                 GRB_CONTINUOUS,
                                                 name));
                    }

                    (void)row;
                }
            }
        }

        // Collision slack variables
        int obs_slack_idx = 0;

        for (size_t oi = 0; oi < N_obs; oi++) {
            if (param.slack_mode == SlackMode::COLLISIONCONSTRAINT || constraints.isDynamicObstacle(oi)) {
                for (int m = 0; m < M; m++) {
                    name = "epsilon_slack_col_" + std::to_string(oi) + "_" + std::to_string(m);

                    x.push_back(model.addVar(-GRB_INFINITY,
                                             0.0,
                                             0.0,
                                             GRB_CONTINUOUS,
                                             name));
                }

                obs_slack_idx++;
            }
        }

        // Cost function
        GRBQuadExpr cost = 0.0;

        // 1. Jerk / control input cost
        for (int k = 0; k < dim; k++) {
            for (int m = 0; m < M; m++) {
                for (int i = 0; i < n + 1; i++) {
                    int row = k * offset_dim + m * offset_seg + i;

                    for (int j = 0; j < n + 1; j++) {
                        int col = k * offset_dim + m * offset_seg + j;

                        if (Q_base(i, j) != 0 && param.control_input_weight != 0) {
                            cost += param.control_input_weight * Q_base(i, j) * x[row] * x[col];
                        }
                    }
                }
            }
        }

        // 2. Terminal goal error cost
        int terminal_segments = getTerminalSegments_old(agent);

        for (int m = M - terminal_segments; m < M; m++) {
            cost += param.terminal_weight *
                    (x[0 * offset_dim + m * offset_seg + n] - agent.current_goal_point.x()) *
                    (x[0 * offset_dim + m * offset_seg + n] - agent.current_goal_point.x());

            cost += param.terminal_weight *
                    (x[1 * offset_dim + m * offset_seg + n] - agent.current_goal_point.y()) *
                    (x[1 * offset_dim + m * offset_seg + n] - agent.current_goal_point.y());

            if (dim == 3) {
                cost += param.terminal_weight *
                        (x[2 * offset_dim + m * offset_seg + n] - agent.current_goal_point.z()) *
                        (x[2 * offset_dim + m * offset_seg + n] - agent.current_goal_point.z());
            }
        }

        // 3. Collision slack cost
        obs_slack_idx = 0;

        for (size_t oi = 0; oi < N_obs; oi++) {
            if (param.slack_mode == SlackMode::COLLISIONCONSTRAINT || constraints.isDynamicObstacle(oi)) {
                for (int m = 0; m < M; m++) {
                    double coef = static_cast<double>(M - m) / M;
                    int idx = offset_slack_col + M * obs_slack_idx + m;

                    cost += param.slack_collision_weight * coef * x[idx] * x[idx];
                }

                obs_slack_idx++;
            }
        }

        model.setObjective(cost, GRB_MINIMIZE);

        // Continuity constraints: initial segment
        for (int k = 0; k < dim; k++) {
            // Front position
            model.addConstr(x[k * offset_dim + 0 * offset_seg + 0] == agent.current_state.position(k));

            // Back position
            if (M > 1) {
                model.addConstr(x[k * offset_dim + 0 * offset_seg + n]
                                - x[k * offset_dim + 1 * offset_seg + 0] == 0.0);
            }

            // Front velocity
            model.addConstr(pow(dt, -1) * n *
                            (x[k * offset_dim + 0 * offset_seg + 1]
                             - x[k * offset_dim + 0 * offset_seg + 0])
                            == agent.current_state.velocity(k));

            // Front acceleration
            model.addConstr(pow(dt, -2) * n * (n - 1) *
                            (x[k * offset_dim + 0 * offset_seg + 2]
                             - 2 * x[k * offset_dim + 0 * offset_seg + 1]
                             + x[k * offset_dim + 0 * offset_seg + 0])
                            == agent.current_state.acceleration(k));

            // Back velocity
            model.addConstr((x[k * offset_dim + 1 * offset_seg + 1]
                             - x[k * offset_dim + 1 * offset_seg + 0])
                            - (x[k * offset_dim + 0 * offset_seg + n]
                               - x[k * offset_dim + 0 * offset_seg + n - 1])
                            == 0.0);

            // Back acceleration
            model.addConstr((x[k * offset_dim + 1 * offset_seg + 2]
                             - 2 * x[k * offset_dim + 1 * offset_seg + 1]
                             + x[k * offset_dim + 1 * offset_seg + 0])
                            - (x[k * offset_dim + 0 * offset_seg + n]
                               - 2 * x[k * offset_dim + 0 * offset_seg + n - 1]
                               + x[k * offset_dim + 0 * offset_seg + n - 2])
                            == 0.0);
        }

        // Continuity constraints: remaining segments
        for (int k = 0; k < dim; k++) {
            for (int i = 0; i < (M - 2) * phi; i++) {
                GRBLinExpr expr = 0.0;

                for (int j = 0; j < offset_dim; j++) {
                    if (Aeq_base(i, j) != 0) {
                        expr += Aeq_base(i, j) * x[k * offset_dim + j];
                    }
                }

                model.addConstr(expr == 0.0);
            }
        }

        // SFC constraints
        if (param.world_use_octomap) {
            for (int m = 0; m < M; m++) {
                std::vector<LSC> lscs = constraints.getSFC(m).convertToLSCs(param.world_dimension);

                for (const auto &lsc: lscs) {
                    for (int j = 0; j < n + 1; j++) {
                        if (m == 0 && j < phi) {
                            continue;
                        }

                        GRBLinExpr expr = 0.0;

                        expr += lsc.normal_vector.x() *
                                (x[0 * offset_dim + m * offset_seg + j] - lsc.obs_control_point.x());

                        expr += lsc.normal_vector.y() *
                                (x[1 * offset_dim + m * offset_seg + j] - lsc.obs_control_point.y());

                        if (dim == 3) {
                            expr += lsc.normal_vector.z() *
                                    (x[2 * offset_dim + m * offset_seg + j] - lsc.obs_control_point.z());
                        }

                        expr += -lsc.d;

                        model.addConstr(expr >= 0.0);
                    }
                }
            }
        }

        // LSC or BVC constraints
        obs_slack_idx = 0;

        for (size_t oi = 0; oi < N_obs; oi++) {
            for (int m = 0; m < M; m++) {
                for (int i = 0; i < n + 1; i++) {
                    if (m == 0 && i < phi) {
                        continue;
                    }

                    LSC lsc = constraints.getLSC(oi, m, i);

                    if (lsc.normal_vector.norm() < SP_EPSILON_FLOAT) {
                        continue;
                    }

                    GRBLinExpr expr = 0.0;

                    expr += lsc.normal_vector.x() *
                            (x[0 * offset_dim + m * offset_seg + i] - lsc.obs_control_point.x());

                    expr += lsc.normal_vector.y() *
                            (x[1 * offset_dim + m * offset_seg + i] - lsc.obs_control_point.y());

                    if (dim == 3) {
                        expr += lsc.normal_vector.z() *
                                (x[2 * offset_dim + m * offset_seg + i] - lsc.obs_control_point.z());
                    }

                    if (param.slack_mode == SlackMode::COLLISIONCONSTRAINT || constraints.isDynamicObstacle(oi)) {
                        expr += -(lsc.d + x[offset_slack_col + M * obs_slack_idx + m]);
                    } else {
                        expr += -lsc.d;
                    }

                    model.addConstr(expr >= 0.0);
                }
            }

            if (param.slack_mode == SlackMode::COLLISIONCONSTRAINT || constraints.isDynamicObstacle(oi)) {
                obs_slack_idx++;
            }
        }

        // Dynamic feasibility
        for (int k = 0; k < dim; k++) {
            for (int m = 0; m < M; m++) {
                // Maximum velocity
                for (int i = 0; i < n; i++) {
                    if (m == 0 && (i == 0 || i == 1)) {
                        continue;
                    }

                    model.addConstr(pow(dt, -1) * n *
                                    (x[k * offset_dim + m * offset_seg + i + 1]
                                     - x[k * offset_dim + m * offset_seg + i])
                                    <= agent.max_vel);

                    model.addConstr(-pow(dt, -1) * n *
                                    (x[k * offset_dim + m * offset_seg + i + 1]
                                     - x[k * offset_dim + m * offset_seg + i])
                                    <= agent.max_vel);
                }

                // Maximum acceleration
                for (int i = 0; i < n - 1; i++) {
                    if (m == 0 && i == 0) {
                        continue;
                    }

                    model.addConstr(pow(dt, -2) * n * (n - 1) *
                                    (x[k * offset_dim + m * offset_seg + i + 2]
                                     - 2 * x[k * offset_dim + m * offset_seg + i + 1]
                                     + x[k * offset_dim + m * offset_seg + i])
                                    <= agent.max_acc);

                    model.addConstr(-pow(dt, -2) * n * (n - 1) *
                                    (x[k * offset_dim + m * offset_seg + i + 2]
                                     - 2 * x[k * offset_dim + m * offset_seg + i + 1]
                                     + x[k * offset_dim + m * offset_seg + i])
                                    <= agent.max_acc);
                }
            }
        }

        // Communication range
        if (param.communication_range > 0) {
            for (int k = 0; k < dim; k++) {
                for (int mi = 0; mi < M; mi++) {
                    for (int m = mi; m < M; m++) {
                        model.addConstr(x[k * offset_dim + m * offset_seg + n]
                                        - x[k * offset_dim + mi * offset_seg + 0]
                                        <= 0.5 * param.communication_range - agent.radius);

                        model.addConstr(-x[k * offset_dim + m * offset_seg + n]
                                        + x[k * offset_dim + mi * offset_seg + 0]
                                        <= 0.5 * param.communication_range - agent.radius);
                    }
                }
            }

            for (int k = 0; k < dim; k++) {
                for (int m = 0; m < M; m++) {
                    model.addConstr(x[k * offset_dim + m * offset_seg + n]
                                    - agent.next_waypoint(k)
                                    <= 0.5 * param.communication_range - SP_EPSILON_FLOAT);

                    model.addConstr(-x[k * offset_dim + m * offset_seg + n]
                                    + agent.next_waypoint(k)
                                    <= 0.5 * param.communication_range - SP_EPSILON_FLOAT);
                }
            }
        }

        // Additional constraints for feasible LSC
        // Stop at the end of planning horizon
        if (param.planner_mode == PlannerMode::DLSCGC || param.planner_mode == PlannerMode::LSC) {
            for (int k = 0; k < dim; k++) {
                int m = M - 1;

                for (int i = 1; i < phi; i++) {
                    model.addConstr(x[k * offset_dim + m * offset_seg + n]
                                    - x[k * offset_dim + m * offset_seg + n - i]
                                    == 0.0);
                }
            }
        }
    }

    int TrajOptimizer::getTerminalSegments(const Agent &agent, const traj_t &initial_traj) const {
        for (int m = 0; m < M; m++) {
            if (agent.current_goal_point.distance(initial_traj[m].control_points.back()) < param.goal_threshold) {
                if (m == 0) {
                    return M;
                } else {
                    return M - m + 1;
                }
            }
        }

        return 1;
    }

    int TrajOptimizer::getTerminalSegments_old(const Agent &agent) const {
        int terminal_segments;
        double ideal_flight_time = (agent.current_goal_point - agent.current_state.position).norm()
                                   / agent.nominal_velocity;

        terminal_segments = std::max(
                static_cast<int>((M * param.dt - ideal_flight_time + SP_EPSILON) / param.dt),
                1
        );

        return terminal_segments;
    }

}