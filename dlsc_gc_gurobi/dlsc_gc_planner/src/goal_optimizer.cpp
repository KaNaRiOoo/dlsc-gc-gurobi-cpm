#include "goal_optimizer.hpp"

namespace MATP {

    GoalOptimizer::GoalOptimizer(const Param &_param, const Mission &_mission)
            : param(_param), mission(_mission) {}

    point3d GoalOptimizer::solve(const Agent& agent,
                                  const CollisionConstraints& constraints,
                                  const point3d &current_goal_point,
                                  const point3d &next_waypoint) {
        if (current_goal_point.distance(next_waypoint) < SP_EPSILON_FLOAT) {
            return next_waypoint;
        }

        point3d goal = current_goal_point;

        auto numericalFallbackAllowed = [&]() -> bool {
            bool numerical_error = true;

            if (param.world_use_octomap) {
                Box sfc = constraints.getSFC(param.M - 1);
                if (!sfc.isPointInBox(current_goal_point)) {
                    numerical_error = false;
                }
            }

            for (size_t oi = 0; oi < constraints.getObsSize(); oi++) {
                if (constraints.isDynamicObstacle(oi)) {
                    continue;
                }

                LSC lsc = constraints.getLSC(oi, param.M - 1, param.n);
                if (lsc.normal_vector.norm() < SP_EPSILON_FLOAT) {
                    continue;
                }

                double delta = lsc.normal_vector.dot(current_goal_point - lsc.obs_control_point) - lsc.d;
                if (delta < -SP_EPSILON_FLOAT) {
                    numerical_error = false;
                }
            }

            return numerical_error;
        };

        try {
            GRBEnv env = GRBEnv(true);
            env.set(GRB_IntParam_Threads, 6);
            env.set(GRB_IntParam_OutputFlag, param.log_solver ? 1 : 0);
            env.start();

            GRBModel model(env);
            std::vector<GRBVar> var;

            populatebyrow(model, var, agent, constraints, current_goal_point, next_waypoint);

            std::string QPmodel_path = param.package_path + "/log/QPmodel_goalOpt.lp";
            std::string conflict_path = param.package_path + "/log/conflict_goalOpt.ilp";

            if (param.log_solver) {
                model.write(QPmodel_path);
            }

            model.optimize();

            int status = model.get(GRB_IntAttr_Status);

            if (status == GRB_OPTIMAL || status == GRB_SUBOPTIMAL) {
                double t = var[0].get(GRB_DoubleAttr_X);
                goal = (current_goal_point - next_waypoint) * t + next_waypoint;
            } else {
                if (numericalFallbackAllowed()) {
                    goal = current_goal_point;
                } else {
                    if (!param.log_solver) {
                        model.write(QPmodel_path);
                    }

                    if (status == GRB_INFEASIBLE || status == GRB_INF_OR_UNBD) {
                        ROS_ERROR_STREAM("[GoalOptimizer] Gurobi infeasible at mav " << agent.id
                                         << ", computing IIS");
                        try {
                            model.computeIIS();
                            model.write(conflict_path);
                        } catch (...) {
                            ROS_ERROR_STREAM("[GoalOptimizer] Gurobi IIS could not be written");
                        }
                    } else {
                        ROS_ERROR_STREAM("[GoalOptimizer] Gurobi failed at mav " << agent.id
                                         << ", status = " << status);
                    }

                    throw PlanningReport::QPFAILED;
                }
            }
        } catch (GRBException &e) {
            if (numericalFallbackAllowed()) {
                goal = current_goal_point;
            } else {
                ROS_ERROR_STREAM("[GoalOptimizer] Gurobi exception caught: "
                                 << e.getErrorCode() << " " << e.getMessage());
                throw PlanningReport::QPFAILED;
            }
        } catch (...) {
            ROS_ERROR_STREAM("[GoalOptimizer] Gurobi unknown exception caught");
            throw PlanningReport::QPFAILED;
        }

        return goal;
    }

    void GoalOptimizer::populatebyrow(GRBModel& model,
                                      std::vector<GRBVar>& x,
                                      const Agent &agent,
                                      const CollisionConstraints &constraints,
                                      const point3d &current_goal_point,
                                      const point3d &next_waypoint) {
        size_t N_obs = constraints.getObsSize();

        // Variable t:
        // goal = (current_goal_point - next_waypoint) * t + next_waypoint
        x.push_back(model.addVar(0.0,
                                 1.0 + SP_EPSILON_FLOAT,
                                 0.0,
                                 GRB_CONTINUOUS,
                                 "t"));

        // Cost function: minimize t
        GRBLinExpr cost = 0.0;
        cost += x[0];
        model.setObjective(cost, GRB_MINIMIZE);

        // SFC constraints
        if (param.world_use_octomap) {
            std::vector<LSC> lscs = constraints.getSFC(param.M - 1).convertToLSCs(param.world_dimension);

            for (const auto &lsc: lscs) {
                GRBLinExpr expr = 0.0;

                for (int k = 0; k < param.world_dimension; k++) {
                    expr += lsc.normal_vector(k) *
                            ((current_goal_point(k) - next_waypoint(k)) * x[0]
                             + next_waypoint(k)
                             - lsc.obs_control_point(k));
                }

                expr += -lsc.d;
                model.addConstr(expr >= 0.0);
            }
        }

        // LSC or BVC constraints
        for (size_t oi = 0; oi < N_obs; oi++) {
            if (constraints.isDynamicObstacle(oi)) {
                continue;
            }

            LSC lsc = constraints.getLSC(oi, param.M - 1, param.n);

            if (lsc.normal_vector.norm() < SP_EPSILON_FLOAT) {
                continue;
            }

            GRBLinExpr expr = 0.0;

            for (int k = 0; k < param.world_dimension; k++) {
                expr += lsc.normal_vector(k) *
                        ((current_goal_point(k) - next_waypoint(k)) * x[0]
                         + next_waypoint(k)
                         - lsc.obs_control_point(k));
            }

            expr += -lsc.d;
            model.addConstr(expr >= 0.0);
        }
    }

}