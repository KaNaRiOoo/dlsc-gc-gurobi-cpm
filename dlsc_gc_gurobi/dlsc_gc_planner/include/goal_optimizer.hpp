#ifndef DLSC_GC_PLANNER_GOAL_OPTIMIZER_HPP
#define DLSC_GC_PLANNER_GOAL_OPTIMIZER_HPP

#include <sp_const.hpp>
#include <param.hpp>
#include <mission.hpp>
#include <collision_constraints.hpp>

// Eigen
#include <Eigen/Dense>
#include <Eigen/Geometry>

// GUROBI
#include "gurobi_c++.h"
#include <vector>

namespace MATP {
    class GoalOptimizer {
    public:
        GoalOptimizer(const Param& param, const Mission& mission);

        point3d solve(const Agent& agent,
                      const CollisionConstraints& constraints,
                      const point3d &current_goal_point,
                      const point3d &next_waypoint);

    private:
        Param param;
        Mission mission;

        void populatebyrow(GRBModel& model,
                   std::vector<GRBVar>& x,
                   const Agent& agent,
                   const CollisionConstraints& constraints,
                   const point3d &current_goal_point,
                   const point3d &next_waypoint);
    };
}


#endif //DLSC_GC_PLANNER_GOAL_OPTIMIZER_HPP
