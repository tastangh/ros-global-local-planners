#include "planners/planners.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>

int main() {
    using namespace planners;
    BoustrophedonCoveragePlanner global_planner(4.0, 3.0, 0.75, 0.15);
    const auto path = global_planner.generate_path();
    PurePursuitController local_planner(0.45, 0.5, 2.0, 0.15);

    std::cout << "#WAYPOINTS " << path.size() << "\n";
    for (const auto& wp : path) {
        std::cout << "W," << std::fixed << std::setprecision(4) << wp.x << "," << wp.y << "\n";
    }

    Pose2D pose{0.0, 0.0, 0.0};
    const double dt = 0.05;
    for (int step = 0; step < 1200; ++step) {
        const double cte = PurePursuitController::cross_track_error(pose, path);
        std::cout << "T," << step << "," << std::fixed << std::setprecision(4)
                  << pose.x << "," << pose.y << "," << cte << "\n";
        if (local_planner.goal_reached(pose, path)) break;
        const auto cmd = local_planner.compute_velocity(pose, path);
        pose.x += cmd.linear_v * dt * std::cos(pose.theta);
        pose.y += cmd.linear_v * dt * std::sin(pose.theta);
        pose.theta += cmd.angular_w * dt;
    }
    return 0;
}
