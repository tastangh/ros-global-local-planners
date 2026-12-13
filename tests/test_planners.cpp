#include "planners/planners.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

int main() {
    using namespace planners;
    BoustrophedonCoveragePlanner gp(4.0, 3.0, 0.75, 0.2);
    const auto path = gp.generate_path();
    assert(path.size() > 50);

    PurePursuitController lp(0.45, 0.5, 2.0, 0.2);
    Pose2D pose{0.0, 0.0, 0.0};
    double sum_cte = 0.0;
    int steps = 0;
    for (; steps < 1200 && !lp.goal_reached(pose, path); ++steps) {
        sum_cte += PurePursuitController::cross_track_error(pose, path);
        const auto cmd = lp.compute_velocity(pose, path);
        pose.x += cmd.linear_v * 0.05 * std::cos(pose.theta);
        pose.y += cmd.linear_v * 0.05 * std::sin(pose.theta);
        pose.theta += cmd.angular_w * 0.05;
    }
    assert(lp.goal_reached(pose, path));
    const double mean_cte = sum_cte / static_cast<double>(steps);
    std::cout << "[PASS] Goal reached in " << steps << " steps, mean CTE = " << mean_cte << " m\n";
    assert(mean_cte < 0.20);
    return 0;
}
