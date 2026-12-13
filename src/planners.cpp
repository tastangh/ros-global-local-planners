#include "planners/planners.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace planners {

BoustrophedonCoveragePlanner::BoustrophedonCoveragePlanner(double width_m,
                                                           double height_m,
                                                           double lane_spacing_m,
                                                           double step_m)
    : width_(width_m), height_(height_m), spacing_(lane_spacing_m), step_(step_m) {}

std::vector<Waypoint2D> BoustrophedonCoveragePlanner::generate_path() const {
    std::vector<Waypoint2D> path;
    bool forward = true;
    for (double y = 0.0; y <= height_ + 1e-9; y += spacing_) {
        if (forward) {
            for (double x = 0.0; x <= width_ + 1e-9; x += step_) {
                path.push_back({std::min(x, width_), std::min(y, height_)});
            }
        } else {
            for (double x = width_; x >= -1e-9; x -= step_) {
                path.push_back({std::max(x, 0.0), std::min(y, height_)});
            }
        }
        forward = !forward;
    }
    return path;
}

PurePursuitController::PurePursuitController(double lookahead_m,
                                             double max_linear_v,
                                             double max_angular_w,
                                             double goal_tolerance_m)
    : lookahead_(lookahead_m), max_v_(max_linear_v), max_w_(max_angular_w), goal_tol_(goal_tolerance_m) {}

bool PurePursuitController::goal_reached(const Pose2D& pose, const std::vector<Waypoint2D>& path) const {
    if (path.empty()) return true;
    const auto& g = path.back();
    return std::hypot(g.x - pose.x, g.y - pose.y) <= goal_tol_;
}

double PurePursuitController::cross_track_error(const Pose2D& pose, const std::vector<Waypoint2D>& path) {
    double best = std::numeric_limits<double>::max();
    for (const auto& wp : path) {
        best = std::min(best, std::hypot(wp.x - pose.x, wp.y - pose.y));
    }
    return best;
}

VelocityCmd PurePursuitController::compute_velocity(const Pose2D& pose,
                                                    const std::vector<Waypoint2D>& path) const {
    if (goal_reached(pose, path)) return {0.0, 0.0};

    // Locate closest point on path, then search forward for lookahead target
    std::size_t nearest = 0;
    double best_d = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < path.size(); ++i) {
        double d = std::hypot(path[i].x - pose.x, path[i].y - pose.y);
        if (d < best_d) {
            best_d = d;
            nearest = i;
        }
    }

    Waypoint2D target = path.back();
    for (std::size_t i = nearest; i < path.size(); ++i) {
        if (std::hypot(path[i].x - pose.x, path[i].y - pose.y) >= lookahead_) {
            target = path[i];
            break;
        }
    }

    const double dx = target.x - pose.x;
    const double dy = target.y - pose.y;
    const double c = std::cos(pose.theta);
    const double s = std::sin(pose.theta);
    const double x_local = c * dx + s * dy;
    const double y_local = -s * dx + c * dy;

    const double ld2 = std::max(x_local * x_local + y_local * y_local, 1e-6);
    const double kappa = (2.0 * y_local) / ld2;
    const double v = (x_local < 0.0) ? (0.3 * max_v_) : max_v_;
    const double w = std::clamp(v * kappa, -max_w_, max_w_);
    return {v, w};
}

}  // namespace planners
