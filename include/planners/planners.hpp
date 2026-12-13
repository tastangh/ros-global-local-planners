#ifndef PLANNERS_PLANNERS_HPP
#define PLANNERS_PLANNERS_HPP

#include <cstddef>
#include <vector>

namespace planners {

struct Waypoint2D {
    double x = 0.0;
    double y = 0.0;
};

struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

struct VelocityCmd {
    double linear_v = 0.0;
    double angular_w = 0.0;
};

class BoustrophedonCoveragePlanner {
public:
    BoustrophedonCoveragePlanner(double width_m, double height_m, double lane_spacing_m, double step_m = 0.15);
    std::vector<Waypoint2D> generate_path() const;

private:
    double width_;
    double height_;
    double spacing_;
    double step_;
};

class PurePursuitController {
public:
    PurePursuitController(double lookahead_m = 0.45,
                          double max_linear_v = 0.5,
                          double max_angular_w = 1.8,
                          double goal_tolerance_m = 0.15);

    VelocityCmd compute_velocity(const Pose2D& pose, const std::vector<Waypoint2D>& path) const;
    bool goal_reached(const Pose2D& pose, const std::vector<Waypoint2D>& path) const;
    static double cross_track_error(const Pose2D& pose, const std::vector<Waypoint2D>& path);

private:
    double lookahead_;
    double max_v_;
    double max_w_;
    double goal_tol_;
};

}  // namespace planners

#endif  // PLANNERS_PLANNERS_HPP
