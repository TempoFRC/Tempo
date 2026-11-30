#include "tempo/AimEvaluator.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "Native.h"

// The evaluator's sums of products. They live here, in the library built with
// -ffp-contract=off, rather than in the header: a header compiles under the
// including program's flags, and a compiler that fuses multiply-adds rounds each
// such sum once, where Java and Python round every product first.

namespace tempo {

bool detail::AimEvaluator::passed_element(const std::string& id, const detail::Pose2d& pose) const {
    if (pack_ == nullptr || seg_len_m_ < 1e-9) {
        return false;
    }
    auto b = pack_->element_bounds(id);
    if (!b) {
        return false;
    }
    // Element bounds are in the authored (pack) frame; mirror the segment
    // axis back to that frame so the projection mixes a single frame.
    detail::Point2d start = pack_frame_point(seg_start_);
    detail::Point2d end = pack_frame_point(seg_end_);
    double cx = ((*b)[0] + (*b)[2]) / 2.0;
    double cy = ((*b)[1] + (*b)[3]) / 2.0;
    double dx = end.x_m - start.x_m;
    double dy = end.y_m - start.y_m;
    double len_sq = seg_len_m_ * seg_len_m_;
    double t_elem = ((cx - start.x_m) * dx + (cy - start.y_m) * dy) / len_sq;
    // a mirror is an isometry, so the robot's projection onto the
    // runtime-frame segment equals its pack-frame one.
    double rx = seg_end_.x_m - seg_start_.x_m;
    double ry = seg_end_.y_m - seg_start_.y_m;
    double t_robot = ((pose.x_m - seg_start_.x_m) * rx + (pose.y_m - seg_start_.y_m) * ry)
        / len_sq;
    // the stand-in for the arrival: the robot's projection within the end
    // tolerance of the end.
    double arrived_at = 1.0 - end_tolerance_m_ / seg_len_m_;
    return t_robot >= std::min(std::max(t_elem, 0.0), arrived_at);
}

std::pair<double, double> detail::AimEvaluator::limited_step(
    double from, double target, double last_rate, double dt, double rate, double acceleration) {
    double out[2] = {0.0, 0.0};
    if (native::symbols().aim_limited_step(from, target, last_rate, dt, rate, acceleration, out)
            == 0) {
        throw std::runtime_error("tempo: the aim limiter refused a step");
    }
    return {out[0], out[1]};
}

double detail::AimEvaluator::distance(const detail::Point2d& a, const detail::Point2d& b) {
    double dx = a.x_m - b.x_m;
    double dy = a.y_m - b.y_m;
    return std::sqrt(dx * dx + dy * dy);
}

} // namespace tempo
