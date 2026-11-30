#include "tempo/Control.h"
#include "tempo/Facade.h"

namespace tempo {

PathFollower Control::filtered(PathFollower inner, RobotSpeedsFilter filter) {
    PathFollower result = PathFollower::of([inner, filter](const ControlContext& ctx) {
        return filter(inner ? inner(ctx) : ctx.suggested);
    });
    result.initialize = inner.initialize;
    result.reset = inner.reset;
    result.end = inner.end;
    return result;
}

Control::Base Control::resolved_base() const {
    if (family_ == Family::Standard && Tempo::is_ready() && Tempo::config().is_differential()) {
        return Base::Differential;
    }
    return base_;
}

} // namespace tempo
