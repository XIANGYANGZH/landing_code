#include "small_marker_descent_state_machine.h"

#include <algorithm>

namespace det_maker {

void SmallMarkerDescentStateMachine::SetParameters(const SmallMarkerPhaseParameters& params) {
    params_ = params;
    params_.engage_stable_frames = std::max(1, params_.engage_stable_frames);
    params_.reacquire_stable_frames = std::max(1, params_.reacquire_stable_frames);
    params_.max_descent_rate_mps = std::max(0.0, params_.max_descent_rate_mps);
    params_.lost_hold_s = std::max(0.0, params_.lost_hold_s);
}

const SmallMarkerPhaseParameters& SmallMarkerDescentStateMachine::Parameters() const {
    return params_;
}

void SmallMarkerDescentStateMachine::Reset() {
    phase_ = Phase::INACTIVE;
    stable_small_frames_ = 0;
    reacquire_small_frames_ = 0;
    last_small_seen_time_ = ros::Time(0);
    missing_since_ = ros::Time(0);
}

double SmallMarkerDescentStateMachine::AgeSeconds(const ros::Time& now, const ros::Time& start) {
    if (now.isZero() || start.isZero()) {
        return std::numeric_limits<double>::infinity();
    }
    return std::max(0.0, (now - start).toSec());
}

SmallMarkerPhaseOutput SmallMarkerDescentStateMachine::Step(const SmallMarkerPhaseInput& input) {
    SmallMarkerPhaseOutput output;

    if (!params_.enabled || !input.in_visual_descent) {
        Reset();
        return output;
    }

    const bool low_height_gate =
        input.height_available &&
        params_.engage_below_height_m > 0.0 &&
        input.current_height_m <= params_.engage_below_height_m;
    const bool small_visible = input.target_fresh && input.small_marker_target;

    if (phase_ == Phase::INACTIVE) {
        if (low_height_gate) {
            phase_ = Phase::WAIT_ENGAGE;
        }
    }

    if (phase_ == Phase::WAIT_ENGAGE) {
        if (!low_height_gate) {
            Reset();
            return output;
        }
        if (small_visible) {
            ++stable_small_frames_;
            last_small_seen_time_ = input.now;
            missing_since_ = ros::Time(0);
        } else {
            stable_small_frames_ = 0;
        }
        output.status = "wait_small_engage";
        if (stable_small_frames_ >= params_.engage_stable_frames) {
            phase_ = Phase::ACTIVE_TRACKING;
            reacquire_small_frames_ = params_.reacquire_stable_frames;
        }
        return output;
    }

    output.phase_active = true;
    output.descent_rate_cap_mps = params_.max_descent_rate_mps;
    output.descent_allowed = true;

    if (small_visible) {
        last_small_seen_time_ = input.now;
        missing_since_ = ros::Time(0);
        if (phase_ == Phase::ACTIVE_REACQUIRE) {
            ++reacquire_small_frames_;
            if (reacquire_small_frames_ >= params_.reacquire_stable_frames) {
                phase_ = Phase::ACTIVE_TRACKING;
                output.status = "small_tracking";
            } else {
                output.status = "small_reacquire_hold";
                output.descent_allowed = false;
            }
        } else {
            phase_ = Phase::ACTIVE_TRACKING;
            output.status = "small_tracking";
        }
        return output;
    }

    if (missing_since_.isZero()) {
        missing_since_ = input.now;
    }
    const double missing_age_s = AgeSeconds(input.now, missing_since_);
    phase_ = Phase::ACTIVE_REACQUIRE;
    reacquire_small_frames_ = 0;
    output.status = "small_missing_hold";
    if (missing_age_s <= params_.lost_hold_s) {
        output.descent_allowed = false;
    } else if (params_.require_small_marker_for_descent) {
        // Keep small-marker preference but avoid deadlock if only large marker stays visible.
        output.status = "small_missing_fallback";
        output.descent_allowed = true;
    }
    return output;
}

}  // namespace det_maker
