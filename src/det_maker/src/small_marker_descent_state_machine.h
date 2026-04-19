#ifndef DET_MAKER_SMALL_MARKER_DESCENT_STATE_MACHINE_H
#define DET_MAKER_SMALL_MARKER_DESCENT_STATE_MACHINE_H

#include <limits>
#include <string>

#include <ros/ros.h>

namespace det_maker {

struct SmallMarkerPhaseParameters {
    bool enabled = true;
    double engage_below_height_m = 0.35;
    int engage_stable_frames = 3;
    int reacquire_stable_frames = 2;
    double max_descent_rate_mps = 0.04;
    double lost_hold_s = 0.35;
    bool require_small_marker_for_descent = true;
};

struct SmallMarkerPhaseInput {
    ros::Time now = ros::Time(0);
    bool in_visual_descent = false;
    bool height_available = false;
    double current_height_m = std::numeric_limits<double>::infinity();
    bool target_fresh = false;
    bool small_marker_target = false;
};

struct SmallMarkerPhaseOutput {
    bool phase_active = false;
    bool descent_allowed = true;
    double descent_rate_cap_mps = std::numeric_limits<double>::infinity();
    std::string status = "inactive";
};

class SmallMarkerDescentStateMachine {
public:
    void SetParameters(const SmallMarkerPhaseParameters& params);
    const SmallMarkerPhaseParameters& Parameters() const;
    void Reset();
    SmallMarkerPhaseOutput Step(const SmallMarkerPhaseInput& input);

private:
    enum class Phase {
        INACTIVE = 0,
        WAIT_ENGAGE,
        ACTIVE_TRACKING,
        ACTIVE_REACQUIRE
    };

    static double AgeSeconds(const ros::Time& now, const ros::Time& start);

    SmallMarkerPhaseParameters params_;
    Phase phase_ = Phase::INACTIVE;
    int stable_small_frames_ = 0;
    int reacquire_small_frames_ = 0;
    ros::Time last_small_seen_time_;
    ros::Time missing_since_;
};

}  // namespace det_maker

#endif  // DET_MAKER_SMALL_MARKER_DESCENT_STATE_MACHINE_H
