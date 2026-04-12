#ifndef DET_MAKER_SEARCH_PATTERN_H
#define DET_MAKER_SEARCH_PATTERN_H

#include <string>

#include <geometry_msgs/Vector3.h>
#include <ros/ros.h>

namespace det_maker {

enum class SearchPatternPhase {
    STAGE1 = 0,
    STAGE2,
    STAGE3,
    ASCEND_TO_SAFE_HEIGHT,
    RECLIMB,
    TIMEOUT_HOLD
};

struct SearchPatternConfig {
    bool enabled = true;
    std::string type = "figure8";
    double figure8_aspect_ratio = 0.5;
    double max_xy_velocity_mps = 0.30;
    double stage1_radius_m = 0.15;
    double stage1_period_s = 6.0;
    double stage2_radius_m = 0.30;
    double stage2_period_s = 8.0;
    double stage3_radius_m = 0.45;
    double stage3_period_s = 10.0;
    double reclimb_step_m = 0.20;
    int reclimb_repeats_max = 2;
    double height_reached_tolerance_m = 0.05;
};

struct SearchPatternState {
    bool initialized = false;
    SearchPatternPhase phase = SearchPatternPhase::STAGE1;
    ros::Time phase_started;
    double hold_height_target_m = 0.0;
    int stage3_retries_completed = 0;
};

struct SearchPatternCommand {
    geometry_msgs::Vector3 linear_body_flu;
    geometry_msgs::Vector3 local_offset;
    double hold_height_target_m = 0.0;
    SearchPatternPhase phase = SearchPatternPhase::STAGE1;
    int active_stage = 1;
    int stage3_retries_completed = 0;
    bool timeout_hover = false;
    bool reclimb_active = false;
    std::string status_text = "idle";
};

std::string SearchPatternPhaseToString(SearchPatternPhase phase);
void ResetSearchPatternState(SearchPatternState& state);
void InitializeSearchPatternState(const SearchPatternConfig& config,
                                  const ros::Time& now,
                                  double current_height_m,
                                  double minimum_search_height_m,
                                  SearchPatternState& state);
SearchPatternCommand StepSearchPattern(const SearchPatternConfig& config,
                                       const ros::Time& now,
                                       double current_height_m,
                                       bool height_available,
                                       double minimum_search_height_m,
                                       SearchPatternState& state);

}  // namespace det_maker

#endif  // DET_MAKER_SEARCH_PATTERN_H
