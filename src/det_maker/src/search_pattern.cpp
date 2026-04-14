#include "search_pattern.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace det_maker {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct StageDefinition {
    double radius_m = 0.0;
    double period_s = 1.0;
    int stage_index = 1;
};

StageDefinition GetStageDefinition(const SearchPatternConfig& config, SearchPatternPhase phase) {
    switch (phase) {
        case SearchPatternPhase::STAGE1:
            return {std::max(0.0, config.stage1_radius_m), std::max(1.0, config.stage1_period_s), 1};
        case SearchPatternPhase::STAGE2:
            return {std::max(0.0, config.stage2_radius_m), std::max(1.0, config.stage2_period_s), 2};
        case SearchPatternPhase::STAGE3:
            return {std::max(0.0, config.stage3_radius_m), std::max(1.0, config.stage3_period_s), 3};
        case SearchPatternPhase::ASCEND_TO_SAFE_HEIGHT:
        case SearchPatternPhase::RECLIMB:
        case SearchPatternPhase::TIMEOUT_HOLD:
        default:
            return {0.0, 1.0, 3};
    }
}

geometry_msgs::Vector3 ComputeFigure8Velocity(const SearchPatternConfig& config,
                                              double elapsed_s,
                                              const StageDefinition& stage) {
    geometry_msgs::Vector3 linear_cmd;
    if (stage.radius_m <= 1e-6 || stage.period_s <= 1e-6) {
        return linear_cmd;
    }

    const double omega = 2.0 * kPi / stage.period_s;
    const double aspect = std::max(0.0, config.figure8_aspect_ratio);

    linear_cmd.x = stage.radius_m * omega * std::cos(omega * elapsed_s);
    linear_cmd.y = 2.0 * aspect * stage.radius_m * omega * std::cos(2.0 * omega * elapsed_s);
    linear_cmd.z = 0.0;

    const double horizontal_speed = std::sqrt(linear_cmd.x * linear_cmd.x + linear_cmd.y * linear_cmd.y);
    const double max_speed = std::max(0.0, config.max_xy_velocity_mps);
    if (horizontal_speed > max_speed && horizontal_speed > 1e-6) {
        const double scale = max_speed / horizontal_speed;
        linear_cmd.x *= scale;
        linear_cmd.y *= scale;
    }
    return linear_cmd;
}

geometry_msgs::Vector3 ComputeFigure8LocalOffset(const SearchPatternConfig& config,
                                                 double elapsed_s,
                                                 const StageDefinition& stage) {
    geometry_msgs::Vector3 local_offset;
    if (stage.radius_m <= 1e-6 || stage.period_s <= 1e-6) {
        return local_offset;
    }

    const double omega = 2.0 * kPi / stage.period_s;
    const double aspect = std::max(0.0, config.figure8_aspect_ratio);

    local_offset.x = stage.radius_m * std::sin(omega * elapsed_s);
    local_offset.y = aspect * stage.radius_m * std::sin(2.0 * omega * elapsed_s);
    local_offset.z = 0.0;
    return local_offset;
}

std::string BuildStatusText(SearchPatternPhase phase,
                            int active_stage,
                            int retries_completed,
                            int retries_max) {
    std::ostringstream oss;
    switch (phase) {
        case SearchPatternPhase::STAGE1:
        case SearchPatternPhase::STAGE2:
        case SearchPatternPhase::STAGE3:
            oss << "search_stage_" << active_stage;
            break;
        case SearchPatternPhase::ASCEND_TO_SAFE_HEIGHT:
            oss << "ascend_to_safe_search_height";
            break;
        case SearchPatternPhase::RECLIMB:
            oss << "reclimb_for_stage3_retry_" << retries_completed << "/" << retries_max;
            break;
        case SearchPatternPhase::TIMEOUT_HOLD:
            oss << "search_timeout_hover";
            break;
    }
    return oss.str();
}

void TransitionToStage(SearchPatternPhase next_phase, const ros::Time& now, SearchPatternState& state) {
    state.phase = next_phase;
    state.phase_started = now;
}

}  // namespace

std::string SearchPatternPhaseToString(SearchPatternPhase phase) {
    switch (phase) {
        case SearchPatternPhase::STAGE1:
            return "stage1";
        case SearchPatternPhase::STAGE2:
            return "stage2";
        case SearchPatternPhase::STAGE3:
            return "stage3";
        case SearchPatternPhase::ASCEND_TO_SAFE_HEIGHT:
            return "ascend_to_safe_height";
        case SearchPatternPhase::RECLIMB:
            return "reclimb";
        case SearchPatternPhase::TIMEOUT_HOLD:
            return "timeout_hold";
    }
    return "unknown";
}

void ResetSearchPatternState(SearchPatternState& state) {
    state = SearchPatternState();
}

void InitializeSearchPatternState(const SearchPatternConfig& config,
                                  const ros::Time& now,
                                  double current_height_m,
                                  double minimum_search_height_m,
                                  SearchPatternState& state) {
    state.initialized = true;
    state.phase = SearchPatternPhase::ASCEND_TO_SAFE_HEIGHT;
    state.phase_started = now;
    state.hold_height_target_m = std::max(0.0, minimum_search_height_m);
    state.stage3_retries_completed = 0;

    if (!config.enabled) {
        state.phase = SearchPatternPhase::TIMEOUT_HOLD;
    } else if (state.hold_height_target_m <= 1e-6) {
        state.hold_height_target_m = std::max(0.0, current_height_m);
        state.phase = SearchPatternPhase::STAGE1;
    } else if (std::abs(current_height_m - state.hold_height_target_m) <=
               std::max(0.0, config.height_reached_tolerance_m)) {
        state.phase = SearchPatternPhase::STAGE1;
    }
}

SearchPatternCommand StepSearchPattern(const SearchPatternConfig& config,
                                       const ros::Time& now,
                                       double current_height_m,
                                       bool height_available,
                                       double minimum_search_height_m,
                                       SearchPatternState& state) {
    if (!state.initialized) {
        InitializeSearchPatternState(config, now, std::max(0.0, current_height_m), minimum_search_height_m, state);
    }

    if (state.phase == SearchPatternPhase::ASCEND_TO_SAFE_HEIGHT &&
        height_available &&
        std::abs(current_height_m - state.hold_height_target_m) <= std::max(0.0, config.height_reached_tolerance_m)) {
        TransitionToStage(SearchPatternPhase::STAGE1, now, state);
    }

    if (state.phase == SearchPatternPhase::RECLIMB &&
        height_available &&
        std::abs(current_height_m - state.hold_height_target_m) <= std::max(0.0, config.height_reached_tolerance_m)) {
        TransitionToStage(SearchPatternPhase::STAGE3, now, state);
    }

    if (state.phase == SearchPatternPhase::STAGE1 ||
        state.phase == SearchPatternPhase::STAGE2 ||
        state.phase == SearchPatternPhase::STAGE3) {
        const StageDefinition stage = GetStageDefinition(config, state.phase);
        const double elapsed_s = std::max(0.0, (now - state.phase_started).toSec());
        if (elapsed_s >= stage.period_s) {
            if (state.phase == SearchPatternPhase::STAGE1) {
                TransitionToStage(SearchPatternPhase::STAGE2, now, state);
            } else if (state.phase == SearchPatternPhase::STAGE2) {
                TransitionToStage(SearchPatternPhase::STAGE3, now, state);
            } else if (state.stage3_retries_completed < std::max(0, config.reclimb_repeats_max)) {
                state.stage3_retries_completed++;
                state.hold_height_target_m += std::max(0.0, config.reclimb_step_m);
                TransitionToStage(SearchPatternPhase::RECLIMB, now, state);
            } else {
                TransitionToStage(SearchPatternPhase::TIMEOUT_HOLD, now, state);
            }
        }
    }

    SearchPatternCommand command;
    command.hold_height_target_m = state.hold_height_target_m;
    command.phase = state.phase;
    command.stage3_retries_completed = state.stage3_retries_completed;

    switch (state.phase) {
        case SearchPatternPhase::STAGE1:
        case SearchPatternPhase::STAGE2:
        case SearchPatternPhase::STAGE3: {
            const StageDefinition stage = GetStageDefinition(config, state.phase);
            const double elapsed_s = std::max(0.0, (now - state.phase_started).toSec());
            command.linear_body_flu = ComputeFigure8Velocity(config, elapsed_s, stage);
            command.local_offset = ComputeFigure8LocalOffset(config, elapsed_s, stage);
            command.active_stage = stage.stage_index;
            break;
        }
        case SearchPatternPhase::ASCEND_TO_SAFE_HEIGHT:
            command.active_stage = 0;
            break;
        case SearchPatternPhase::RECLIMB:
            command.reclimb_active = true;
            command.active_stage = 3;
            break;
        case SearchPatternPhase::TIMEOUT_HOLD:
            command.timeout_hover = true;
            command.active_stage = 3;
            break;
    }

    command.status_text = BuildStatusText(state.phase,
                                          command.active_stage,
                                          state.stage3_retries_completed,
                                          std::max(0, config.reclimb_repeats_max));
    return command;
}

}  // namespace det_maker
