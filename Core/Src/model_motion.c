/**
 * @file model_motion.c
 * @brief DIRECT_VELOCITY、ROTATE_TO 与 DRIVE_TO 高层动作解析
 * @author zzm
 */

#include "model_motion_internal.h"

#include <limits.h>
#include <math.h>
#include <string.h>

enum {
    MODEL_MOTION_FLAG_INITIALIZED = (1U << 0),
    MODEL_MOTION_FLAG_SETTLING = (1U << 1),
    MODEL_MOTION_FLAG_TIME_INITIALIZED = (1U << 2),
    MODEL_MOTION_ACTION_KIND_SHIFT = 3U,
    MODEL_MOTION_ACTION_KIND_MASK = (3U << MODEL_MOTION_ACTION_KIND_SHIFT),
    MODEL_MOTION_ACTION_STATE_SHIFT = 5U,
    MODEL_MOTION_ACTION_STATE_MASK = (7U << MODEL_MOTION_ACTION_STATE_SHIFT),
    MODEL_MOTION_DRIVE_REQUIRE_FINAL_YAW = (1U << 0),
    MODEL_MOTION_DRIVE_ALLOW_REVERSE = (1U << 1),
    MODEL_MOTION_DRIVE_REVERSE_SELECTED = (1U << 2),
    MODEL_MOTION_TARGET_ACQUIRED = (1U << 3),
    MODEL_MOTION_DRIVE_FINAL_YAW_ACTIVE = (1U << 4),
    MODEL_MOTION_DRIVE_FLAG_MASK =
        MODEL_MOTION_DRIVE_REQUIRE_FINAL_YAW |
        MODEL_MOTION_DRIVE_ALLOW_REVERSE |
        MODEL_MOTION_DRIVE_REVERSE_SELECTED |
        MODEL_MOTION_TARGET_ACQUIRED |
        MODEL_MOTION_DRIVE_FINAL_YAW_ACTIVE
};

/** @brief 计算有限二维向量长度，避免 newlib hypotf 引入堆依赖。 */
static float ModelMotion_Hypot(float x, float y)
{
    float major = fabsf(x);
    float minor = fabsf(y);
    float ratio;
    float square;
    float root;
    uint32_t iteration;

    if (minor > major) {
        const float swap = major;
        major = minor;
        minor = swap;
    }
    if (major == 0.0F) {
        return 0.0F;
    }
    ratio = minor / major;
    square = 1.0F + (ratio * ratio);
    root = 1.0F;
    for (iteration = 0U; iteration < 4U; ++iteration) {
        root = 0.5F * (root + (square / root));
    }
    return major * root;
}

/** @brief 计算有限二维向量航向，避免 newlib atan2f 引入堆依赖。 */
static float ModelMotion_Atan2(float y, float x)
{
    const float abs_x = fabsf(x);
    const float abs_y = fabsf(y);
    float ratio;
    float squared;
    float angle;

    if ((abs_x == 0.0F) && (abs_y == 0.0F)) {
        return 0.0F;
    }
    if (abs_x >= abs_y) {
        ratio = abs_y / abs_x;
        squared = ratio * ratio;
        angle = ratio *
            (0.9998660F + squared *
             (-0.3302995F + squared *
              (0.1801410F + squared *
               (-0.0851330F + squared * 0.0208351F))));
    } else {
        ratio = abs_x / abs_y;
        squared = ratio * ratio;
        angle = (MODEL_CORE_PI_F * 0.5F) - ratio *
            (0.9998660F + squared *
             (-0.3302995F + squared *
              (0.1801410F + squared *
               (-0.0851330F + squared * 0.0208351F))));
    }
    if (x < 0.0F) {
        angle = MODEL_CORE_PI_F - angle;
    }
    return y < 0.0F ? -angle : angle;
}

/**
 * @brief 以航向误差积分和 IMU 角速度阻尼计算角速度目标。
 * @param heading_kp 航向比例增益
 * @param heading_ki 航向积分增益
 * @param heading_kd 角速度阻尼增益
 * @param integral_limit_rad_s 积分分量绝对限幅
 * @param heading_error_rad 已归一化到负 pi 至正 pi 的航向误差
 * @param angular_rate_rad_s 当前车体角速度
 * @param dt_s 当前控制周期秒数
 * @param output_limit_rad_s 角速度目标绝对限幅
 * @param state 当前动作状态
 * @param output 输出角速度目标
 * @return 输入、状态和结果均有效时为 OK
 */
static ModelCore_Status ModelMotion_HeadingPidStep(
    float heading_kp,
    float heading_ki,
    float heading_kd,
    float integral_limit_rad_s,
    float heading_error_rad,
    float angular_rate_rad_s,
    float dt_s,
    float output_limit_rad_s,
    ModelMotion_State *state,
    float *output)
{
    float integral_candidate;
    float unsaturated;
    float limited;
    ModelCore_Status status;

    if ((state == NULL) || (output == NULL) ||
        (!ModelCore_IsFinite(heading_error_rad)) ||
        (!ModelCore_IsFinite(angular_rate_rad_s)) ||
        (!ModelCore_IsFinite(dt_s)) || (dt_s <= 0.0F)) {
        return MODEL_CORE_STATUS_INVALID_VALUE;
    }
    integral_candidate = state->heading_integral_output_rad_s;
    if (heading_ki > 0.0F) {
        integral_candidate += heading_ki * heading_error_rad * dt_s;
        status = ModelCore_Clamp(
            integral_candidate,
            -integral_limit_rad_s,
            integral_limit_rad_s,
            &integral_candidate);
        if (status != MODEL_CORE_STATUS_OK) {
            return status;
        }
    } else {
        integral_candidate = 0.0F;
    }
    unsaturated = heading_kp * heading_error_rad +
                  integral_candidate -
                  heading_kd * angular_rate_rad_s;
    if (!ModelCore_IsFinite(unsaturated)) {
        return MODEL_CORE_STATUS_INVALID_VALUE;
    }
    status = ModelCore_Clamp(
        unsaturated,
        -output_limit_rad_s,
        output_limit_rad_s,
        &limited);
    if (status != MODEL_CORE_STATUS_OK) {
        return status;
    }
    if ((limited == unsaturated) ||
        ((unsaturated > output_limit_rad_s) &&
         (heading_error_rad < 0.0F)) ||
        ((unsaturated < -output_limit_rad_s) &&
         (heading_error_rad > 0.0F))) {
        state->heading_integral_output_rad_s = integral_candidate;
    }
    *output = limited;
    return MODEL_CORE_STATUS_OK;
}

/** @copydoc ModelMotion_RotateToConfigIsValid */
bool ModelMotion_RotateToConfigIsValid(const Model_RotateToConfig *config)
{
    if ((config == NULL) || (config->state > MODEL_PARAMETER_ACTIVE)) {
        return false;
    }
    if (config->state != MODEL_PARAMETER_ACTIVE) {
        return true;
    }
    return ModelCore_IsFinite(config->heading_kp) &&
           ModelCore_IsFinite(config->heading_ki) &&
           ModelCore_IsFinite(config->heading_kd) &&
           ModelCore_IsFinite(config->heading_integral_limit_rad_s) &&
           ModelCore_IsFinite(config->max_abs_angular_rad_s) &&
           ModelCore_IsFinite(config->angle_tolerance_rad) &&
           ModelCore_IsFinite(config->settled_angular_rate_rad_s) &&
           (config->heading_kp > 0.0F) &&
           (config->heading_ki >= 0.0F) &&
           (config->heading_kd >= 0.0F) &&
           (config->heading_integral_limit_rad_s >= 0.0F) &&
           ((config->heading_ki == 0.0F) ||
            (config->heading_integral_limit_rad_s > 0.0F)) &&
           (config->max_abs_angular_rad_s > 0.0F) &&
           (config->angle_tolerance_rad > 0.0F) &&
           (config->angle_tolerance_rad < MODEL_CORE_PI_F) &&
           (config->settled_angular_rate_rad_s >= 0.0F) &&
           (config->settling_time_us > 0U) &&
           (config->settling_time_us <= (uint32_t)INT32_MAX);
}

/** @copydoc ModelMotion_DriveToConfigIsValid */
bool ModelMotion_DriveToConfigIsValid(const Model_DriveToConfig *config)
{
    if ((config == NULL) || (config->state > MODEL_PARAMETER_ACTIVE)) {
        return false;
    }
    if (config->state != MODEL_PARAMETER_ACTIVE) {
        return true;
    }
    return ModelCore_IsFinite(config->position_kp) &&
           ModelCore_IsFinite(config->heading_kp) &&
           ModelCore_IsFinite(config->heading_ki) &&
           ModelCore_IsFinite(config->heading_kd) &&
           ModelCore_IsFinite(config->heading_integral_limit_rad_s) &&
           ModelCore_IsFinite(config->max_abs_linear_mps) &&
           ModelCore_IsFinite(config->max_abs_angular_rad_s) &&
           ModelCore_IsFinite(config->alignment_tolerance_rad) &&
           ModelCore_IsFinite(config->position_tolerance_m) &&
           ModelCore_IsFinite(config->heading_tolerance_rad) &&
           ModelCore_IsFinite(config->settled_linear_speed_mps) &&
           ModelCore_IsFinite(config->settled_angular_rate_rad_s) &&
           (config->position_kp > 0.0F) &&
           (config->heading_kp > 0.0F) &&
           (config->heading_ki >= 0.0F) &&
           (config->heading_kd >= 0.0F) &&
           (config->heading_integral_limit_rad_s >= 0.0F) &&
           ((config->heading_ki == 0.0F) ||
            (config->heading_integral_limit_rad_s > 0.0F)) &&
           (config->max_abs_linear_mps > 0.0F) &&
           (config->max_abs_angular_rad_s > 0.0F) &&
           (config->alignment_tolerance_rad > 0.0F) &&
           (config->alignment_tolerance_rad < MODEL_CORE_PI_F) &&
           (config->position_tolerance_m > 0.0F) &&
           (config->heading_tolerance_rad > 0.0F) &&
           (config->heading_tolerance_rad < MODEL_CORE_PI_F) &&
           (config->settled_linear_speed_mps >= 0.0F) &&
           (config->settled_angular_rate_rad_s >= 0.0F) &&
           (config->settling_time_us > 0U) &&
           (config->settling_time_us <= (uint32_t)INT32_MAX);
}

/** @copydoc ModelMotion_StateIsValid */
bool ModelMotion_StateIsValid(const ModelMotion_State *state)
{
    return (state != NULL) &&
           ModelCore_IsFinite(state->travel_yaw_rad) &&
           ModelCore_IsFinite(state->heading_integral_output_rad_s) &&
           (ModelMotion_ActionKind(state) <= MODEL_ACTION_DRIVE_TO) &&
           (ModelMotion_ActionState(state) <= MODEL_ACTION_COMPLETED) &&
           ((state->drive_flags & (uint8_t)~MODEL_MOTION_DRIVE_FLAG_MASK) ==
            0U);
}

/** @copydoc ModelMotion_Reset */
void ModelMotion_Reset(ModelMotion_State *state)
{
    if (state != NULL) {
        const uint8_t time_flag = state->flags &
            MODEL_MOTION_FLAG_TIME_INITIALIZED;
        memset(state, 0, sizeof(*state));
        state->flags = time_flag;
    }
}

/** @copydoc ModelMotion_TimeIsInitialized */
bool ModelMotion_TimeIsInitialized(const ModelMotion_State *state)
{
    return (state != NULL) &&
           ((state->flags & MODEL_MOTION_FLAG_TIME_INITIALIZED) != 0U);
}

/** @copydoc ModelMotion_SetTimeInitialized */
void ModelMotion_SetTimeInitialized(
    ModelMotion_State *state,
    bool initialized)
{
    if (state == NULL) {
        return;
    }
    if (initialized) {
        state->flags |= MODEL_MOTION_FLAG_TIME_INITIALIZED;
    } else {
        state->flags &= (uint8_t)~MODEL_MOTION_FLAG_TIME_INITIALIZED;
    }
}

/** @copydoc ModelMotion_ActionKind */
Model_ActionKind ModelMotion_ActionKind(const ModelMotion_State *state)
{
    if (state == NULL) {
        return MODEL_ACTION_STOP;
    }
    return (Model_ActionKind)((state->flags &
        MODEL_MOTION_ACTION_KIND_MASK) >> MODEL_MOTION_ACTION_KIND_SHIFT);
}

/** @copydoc ModelMotion_ActionState */
Model_ActionState ModelMotion_ActionState(const ModelMotion_State *state)
{
    if (state == NULL) {
        return MODEL_ACTION_IDLE;
    }
    return (Model_ActionState)((state->flags &
        MODEL_MOTION_ACTION_STATE_MASK) >>
        MODEL_MOTION_ACTION_STATE_SHIFT);
}

/** @copydoc ModelMotion_SetAction */
void ModelMotion_SetAction(
    ModelMotion_State *state,
    Model_ActionKind kind,
    Model_ActionState action_state)
{
    uint8_t preserved;

    if (state == NULL) {
        return;
    }
    preserved = state->flags & (uint8_t)~(
        MODEL_MOTION_ACTION_KIND_MASK | MODEL_MOTION_ACTION_STATE_MASK);
    state->flags = preserved |
        (uint8_t)(kind << MODEL_MOTION_ACTION_KIND_SHIFT) |
        (uint8_t)(action_state << MODEL_MOTION_ACTION_STATE_SHIFT);
}

/** @brief 检查并计算一次 ROTATE_TO 航向外环。 */
static ModelCore_Status ModelMotion_RotateToStep(
    const Model_Config *config,
    ModelMotion_State *state,
    const Model_RotateToRequest *request,
    uint32_t now_us,
    float dt_s,
    float yaw_rad,
    float angular_rad_s,
    ModelMotion_Diagnostics *diagnostics)
{
    ModelCore_Status status;
    float requested_yaw;
    float current_yaw;
    bool initial_cycle;
    bool angle_settled;
    bool rate_settled;

    if ((!ModelMotion_RotateToConfigIsValid(&config->rotate_to)) ||
        (config->rotate_to.state != MODEL_PARAMETER_ACTIVE)) {
        return MODEL_CORE_STATUS_INVALID_CONFIG;
    }
    if ((!ModelCore_IsFinite(request->target_yaw_rad)) ||
        (!ModelCore_IsFinite(yaw_rad)) ||
        (!ModelCore_IsFinite(angular_rad_s)) ||
        ((request->timeout_us != 0U) &&
         ((request->timeout_us < config->rotate_to.settling_time_us) ||
          (request->timeout_us > (uint32_t)INT32_MAX)))) {
        return MODEL_CORE_STATUS_INVALID_VALUE;
    }

    status = ModelCore_WrapToPi(request->target_yaw_rad, &requested_yaw);
    if (status == MODEL_CORE_STATUS_OK) {
        status = ModelCore_WrapToPi(yaw_rad, &current_yaw);
    }
    if (status != MODEL_CORE_STATUS_OK) {
        return status;
    }

    initial_cycle =
        (state->flags & MODEL_MOTION_FLAG_INITIALIZED) == 0U;
    if (initial_cycle) {
        state->start_us = now_us;
        state->target_yaw_rad = requested_yaw;
        state->timeout_us = request->timeout_us;
        state->flags |= MODEL_MOTION_FLAG_INITIALIZED;
    } else if ((requested_yaw != state->target_yaw_rad) ||
               (request->timeout_us != state->timeout_us)) {
        return MODEL_CORE_STATUS_INVALID_VALUE;
    }
    status = ModelCore_WrapToPi(
        state->target_yaw_rad - current_yaw,
        &diagnostics->heading_error_rad);
    if (status != MODEL_CORE_STATUS_OK) {
        return status;
    }
    status = ModelCore_ElapsedUs(
        now_us, state->start_us, &diagnostics->elapsed_us);
    if (status != MODEL_CORE_STATUS_OK) {
        return status;
    }

    angle_settled =
        fabsf(diagnostics->heading_error_rad) <=
        config->rotate_to.angle_tolerance_rad;
    rate_settled =
        fabsf(angular_rad_s) <=
        config->rotate_to.settled_angular_rate_rad_s;
    if (angle_settled && rate_settled) {
        if ((state->flags & MODEL_MOTION_FLAG_SETTLING) == 0U) {
            state->settling_start_us = now_us;
            state->flags |= MODEL_MOTION_FLAG_SETTLING;
        }
        status = ModelCore_ElapsedUs(
            now_us, state->settling_start_us,
            &diagnostics->settling_us);
        if (status != MODEL_CORE_STATUS_OK) {
            return status;
        }
        if (diagnostics->settling_us >=
            config->rotate_to.settling_time_us) {
            state->drive_flags |= MODEL_MOTION_TARGET_ACQUIRED;
            diagnostics->outcome = MODEL_MOTION_COMPLETED;
            return MODEL_CORE_STATUS_OK;
        }
    } else {
        state->flags &= (uint8_t)~MODEL_MOTION_FLAG_SETTLING;
        state->settling_start_us = 0U;
    }

    if ((state->timeout_us != 0U) &&
        ((state->drive_flags & MODEL_MOTION_TARGET_ACQUIRED) == 0U) &&
        (diagnostics->elapsed_us >= state->timeout_us)) {
        diagnostics->outcome = MODEL_MOTION_TIMED_OUT;
        return MODEL_CORE_STATUS_OK;
    }
    if (angle_settled && rate_settled) {
        state->heading_integral_output_rad_s = 0.0F;
        diagnostics->angular_target_rad_s = 0.0F;
        return MODEL_CORE_STATUS_OK;
    }
    return ModelMotion_HeadingPidStep(
        config->rotate_to.heading_kp,
        config->rotate_to.heading_ki,
        config->rotate_to.heading_kd,
        config->rotate_to.heading_integral_limit_rad_s,
        diagnostics->heading_error_rad,
        angular_rad_s,
        dt_s,
        config->rotate_to.max_abs_angular_rad_s,
        state,
        &diagnostics->angular_target_rad_s);
}

/** @brief 检查并计算一次 DRIVE_TO 分阶段位姿外环。 */
static ModelCore_Status ModelMotion_DriveToStep(
    const Model_Config *config,
    ModelMotion_State *state,
    const Model_DriveToRequest *request,
    uint32_t now_us,
    float dt_s,
    const ModelCore_PoseState *pose,
    ModelMotion_Diagnostics *diagnostics)
{
    ModelCore_Status status;
    float current_yaw;
    float requested_yaw;
    float dx;
    float dy;
    float travel_yaw;
    float travel_cos;
    float travel_sin;
    float longitudinal_error_m;
    float lateral_error_m;
    float course_correction_rad;
    float lookahead_m;
    float travel_sign;
    float command;
    uint8_t request_flags = 0U;
    bool initial_cycle;
    bool position_settled;
    bool heading_settled;
    bool rate_settled;

    if ((!ModelMotion_DriveToConfigIsValid(&config->drive_to)) ||
        (config->drive_to.state != MODEL_PARAMETER_ACTIVE)) {
        return MODEL_CORE_STATUS_INVALID_CONFIG;
    }
    if ((pose == NULL) || (!pose->valid) ||
        (!ModelCore_IsFinite(request->target_x_m)) ||
        (!ModelCore_IsFinite(request->target_y_m)) ||
        (!ModelCore_IsFinite(request->target_yaw_rad)) ||
        (!ModelCore_IsFinite(request->max_abs_linear_mps)) ||
        (!ModelCore_IsFinite(request->max_abs_angular_rad_s)) ||
        (!ModelCore_IsFinite(pose->x_m)) ||
        (!ModelCore_IsFinite(pose->y_m)) ||
        (!ModelCore_IsFinite(pose->yaw_rad)) ||
        (!ModelCore_IsFinite(pose->linear_mps)) ||
        (!ModelCore_IsFinite(pose->angular_rad_s)) ||
        (request->max_abs_linear_mps <= 0.0F) ||
        (request->max_abs_angular_rad_s <= 0.0F) ||
        (request->max_abs_linear_mps >
         config->drive_to.max_abs_linear_mps) ||
        (request->max_abs_angular_rad_s >
         config->drive_to.max_abs_angular_rad_s) ||
        ((request->timeout_us != 0U) &&
         ((request->timeout_us < config->drive_to.settling_time_us) ||
          (request->timeout_us > (uint32_t)INT32_MAX))) ||
        (request->allow_reverse &&
         (!config->drive_to.reverse_supported))) {
        return MODEL_CORE_STATUS_INVALID_VALUE;
    }

    status = ModelCore_WrapToPi(pose->yaw_rad, &current_yaw);
    if (status == MODEL_CORE_STATUS_OK) {
        status = ModelCore_WrapToPi(
            request->target_yaw_rad, &requested_yaw);
    }
    if (status != MODEL_CORE_STATUS_OK) {
        return status;
    }
    if (request->require_final_yaw) {
        request_flags |= MODEL_MOTION_DRIVE_REQUIRE_FINAL_YAW;
    }
    if (request->allow_reverse) {
        request_flags |= MODEL_MOTION_DRIVE_ALLOW_REVERSE;
    }

    initial_cycle =
        (state->flags & MODEL_MOTION_FLAG_INITIALIZED) == 0U;
    if (initial_cycle) {
        float initial_heading_error;

        state->start_us = now_us;
        state->target_x_m = request->target_x_m;
        state->target_y_m = request->target_y_m;
        state->target_yaw_rad = requested_yaw;
        state->max_abs_linear_mps = request->max_abs_linear_mps;
        state->max_abs_angular_rad_s = request->max_abs_angular_rad_s;
        state->timeout_us = request->timeout_us;
        state->drive_flags = request_flags;
        state->travel_yaw_rad = current_yaw;
        dx = state->target_x_m - pose->x_m;
        dy = state->target_y_m - pose->y_m;
        diagnostics->position_error_m = ModelMotion_Hypot(dx, dy);
        if (!ModelCore_IsFinite(diagnostics->position_error_m)) {
            return MODEL_CORE_STATUS_OUT_OF_RANGE;
        }
        if (diagnostics->position_error_m >
            config->drive_to.position_tolerance_m) {
            travel_yaw = ModelMotion_Atan2(dy, dx);
            status = ModelCore_WrapToPi(
                travel_yaw - current_yaw, &initial_heading_error);
            if (status != MODEL_CORE_STATUS_OK) {
                return status;
            }
            if (fabsf(initial_heading_error) >
                (MODEL_CORE_PI_F * 0.5F) && request->allow_reverse) {
                state->drive_flags |=
                    MODEL_MOTION_DRIVE_REVERSE_SELECTED;
                status = ModelCore_WrapToPi(
                    travel_yaw + MODEL_CORE_PI_F, &travel_yaw);
                if (status != MODEL_CORE_STATUS_OK) {
                    return status;
                }
            }
            state->travel_yaw_rad = travel_yaw;
        }
        state->flags |= MODEL_MOTION_FLAG_INITIALIZED;
    } else if ((request->target_x_m != state->target_x_m) ||
               (request->target_y_m != state->target_y_m) ||
               (requested_yaw != state->target_yaw_rad) ||
               (request->max_abs_linear_mps !=
                state->max_abs_linear_mps) ||
               (request->max_abs_angular_rad_s !=
                state->max_abs_angular_rad_s) ||
               (request->timeout_us != state->timeout_us) ||
               ((state->drive_flags &
                 (MODEL_MOTION_DRIVE_REQUIRE_FINAL_YAW |
                  MODEL_MOTION_DRIVE_ALLOW_REVERSE)) != request_flags)) {
        return MODEL_CORE_STATUS_INVALID_VALUE;
    }

    diagnostics->target_x_m = state->target_x_m;
    diagnostics->target_y_m = state->target_y_m;
    diagnostics->target_yaw_rad = state->target_yaw_rad;
    dx = state->target_x_m - pose->x_m;
    dy = state->target_y_m - pose->y_m;
    diagnostics->position_error_m = ModelMotion_Hypot(dx, dy);
    if (!ModelCore_IsFinite(diagnostics->position_error_m)) {
        return MODEL_CORE_STATUS_OUT_OF_RANGE;
    }
    status = ModelCore_ElapsedUs(
        now_us, state->start_us, &diagnostics->elapsed_us);
    if (status != MODEL_CORE_STATUS_OK) {
        return status;
    }

    position_settled = diagnostics->position_error_m <=
        config->drive_to.position_tolerance_m;
    if (position_settled) {
        if ((state->drive_flags &
             MODEL_MOTION_DRIVE_REQUIRE_FINAL_YAW) != 0U) {
            if ((state->drive_flags &
                 MODEL_MOTION_DRIVE_FINAL_YAW_ACTIVE) == 0U) {
                state->heading_integral_output_rad_s = 0.0F;
                state->drive_flags |=
                    MODEL_MOTION_DRIVE_FINAL_YAW_ACTIVE;
            }
            status = ModelCore_WrapToPi(
                state->target_yaw_rad - current_yaw,
                &diagnostics->heading_error_rad);
            if (status != MODEL_CORE_STATUS_OK) {
                return status;
            }
            heading_settled = fabsf(diagnostics->heading_error_rad) <=
                config->drive_to.heading_tolerance_rad;
        } else {
            state->heading_integral_output_rad_s = 0.0F;
            diagnostics->target_yaw_rad = current_yaw;
            diagnostics->heading_error_rad = 0.0F;
            heading_settled = true;
        }
        rate_settled =
            (fabsf(pose->linear_mps) <=
             config->drive_to.settled_linear_speed_mps) &&
            (fabsf(pose->angular_rad_s) <=
             config->drive_to.settled_angular_rate_rad_s);
        if (heading_settled && rate_settled) {
            if ((state->flags & MODEL_MOTION_FLAG_SETTLING) == 0U) {
                state->settling_start_us = now_us;
                state->flags |= MODEL_MOTION_FLAG_SETTLING;
            }
            status = ModelCore_ElapsedUs(
                now_us, state->settling_start_us,
                &diagnostics->settling_us);
            if (status != MODEL_CORE_STATUS_OK) {
                return status;
            }
            if (diagnostics->settling_us >=
                config->drive_to.settling_time_us) {
                state->drive_flags |= MODEL_MOTION_TARGET_ACQUIRED;
                diagnostics->outcome = MODEL_MOTION_COMPLETED;
                return MODEL_CORE_STATUS_OK;
            }
        } else {
            state->flags &= (uint8_t)~MODEL_MOTION_FLAG_SETTLING;
            state->settling_start_us = 0U;
        }
        if ((state->timeout_us != 0U) &&
            ((state->drive_flags & MODEL_MOTION_TARGET_ACQUIRED) == 0U) &&
            (diagnostics->elapsed_us >= state->timeout_us)) {
            diagnostics->outcome = MODEL_MOTION_TIMED_OUT;
            return MODEL_CORE_STATUS_OK;
        }
        if (heading_settled &&
            (fabsf(pose->angular_rad_s) <=
             config->drive_to.settled_angular_rate_rad_s)) {
            state->heading_integral_output_rad_s = 0.0F;
            return MODEL_CORE_STATUS_OK;
        }
        return ModelMotion_HeadingPidStep(
            config->drive_to.heading_kp,
            config->drive_to.heading_ki,
            config->drive_to.heading_kd,
            config->drive_to.heading_integral_limit_rad_s,
            diagnostics->heading_error_rad,
            pose->angular_rad_s,
            dt_s,
            state->max_abs_angular_rad_s,
            state,
            &diagnostics->angular_target_rad_s);
    }

    if ((state->drive_flags &
         MODEL_MOTION_DRIVE_FINAL_YAW_ACTIVE) != 0U) {
        state->drive_flags &=
            (uint8_t)~MODEL_MOTION_DRIVE_FINAL_YAW_ACTIVE;
        state->heading_integral_output_rad_s = 0.0F;
    }
    state->flags &= (uint8_t)~MODEL_MOTION_FLAG_SETTLING;
    state->settling_start_us = 0U;
    if ((state->timeout_us != 0U) &&
        ((state->drive_flags & MODEL_MOTION_TARGET_ACQUIRED) == 0U) &&
        (diagnostics->elapsed_us >= state->timeout_us)) {
        diagnostics->outcome = MODEL_MOTION_TIMED_OUT;
        return MODEL_CORE_STATUS_OK;
    }
    travel_cos = cosf(state->travel_yaw_rad);
    travel_sin = sinf(state->travel_yaw_rad);
    longitudinal_error_m = dx * travel_cos + dy * travel_sin;
    lateral_error_m = -dx * travel_sin + dy * travel_cos;
    if ((!ModelCore_IsFinite(travel_cos)) ||
        (!ModelCore_IsFinite(travel_sin)) ||
        (!ModelCore_IsFinite(longitudinal_error_m)) ||
        (!ModelCore_IsFinite(lateral_error_m))) {
        return MODEL_CORE_STATUS_INVALID_VALUE;
    }
    if (longitudinal_error_m > 0.0F) {
        travel_sign = 1.0F;
    } else if (longitudinal_error_m < 0.0F) {
        travel_sign = -1.0F;
    } else {
        travel_sign =
            (state->drive_flags &
             MODEL_MOTION_DRIVE_REVERSE_SELECTED) != 0U
                ? -1.0F
                : 1.0F;
    }
    lookahead_m = fabsf(longitudinal_error_m);
    if (lookahead_m < (config->drive_to.position_tolerance_m * 4.0F)) {
        lookahead_m = config->drive_to.position_tolerance_m * 4.0F;
    }
    course_correction_rad = travel_sign *
        ModelMotion_Atan2(lateral_error_m, lookahead_m);
    status = ModelCore_Clamp(
        course_correction_rad,
        -config->drive_to.alignment_tolerance_rad,
        config->drive_to.alignment_tolerance_rad,
        &course_correction_rad);
    if (status != MODEL_CORE_STATUS_OK) {
        return status;
    }
    status = ModelCore_WrapToPi(
        state->travel_yaw_rad + course_correction_rad, &travel_yaw);
    if (status != MODEL_CORE_STATUS_OK) {
        return status;
    }
    diagnostics->target_yaw_rad = travel_yaw;
    status = ModelCore_WrapToPi(
        travel_yaw - current_yaw, &diagnostics->heading_error_rad);
    if (status != MODEL_CORE_STATUS_OK) {
        return status;
    }
    status = ModelMotion_HeadingPidStep(
        config->drive_to.heading_kp,
        config->drive_to.heading_ki,
        config->drive_to.heading_kd,
        config->drive_to.heading_integral_limit_rad_s,
        diagnostics->heading_error_rad,
        pose->angular_rad_s,
        dt_s,
        state->max_abs_angular_rad_s,
        state,
        &diagnostics->angular_target_rad_s);
    if (status != MODEL_CORE_STATUS_OK) {
        return status;
    }
    if (fabsf(diagnostics->heading_error_rad) >
        config->drive_to.alignment_tolerance_rad) {
        return MODEL_CORE_STATUS_OK;
    }
    command = config->drive_to.position_kp *
              diagnostics->position_error_m * travel_sign;
    if (!ModelCore_IsFinite(command)) {
        return MODEL_CORE_STATUS_INVALID_VALUE;
    }
    return ModelCore_Clamp(
        command, -state->max_abs_linear_mps,
        state->max_abs_linear_mps,
        &diagnostics->linear_target_mps);
}

/** @copydoc ModelMotion_Step */
ModelCore_Status ModelMotion_Step(
    const Model_Config *config,
    ModelMotion_State *state,
    const Model_ActionRequest *action,
    uint32_t now_us,
    float dt_s,
    const ModelCore_PoseState *pose,
    ModelMotion_Diagnostics *diagnostics)
{
    if ((config == NULL) || (state == NULL) || (action == NULL) ||
        (diagnostics == NULL) || (!ModelMotion_StateIsValid(state))) {
        return MODEL_CORE_STATUS_INVALID_ARGUMENT;
    }
    if ((!ModelCore_IsFinite(dt_s)) || (dt_s <= 0.0F)) {
        return MODEL_CORE_STATUS_INVALID_VALUE;
    }
    memset(diagnostics, 0, sizeof(*diagnostics));
    diagnostics->outcome = MODEL_MOTION_ACTIVE;
    if (action->kind == MODEL_ACTION_DIRECT_VELOCITY) {
        if ((!ModelCore_IsFinite(
                 action->parameters.direct_velocity.linear_mps)) ||
            (!ModelCore_IsFinite(
                 action->parameters.direct_velocity.angular_rad_s)) ||
            (fabsf(action->parameters.direct_velocity.linear_mps) >
             config->linear_shaper.max_abs_target) ||
            (fabsf(action->parameters.direct_velocity.angular_rad_s) >
             config->angular_shaper.max_abs_target)) {
            return MODEL_CORE_STATUS_INVALID_VALUE;
        }
        diagnostics->linear_target_mps =
            action->parameters.direct_velocity.linear_mps;
        diagnostics->angular_target_rad_s =
            action->parameters.direct_velocity.angular_rad_s;
        return MODEL_CORE_STATUS_OK;
    }
    if (action->kind == MODEL_ACTION_ROTATE_TO) {
        if (pose == NULL) {
            return MODEL_CORE_STATUS_INVALID_ARGUMENT;
        }
        return ModelMotion_RotateToStep(
            config, state, &action->parameters.rotate_to, now_us,
            dt_s, pose->yaw_rad, pose->angular_rad_s, diagnostics);
    }
    if (action->kind == MODEL_ACTION_DRIVE_TO) {
        return ModelMotion_DriveToStep(
            config, state, &action->parameters.drive_to, now_us,
            dt_s, pose, diagnostics);
    }
    return MODEL_CORE_STATUS_INVALID_ARGUMENT;
}

/** @copydoc ModelMotion_Publish */
void ModelMotion_Publish(
    const ModelMotion_Diagnostics *diagnostics,
    Model_OutputFrame *output)
{
    if ((diagnostics == NULL) || (output == NULL)) {
        return;
    }
    output->motion_linear_target_mps = diagnostics->linear_target_mps;
    output->motion_angular_target_rad_s = diagnostics->angular_target_rad_s;
    output->motion_target_x_m = diagnostics->target_x_m;
    output->motion_target_y_m = diagnostics->target_y_m;
    output->motion_target_yaw_rad = diagnostics->target_yaw_rad;
    output->position_error_m = diagnostics->position_error_m;
    output->heading_error_rad = diagnostics->heading_error_rad;
    output->motion_elapsed_us = diagnostics->elapsed_us;
    output->motion_settling_us = diagnostics->settling_us;
}
