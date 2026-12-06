/**
 * @file motion.h
 * @brief Model 高层运动动作、参数与诊断公共契约
 * @author zzm
 */

#ifndef MODEL_MOTION_H
#define MODEL_MOTION_H

#include <stdbool.h>
#include <stdint.h>

/** @brief Model 支持的高层动作类型。 */
typedef uint32_t Model_ActionKind;
enum {
    MODEL_ACTION_STOP = 0,
    MODEL_ACTION_DIRECT_VELOCITY,
    MODEL_ACTION_ROTATE_TO,
    MODEL_ACTION_DRIVE_TO
};

/** @brief 高层动作运行状态。 */
typedef uint32_t Model_ActionState;
enum {
    MODEL_ACTION_IDLE = 0,
    MODEL_ACTION_ACTIVE,
    MODEL_ACTION_CANCELLED,
    MODEL_ACTION_FAILED,
    MODEL_ACTION_COMPLETED
};

/** @brief 跨周期唯一标识一次底盘动作。 */
typedef struct {
    uint32_t session_id;
    uint32_t request_id;
    uint32_t generation;
} Model_ActionIdentity;

/** @brief 车体直接速度动作参数，单位固定为 SI。 */
typedef struct {
    float linear_mps;
    float angular_rad_s;
} Model_DirectVelocityRequest;

/** @brief 转到局部绝对航向的动作参数。 */
typedef struct {
    float target_yaw_rad;
    uint32_t timeout_us;
} Model_RotateToRequest;

/** @brief 驶向局部绝对位姿的动作参数与单次速度约束。 */
typedef struct {
    float target_x_m;
    float target_y_m;
    float target_yaw_rad;
    float max_abs_linear_mps;
    float max_abs_angular_rad_s;
    uint32_t timeout_us;
    bool require_final_yaw;
    bool allow_reverse;
} Model_DriveToRequest;

/** @brief 动作参数命名联合体，为后续路径动作保持固定请求宽度。 */
typedef union {
    Model_DirectVelocityRequest direct_velocity;
    Model_RotateToRequest rotate_to;
    Model_DriveToRequest drive_to;
} Model_ActionParameters;

/** @brief ROTATE_TO 外环、完成判据与稳定窗口参数。 */
typedef struct {
    uint32_t state;
    float heading_kp;
    float heading_ki;
    float heading_kd;
    float heading_integral_limit_rad_s;
    float max_abs_angular_rad_s;
    float angle_tolerance_rad;
    float settled_angular_rate_rad_s;
    uint32_t settling_time_us;
} Model_RotateToConfig;

/** @brief DRIVE_TO 分阶段外环、完成判据与稳定窗口参数。 */
typedef struct {
    uint32_t state;
    float position_kp;
    float heading_kp;
    float heading_ki;
    float heading_kd;
    float heading_integral_limit_rad_s;
    float max_abs_linear_mps;
    float max_abs_angular_rad_s;
    float alignment_tolerance_rad;
    float position_tolerance_m;
    float heading_tolerance_rad;
    float settled_linear_speed_mps;
    float settled_angular_rate_rad_s;
    uint32_t settling_time_us;
    bool reverse_supported;
} Model_DriveToConfig;

/**
 * @brief APP 每周期完整复制给 Model 的当前动作请求。
 *
 * 所有动作都必须复用同一 Shaper、Kinematics、WheelControl 和安全门。
 * Model 只读取 kind 对应的命名联合体成员。
 */
typedef struct {
    Model_ActionKind kind;
    Model_ActionIdentity identity;
    Model_ActionParameters parameters;
} Model_ActionRequest;

#endif
