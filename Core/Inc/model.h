/**
 * @file model.h
 * @brief 纯算法层公共门面、车辆参数生命周期与单周期控制帧
 * @author zzm
 */

#ifndef MODEL_MODEL_H
#define MODEL_MODEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "motion.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MODEL_CONTEXT_BYTES (640U)
// 单个 Model 实例的固定容量存储；实现必须在构建期证明私有状态可装入。
#define MODEL_CONFIG_SCHEMA_VERSION (9U)
// 公共配置结构版本；本版新增连续静摩擦前馈过渡，避免低速目标注入完整 kS。

enum {
    MODEL_FAULT_NONE = 0U,
    MODEL_FAULT_INVALID_INPUT = (1UL << 0),
    MODEL_FAULT_CONFIG = (1UL << 1),
    MODEL_FAULT_CAPABILITY_LOCKED = (1UL << 2),
    MODEL_FAULT_PARAMETER_NOT_ACTIVE = (1UL << 3),
    MODEL_FAULT_SENSOR_UNAVAILABLE = (1UL << 4),
    MODEL_FAULT_UNSUPPORTED_ACTION = (1UL << 5),
    MODEL_FAULT_NUMERIC = (1UL << 6),
    MODEL_FAULT_TIME = (1UL << 7),
    MODEL_FAULT_ACTION_TIMEOUT = (1UL << 8)
};

enum {
    MODEL_CAPABILITY_SENSOR_BASE = (1UL << 0),
    MODEL_CAPABILITY_MOTOR_OUTPUT = (1UL << 1),
    MODEL_CAPABILITY_WHEEL_SPEED = (1UL << 2),
    MODEL_CAPABILITY_LOCAL_POSE = (1UL << 3),
    MODEL_CAPABILITY_DIRECT_VELOCITY_REQUIRED =
        MODEL_CAPABILITY_SENSOR_BASE |
        MODEL_CAPABILITY_MOTOR_OUTPUT |
        MODEL_CAPABILITY_WHEEL_SPEED,
    MODEL_CAPABILITY_ROTATE_TO_REQUIRED =
        MODEL_CAPABILITY_DIRECT_VELOCITY_REQUIRED |
        MODEL_CAPABILITY_LOCAL_POSE,
    MODEL_CAPABILITY_DRIVE_TO_REQUIRED =
        MODEL_CAPABILITY_ROTATE_TO_REQUIRED
};

enum {
    MODEL_SENSOR_FLAG_NONE = 0U,
    MODEL_SENSOR_FLAG_INVALID_VALUE = (1UL << 0),
    MODEL_SENSOR_FLAG_STALE = (1UL << 1),
    MODEL_SENSOR_FLAG_DUPLICATE = (1UL << 2),
    MODEL_SENSOR_FLAG_OUT_OF_ORDER = (1UL << 3),
    MODEL_SENSOR_FLAG_SEQUENCE_GAP = (1UL << 4),
    MODEL_SENSOR_FLAG_TIMESTAMP_REVERSED = (1UL << 5),
    MODEL_SENSOR_FLAG_UNAVAILABLE = (1UL << 6),
    MODEL_SENSOR_FLAG_REJECTED_JUMP = (1UL << 7)
};

enum {
    MODEL_POSE_SOURCE_NONE = 0U,
    MODEL_POSE_SOURCE_ENCODER = (1UL << 0),
    MODEL_POSE_SOURCE_IMU_ANGULAR_RATE = (1UL << 1),
    MODEL_POSE_SOURCE_IMU_ATTITUDE = (1UL << 2)
};

typedef uint32_t Model_PoseQuality;
enum {
    MODEL_POSE_QUALITY_UNAVAILABLE = 0,
    MODEL_POSE_QUALITY_ENCODER_ONLY,
    MODEL_POSE_QUALITY_IMU_AIDED
};

typedef uint32_t Model_Status;
enum {
    MODEL_STATUS_OK = 0,
    MODEL_STATUS_INVALID_ARGUMENT,
    MODEL_STATUS_NOT_INITIALIZED,
    MODEL_STATUS_CONFIG_MISMATCH,
    MODEL_STATUS_CAPABILITY_LOCKED
};

typedef uint32_t Model_ResetReason;
enum {
    MODEL_RESET_STARTUP = 0,
    MODEL_RESET_STOP,
    MODEL_RESET_INVALID_INPUT,
    MODEL_RESET_ACTION_CHANGE,
    MODEL_RESET_RECONFIGURE,
    MODEL_RESET_CAPABILITY_LOST,
    MODEL_RESET_SENSOR_INVALID,
    MODEL_RESET_TIME_INVALID,
    MODEL_RESET_ACTION_TIMEOUT,
    MODEL_RESET_ACTION_COMPLETED
};

/**
 * @brief 参数从采集到生产发布的生命周期。
 *
 * 只有 ACTIVE 会被 Model 计入运动所需参数掩码。CANDIDATE 和
 * VALIDATED 可随配置传入用于诊断，但不得产生任何非零执行器输出。
 */
typedef uint32_t Model_ParameterState;
enum {
    MODEL_PARAMETER_UNSET = 0,
    MODEL_PARAMETER_CANDIDATE,
    MODEL_PARAMETER_VALIDATED,
    MODEL_PARAMETER_ACTIVE
};

/**
 * @brief BSP 已完成电气方向解码后的左右编码器样本。
 *
 * delta_ticks 是本样本覆盖区间的有符号增量；Model 仍会应用车辆几何
 * 中的机械符号。valid 为 false 时，sequence 或 tick 数值都不能用于控制。
 */
typedef struct {
    int32_t left_delta_ticks;
    int32_t right_delta_ticks;
    uint32_t sequence;
    uint32_t timestamp_us;
    bool valid;
} Model_EncoderSample;

/** @brief 一类三轴 IMU 观测及其独立身份与时效。 */
typedef struct {
    float x;
    float y;
    float z;
    uint32_t sequence;
    uint32_t timestamp_us;
    bool valid;
} Model_ImuVectorSample;

/** @brief 与具体 IMU 型号无关的惯性输入集合。 */
typedef struct {
    Model_ImuVectorSample acceleration_mps2;
    Model_ImuVectorSample angular_rate_rad_s;
    Model_ImuVectorSample attitude_rad;
} Model_ImuSample;

/** @brief 与内部 PID 原语逐字段对应的公共控制器配置。 */
typedef struct {
    float kp;
    float ki;
    float kd;
    float output_min;
    float output_max;
    float integral_min;
    float integral_max;
    float derivative_cutoff_hz;
    float dt_min_s;
    float dt_max_s;
} Model_PidConfig;

/** @brief 差速底盘机械几何与 BSP tick 到车体前进方向的符号。 */
typedef struct {
    Model_ParameterState state;
    float left_m_per_tick;
    float right_m_per_tick;
    float track_width_m;
    int8_t left_tick_sign;
    int8_t right_tick_sign;
} Model_WheelGeometry;

/** @brief 单轮四象限前馈、目标速度包络与归一化 effort 包络。 */
typedef struct {
    Model_ParameterState state;
    float static_forward;
    float velocity_forward;
    float static_reverse;
    float velocity_reverse;
    float effort_min;
    float effort_max;
    float max_abs_target_speed_mps;
} Model_WheelPlant;

/** @brief 单轮反馈控制器参数组；首版 WheelControl 只接受 PI。 */
typedef struct {
    Model_ParameterState state;
    float static_feedforward_transition_speed_mps;
    float running_static_forward;
    float running_static_reverse;
    float startup_boost_release_speed_mps;
    Model_PidConfig feedback;
} Model_WheelControllerConfig;

/** @brief 单个车体速度分量的目标包络与显式周期范围。 */
typedef struct {
    Model_ParameterState state;
    float max_abs_target;
    float acceleration_limit_per_s;
    float deceleration_limit_per_s;
    float dt_min_s;
    float dt_max_s;
} Model_ShaperConfig;

/** @brief 编码器进入闭环所需的独立时效参数组。 */
typedef struct {
    Model_ParameterState state;
    uint32_t max_age_us;
} Model_EncoderHealthConfig;

/** @brief 局部位姿估计与可选 IMU 航向辅助参数。 */
typedef struct {
    Model_ParameterState state;
    uint32_t encoder_max_age_us;
    uint32_t angular_rate_max_age_us;
    uint32_t attitude_max_age_us;
    float attitude_correction_gain;
    float max_attitude_jump_rad;
    int8_t angular_rate_z_sign;
    int8_t attitude_yaw_sign;
} Model_LocalizationConfig;

/**
 * @brief 一份完整、可原子复制进 Model 的车辆控制配置。
 *
 * schema 和 generation 有效只说明配置容器可识别。任一必需参数组不是
 * ACTIVE 时，Model_Init 仍成功以允许安全启动，但所有运动请求固定归零。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t generation;
    Model_WheelGeometry wheel_geometry;
    Model_WheelPlant left_wheel_plant;
    Model_WheelPlant right_wheel_plant;
    Model_WheelControllerConfig left_wheel_controller;
    Model_WheelControllerConfig right_wheel_controller;
    Model_ShaperConfig linear_shaper;
    Model_ShaperConfig angular_shaper;
    Model_EncoderHealthConfig encoder_health;
    Model_LocalizationConfig localization;
    Model_RotateToConfig rotate_to;
    Model_DriveToConfig drive_to;
} Model_Config;

/** @brief 单个控制周期内由 APP 组装的只读输入快照。 */
typedef struct {
    uint32_t now_us;
    float dt_s;
    uint32_t config_generation;
    bool stop_requested;
    bool motion_authorized;
    uint32_t capability_bits;
    Model_EncoderSample encoder;
    Model_ImuSample imu;
    Model_ActionRequest action;
} Model_InputFrame;

/** @brief Model 在单周期内发布的一致局部位姿与观测健康。 */
typedef struct {
    float x_m;
    float y_m;
    float yaw_rad;
    float linear_mps;
    float angular_rad_s;
    uint32_t sequence;
    uint32_t source_bits;
    Model_PoseQuality quality;
    uint32_t encoder_age_us;
    uint32_t angular_rate_age_us;
    uint32_t attitude_age_us;
    uint32_t encoder_flags;
    uint32_t angular_rate_flags;
    uint32_t attitude_flags;
    bool valid;
} Model_PoseEstimate;

/**
 * @brief 一次 Model_Step 生成的完整一致输出。
 *
 * 任何错误或门控拒绝都会先清空整帧，因此 actuator_enable 必为 false，
 * effort 和速度诊断必为零；随后才写入状态、原因、身份和健康位。
 */
typedef struct {
    Model_Status status;
    uint32_t fault_bits;
    uint32_t config_generation;
    Model_ActionIdentity action_identity;
    Model_ActionState action_state;
    Model_ResetReason reset_reason;
    uint32_t sensor_flags;
    Model_PoseEstimate pose;
    float target_left_speed_mps;
    float target_right_speed_mps;
    float measured_left_speed_mps;
    float measured_right_speed_mps;
    float left_effort;
    float right_effort;
    float left_feedforward_effort;
    float right_feedforward_effort;
    float left_feedback_effort;
    float right_feedback_effort;
    float left_proportional_effort;
    float right_proportional_effort;
    float left_integral_effort;
    float right_integral_effort;
    float left_integral_committed_effort;
    float right_integral_committed_effort;
    float motion_linear_target_mps;
    float motion_angular_target_rad_s;
    float motion_target_x_m;
    float motion_target_y_m;
    float motion_target_yaw_rad;
    float position_error_m;
    float heading_error_rad;
    uint32_t motion_elapsed_us;
    uint32_t motion_settling_us;
    bool left_saturated;
    bool right_saturated;
    bool left_integrator_held;
    bool right_integrator_held;
    bool actuator_enable;
} Model_OutputFrame;

typedef union {
    max_align_t alignment;
    uint8_t bytes[MODEL_CONTEXT_BYTES];
} Model_Context;

/*
 * 公共结构是 Host/ARM 共用的进程内 ABI，不得直接持久化或上线传输。
 * 持久化、CRC 与线协议必须逐字段编码，避免依赖填充字节和端序。
 */
#if defined(__cplusplus)
#define MODEL_ABI_STATIC_ASSERT(condition, message) static_assert((condition), message)
#define MODEL_ABI_ALIGNOF(type) alignof(type)
#else
#define MODEL_ABI_STATIC_ASSERT(condition, message) _Static_assert((condition), message)
#define MODEL_ABI_ALIGNOF(type) _Alignof(type)
#endif

MODEL_ABI_STATIC_ASSERT(sizeof(bool) == 1U, "Model bool ABI 漂移");
MODEL_ABI_STATIC_ASSERT(sizeof(Model_Status) == 4U, "Model_Status ABI 漂移");
MODEL_ABI_STATIC_ASSERT(sizeof(Model_ResetReason) == 4U, "Model_ResetReason ABI 漂移");
MODEL_ABI_STATIC_ASSERT(sizeof(Model_ParameterState) == 4U, "参数状态 ABI 漂移");
MODEL_ABI_STATIC_ASSERT(sizeof(Model_ActionKind) == 4U, "动作类型 ABI 漂移");
MODEL_ABI_STATIC_ASSERT(sizeof(Model_ActionState) == 4U, "动作状态 ABI 漂移");
MODEL_ABI_STATIC_ASSERT(sizeof(Model_PoseQuality) == 4U, "位姿质量 ABI 漂移");
MODEL_ABI_STATIC_ASSERT(
    sizeof(Model_Context) == MODEL_CONTEXT_BYTES,
    "Model_Context 固定容量 ABI 漂移");
MODEL_ABI_STATIC_ASSERT(
    MODEL_ABI_ALIGNOF(Model_Context) >= MODEL_ABI_ALIGNOF(max_align_t),
    "Model_Context 对齐不足");

#undef MODEL_ABI_ALIGNOF
#undef MODEL_ABI_STATIC_ASSERT

/**
 * @brief 初始化 Model 实例并复制完整配置。
 * @param context Model 固定容量上下文
 * @param config 只读完整配置；未 ACTIVE 参数不会导致启动失败
 * @return 配置容器有效时为 MODEL_STATUS_OK
 */
Model_Status Model_Init(Model_Context *context, const Model_Config *config);

/**
 * @brief 执行一次确定性控制事务。
 * @param context Model 上下文
 * @param input 本周期不可变输入帧
 * @param output 本周期一致输出帧
 * @return 本周期计算或门控结果
 */
Model_Status Model_Step(
    Model_Context *context,
    const Model_InputFrame *input,
    Model_OutputFrame *output);

/**
 * @brief 原子替换完整配置并使此前动作身份失效。
 * @param context Model 上下文
 * @param config generation 严格更新的新配置
 * @return 配置替换结果；失败时旧上下文逐字节保持不变
 */
Model_Status Model_Reconfigure(
    Model_Context *context,
    const Model_Config *config);

/**
 * @brief 按明确原因复位运行状态并保持已复制配置。
 * @param context Model 上下文
 * @param reason 复位原因；越界值会规范化为 INVALID_INPUT
 */
void Model_Reset(Model_Context *context, Model_ResetReason reason);

#ifdef __cplusplus
}
#endif

#endif
