/**
 * @file model_core_internal.h
 * @brief Model 数值、传感器健康与轮控原语的私有契约
 * @author zzm
 */

#ifndef MODEL_CORE_INTERNAL_H
#define MODEL_CORE_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MODEL_CORE_PI_F (3.14159265358979323846F)
// 单精度弧度制圆周率。
#define MODEL_CORE_TWO_PI_F (6.28318530717958647692F)
// 单精度完整圆周弧度。
#define MODEL_CORE_MAX_ABS_ANGLE_RAD (1000000.0F)
// 角度范围缩减允许的最大绝对输入，超出时拒绝计算。

typedef enum {
    MODEL_CORE_STATUS_OK = 0,
    MODEL_CORE_STATUS_INVALID_ARGUMENT,
    MODEL_CORE_STATUS_INVALID_CONFIG,
    MODEL_CORE_STATUS_INVALID_VALUE,
    MODEL_CORE_STATUS_OUT_OF_RANGE
} ModelCore_Status;

typedef enum {
    MODEL_CORE_RESET_STARTUP = 0,
    MODEL_CORE_RESET_STOP,
    MODEL_CORE_RESET_ZERO_TARGET,
    MODEL_CORE_RESET_DIRECTION_CHANGE,
    MODEL_CORE_RESET_INVALID_INPUT,
    MODEL_CORE_RESET_ACTION_CHANGE,
    MODEL_CORE_RESET_RECONFIGURE,
    MODEL_CORE_RESET_CAPABILITY_LOST
} ModelCore_ResetReason;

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
} ModelCore_PidConfig;

typedef struct {
    float integral;
    float previous_measurement;
    float derivative_state;
    bool initialized;
} ModelCore_PidState;

typedef struct {
    float proportional;
    float integral;
    float derivative;
    float output;
    bool saturated;
} ModelCore_PidDiagnostics;

typedef struct {
    float acceleration_limit_per_s;
    float deceleration_limit_per_s;
    float dt_min_s;
    float dt_max_s;
} ModelCore_ShaperConfig;

typedef struct {
    float current;
    bool initialized;
} ModelCore_ShaperState;

typedef struct {
    float left_m_per_tick;
    float right_m_per_tick;
    float track_width_m;
} ModelCore_KinematicsConfig;

typedef struct {
    float left_distance_m;
    float right_distance_m;
    float linear_distance_m;
    float yaw_delta_rad;
} ModelCore_WheelDelta;

enum {
    MODEL_CORE_SAMPLE_FLAG_NONE = 0U,
    MODEL_CORE_SAMPLE_FLAG_INVALID_VALUE = (1UL << 0),
    MODEL_CORE_SAMPLE_FLAG_STALE = (1UL << 1),
    MODEL_CORE_SAMPLE_FLAG_DUPLICATE = (1UL << 2),
    MODEL_CORE_SAMPLE_FLAG_OUT_OF_ORDER = (1UL << 3),
    MODEL_CORE_SAMPLE_FLAG_SEQUENCE_GAP = (1UL << 4),
    MODEL_CORE_SAMPLE_FLAG_TIMESTAMP_REVERSED = (1UL << 5)
};

typedef struct {
    uint32_t last_sequence;
    uint32_t last_timestamp_us;
    bool initialized;
} ModelCore_SampleTracker;

typedef struct {
    uint32_t flags;
    uint32_t age_us;
    uint32_t missed_samples;
    bool observed;
    bool fresh;
} ModelCore_SampleResult;

typedef struct {
    float static_forward;
    float velocity_forward;
    float static_reverse;
    float velocity_reverse;
} ModelCore_FeedforwardConfig;

typedef struct {
    ModelCore_FeedforwardConfig feedforward;
    float static_feedforward_transition_speed;
    float running_static_forward;
    float running_static_reverse;
    float startup_boost_release_speed;
    ModelCore_PidConfig feedback;
    float effort_min;
    float effort_max;
    float max_abs_target_speed;
} ModelCore_WheelControlConfig;

typedef struct {
    ModelCore_PidState feedback;
    float startup_boost_scale;
    int8_t last_direction;
    ModelCore_ResetReason last_reset_reason;
} ModelCore_WheelControlState;

typedef struct {
    float feedforward;
    float feedback;
    float proportional;
    float integral;
    float integral_committed;
    float effort;
    bool saturated;
    bool integrator_held;
    ModelCore_ResetReason last_reset_reason;
} ModelCore_WheelControlDiagnostics;

/**
 * @brief 判断单精度数值是否有限
 * @param value 待检查数值
 * @return 非 NaN 且非无穷时为 true
 */
bool ModelCore_IsFinite(float value);

/**
 * @brief 将有限数值限制到闭区间
 * @param value 输入数值
 * @param minimum 区间下界
 * @param maximum 区间上界
 * @param output 输出数值
 * @return 参数和数值有效时为 OK
 */
ModelCore_Status ModelCore_Clamp(
    float value,
    float minimum,
    float maximum,
    float *output);

/**
 * @brief 将有限角度归一化到 [-pi, pi)
 * @param angle_rad 输入角度
 * @param wrapped_rad 输出角度
 * @return 参数、数值和范围有效时为 OK
 */
ModelCore_Status ModelCore_WrapToPi(float angle_rad, float *wrapped_rad);

/**
 * @brief 按无符号半范围规则计算微秒时间差
 * @param now_us 当前时间
 * @param previous_us 过去时间
 * @param elapsed_us 输出时间差
 * @return 时间顺序明确时为 OK
 */
ModelCore_Status ModelCore_ElapsedUs(
    uint32_t now_us,
    uint32_t previous_us,
    uint32_t *elapsed_us);

/**
 * @brief 按无符号半范围规则判断序号是否严格更新
 * @param candidate 候选序号
 * @param reference 参考序号
 * @return 候选序号严格更新时为 true
 */
bool ModelCore_SequenceIsNewer(uint32_t candidate, uint32_t reference);

/**
 * @brief 校验 PID 配置
 * @param config PID 配置
 * @return 配置有效时为 OK
 */
ModelCore_Status ModelCore_PidValidate(const ModelCore_PidConfig *config);

/**
 * @brief 清空 PID 状态
 * @param state PID 状态
 */
void ModelCore_PidReset(ModelCore_PidState *state);

/**
 * @brief 执行一次测量微分、条件积分 PID
 * @param config PID 配置
 * @param state PID 状态
 * @param setpoint 设定值
 * @param measurement 测量值
 * @param dt_s 周期秒数
 * @param output 输出控制量
 * @param diagnostics 可选诊断
 * @return 本次计算状态
 */
ModelCore_Status ModelCore_PidStep(
    const ModelCore_PidConfig *config,
    ModelCore_PidState *state,
    float setpoint,
    float measurement,
    float dt_s,
    float *output,
    ModelCore_PidDiagnostics *diagnostics);

/**
 * @brief 校验目标整形配置
 * @param config 整形配置
 * @return 配置有效时为 OK
 */
ModelCore_Status ModelCore_ShaperValidate(const ModelCore_ShaperConfig *config);

/**
 * @brief 清空目标整形状态
 * @param state 整形状态
 */
void ModelCore_ShaperReset(ModelCore_ShaperState *state);

/**
 * @brief 执行一次有界加减速和跨零整形
 * @param config 整形配置
 * @param state 整形状态
 * @param target 目标值
 * @param dt_s 周期秒数
 * @param stop_requested 是否立即停止
 * @param output 本周期整形结果
 * @return 本次计算状态
 */
ModelCore_Status ModelCore_ShaperStep(
    const ModelCore_ShaperConfig *config,
    ModelCore_ShaperState *state,
    float target,
    float dt_s,
    bool stop_requested,
    float *output);

/**
 * @brief 校验差速运动学配置
 * @param config 运动学配置
 * @return 配置有效时为 OK
 */
ModelCore_Status ModelCore_KinematicsValidate(
    const ModelCore_KinematicsConfig *config);

/**
 * @brief 将车体速度需求转换为左右轮速度
 * @param config 运动学配置
 * @param linear_mps 车体线速度
 * @param angular_rad_s 车体角速度
 * @param left_mps 左轮速度
 * @param right_mps 右轮速度
 * @return 本次计算状态
 */
ModelCore_Status ModelCore_BodyToWheels(
    const ModelCore_KinematicsConfig *config,
    float linear_mps,
    float angular_rad_s,
    float *left_mps,
    float *right_mps);

/**
 * @brief 将左右轮速度转换为车体速度
 * @param config 运动学配置
 * @param left_mps 左轮速度
 * @param right_mps 右轮速度
 * @param linear_mps 车体线速度
 * @param angular_rad_s 车体角速度
 * @return 本次计算状态
 */
ModelCore_Status ModelCore_WheelsToBody(
    const ModelCore_KinematicsConfig *config,
    float left_mps,
    float right_mps,
    float *linear_mps,
    float *angular_rad_s);

/**
 * @brief 将有符号编码器增量转换为轮端和车体增量
 * @param config 运动学配置
 * @param left_ticks 左轮有符号增量
 * @param right_ticks 右轮有符号增量
 * @param delta 输出轮端和车体增量
 * @return 本次计算状态
 */
ModelCore_Status ModelCore_TicksToWheelDelta(
    const ModelCore_KinematicsConfig *config,
    int32_t left_ticks,
    int32_t right_ticks,
    ModelCore_WheelDelta *delta);

/**
 * @brief 复位传感器样本身份跟踪器
 * @param tracker 样本跟踪器
 */
void ModelCore_SampleTrackerReset(ModelCore_SampleTracker *tracker);

/**
 * @brief 检查样本的数值、身份、时间顺序和年龄
 * @param tracker 样本跟踪器
 * @param now_us 当前时间
 * @param sample_timestamp_us 样本时间
 * @param sequence 样本序号
 * @param max_age_us 最大允许年龄
 * @param values_finite 样本数值是否全部有限
 * @param result 输出健康结果
 * @return 参数有效且完成分类时为 OK
 */
ModelCore_Status ModelCore_SampleTrackerUpdate(
    ModelCore_SampleTracker *tracker,
    uint32_t now_us,
    uint32_t sample_timestamp_us,
    uint32_t sequence,
    uint32_t max_age_us,
    bool values_finite,
    ModelCore_SampleResult *result);

/**
 * @brief 校验单轮控制配置
 * @param config 单轮控制配置
 * @return 配置有效时为 OK
 */
ModelCore_Status ModelCore_WheelControlValidate(
    const ModelCore_WheelControlConfig *config);

/**
 * @brief 按明确原因复位单轮控制状态
 * @param state 单轮控制状态
 * @param reason 复位原因
 */
void ModelCore_WheelControlReset(
    ModelCore_WheelControlState *state,
    ModelCore_ResetReason reason);

/**
 * @brief 执行一次前馈加 PI 的单轮控制
 * @param config 单轮控制配置
 * @param state 单轮控制状态
 * @param target_speed_mps 目标轮速
 * @param measured_speed_mps 实测轮速
 * @param dt_s 周期秒数
 * @param enabled 能力与动作是否允许
 * @param effort 输出归一化 effort
 * @param diagnostics 可选诊断
 * @return 本次计算状态
 */
ModelCore_Status ModelCore_WheelControlStep(
    const ModelCore_WheelControlConfig *config,
    ModelCore_WheelControlState *state,
    float target_speed_mps,
    float measured_speed_mps,
    float dt_s,
    bool enabled,
    float *effort,
    ModelCore_WheelControlDiagnostics *diagnostics);

#ifdef __cplusplus
}
#endif

#endif
