/**
 * @file model_pose_internal.h
 * @brief 局部二维位姿积分与可选 IMU 航向辅助私有契约
 * @author zzm
 */

#ifndef MODEL_POSE_INTERNAL_H
#define MODEL_POSE_INTERNAL_H

#include "model_core_internal.h"

#include <stdbool.h>
#include <stdint.h>

enum {
    MODEL_CORE_POSE_SOURCE_NONE = 0U,
    MODEL_CORE_POSE_SOURCE_ENCODER = (1UL << 0),
    MODEL_CORE_POSE_SOURCE_IMU_ANGULAR_RATE = (1UL << 1),
    MODEL_CORE_POSE_SOURCE_IMU_ATTITUDE = (1UL << 2)
};

typedef struct {
    float attitude_correction_gain;
    float max_attitude_jump_rad;
    int8_t angular_rate_z_sign;
    int8_t attitude_yaw_sign;
} ModelCore_PoseConfig;

typedef struct {
    float x_m;
    float y_m;
    float yaw_rad;
    float linear_mps;
    float angular_rad_s;
    float attitude_offset_rad;
    float last_attitude_rad;
    uint32_t sequence;
    uint32_t source_bits;
    bool valid;
    bool attitude_aligned;
    bool attitude_history_valid;
} ModelCore_PoseState;

typedef struct {
    ModelCore_WheelDelta wheel_delta;
    float dt_s;
    float angular_rate_z_rad_s;
    float attitude_yaw_rad;
    bool angular_rate_fresh;
    bool attitude_fresh;
} ModelCore_PoseObservation;

typedef struct {
    uint32_t source_bits;
    bool attitude_used;
    bool attitude_rejected;
} ModelCore_PoseDiagnostics;

/**
 * @brief 校验局部位姿融合参数
 * @param config 位姿融合参数
 * @return 参数有效时为 OK
 */
ModelCore_Status ModelCore_PoseValidate(const ModelCore_PoseConfig *config);

/**
 * @brief 清空局部位姿、IMU 对齐和速度历史
 * @param state 位姿状态
 */
void ModelCore_PoseReset(ModelCore_PoseState *state);

/**
 * @brief 用编码器增量和可选 IMU 观测推进一次局部位姿
 * @param config 位姿融合参数
 * @param state 位姿状态
 * @param observation 本周期观测
 * @param diagnostics 可选诊断
 * @return 本次计算状态
 */
ModelCore_Status ModelCore_PoseStep(
    const ModelCore_PoseConfig *config,
    ModelCore_PoseState *state,
    const ModelCore_PoseObservation *observation,
    ModelCore_PoseDiagnostics *diagnostics);

#endif
