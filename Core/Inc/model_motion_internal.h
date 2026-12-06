/**
 * @file model_motion_internal.h
 * @brief 高层动作到车体速度目标的私有契约
 * @author zzm
 */

#ifndef MODEL_MOTION_INTERNAL_H
#define MODEL_MOTION_INTERNAL_H

#include "model/model.h"
#include "model_core_internal.h"
#include "model_pose_internal.h"

#include <stdbool.h>
#include <stdint.h>

typedef uint32_t ModelMotion_Outcome;
enum {
    MODEL_MOTION_ACTIVE = 0,
    MODEL_MOTION_COMPLETED,
    MODEL_MOTION_TIMED_OUT
};

typedef struct {
    uint32_t start_us;
    uint32_t settling_start_us;
    float target_x_m;
    float target_y_m;
    float target_yaw_rad;
    float travel_yaw_rad;
    float max_abs_linear_mps;
    float max_abs_angular_rad_s;
    float heading_integral_output_rad_s;
    uint32_t timeout_us;
    uint8_t flags;
    uint8_t drive_flags;
} ModelMotion_State;

typedef struct {
    float linear_target_mps;
    float angular_target_rad_s;
    float target_x_m;
    float target_y_m;
    float target_yaw_rad;
    float position_error_m;
    float heading_error_rad;
    uint32_t elapsed_us;
    uint32_t settling_us;
    ModelMotion_Outcome outcome;
} ModelMotion_Diagnostics;

/** @brief 校验 ROTATE_TO 生命周期和值域。 */
bool ModelMotion_RotateToConfigIsValid(const Model_RotateToConfig *config);

/** @brief 校验 DRIVE_TO 生命周期和值域。 */
bool ModelMotion_DriveToConfigIsValid(const Model_DriveToConfig *config);

/** @brief 校验私有动作计时状态。 */
bool ModelMotion_StateIsValid(const ModelMotion_State *state);

/** @brief 清空动作计时与稳定窗口。 */
void ModelMotion_Reset(ModelMotion_State *state);

/** @brief 查询 Model 全局时间历史是否已建立。 */
bool ModelMotion_TimeIsInitialized(const ModelMotion_State *state);

/** @brief 更新 Model 全局时间历史标志。 */
void ModelMotion_SetTimeInitialized(
    ModelMotion_State *state,
    bool initialized);

/** @brief 读取当前已锁存动作类型。 */
Model_ActionKind ModelMotion_ActionKind(const ModelMotion_State *state);

/** @brief 读取当前已锁存动作状态。 */
Model_ActionState ModelMotion_ActionState(const ModelMotion_State *state);

/** @brief 原子更新当前动作类型与状态。 */
void ModelMotion_SetAction(
    ModelMotion_State *state,
    Model_ActionKind kind,
    Model_ActionState action_state);

/**
 * @brief 把当前动作解析成整形前车体速度目标。
 * @param config 完整 Model 配置
 * @param state 当前动作私有状态
 * @param action 当前动作请求
 * @param now_us 当前单调微秒时间
 * @param dt_s 当前控制周期秒数
 * @param pose 当前一致局部位姿与车体速度
 * @param diagnostics 输出动作目标、误差、计时和终态
 * @return 输入与计算均有效时为 OK
 */
ModelCore_Status ModelMotion_Step(
    const Model_Config *config,
    ModelMotion_State *state,
    const Model_ActionRequest *action,
    uint32_t now_us,
    float dt_s,
    const ModelCore_PoseState *pose,
    ModelMotion_Diagnostics *diagnostics);

/** @brief 把高层动作诊断写入已清零的公共输出帧。 */
void ModelMotion_Publish(
    const ModelMotion_Diagnostics *diagnostics,
    Model_OutputFrame *output);

#endif
