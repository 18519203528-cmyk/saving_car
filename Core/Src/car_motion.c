/**
 * @file car_motion.c
 * @brief BMI088航向数据与Model运动控制算法的连接
 */

#include "car_motion.h"
#include "model_motion_internal.h"
#include "imu_internal.h"
#include "main.h"

// 航向PID控制参数
static const Model_Config motion_config = {
    .rotate_to = {
        .state = MODEL_PARAMETER_ACTIVE,
        .heading_kp = 0.05F,
        .heading_ki = 0.0F,
        .heading_kd = 0.0F,
        .heading_integral_limit_rad_s = 0.12F,
        .max_abs_angular_rad_s = 1.20F,
        .angle_tolerance_rad = 0.0349066F,
        .settled_angular_rate_rad_s = 0.05F,
        .settling_time_us = 200000U
    }
};

static Model_ActionRequest motion_action = {
    .kind = MODEL_ACTION_ROTATE_TO
};

static ModelMotion_State motion_state;
static ModelCore_PoseState motion_pose;
static ModelMotion_Diagnostics motion_diag;
static uint32_t last_us;   

// 用于调试观察
BSP_ImuSnapshot imu_snapshot;
ModelCore_Status motion_status;
float yaw_deg;
float target_w;

/** @copydoc CarMotion_Init */
void CarMotion_Init(void)
{
    ModelMotion_Reset(&motion_state);

    last_us = HAL_GetTick() * 1000U;
}

/** @copydoc AngleControl */
float AngleControl(float target_angle_deg)
{
    // 更新陀螺仪数据
    BSP_InternalImuService();
    BSP_InternalImuGetSnapshot(&imu_snapshot);

    // 获取实际航向角和角速度
    motion_pose.yaw_rad = imu_snapshot.attitude_rad.z;
    motion_pose.angular_rad_s = imu_snapshot.angular_rate_rad_s.z;

    // 目标角度转换为弧度
    float target_rad =
        target_angle_deg * MODEL_CORE_PI_F / 180.0F;

    // 目标改变时复位角度控制状态
    if (motion_action.parameters.rotate_to.target_yaw_rad != target_rad) {
        ModelMotion_Reset(&motion_state);

        motion_action.parameters.rotate_to.target_yaw_rad = target_rad;
    }

    // 计算实际控制周期
    uint32_t now_us = imu_snapshot.attitude_rad.timestamp_us;

    if (now_us == last_us) {
        return target_w;
    }

    float dt_s = (now_us - last_us) * 0.000001F;
    last_us = now_us;

    // 调用MSPM0原有角度控制算法
    motion_status = ModelMotion_Step(
        &motion_config,
        &motion_state,
        &motion_action,
        now_us,
        dt_s,
        &motion_pose,
        &motion_diag);

    // 获取控制结果
    target_w = (motion_status == MODEL_CORE_STATUS_OK)
        ? motion_diag.angular_target_rad_s : 0.0F;

    yaw_deg = motion_pose.yaw_rad * 180.0F / MODEL_CORE_PI_F;

    return target_w;
}