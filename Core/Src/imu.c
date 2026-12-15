/**
 * @file imu.c
 * @brief BMI088角速度零偏校准与航向角解算
 * @author zzm
 */
#include "imu_internal.h"
#include "BMI088driver.h"

#include <string.h>

#define BSP_IMU_CALIBRATION_COUNT (1000U)
// 静止状态下的零偏校准采样次数

#define BSP_IMU_CALIBRATION_DELAY_MS (5U)
// 零偏校准采样间隔

typedef struct {
    float gyro_z_offset_rad_s; // Z轴角速度零偏
    uint32_t last_sample_ms;   // 上一次采样时间
    BSP_ImuSnapshot snapshot;  // IMU数据快照
} BSP_ImuState;

static BSP_ImuState g_imu_state;

/**
 * @brief 计算BMI088静止状态下的Z轴角速度零偏
 * @return 平均角速度零偏，单位为rad/s
 */
static float BSP_ImuCalibrateGyroZ(void)
{
    float gyro[3] = {0};
    float accel[3];
    float temperature;
    float sum = 0.0F;

    for (uint32_t index = 0U;
         index < BSP_IMU_CALIBRATION_COUNT;
         index++) {

        BMI088_read(gyro, accel, &temperature);

        sum += gyro[2];

        HAL_Delay(BSP_IMU_CALIBRATION_DELAY_MS);
    }

    return sum / BSP_IMU_CALIBRATION_COUNT;
}

/** @copydoc BSP_InternalImuInitialize */
void BSP_InternalImuInitialize(void)
{
    memset(&g_imu_state, 0, sizeof(g_imu_state));

    // 静止状态下计算Z轴角速度零偏
    g_imu_state.gyro_z_offset_rad_s =
        BSP_ImuCalibrateGyroZ();

    // 记录初始采样时间
    g_imu_state.last_sample_ms = HAL_GetTick();
}

/** @copydoc BSP_InternalImuService */

void BSP_InternalImuService(void)
{
    float gyro[3] = {0};
    float accel[3];
    float temperature;
    float dt_s;
    uint32_t now_ms;

    // 读取BMI088数据
    BMI088_read(gyro, accel, &temperature);

    // 计算实际采样周期，单位为秒
    now_ms = HAL_GetTick();
    dt_s = (now_ms - g_imu_state.last_sample_ms) * 0.001F;

    g_imu_state.last_sample_ms = now_ms;

    // 保存三轴角速度
    g_imu_state.snapshot.angular_rate_rad_s.x = gyro[0];
    g_imu_state.snapshot.angular_rate_rad_s.y = gyro[1];
    g_imu_state.snapshot.angular_rate_rad_s.z =
        gyro[2] - g_imu_state.gyro_z_offset_rad_s;

    // 角速度积分，计算车身航向角
    g_imu_state.snapshot.attitude_rad.z +=
        g_imu_state.snapshot.angular_rate_rad_s.z * dt_s;

    // 更新数据有效状态
    g_imu_state.snapshot.angular_rate_rad_s.valid = true;
    g_imu_state.snapshot.attitude_rad.valid = true;

    // 更新采样序号
    g_imu_state.snapshot.angular_rate_rad_s.sequence++;
    g_imu_state.snapshot.attitude_rad.sequence++;

    // 更新时间戳
    g_imu_state.snapshot.angular_rate_rad_s.timestamp_us =
        now_ms * 1000U;

    g_imu_state.snapshot.attitude_rad.timestamp_us =
        now_ms * 1000U;
}

/** @copydoc BSP_InternalImuGetSnapshot */
void BSP_InternalImuGetSnapshot(BSP_ImuSnapshot *snapshot)
{
    if (snapshot != NULL) {
        *snapshot = g_imu_state.snapshot;
    }
}
