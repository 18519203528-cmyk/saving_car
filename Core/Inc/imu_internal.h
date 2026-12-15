/**
 * @file bsp_imu_internal.h
 * @brief BMI088姿态数据处理与航向角解算接口
 * @author zzm
 */

#ifndef BSP_IMU_INTERNAL_H
#define BSP_IMU_INTERNAL_H

#include "bsp.h"

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 初始化IMU航向角并进行零偏校准
 */
void BSP_InternalImuInitialize(void);

/**
 * @brief 读取BMI088数据并更新车身航向角
 */
void BSP_InternalImuService(void);

/**
 * @brief 获取当前IMU数据快照
 * @param snapshot 输出的IMU数据结构
 */
void BSP_InternalImuGetSnapshot(BSP_ImuSnapshot *snapshot);
#endif
