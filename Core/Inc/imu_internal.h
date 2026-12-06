/**
 * @file bsp_imu_internal.h
 * @brief JY901S/HWT101CT 解析器与字节传输之间的私有契约
 * @author zzm
 */

#ifndef BSP_IMU_INTERNAL_H
#define BSP_IMU_INTERNAL_H

#include "bsp/bsp.h"

#include <stdbool.h>
#include <stdint.h>

#define BSP_IMU_BACKEND_JY901S (1U)
#define BSP_IMU_BACKEND_HWT101CT (2U)

#ifndef BSP_IMU_BACKEND
#define BSP_IMU_BACKEND BSP_IMU_BACKEND_JY901S
#endif
// 更换 IMU 时只修改本宏；BSP 公共快照、APP 与 Model 接口保持不变。

#if (BSP_IMU_BACKEND != BSP_IMU_BACKEND_JY901S) && \
    (BSP_IMU_BACKEND != BSP_IMU_BACKEND_HWT101CT)
#error "BSP_IMU_BACKEND 仅支持 JY901S 或 HWT101CT"
#endif

#define BSP_IMU_SERVICE_BYTE_LIMIT (32U)
// 每次后台调用最多解析的 IMU 字节数。

bool BSP_InternalUartPopImuByte(uint8_t *byte, uint32_t *arrival_us);
uint32_t BSP_InternalUartImuOverflowCount(void);

void BSP_InternalImuInitialize(void);
void BSP_InternalImuService(void);
void BSP_InternalImuGetSnapshot(BSP_ImuSnapshot *snapshot);

#endif
