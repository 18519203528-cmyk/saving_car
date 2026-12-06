/**
 * @file bsp_imu.c
 * @brief 编译期可选 WIT IMU 后端的有界帧重同步与 SI 单位解码
 * @author zzm
 */

#include "bsp_imu_internal.h"

#include <string.h>

#define BSP_IMU_FRAME_LENGTH (11U)
// JY901S 与 HWT101CT 的 WIT 标准输出帧均固定为 11 字节。

#define BSP_IMU_FRAME_HEADER (0x55U)
// WIT 标准输出帧固定帧头。

#define BSP_IMU_TYPE_ACCELERATION (0x51U)
// WIT 加速度帧；JY901S 应输出，HWT101CT 单轴型号可不输出。

#define BSP_IMU_TYPE_ANGULAR_RATE (0x52U)
// WIT 角速度帧；JY901S 为三轴，HWT101CT 只保证 Z 轴有效。

#define BSP_IMU_TYPE_ATTITUDE (0x53U)
// WIT 姿态帧；JY901S 为三轴，HWT101CT 只保证 Z 轴有效。

#define BSP_IMU_TYPE_MAGNETIC_FIELD (0x54U)
// JY901S 三轴磁场原始帧；当前不假设未经现场确认的物理量比例。

#define BSP_IMU_ACCELERATION_SCALE (0.0047884033F)
// 16 g 满量程换算到 m/s^2：16 × 9.80665 / 32768。

#define BSP_IMU_ANGULAR_RATE_SCALE (0.0010652644F)
// 2000 deg/s 满量程换算到 rad/s。

#define BSP_IMU_ATTITUDE_SCALE (0.0000958738F)
// 180 度满量程换算到 rad。

typedef struct {
    uint8_t frame[BSP_IMU_FRAME_LENGTH];
    uint8_t length;
    uint32_t observed_overflow_count;
    BSP_ImuSnapshot snapshot;
} BSP_ImuParser;

static BSP_ImuParser g_imu_parser;

/**
 * @brief 解码小端有符号 16 位字段
 * @param low 低字节
 * @param high 高字节
 * @return 有符号原始值
 */
static int16_t BSP_ImuDecodeInt16(uint8_t low, uint8_t high)
{
    const uint16_t raw = (uint16_t)low | ((uint16_t)high << 8);
    return (int16_t)raw;
}

/**
 * @brief 解码小端无符号 16 位字段
 * @param low 低字节
 * @param high 高字节
 * @return 无符号原始值
 */
static uint16_t BSP_ImuDecodeUint16(uint8_t low, uint8_t high)
{
    return (uint16_t)low | ((uint16_t)high << 8);
}

/**
 * @brief 判断帧类型是否为当前运动观测类型
 * @param type 帧类型
 * @return 支持时为 true
 */
static bool BSP_ImuTypeIsSupported(uint8_t type)
{
#if BSP_IMU_BACKEND == BSP_IMU_BACKEND_JY901S
    return (type == BSP_IMU_TYPE_ACCELERATION) ||
           (type == BSP_IMU_TYPE_ANGULAR_RATE) ||
           (type == BSP_IMU_TYPE_ATTITUDE) ||
           (type == BSP_IMU_TYPE_MAGNETIC_FIELD);
#else
    return (type == BSP_IMU_TYPE_ANGULAR_RATE) ||
           (type == BSP_IMU_TYPE_ATTITUDE);
#endif
}

/**
 * @brief 把 WIT 惯性帧类型映射为已观测能力位
 * @param type 帧类型
 * @return 对应 BSP_IMU_OBSERVED_* 位
 */
static uint32_t BSP_ImuObservedBit(uint8_t type)
{
    if (type == BSP_IMU_TYPE_ACCELERATION) {
        return BSP_IMU_OBSERVED_ACCELERATION;
    }
    if (type == BSP_IMU_TYPE_ANGULAR_RATE) {
        return BSP_IMU_OBSERVED_ANGULAR_RATE;
    }
    if (type == BSP_IMU_TYPE_ATTITUDE) {
        return BSP_IMU_OBSERVED_ATTITUDE;
    }
    return BSP_IMU_OBSERVED_MAGNETIC_FIELD;
}

/**
 * @brief 校验 11 字节 WIT 帧的低八位累加和
 * @param frame 完整帧
 * @return 校验通过时为 true
 */
static bool BSP_ImuChecksumIsValid(const uint8_t *frame)
{
    uint8_t checksum = 0U;
    uint32_t index;

    for (index = 0U; index < (BSP_IMU_FRAME_LENGTH - 1U); index++) {
        checksum = (uint8_t)(checksum + frame[index]);
    }
    return checksum == frame[BSP_IMU_FRAME_LENGTH - 1U];
}

/**
 * @brief 解码三轴与型号相关辅助原始字段
 * @param frame 完整帧
 * @param scale 三轴换算比例
 * @param timestamp_us 最后字节到达时间
 * @param sample 输出样本
 */
static void BSP_ImuDecodeVector(
    const uint8_t *frame,
    float scale,
    uint32_t timestamp_us,
    BSP_ImuVectorSample *sample)
{
    sample->x = (float)BSP_ImuDecodeInt16(frame[2], frame[3]) * scale;
    sample->y = (float)BSP_ImuDecodeInt16(frame[4], frame[5]) * scale;
    sample->z = (float)BSP_ImuDecodeInt16(frame[6], frame[7]) * scale;
    sample->auxiliary_raw = BSP_ImuDecodeUint16(frame[8], frame[9]);
    sample->sequence++;
    sample->timestamp_us = timestamp_us;
    sample->valid = true;
}

/**
 * @brief 解码不预设比例的三轴原始字段
 * @param frame 完整帧
 * @param timestamp_us 最后字节到达时间
 * @param sample 输出样本
 */
static void BSP_ImuDecodeRawVector(
    const uint8_t *frame,
    uint32_t timestamp_us,
    BSP_ImuRawVectorSample *sample)
{
    sample->x = BSP_ImuDecodeInt16(frame[2], frame[3]);
    sample->y = BSP_ImuDecodeInt16(frame[4], frame[5]);
    sample->z = BSP_ImuDecodeInt16(frame[6], frame[7]);
    sample->auxiliary_raw = BSP_ImuDecodeUint16(frame[8], frame[9]);
    sample->sequence++;
    sample->timestamp_us = timestamp_us;
    sample->valid = true;
}

/**
 * @brief 在坏帧内寻找下一帧头并保留候选后缀
 */
static void BSP_ImuResynchronize(void)
{
    uint32_t index;

    for (index = 1U; index < g_imu_parser.length; index++) {
        if (g_imu_parser.frame[index] == BSP_IMU_FRAME_HEADER) {
            const uint8_t remaining =
                (uint8_t)(g_imu_parser.length - index);
            memmove(
                g_imu_parser.frame,
                &g_imu_parser.frame[index],
                remaining);
            g_imu_parser.length = remaining;
            return;
        }
    }
    g_imu_parser.length = 0U;
}

/**
 * @brief 解析一帧已通过校验的运动观测
 * @param timestamp_us 最后字节到达时间
 */
static void BSP_ImuAcceptFrame(uint32_t timestamp_us)
{
    const uint8_t type = g_imu_parser.frame[1];

    g_imu_parser.snapshot.observed_frame_bits |=
        BSP_ImuObservedBit(type);
    if (type == BSP_IMU_TYPE_ACCELERATION) {
        BSP_ImuDecodeVector(
            g_imu_parser.frame,
            BSP_IMU_ACCELERATION_SCALE,
            timestamp_us,
            &g_imu_parser.snapshot.acceleration_mps2);
    } else if (type == BSP_IMU_TYPE_ANGULAR_RATE) {
        BSP_ImuDecodeVector(
            g_imu_parser.frame,
            BSP_IMU_ANGULAR_RATE_SCALE,
            timestamp_us,
            &g_imu_parser.snapshot.angular_rate_rad_s);
    } else if (type == BSP_IMU_TYPE_ATTITUDE) {
        BSP_ImuDecodeVector(
            g_imu_parser.frame,
            BSP_IMU_ATTITUDE_SCALE,
            timestamp_us,
            &g_imu_parser.snapshot.attitude_rad);
    } else {
        BSP_ImuDecodeRawVector(
            g_imu_parser.frame,
            timestamp_us,
            &g_imu_parser.snapshot.magnetic_raw);
    }
    g_imu_parser.length = 0U;
}

/**
 * @brief 向解析器输入一个带到达时间的字节
 * @param byte 输入字节
 * @param arrival_us 到达时间
 */
static void BSP_ImuConsumeByte(uint8_t byte, uint32_t arrival_us)
{
    if ((g_imu_parser.length == 0U) && (byte != BSP_IMU_FRAME_HEADER)) {
        g_imu_parser.snapshot.discarded_byte_count++;
        return;
    }

    g_imu_parser.frame[g_imu_parser.length] = byte;
    g_imu_parser.length++;
    if (g_imu_parser.length < BSP_IMU_FRAME_LENGTH) {
        return;
    }

    if (!BSP_ImuChecksumIsValid(g_imu_parser.frame)) {
        g_imu_parser.snapshot.checksum_error_count++;
        BSP_ImuResynchronize();
        return;
    }
    if (!BSP_ImuTypeIsSupported(g_imu_parser.frame[1])) {
        g_imu_parser.snapshot.unknown_frame_count++;
        BSP_ImuResynchronize();
        return;
    }
    BSP_ImuAcceptFrame(arrival_us);
}

/**
 * @brief 在 RX 溢出后丢弃半帧和旧观测有效性
 */
static void BSP_ImuHandleTransportOverflow(void)
{
    const uint32_t overflow_count =
        BSP_InternalUartImuOverflowCount();

    if (overflow_count == g_imu_parser.observed_overflow_count) {
        return;
    }
    g_imu_parser.observed_overflow_count = overflow_count;
    g_imu_parser.length = 0U;
    g_imu_parser.snapshot.acceleration_mps2.valid = false;
    g_imu_parser.snapshot.angular_rate_rad_s.valid = false;
    g_imu_parser.snapshot.attitude_rad.valid = false;
    g_imu_parser.snapshot.magnetic_raw.valid = false;
}

/** @copydoc BSP_InternalImuInitialize */
void BSP_InternalImuInitialize(void)
{
    memset(&g_imu_parser, 0, sizeof(g_imu_parser));
}

/** @copydoc BSP_InternalImuService */
void BSP_InternalImuService(void)
{
    uint32_t processed;

    BSP_ImuHandleTransportOverflow();
    for (processed = 0U; processed < BSP_IMU_SERVICE_BYTE_LIMIT;
         processed++) {
        uint8_t byte;
        uint32_t arrival_us;

        if (!BSP_InternalUartPopImuByte(&byte, &arrival_us)) {
            break;
        }
        BSP_ImuConsumeByte(byte, arrival_us);
    }
}

/** @copydoc BSP_InternalImuGetSnapshot */
void BSP_InternalImuGetSnapshot(BSP_ImuSnapshot *snapshot)
{
    if (snapshot != NULL) {
        *snapshot = g_imu_parser.snapshot;
    }
}
