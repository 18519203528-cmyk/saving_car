/**
 * @file car_motion.h
 * @brief 小车车身运动控制接口
 */

#ifndef CAR_MOTION_H
#define CAR_MOTION_H

/**
 * @brief 初始化车身运动控制状态
 */
void CarMotion_Init(void);

/**
 * @brief 根据目标航向角计算车身目标角速度
 * @param target_angle_deg 目标航向角，单位为度
 * @return 目标车身角速度，单位为rad/s
 */
float AngleControl(float target_angle_deg);

#endif