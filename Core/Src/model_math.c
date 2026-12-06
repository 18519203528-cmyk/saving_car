/**
 * @file model_math.c
 * @brief Model 有限数、角度与无符号半范围时间原语
 * @author zzm
 */

#include "model_core_internal.h"

#include <math.h>
#include <stddef.h>

/** @copydoc ModelCore_IsFinite */
bool ModelCore_IsFinite(float value)
{
    return isfinite(value) != 0;
}

/** @copydoc ModelCore_Clamp */
ModelCore_Status ModelCore_Clamp(
    float value,
    float minimum,
    float maximum,
    float *output)
{
    if (output == NULL) {
        return MODEL_CORE_STATUS_INVALID_ARGUMENT;
    }
    *output = 0.0F;

    if ((!ModelCore_IsFinite(value)) ||
        (!ModelCore_IsFinite(minimum)) ||
        (!ModelCore_IsFinite(maximum))) {
        return MODEL_CORE_STATUS_INVALID_VALUE;
    }
    if (minimum > maximum) {
        return MODEL_CORE_STATUS_INVALID_CONFIG;
    }

    if (value < minimum) {
        *output = minimum;
    } else if (value > maximum) {
        *output = maximum;
    } else {
        *output = value;
    }
    return MODEL_CORE_STATUS_OK;
}

/** @copydoc ModelCore_WrapToPi */
ModelCore_Status ModelCore_WrapToPi(float angle_rad, float *wrapped_rad)
{
    float reduced;
    int32_t turns;

    if (wrapped_rad == NULL) {
        return MODEL_CORE_STATUS_INVALID_ARGUMENT;
    }
    *wrapped_rad = 0.0F;

    if (!ModelCore_IsFinite(angle_rad)) {
        return MODEL_CORE_STATUS_INVALID_VALUE;
    }
    if ((angle_rad > MODEL_CORE_MAX_ABS_ANGLE_RAD) ||
        (angle_rad < -MODEL_CORE_MAX_ABS_ANGLE_RAD)) {
        return MODEL_CORE_STATUS_OUT_OF_RANGE;
    }

    /*
     * 输入范围保证商可装入 int32_t；一次除法完成范围缩减，
     * 避免按圈数循环导致执行时间随输入增长。
     */
    turns = (int32_t)(angle_rad / MODEL_CORE_TWO_PI_F);
    reduced = angle_rad - ((float)turns * MODEL_CORE_TWO_PI_F);
    if (reduced >= MODEL_CORE_PI_F) {
        reduced -= MODEL_CORE_TWO_PI_F;
    } else if (reduced < -MODEL_CORE_PI_F) {
        reduced += MODEL_CORE_TWO_PI_F;
    }

    *wrapped_rad = reduced;
    if (*wrapped_rad >= MODEL_CORE_PI_F) {
        *wrapped_rad -= MODEL_CORE_TWO_PI_F;
    } else if (*wrapped_rad < -MODEL_CORE_PI_F) {
        *wrapped_rad += MODEL_CORE_TWO_PI_F;
    }
    if (*wrapped_rad == 0.0F) {
        *wrapped_rad = 0.0F;
    }
    return MODEL_CORE_STATUS_OK;
}

/** @copydoc ModelCore_ElapsedUs */
ModelCore_Status ModelCore_ElapsedUs(
    uint32_t now_us,
    uint32_t previous_us,
    uint32_t *elapsed_us)
{
    uint32_t delta_us;

    if (elapsed_us == NULL) {
        return MODEL_CORE_STATUS_INVALID_ARGUMENT;
    }
    *elapsed_us = 0U;

    delta_us = now_us - previous_us;
    if (delta_us > (uint32_t)INT32_MAX) {
        return MODEL_CORE_STATUS_OUT_OF_RANGE;
    }

    *elapsed_us = delta_us;
    return MODEL_CORE_STATUS_OK;
}

/** @copydoc ModelCore_SequenceIsNewer */
bool ModelCore_SequenceIsNewer(uint32_t candidate, uint32_t reference)
{
    const uint32_t delta = candidate - reference;

    return (delta != 0U) && (delta <= (uint32_t)INT32_MAX);
}
