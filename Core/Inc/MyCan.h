#ifndef _MyCan_H
#define _MyCan_H

#include <stdint.h>
#include <stdbool.h>
#include "can.h"

//命令枚举  
typedef enum
{
   QD_CMD_NOP                = 0x00U,  /*获取反馈报文*/
   QD_CMD_ENABLE             = 0x01U,  /*使能*/
   QD_CMD_DISABLE            = 0x02U,  /*失能*/
   QD_CMD_CURRENT            = 0x03U,  /*电流(力矩)控制 */
   QD_CMD_SPEED              = 0x04U,  /*速度控制 */
   QD_CMD_ANGLE              = 0x05U,   /*角度控制*/
   QD_CMD_LOW_SPEED          = 0x06U,   //低速控制
   QD_CMD_STEP_ANGLE         = 0x07U,   //角度步进控制

   QD_CMD_REBOOT             = 0xFFU,   //重启设备 
   QD_CMD_SET_ZERO_POS       = 0xFEU,   //设置零点
   QD_CMD_CLEAR_ERROR        = 0xFBU,   //清除错误

} QD4310_Command_t;

typedef struct 
{
    bool enabled;
    uint8_t id;
    float SetSpeed;         // 设置转速
    float ActualSpeed;   // 实际转速
    float err;           // 设置转速-实际转速
    float current;       // 电流，单位A
    CAN_HandleTypeDef *hcan;
} QD4310_t;

extern QD4310_t motor1;
extern QD4310_t motor2;
extern QD4310_t motor3;

void MyCan_Init(void);
void MyCan_SendCommand(QD4310_t *motor, QD4310_Command_t cmd, int16_t value);
void QD4310_Enable(QD4310_t *motor);
void QD4310_Disable(QD4310_t *motor);
void QD4310_SetSpeed(QD4310_t *motor,float speed);
void QD4310_Setcurrent(QD4310_t *motor,float current);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);

#endif
