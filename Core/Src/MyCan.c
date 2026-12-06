#include"MyCan.h"
#include "can.h"
#include "pid.h"

//配置过滤器
void MyCan_Init(void)
{
    CAN_FilterTypeDef filter;
    filter.FilterBank = 0 ;//第0个过滤器
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.SlaveStartFilterBank = 14 ;//can1的配置
    filter.FilterIdHigh = 0x0000 ;
    filter.FilterIdLow = 0x0000 ;
    filter.FilterMaskIdHigh = 0x0000;
    filter.FilterMaskIdLow = 0x0000;//全部通过
    filter.FilterMode = CAN_FILTERMODE_IDMASK; //屏蔽模式
    filter.FilterScale = CAN_FILTERSCALE_32BIT;//32位位宽
    filter.FilterActivation = ENABLE ;// 使能过滤器
    
    HAL_CAN_ConfigFilter(&hcan1,&filter);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING); 
}

 
//发送函数
void MyCan_SendCommand(QD4310_t *motor, QD4310_Command_t cmd, int16_t value)
{
    uint8_t data[3] ;
    uint32_t mailbox;

    data[0] = (uint8_t)cmd;
    data[1] = (uint8_t)(value & 0xFF);
    data[2] = (uint8_t)((value >> 8) & 0xFF);
    
    CAN_TxHeaderTypeDef TxHeader; 
    TxHeader.StdId              = (uint32_t)(0x400 + motor->id);  
    TxHeader.ExtId              = (uint32_t)(0x400  + motor->id);                               
    TxHeader.IDE                = CAN_ID_STD;
    TxHeader.RTR                = CAN_RTR_DATA;
    TxHeader.DLC                = 3;
    TxHeader.TransmitGlobalTime = DISABLE;                   

    HAL_CAN_AddTxMessage(motor->hcan, &TxHeader, data, &mailbox);  /*can的中断 */
}

// 使能电机
void QD4310_Enable(QD4310_t *motor) 
{
    MyCan_SendCommand(motor, QD_CMD_ENABLE, 0x0000);
}

// 失能电机
void QD4310_Disable(QD4310_t *motor) 
{
    MyCan_SendCommand(motor, QD_CMD_DISABLE , 0x0000);
}

//速度转化
void QD4310_SetSpeed(QD4310_t *motor,float speed)
{
    motor->SetSpeed = speed;             //访问结构体指针所指对象的成员
    float current = PID_realize(motor->id, speed, motor->ActualSpeed);
    int16_t value = (int16_t)(current / 10.0f * 32767.0f);
    MyCan_SendCommand(motor,QD_CMD_CURRENT,value);
    /*float current = PID_realize(speed);
    QD4310_Setcurrent(motor, current);*/
}

//电流转化
/*void QD4310_Setcurrent(QD4310_t *motor,float current)
{
    int16_t value = (int16_t)(current / 10.0f * 32767.0f);
    MyCan_SendCommand(motor,QD_CMD_CURRENT,value);
}  */



/* ================= 以下为新加：接收 0x500+ID 的反馈帧 ================= */

static void MyCan_ParseFeedback(QD4310_t *motor, const uint8_t d[8])
{
   motor->enabled = (d[0] & 0x01U) ? true : false;                                   // 状态位
   motor->current = (int16_t)(((uint16_t)d[3] << 8) | d[2]) * (10.0f / 32767.0f);    // A
   motor->ActualSpeed = (int16_t)(((uint16_t)d[5] << 8) | d[4])
                 * (1000.0f / 32767.0f);
   motor->err = motor->SetSpeed - motor->ActualSpeed;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance != CAN1) {
        return;
    }

    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U) {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK) {
            break;
        }

        if (header.IDE != CAN_ID_STD ||
            header.RTR != CAN_RTR_DATA ||
            header.DLC != 8U) {
            continue;
        }

        if (header.StdId == 0x500U + motor1.id) 
        {
            MyCan_ParseFeedback(&motor1, data);
            
        } 
        else if (header.StdId == 0x500U + motor2.id) 
        {
            MyCan_ParseFeedback(&motor2, data);
        } 
        else if (header.StdId == 0x500U + motor3.id) 
        {
            MyCan_ParseFeedback(&motor3, data);
        }
    }
}