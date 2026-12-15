/* USER CODE BEGIN Header */

#include "main.h"
#include "can.h"
#include "gpio.h"
#include "spi.h" // 新增：BMI088 使用 SPI1

#include "MyCan.h"
#include "pid.h"
#include "speed.h"
#include "imu_internal.h"
#include "BMI088driver.h"
#include "car_motion.h"

uint8_t imu_status;
volatile float test_w = 0.3F; // 测试车身旋转角速度
void SystemClock_Config(void);  
QD4310_t motor1 = {.id = 1U, .hcan = &hcan1};
QD4310_t motor2 = {.id = 2U, .hcan = &hcan1};
QD4310_t motor3 = {.id = 3U, .hcan = &hcan1};
volatile float a =0;
volatile float w =0.0;
volatile float target_angle = 00.0F;
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_SPI1_Init();

    imu_status = BMI088_init(); // 初始化陀螺仪
    // BMI088初始化成功后进行零偏校准
    if (imu_status != BMI088_NO_ERROR)
    {
        Error_Handler();
    }

// 静止状态下进行零偏校准
BSP_InternalImuInitialize();
CarMotion_Init(); // 初始化角度PID控制状态
MX_CAN1_Init();
MyCan_Init();

PID_init(1);
PID_init(2);
PID_init(3);

QD4310_Enable(&motor1);
QD4310_Enable(&motor2);
QD4310_Enable(&motor3);   

while (1)
{
CountSpeed(0.0F, 0.0F, AngleControl(target_angle));
HAL_Delay(10);
}
}






















/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */