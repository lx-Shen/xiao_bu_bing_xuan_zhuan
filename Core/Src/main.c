/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Motor.h"
#include "chassis.h"
#include "delay.h"
#include "uart.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  Delay_Init();   /* DWT 计数使能，必须在任何 delay_us/ms 之前 */

  /* 编码器 + PID + 电机驱动一次性初始化，目标速度默认为 0（不动作） */
  Chassis_Init();
  Uart_Init();   /* 串口初始化，等待第一个字符 */

  delay_ms(20);
  //Chassis_SetSpeed(0.0f, 0.0f, 0.0f);
  
  //Chassis_Forward(0);
  
  //Chassis_SpinDrive(40.0f, 150.0f);
  
  //Chassis_MoveDistance(0.0f, 40.0f);

  //Chassis_SpinDrive(45.0f, 30.0f);   // 前进 45 轮速，同时自旋 30（6.8 s 一圈）
 // Chassis_SpinDrive(-30.0f,  0.0f);   // 纯直行（θ 恒 0，等价于原来 Forward）
  //Chassis_SpinDriveStop();           // 斜坡收尾

  //Chassis_SetSpeed(0, 30, 0);

  //Chassis_SpinDrive(0, 30);

  //Chassis_SpinDrive(25.0f, 50.0f);

  //Chassis_SpinDriveDistance(1.0f, 30.0f, 100.0f);   /* 前进 0.5 米，同时自旋 30（6.8 s 一圈） */
  // Chassis_SpinDriveRoundTrip(1.0f, 30.0f, 100.0f);   /* 往返 1 米，同时自旋 100（6.8 s 一圈） */

  /* 走到 1m 后不自动折返：保持原地自转等待，主循环里等 5 秒再触发回程
     keep_spin = 1：到终点后只给自转（vx=vy=0），原地保持自转
     keep_spin = 0：到终点后完全停车不动 */
  //Chassis_SpinDriveDistanceWait(1.0f, 30.0f, 100.0f, 1);
  uint32_t wait_tick    = 0;   /* 到达终点的时刻 */
  uint8_t  wait_started = 0;   /* 是否已记录到达时刻 */

  /* ---- 闭环测试：确认四个轮子的编码器符号都和转向一致后，再取消注释 ----
   *   Chassis_Forward(50.0f);   轮子 50rpm 前进（电机轴 1500rpm）
   *   Chassis_Forward(-50.0f);  后退
   *   Chassis_Spin(40.0f);      原地旋转
   *   Chassis_Stop();           停车
   * 注意：这里只改目标值，PID 在 while 里每 10ms 自动调节 */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */  
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 四路速度闭环：读编码器 -> 算实际转速 -> PI 调节 -> 写 PWM
     * 内部按 10ms 节拍运行，与下面的 delay_ms(10) 对应 */
    Chassis_Update();
    Uart_Poll();   /* 串口数字停顿 50ms 后自动执行（不用发回车） */

    /* 到达终点后原地自转等待 5 秒，再沿原路返回起点 */
    if (Chassis_SpinDriveWaitReady())
    {
        if (!wait_started)
        {
            wait_started = 1;
            wait_tick    = HAL_GetTick();   /* 第一次检测到已到终点，记时 */
        }
        if ((HAL_GetTick() - wait_tick) >= 5000)
        {
            Chassis_SpinDriveReturn();      /* 触发回程，sd_wait 自动清 0 */
        }
    }
    else
    {
        wait_started = 0;                   /* 下一次任务可重新计时 */
    }

  }
  /* USER CODE END 3 */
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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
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
