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
#include "dma.h"
#include "fdcan.h"
#include "gpio.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "imu.h"           /* 两路 HI226 陀螺仪：DMA 接收 + 解码 + yaw/角速度监视变量 */
#include "gimbal.h"        /* 云台控制层：虚拟目标积分 + 陀螺仪角速度闭环 -> 4310 速度指令 */
#include "dm4310.h"        /* 大 yaw 电机执行层：MIT 速度帧 + 反馈 */
#include "motor_can.h"     /* 底盘 8 电机执行层：FDCAN1 收发/1ms 调度 */
#include "vehicle.h"       /* 底盘控制层：遥控/跟随 -> x/y/w -> 四轮逆解 -> 电机目标 */
#include "remote_control.h" /* 遥控链路：USART3 + TIM5 -> g_rc（rc-tune 模拟 / 真接收机）*/
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* 主循环被卡住后最多补的拍数（ms）：防止一次补跑一堆 1ms 任务 */
#define MAIN_MAX_CATCHUP_MS        10U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint32_t s_last_tick = 0U;   /* 1ms 软件定时器基准（HAL_GetTick） */
volatile uint32_t g_main_loop_max_elapsed_ms;  /* 主循环两次到达之间最大间隔（ms，诊断） */
volatile uint32_t g_main_loop_overrun_count;   /* 主循环超过 1 ms 的次数（诊断） */
volatile uint32_t g_main_loop_catchup_ticks;   /* 主循环补拍总拍数（诊断） */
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
  MX_DMA_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_USART2_UART_Init();
  MX_UART8_UART_Init();
  /* USER CODE BEGIN 2 */

  /* 遥控：USART3(PB10/PB11) + TIM5 1ms 由驱动自己接管；失败直接进错误处理 */
  if (RC_Init(115200U) != HAL_OK)
  {
    Error_Handler();
  }

  /* 陀螺仪：两路 HI226 的 DMA 接收 + 解码器初始化（UART 初始化之后） */
  Imu_Init();

  /* 云台：大 yaw 达妙 DM4310（FDCAN2，MIT 速度控制）+ 陀螺仪闭环控制层；上电/每次使能先转到编码器设定角 */
  Gimbal_Init();

  /* 底盘（User/dipan）：8 颗电机在 FDCAN1。MotorCan_Init() 必须在 HAL_FDCAN_Start(&hfdcan1) 之前
     （滤波/中断只在启动前配）；Vehicle_Init() 把车体命令/斜坡/电机目标清零。 */
  MotorCan_Init();
  Vehicle_Init();
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }

  /* 1ms 软件定时基准 */
  s_last_tick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 用 SysTick 做 1kHz 软定时：每过 1ms 跑一次 1ms 任务。
       主循环被阻塞后最多补 10 拍。 */
    uint32_t now     = HAL_GetTick();
    uint32_t elapsed = now - s_last_tick;
    uint32_t raw_elapsed = elapsed;

    if (raw_elapsed > g_main_loop_max_elapsed_ms)
    {
      g_main_loop_max_elapsed_ms = raw_elapsed;
    }
    if (raw_elapsed > 1U)
    {
      g_main_loop_overrun_count++;
    }

    if (elapsed > MAIN_MAX_CATCHUP_MS)
    {
      s_last_tick = now - MAIN_MAX_CATCHUP_MS;
      elapsed     = MAIN_MAX_CATCHUP_MS;
    }
    if (elapsed > 1U)
    {
      g_main_loop_catchup_ticks += (elapsed - 1U);
    }

    while (elapsed-- != 0U)
    {
      s_last_tick++;

      /* 1ms 任务：陀螺仪 -> 云台控制 -> 4310 发帧 -> 底盘控制 -> 底盘 8 电机发帧
         （遥控看门狗在 TIM5 中断里）。Vehicle 放在 Dm4310 之后：跟随时用本拍刷新的 4310 编码角。 */
      Imu_Task1ms();          /* 两路 HI226 取字节、解码、更新 yaw/角速度 */
      Gimbal_Task1ms();       /* 上电编码器归位 / 摇杆积分虚拟目标角；位置环/摩擦前馈 + MIT 世界阻尼 -> 4310 */
      Dm4310_Task1ms();       /* 发使能/失能/MIT 速度+前馈力矩帧，反馈超时保护 */
      Vehicle_Task1ms();      /* 遥控 + 底盘跟随 -> x/y/w -> 四轮转向角/轮速目标 */
      MotorCan_Task1ms();     /* 8 颗电机闭环 + 0x1FF / 0x200 发 FDCAN1 */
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = 64;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 16;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/**
 * FDCAN 接收中断总入口（全工程唯一，覆盖 HAL 的弱函数）：按总线实例分发。
 *   FDCAN1（底盘 8 颗电机）  -> MotorCan_OnRxFifo0
 *   FDCAN2（云台大 yaw DM4310）-> Dm4310_OnRxFifo0
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if (hfdcan->Instance == FDCAN1)
  {
    MotorCan_OnRxFifo0(RxFifo0ITs);
  }
  else if (hfdcan->Instance == FDCAN2)
  {
    Dm4310_OnRxFifo0(RxFifo0ITs);
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  /* 错误处理只在初始化阶段会进来（还没有电机指令、主循环也没跑），关中断停下即可 */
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
