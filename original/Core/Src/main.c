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
#include "can.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "jy61p.h"       /* yaw_init() 陀螺仪采基准 */
#include "Base_motor.h"  /* yaw_init() 声明在这里 */
#include "tower_task.h"   /* ta_diao_home() 开局回零及塔吊任务 */
#include "bus_servo.h"   /* claw_bus_init() 幻尔总线爪子舵机(UART6) */
#include "radar_uart_port.h"  /* 创源雷达协议层 USART2 适配 */
#include "radar_client.h"     /* RadarClient_Init/Poll/RequestXXX */
#include "radar_plan.h"      /* Radar_Startup_Plan 阻塞扫全图+规划 */
#include "visual.h"      /* visual_rx_start() 视觉UART4中断接收 */
#include "test.h"        /* 所有测试入口集中在test.c */
#include "screen.h"
#include "start_area.h"  /* start_area_init/run 启停区2任务流程 */
#include "juesai.h"      /* chusai_run/juesai_run 初赛、决赛总流程 */
#include "base_task.h"
#include "map_contol.h"  /* tick_navigation_control() 雷达路径跟踪 */
#include "ops.h"         /* ops_pos_init() 测量轮平面定位 */
#include "flash_params.h" /* 塔吊校准角度掉电保存 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ============================================================
   塔吊校准角度"一键保存"模式（用完务必改回 0 再烧录！）
   ------------------------------------------------------------
   使用方法：
     1) 【先断电】，用手动方式把塔吊底座和前后轴摆到目标校准姿态；
     2) 把 TOWER_CAL_SAVE_MODE 改成 1，烧录；
     3) 上电后程序【不动底盘、不回零、不发任何运动命令】，
        只使能塔吊电机并延时 TOWER_CAL_SAVE_DELAY_MS，
        然后读取两轴当前角度写入 Flash：
          保存成功 → 绿色LED(PA6)亮；失败 → 红色LED(PA5)亮；
     4) 把 TOWER_CAL_SAVE_MODE 改回 0，重新烧录，恢复正常比赛流程。
   非保存模式：上电回零后自动走到 Flash 中保存的角度。
   ★ 保存模式下严禁调用 ta_diao_home()/juesai_run_* 等会动车的流程。
   ============================================================ */
#define TOWER_CAL_SAVE_MODE       2
#define TOWER_CAL_SAVE_DELAY_MS   2000U   /* 上电后延时多久再保存（车已失能，电机已摆好即可） */

/* 视觉/雷达接收相关变量和中断回调已整合到:
   visual.c  —— UART4 视觉接收 + HAL_UART_RxCpltCallback
   radar_uart_port.c —— UART2 雷达DMA接收 + HAL_UART_TxCpltCallback/ErrorCallback */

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

/* 串口中断回调已整合到各模块:
   HAL_UART_RxCpltCallback  -> visual.c (UART4视觉)
   HAL_UART_TxCpltCallback / HAL_UART_ErrorCallback -> main.c (UART2雷达协议层) */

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
  MX_CAN1_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_USART3_UART_Init();
  MX_UART4_Init();
  MX_I2C1_Init();
  MX_UART5_Init();
  MX_TIM2_Init();
  MX_USART6_UART_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  MX_TIM4_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */

#if TOWER_CAL_SAVE_MODE == 1
  /* ===== 校准保存模式：绝对不使能底盘、不回零、不发任何运动命令 =====
     前提：本段代码执行前，塔吊两轴已由人工摆到目标校准姿态。
     上电只初始化必要的串口/USART3，等待延时后读编码器并写 Flash。 */
  {
    uint8_t saved;
    /* 诊断区：把关键中间量写到固定RAM地址，STLINK可直接读，无需串口。
       0x2000B000: 阶段码; 0x2000B004/008: 底座/前后原始编码器读数;
       0x2000B00C/010: 换算角度(float位模式); 0x2000B014: 保存结果 */
    volatile uint32_t *diag = (volatile uint32_t *)0x2000B000;
    diag[0] = 1;  /* 已进入保存模式 */
    /* 只使能塔吊三轴驱动器（不发运动命令），使 0x36 可读。
       注意：ta_diao_init() 内部只有使能，没有回零，安全。 */
    ta_diao_init();
    diag[0] = 2;  /* 塔吊已使能 */

    /* 延时窗口：期间程序不发任何运动命令，保持你摆好的姿态。 */
    HAL_Delay(TOWER_CAL_SAVE_DELAY_MS);
    diag[0] = 3;  /* 延时结束，准备读编码器 */

    /* 先单独读两轴原始编码器值，便于诊断0x36通信是否正常 */
    diag[1] = (uint32_t)TTL_read_pos(1);   /* addr1 底座 */
    diag[2] = (uint32_t)TTL_read_pos(3);   /* addr3 前后 */
    {
      float d = tower_axis_read_deg(1);
      float q = tower_axis_read_deg(3);
      uint32_t du, qu;
      {
        union { float f; uint32_t u; } ud, uq;
        ud.f = d; uq.f = q; du = ud.u; qu = uq.u;
      }
      diag[3] = du;
      diag[4] = qu;
    }
    diag[0] = 4;  /* 编码器已读 */

    saved = tower_cal_save_current();   /* 读当前两轴角度 → 写 Flash */
    diag[5] = saved;
    diag[0] = 5;  /* 保存流程结束 */
    if (saved)
    {
      screen_send("page0.t0.txt=\"CAL SAVE OK\"");
    }
    else
    {
      screen_send("page0.t0.txt=\"CAL SAVE FAIL\"");
    }
    /* 保存完原地停机，不进入任何比赛流程；请断电把宏改回0再烧录。 */
    while (1)
    {
      HAL_Delay(500);
    }
  }
#endif

  if (Motor_Enable() == 0)             // 先清旧运动命令，再使能四个底盘电机
  {
    Motor_Stop();                      // 底盘使能失败不停机：塔吊/视觉仍可调试
  }
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);   // 转盘舵机
  __HAL_TIM_MOE_ENABLE(&htim1);   // TIM1高级定时器必须开MOE主输出
  claw_bus_init();                //爪子舵机上力矩锁定

	//检查陀螺仪
  if (HWT101_Init() == 0)
  {
    Motor_Stop();
  }
  yaw_init();

  visual_rx_start(); // 视觉UART4单字节中断接收启动
	
	//等回零
  if (ta_diao_home() == 0)
  {
    Motor_Stop();
  }
  /* 若已保存过校准角度，回零后自动走到该姿态；无参数则保持回零位。
     注意：这里只读取并恢复，不发任何"保存"命令，避免误覆盖已保存值。 */
  ta_diao_home_restore();

  /* 回零/恢复后前后轴可能停在伸出位(0°=前伸到头)。
     开赛前先把爪子缩到最里面，等快到夹取点时才由 claw_extend() 伸出。 */
  claw_retract();

#if TOWER_CAL_SAVE_MODE == 2
  /* 诊断模式2：初始化+恢复+收爪后停住，不跑比赛流程，
     便于观察塔吊是否走到保存角度。 */
  while (1)
  {
    HAL_Delay(100);
  }
#endif

//	chusai_run();
	juesai_run_A();	//障碍物在启停区域1 方案A
	//juesai_run_B();	//障碍物在中间的路上  方案B
	//juesai_run_AB();
	
	//identify_pos(open);
while (1)  
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    base_pose_poll();//更新地盘状态
    HAL_Delay(1);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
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
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None 
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
  else if (htim->Instance == TIM7)
  {
    ops_pos_tick();   // 1ms累计编码器；读到有效航向后在主循环解算
  }
  /* USER CODE END Callback 1 */
}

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
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

