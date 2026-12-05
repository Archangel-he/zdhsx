/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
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
#include "lab3_app.h"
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
  HAL_Init(); //flash 中断优先级 滴答时钟 JTAG口设置等

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  /* 外设初始化顺序有讲究：
     MX_DMA_Init() 必须排在 MX_USART3_UART_Init() 之前。
     因为 USART3 的 HAL_UART_MspInit() 里要调用 HAL_DMA_Init() 配置 DMA1_Channel3，
     并且依赖 dma.c 里已经打开的 DMA1 时钟和 NVIC 使能。
     顺序颠倒的典型症状：串口能发不能收、DMA 回调一次都不进。 */
  MX_GPIO_Init();
  MX_DMA_Init();          /* 开 DMA1 时钟 + 配置 DMA1_Channel3 中断（优先级 0，最高） */
  MX_UART5_Init();        /* C50C link */
  MX_USART3_UART_Init();  /* K210 byte receive interrupt */
  MX_TIM2_Init();  //分频、计数模式、开时钟、配置PA1、开中断配置中断优先级等
  MX_USART1_UART_Init();  /* USART1 -> 调试口，printf 输出 */
  /* USER CODE BEGIN 2 */
	DWT_Init();
	OLED_Init();
	
	//启动超声波通道
	HAL_TIM_IC_Start_IT(&htim2,TIM_CHANNEL_2);   //开启捕获中断
	
	//MPU6050初始化（MPU6050.C）
	MPU6050_initialize();  //检查通讯、设置量程、关闭休眠和AUX IIC 接口
	DMP_Init(); //这里包含MPU6050初始化
	
  HAL_GPIO_WritePin(GPIOA, beep_Pin, GPIO_PIN_RESET);
  Lab_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      Lab_Loop();
      HAL_Delay(1);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;  //HSE：8MHz
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;               //PLL 倍频：MUL9  SYSCLK = 8 × 9 = 72MHz
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;   //AHB(HCLK)：72MHz / 1 = 72MHz
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;    //APB1(PCLK1)：72MHz / 2 = 36MHz 
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;    //APB2(PCLK2)：72MHz / 1 = 72MHz

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* ==========================================================================
 *  串口重定向：让 printf 走 USART1
 * ==========================================================================
 *  Keil MDK 里 printf 最终会逐字符调用库函数 fputc()，
 *  所以自己实现一个 fputc 把字符塞进串口，printf 就"改道"到串口了。
 *  前提：工程勾选了 Use MicroLIB（本工程 C10B.uvprojx 中 useUlib=1），
 *        否则标准库还会牵扯 semihosting，需要额外 #pragma 才能编译通过。
 *
 *  调用链： printf("x=%d",1) -> 格式化 -> 逐字符 fputc() -> USART1 发送
 * ========================================================================== */
UART_HandleTypeDef *DebugSerial = &huart1;   /* 调试输出绑定的串口，换口只改这一行 */

/**
  * @brief  printf 的底层字符输出函数（重定向到 USART1）
  * @param  ch     要发送的字符（库传入的是 int，实际只用低 8 位）
  * @param  stream 文件流指针，printf 默认 stdout；本实现不使用，
  *                但函数签名由库规定，参数必须保留
  * @retval 返回 ch 表示"该字符已被接受"，printf 才会继续输出下一个字符
  * @note   阻塞式发送，每字节约 87us@115200。
  *         若在主循环里高频 printf，会明显拖慢主循环节拍，调试完记得注释掉。
  */
int fputc(int ch, FILE* stream)
{
	uint16_t cnt = 0;

	/* HAL_UART_Transmit(句柄, 数据指针, 长度, 超时ms)
	   - (const uint8_t *)&ch : 取 ch 的地址并强制转成字节指针（HAL 需要按字节发）
	   - 1                      : 本次只发 1 个字符
	   - 100                    : 单次发送最长等 100ms，超时返回 HAL_TIMEOUT */
	while(HAL_OK != HAL_UART_Transmit(DebugSerial,(const uint8_t *)&ch,1,10)){if(++cnt>=3)break;}

	/* 【已知问题】上面的 cnt 本意是"最多重试 1000 次"的保险丝，
	   但循环体内没有 cnt++，条件恒为真 -> 超时保护实际失效。
	   一旦串口异常（被其它代码占用、或波特率/时钟配错导致 TXE 一直不来），
	   程序会在这里反复等 100ms 超时，表现为整机卡死在 printf 上。
	   建议改为： while( HAL_OK != HAL_UART_Transmit(...) ) { if(++cnt >= 3) break; } */
	return ch;
}

//MPU6050外部中断
void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
 if(pin==MPU6050_INT_Pin)lab_imu_due=1;
}


//超声波采集辅助变量
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *h)
{
  Lab_Capture(h);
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
