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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include "stdio.h"
#include "oled.h"
#include "bsp_uart.h"
#include "dsp_jy901s.h"
#include "pid_motor.h"
#include "timer.h"
#include "step.h"
#include "key.h"
#include "led.h"
#include "task.h"
#include "pid_step.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
uint16_t Top_Left_X,Top_Left_Y  = 0;//左上角
uint16_t Top_Right_X,Top_Right_Y = 0;//右上角
uint16_t Lower_Left_X,Lower_Left_Y = 0;//左下角
uint16_t Lower_Right_X,Lower_Right_Y = 0;//右下角
uint16_t Midpiont_X,Midpiont_Y = 0;//中点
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
uint16_t keynum;
uint16_t current_task = 0;


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /**************************************************************************
   * 模块1：HAL库基础初始化
   *
   * HAL_Init() 会初始化 HAL 库内部状态、Flash 接口和 SysTick 时基。
   * 后面的 HAL_Delay()、HAL_UART_xxx()、HAL_TIM_xxx() 等函数都依赖它。
   **************************************************************************/
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /**************************************************************************
   * 模块2：系统时钟初始化
   *
   * SystemClock_Config() 会配置单片机主频。
   * 本工程使用外部 HSE 晶振，再通过 PLL 倍频得到系统时钟。
   **************************************************************************/
  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /*
   * 模块3：OLED初始化
   *
   * OLED 用来显示 K230 视觉模块识别到的坐标、中心点坐标和当前激光点坐标。
   * 注意：当前工程把 OLED_Init() 放在 MX_GPIO_Init() 之前；
   * 如果后续硬件上 OLED 显示异常，可以优先检查这里的初始化顺序。
   */
  OLED_Init();
  /* USER CODE END SysInit */

  /**************************************************************************
   * 模块4：CubeMX生成的外设初始化
   *
   * 这些 MX_xxx_Init() 函数配置 STM32 的 GPIO、串口和定时器。
   * 只要 CubeMX 重新生成代码，这一段通常会被保留或更新。
   **************************************************************************/
  /* Initialize all configured peripherals */
  /* 初始化GPIO：按键、步进电机方向/使能脚、OLED软件I2C引脚等都在这里配置。 */
  MX_GPIO_Init();

  /* USART1：主要用于 printf 重定向和调试输出。 */
  MX_USART1_UART_Init();

  /* USART2：用于接收 K230 视觉模块发送的坐标数据。 */
  MX_USART2_UART_Init();

  /* TIM6：普通定时器，当前用于基础定时中断/预留按键长按逻辑。 */
  MX_TIM6_Init();

  /* TIM3：PWM输出，当前给 servo.c 中的舵机控制预留/使用。 */
  MX_TIM3_Init();

  /* USART3：工程中已经初始化，可能预留给其他串口设备。 */
  MX_USART3_UART_Init();

  /* TIM2：X轴步进电机PWM脉冲输出。 */
  MX_TIM2_Init();

  /* TIM5：Y轴步进电机PWM脉冲输出。 */
  MX_TIM5_Init();
  /* USER CODE BEGIN 2 */
  /**************************************************************************
   * 模块5：用户业务模块初始化
   *
   * 这里初始化自己写的业务模块，而不是 CubeMX 自动生成的外设模块。
   **************************************************************************/

  /* 初始化步进电机相关GPIO状态，例如使能脚默认拉高。 */
  Step_Init();

  /*
   * 启动定时器中断。
   * timer.c 中会在定时器回调里统计 X/Y 轴步进脉冲数量，到达目标后停止PWM。
   */
  Timer_Init();//定时器中断初始化
  /*
   * 开启 USART2 单字节中断接收。
   * K230 每发送一个字节，都会触发串口接收完成回调，
   * 然后在 bsp_uart.c 的 HAL_UART_RxCpltCallback() 中拼包解析坐标。
   */
  K230_UART2_Init();

  /* 提高 USART2 中断优先级，尽量保证视觉坐标数据能及时接收。 */
  HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);

  /* 使能 USART2 全局中断。 */
  HAL_NVIC_EnableIRQ(USART2_IRQn); 
  /* USER CODE END 2 */

  /**************************************************************************
   * 模块6：主循环
   *
   * 主循环反复完成三件事：
   * 1. 根据四个角点计算矩形中心点；
   * 2. 把坐标显示到 OLED；
   * 3. 读取按键，切换或执行任务。
   **************************************************************************/
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /**********************************************************************
     * 模块6.1：计算目标区域中心点
     *
     * 四个角点坐标由 K230 视觉模块通过 USART2 发送并解析得到。
     * 这里先计算上边中点和下边中点，再取二者平均值，
     * 最终得到矩形中心点 Midpiont_X / Midpiont_Y。
     **********************************************************************/
    Midpiont_X = (((Top_Left_X + Top_Right_X) / 2) + ((Lower_Left_X + Lower_Right_X) / 2 ) ) / 2;
    Midpiont_Y = (((Top_Left_Y + Top_Right_Y) / 2) + ((Lower_Left_Y + Lower_Right_Y) / 2 ) ) / 2;

    /**********************************************************************
     * 模块6.2：OLED显示坐标
     *
     * OLED_ShowNum(行, 列, 数值, 位数)
     * 这里显示四个角点、中点以及当前激光点坐标，方便现场调试。
     **********************************************************************/

    /* 第1行左侧：左上角 X/Y 坐标。 */
    OLED_ShowNum(1,1,Top_Left_X,3);
    OLED_ShowNum(1,5,Top_Left_Y,3);

    /* 第2行左侧：右上角 X/Y 坐标。 */
    OLED_ShowNum(2,1,Top_Right_X,3);
    OLED_ShowNum(2,5,Top_Right_Y,3);

    /* 第3行左侧：左下角 X/Y 坐标。 */
    OLED_ShowNum(3,1,Lower_Left_X,3);
    OLED_ShowNum(3,5,Lower_Left_Y,3);

    /* 第4行左侧：右下角 X/Y 坐标。 */
    OLED_ShowNum(4,1,Lower_Right_X,3);
    OLED_ShowNum(4,5,Lower_Right_Y,3);

    /* 右侧第1、2行：显示计算出来的矩形中心点坐标。 */
    OLED_ShowString(1,11,"X:");
    OLED_ShowNum(1,13,Midpiont_X,3);
    OLED_ShowString(2,11,"Y:");
    OLED_ShowNum(2,13,Midpiont_Y,3);

    /* 右侧第3、4行：显示当前激光点坐标，由 K230 串口数据实时更新。 */
    OLED_ShowNum(3,13,current_x,3);
    OLED_ShowNum(4,13,current_y,3);
    OLED_ShowChar(4,16,(current_task >= 1 && current_task <= 5) ? ('A' + current_task - 1) : ' ');

    /* PC13 回中按钮只在中断里置位，在主循环里真正执行回中。 */
    if(in_homing)
    {
      in_homing = 0;
      Reset_To_Origin();
    }

    /**********************************************************************
     * 模块6.3：按键选择和执行任务
     *
     * Key_Getnum() 会读取两个按键：
     *   返回1：切换任务编号；
     *   返回2：执行当前任务。
     **********************************************************************/
    keynum = Key_Getnum();

    /* keynum == 1：切换任务编号。% 6 表示任务编号在 0~5 之间循环。 */
    if(keynum == 1)
    {
      current_task = (current_task + 1) % 6;
    }

    /* keynum == 2：根据 current_task 执行对应任务。 */
    if(keynum == 2)
    {
      switch (current_task)
      {
      /* Task1~Task5 的具体运动路径在 dsp/task.c 中实现。 */
      case 1: Task1(); OLED_Clear(); break;
      case 2: Task2(); break;
      case 3: Task3(); OLED_Clear(); break;
      case 4: Task4(); break;
      case 5: Task5(); OLED_Clear(); break;

      /* current_task 为0或其他异常值时，不执行任何任务。 */
      default:
        break;
      }
    }

    /**********************************************************************
     * 模块6.4：暂停保护
     *
     * stateA 在 key.c 中定义，设计含义：
     *   0：正常运动；
     *   1：暂停。
     *
     * 当 stateA 为1时，停止步进电机 PWM，避免设备继续运动。
     **********************************************************************/
    if(stateA)
    {
        // 显示暂停状态
        OLED_ShowString(3, 8, "PAUSE");
        // 保持电机停止状态
        HAL_TIM_PWM_Stop_IT(&htim2, TIM_CHANNEL_2);
        /* 停止Y轴步进电机PWM输出。 */
        HAL_TIM_PWM_Stop_IT(&htim5, TIM_CHANNEL_1);
    }
    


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
  /*
   * 模块7：系统时钟配置函数
   *
   * 这个函数由 CubeMX 生成，负责把单片机的时钟源、PLL倍频、
   * AHB/APB总线分频配置好。main() 中调用它以后，
   * CPU、定时器、串口等外设才会按照预期频率工作。
   */

  /* RCC_OscInitStruct：用于配置振荡器，例如 HSE、HSI、PLL。 */
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};

  /* RCC_ClkInitStruct：用于配置系统时钟和各级总线时钟。 */
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  /*
   * 模块7.1：配置时钟源和PLL
   *
   * HSE：外部高速晶振。
   * HSI：内部高速RC时钟，这里也打开，通常可作为备用。
   * PLL：锁相环，用来把输入时钟倍频，提高系统主频。
   */

  /* 选择要配置的振荡器类型：这里配置 HSE。 */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;

  /* 开启外部高速晶振 HSE。 */
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;

  /* HSE 预分频为1，相当于外部晶振不先降频。 */
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;

  /* 同时开启内部高速时钟 HSI。 */
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;

  /* 开启 PLL 倍频模块。 */
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;

  /* PLL 的输入源选择 HSE，也就是用外部晶振作为倍频基础。 */
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;

  /* PLL 倍频系数为9。若外部晶振为8MHz，则系统主频通常为72MHz。 */
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;

  /* 将上面的振荡器/PLL配置写入硬件。如果失败，就进入错误处理。 */
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  /*
   * 模块7.2：配置CPU和总线时钟
   *
   * SYSCLK：系统时钟，CPU主要使用它。
   * HCLK：AHB总线时钟。
   * PCLK1：APB1低速外设总线时钟，例如 TIM2/TIM3/TIM5/USART2 等。
   * PCLK2：APB2高速外设总线时钟，例如 GPIO、USART1 等。
   */

  /* 指定本次要配置 SYSCLK、HCLK、PCLK1、PCLK2。 */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;

  /* 系统时钟来源选择 PLL 输出。 */
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;

  /* AHB 不分频，HCLK = SYSCLK。 */
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;

  /* APB1 二分频，PCLK1 = HCLK / 2，满足 STM32F1 APB1 最大36MHz限制。 */
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;

  /* APB2 不分频，PCLK2 = HCLK。 */
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  /*
   * 写入总线时钟配置。
   * FLASH_LATENCY_2 表示 Flash 等待周期为2，
   * 主频较高时需要增加等待周期，保证取指稳定。
   */
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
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

  /*
   * 模块8：错误处理函数
   *
   * 当 HAL 初始化或时钟配置失败时，会进入这里。
   * 当前处理方式是关闭全局中断，然后停在 while(1) 死循环中。
   * 调试时如果程序卡在这里，通常说明某个初始化步骤失败了。
   */

  /* 关闭全局中断，避免错误状态下继续响应中断导致问题扩大。 */
  __disable_irq();

  /* 死循环停机，方便调试器定位错误现场。 */
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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

  /*
   * 模块9：断言失败处理
   *
   * 只有开启 USE_FULL_ASSERT 后，HAL库里的 assert_param 才会调用这里。
   * file 表示出错文件名，line 表示出错行号。
   * 当前工程没有实现打印逻辑，所以这里暂时为空。
   */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
