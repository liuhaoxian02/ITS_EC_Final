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
#include "gpio.h"
#include "tim.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Motor_MG513.h"
#include "Motor_MG996R.h"
#include "Motor_Stepper.h"
#include "app_task.h"
#include <math.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
MOTOR_MG513 motor;
MOTOR_MG996R MG996R;
MOTOR_Stepper stepper;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// MG513模块
volatile uint8_t encoder_count_10ms = 0; // 每10ms进行一次MG513的运算
volatile int32_t encoder_count_last = 0; // 编码器TIM2上次的计数值
volatile int32_t encoder_count = 0;      // 当前计数值
volatile int32_t deffer;                 // 每10ms对应的脉冲差
volatile uint8_t stop_flag = 0;          // 0时标志着MOTOR_Stop函数没有调用，1标志着MOTOR_Stop函数调用

// MG996R模块
volatile uint8_t read_count_20ms = 0; // 每20ms进行一次MG996R的运算

// 步进电机模块
volatile uint8_t Stepper_count_gap = 0; // 半个脉动周期，电平跳变的时间

// 状态机模块
volatile uint8_t stable_count_begin = 0; // 判断到达取货区开始标志
volatile uint8_t stable_count_50ms = 0;  // 判断到达取货区时间是否够50ms

//舵机释放延时模块（放货后舵机开始旋转，延时后小车后退）
volatile uint8_t servo_turn_begin = 0;    //1=正在计时
volatile uint8_t servo_turn_count = 0;    //每1ms加1，加到 TASK2_RETURN_DELAY_MS 触发后退

// 测试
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
    MX_TIM1_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    MX_USART2_UART_Init();
    /* USER CODE BEGIN 2 */
    read_count_20ms = 0;
    Stepper_count_gap = 0;
    stable_count_50ms = 0;

    // 步进电机模块初始化和使能
    Stepper_Init(&stepper); // 这个init函数写的时候已经包含了enable

    // MG996R模块初始化和使能
    MG996R_Init(&MG996R);

    // MG513模块初始化和使能
    MOTOR_Init(&motor);
    encoder_count_10ms = 0;
    stop_flag = 0;
    MOTOR_Enable(&motor);

    // 状态机模块初始化
    App_Task_Init();

    // 测试
    //  motor.motor_position_ref = 3;

    // HAL_GPIO_WritePin(ENA_GPIO_Port, ENA_Pin, GPIO_PIN_SET);
    // Stepper_Move(&stepper,
    //                     0,
    //                     90,
    //                     2000,
    //                     &Stepper_count_gap);

    // MG996R.target_angle = 1;
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        // if(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET)
        // {
        //   HAL_Delay(20);
        //   while(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET);
        //   HAL_Delay(20);
        //   motor.motor_position_ref = 2;
        // }

        App_Task_Run();

        // printf("%f,%f,%f\r\n",(float)motor.motor_dutyfactor, (float)MG996R.current_angle, (float)MG996R.crr_MG996R);
        // HAL_Delay(1);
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
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4) // 定时器4对应1ms进入中断一次
    {
        // 每10ms进行一次MG513的扫描并进行速度控制
        encoder_count_10ms++;
        if (encoder_count_10ms >= 10)
        {
            encoder_count_10ms = 0;
            MOTOR_Step_10ms(&motor, &encoder_count_last, &encoder_count, &deffer); // 编码器计数获取当前已经走过的圈数和当前的速度rpm
            if (motor.pid_flag == 1)                                               // 只有pid_flag为1时进行pid计算
            {
                if (stop_flag == 1) // 停止时进行减速
                {
                    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0); // 停止中：直接断电，不再跑 PID
                }
                else // 不停止时正常串级pid进行速度控制
                {
                    MOTOR_Position_Control(&motor);
                    // MOTOR_Speed_Control(&motor); //调速度环pid用
                }
            }

            // 检测是否需要刹车停止
            if (stop_flag == 1)
            {
                if (fabsf(motor.motor_speed_fdb) <= 4.0f) // 先减速到固定速度再停止，防止抖动
                {
                    MOTOR_Disable(&motor);
                    stop_flag = 0;
                }
            }
        }

        // MG996R检测
        read_count_20ms++;
        if (read_count_20ms >= 20)
        {
            read_count_20ms = 0;
            MG996R_Revolve(&MG996R);
        }

        // 步进电机检测
        Stepper_count_gap++;
        Stepper_Servo(&stepper, &Stepper_count_gap);

        // 判断到达取货区时间是否够50ms
        if (stable_count_begin == 1)
        {
            stable_count_50ms++;
            
        }

        // 舵机开始旋转后的延时计数（放货后延时让小车后退）
        if (servo_turn_begin == 1)
        {
            servo_turn_count++;
        }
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
