#include <stdint.h>
#include "Motor_Stepper.h"
#include "gpio.h"
#include "tim.h"

/*@brief:初始化Stepper结构体*/
void Stepper_Init(MOTOR_Stepper * motor)
{
    motor->current_steps = 0;   //初始化参数
    motor->direction = 1;       
    motor->speed = 1;   //防止除零风险
    motor->target_angle = 0;

    HAL_GPIO_WritePin(PUL_GPIO_Port, PUL_Pin, GPIO_PIN_RESET);  //设置PUL脚为低电平
    Stepper_Enable();   //调用使能函数钳位，防止下跌
}

/*@brief:使能函数*/
void Stepper_Enable()
{
    HAL_GPIO_WritePin(ENA_GPIO_Port, ENA_Pin, GPIO_PIN_SET);
}

/*@brief:方向设置正反（1对应正转，0对应反转）*/
void Stepper_Direct_Set(MOTOR_Stepper * motor)
{
    if(motor->direction == 1)
    {
        HAL_GPIO_WritePin(DIR_GPIO_Port, DIR_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(DIR_GPIO_Port, DIR_Pin, GPIO_PIN_RESET);
    }
}

/*@brief:根据目标速度算出每步之间时间间隔，利用TIM4定时器，每隔time_gap进行扫描，以此进行速度控制*/
uint8_t Stepper_Servo(MOTOR_Stepper * motor, volatile uint8_t * stepper_count_gap)
{
    if(motor->speed <= 0) return 1; //速度边界判断
    if(motor->speed >= 225.0f) motor->speed = 224.0f;

    uint16_t target_steps  = (uint16_t)(motor->target_angle * 4.0f / 1.8f + 0.5f);  //算得要走的步数和每一步之间对应的time_gap
    uint8_t  time_gap      = (uint8_t)(450.0f / (motor->speed * 2.0f) + 0.5f);
    
    if(target_steps <= 0) return 1;
    
    if(HAL_GPIO_ReadPin(ENA_GPIO_Port, ENA_Pin) == GPIO_PIN_RESET)  //防止未使能
        Stepper_Enable();
    
    Stepper_Direct_Set(motor);  //进行方向设置

    if((uint16_t)(motor->current_steps) >= target_steps)    //到达目标位置时返回1当作到达标志位
    {   
        return 1;   
    }
    else
    {
        if(*stepper_count_gap >= time_gap)  //未到达时继续产生脉冲
        {
            HAL_GPIO_TogglePin(PUL_GPIO_Port, PUL_Pin);
            *stepper_count_gap = 0;
            motor->current_steps += 0.5f;
        }   
        return 0;
    }
}

/*@brief:改变Stepper结构体中的参数用来改变方向、速度、目标位置等*/
void Stepper_Move(MOTOR_Stepper * motor, 
                  volatile uint8_t direction, 
                  volatile float target_angle,  
                  volatile float speed,
                  volatile uint8_t * stepper_count_gap)
{
    motor->target_angle = 0.0f;
    
    motor->direction = direction;
    motor->speed = speed;
    motor->current_steps = 0;
    *stepper_count_gap = 0;
    motor->target_angle = target_angle;
}

/*@brief:失能函数*/
void Stepper_Disable(MOTOR_Stepper * motor)
{
    motor->target_angle = 0;    //清零目标角度和当前步数，为下一次启动作准备
    motor->current_steps = 0;
    HAL_GPIO_WritePin(ENA_GPIO_Port, ENA_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PUL_GPIO_Port, PUL_Pin, GPIO_PIN_RESET);
}