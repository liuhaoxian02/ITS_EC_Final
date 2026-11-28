#include "Motor_MG996R.h"
#include <math.h>
#include "tim.h"
#include "gpio.h"
#include <stdint.h>

void MG996R_Init(MOTOR_MG996R * MG996R)
{
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    MG996R->crr_MG996R = 512;   //对应1°的crr值
    MG996R->revolve_flag = 0;
    MG996R->target_angle = 1;   //初始为0°对应取货物
    MG996R->current_angle = 1;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, MG996R->crr_MG996R);
}

void MG996R_Enable(MOTOR_MG996R * MG996R)
{
    MG996R->revolve_flag = 1;
}

void MG996R_Disable(MOTOR_MG996R * MG996R)
{
    MG996R->revolve_flag = 0;
}

void MG996R_Revolve(MOTOR_MG996R * MG996R)
{
    if(fabsf(MG996R->target_angle - MG996R->current_angle) > 0.1f)
        MG996R_Enable(MG996R);
    else
        MG996R_Disable(MG996R);

    if(MG996R->target_angle <= 0.0f)
        MG996R->target_angle = 1.0f;
    if(MG996R->target_angle >= 180.0f)
        MG996R->target_angle = 179.0f;

    if(MG996R->target_angle - MG996R->current_angle >= 1.5f)    
        MG996R->current_angle += 1.5f;    
    else if(fabsf(MG996R->target_angle - MG996R->current_angle) <= 1.5f)    
        MG996R->current_angle = MG996R->target_angle;     
    else
        MG996R->current_angle -= 1.5f;
    MG996R->crr_MG996R = (uint16_t)((100.0f/9.0f) * MG996R->current_angle + 500.5f); 

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, MG996R->crr_MG996R);
}

uint8_t MG996R_IsArrive(MOTOR_MG996R * MG996R)
{
    if(fabsf(MG996R->target_angle - MG996R->current_angle) <= 0.5f)
        return 1;
    else return 0;
}