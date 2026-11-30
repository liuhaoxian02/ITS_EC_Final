#include "Motor_MG996R.h"
#include <math.h>
#include "tim.h"
#include "gpio.h"
#include <stdint.h>

/*@brief:初始化MG996R结构体*/
void MG996R_Init(MOTOR_MG996R * MG996R)
{
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);   //开启TIM3的pwm输出
    MG996R->crr_MG996R = 512;   //对应1°的crr值
    MG996R->revolve_flag = 0;   //旋转标志位
    MG996R->target_angle = 1;   //初始为1°对应取货物
    MG996R->current_angle = 1;  //初始角度为1°
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, MG996R->crr_MG996R);
}

/*@brief:使能函数，开始旋转*/
void MG996R_Enable(MOTOR_MG996R * MG996R)
{
    MG996R->revolve_flag = 1;
}

/*@brief:失能函数，停止旋转*/
void MG996R_Disable(MOTOR_MG996R * MG996R)
{
    MG996R->revolve_flag = 0;
}

/*@brief:平滑的旋转到固定角度（每次旋转固定角度）*/
void MG996R_Revolve(MOTOR_MG996R * MG996R)
{
    if(fabsf(MG996R->target_angle - MG996R->current_angle) > 0.1f)  //当与目标角度差值的绝对值大于0.1°时才启动旋转，防止抖动
        MG996R_Enable(MG996R);
    else
        MG996R_Disable(MG996R);

    if(MG996R->target_angle <= 0.0f)    //边界判断，防止越界时电机发烫或者转动不理想
        MG996R->target_angle = 1.0f;
    if(MG996R->target_angle >= 180.0f)
        MG996R->target_angle = 179.0f;

    if(MG996R->target_angle - MG996R->current_angle >= 1.5f)    //距目标角度差值大于1.5°时一次只正转1.5°    
        MG996R->current_angle += 1.5f;    
    else if(fabsf(MG996R->target_angle - MG996R->current_angle) <= 1.5f)    //距目标角度差值小于1.5°时直接转到目标位置
        MG996R->current_angle = MG996R->target_angle;     
    else    //距目标角度差值小于-1.5°时一次只反转1.5° 
        MG996R->current_angle -= 1.5f;
    MG996R->crr_MG996R = (uint16_t)((100.0f/9.0f) * MG996R->current_angle + 500.5f);    //根据更新后的current_angle算得crr，此时arr为999

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, MG996R->crr_MG996R);
}

/*@brief:到达时返回uint8_t类型的1，没到达返回0*/
uint8_t MG996R_IsArrive(MOTOR_MG996R * MG996R)
{
    if(fabsf(MG996R->target_angle - MG996R->current_angle) <= 0.5f)
        return 1;
    else return 0;
}