#include "motor.h"
#include "pid.h"
#include <math.h>
#include "tim.h"
#include "gpio.h"
#include <stdint.h>

#define GEAR_RATIO 30.0f

/*@brief:初始化motor结构体，在此调参*/
void MOTOR_Init(MOTOR_t * motor)    
{
    motor->pid_flag = 0;
    motor->motor_dutyfactor= 0.0f;
    motor->motor_position_ref = 0.0f;
    motor->motor_speed_ref = 0.0f;
    motor->motor_position_fdb = 0.0f;
    motor->motor_speed_fdb = 0.0f;
    
    PID_Param_Init(&motor->pid_position_control, 35.0f, 0.0f, 0.0f, 150.0f);
    PID_Param_Init(&motor->pid_speed_control, 0.0f, 0.6f, 0.0f, 1000.0f);
}

/*@brief:开启定时器和定时器中断，
         开启pwm,
         给对应cnt，arr，crr分别赋初值为0，0，motor->dutyfactor*/
void MOTOR_Enable(MOTOR_t * motor)  
{
    HAL_TIM_Base_Start_IT(&htim1);
    HAL_TIM_Base_Start_IT(&htim2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)motor->motor_dutyfactor);
}

/*@brief:根据状态变量调整转动方向*/
void MOTOR_SetDirection(uint8_t Direction)
{
    if(Direction)
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);        
    }
    else
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);        
    }

}

/*@brief:关闭定时器和定时器中断，
         关闭pwm,
         给cnt，arr，crr，motor_factor赋值为0，
         将AIN1,AIN2对应串口设置为低电平使其停止转动*/
void MOTOR_Disable(MOTOR_t * motor) 
{
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    motor->motor_dutyfactor = 0.0f;

    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
}

/*@brief:双环进行位置控制，位置pid的输出作为增量pid的理想速度*/
void MOTOR_Position_Control(MOTOR_t * motor)
{
    motor->pid_position_control.ref = (float)motor->motor_position_ref;
    motor->pid_position_control.fdb = (float)motor->motor_position_fdb;
    PID_Calc_P(&motor->pid_position_control);
    
    motor->pid_speed_control.ref = motor->pid_position_control.output;
    motor->pid_speed_control.fdb = (float)motor->motor_speed_fdb;
    PID_Calc_I(&motor->pid_speed_control);

    if(motor->pid_speed_control.output >= 0)
    {
        MOTOR_SetDirection(1);
        motor->motor_dutyfactor = (float)(motor->pid_speed_control.output);
    }
    else
    {
        MOTOR_SetDirection(0);
        motor->motor_dutyfactor = (float)(-motor->pid_speed_control.output);
    }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)motor->motor_dutyfactor);
}

/*@brief:使用增量式pid对电机进行速度控制*/
void MOTOR_Speed_Control(MOTOR_t * motor)
{
    motor->pid_speed_control.ref = (float)motor->motor_speed_ref;
    motor->pid_speed_control.fdb = (float)motor->motor_speed_fdb;
    PID_Calc_I(&motor->pid_speed_control);
    
    if(motor->pid_speed_control.output >= 0)
    {
        MOTOR_SetDirection(1);
        motor->motor_dutyfactor = (float)(motor->pid_speed_control.output);
    }
    else
    {
        MOTOR_SetDirection(0);
        motor->motor_dutyfactor = (float)(-motor->pid_speed_control.output);
    }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)motor->motor_dutyfactor);
}

/*@brief:使电机停止转动*/
void MOTOR_Stop(MOTOR_t * motor)
{
    if(motor->pid_flag == 0) motor->pid_flag = 1;
    motor->motor_speed_ref = 0.0f;
    MOTOR_Speed_Control(motor);
}

/*@brief:使电机转向翻转*/
void MOTOR_Direction_Switch(MOTOR_t * motor)
{
    motor->motor_speed_ref = -motor->motor_speed_ref;
    MOTOR_Speed_Control(motor);
}