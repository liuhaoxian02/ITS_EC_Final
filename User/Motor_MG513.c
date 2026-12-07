#include "Motor_MG513.h"
#include "pid.h"
#include <math.h>
#include "tim.h"
#include <stdint.h>

/*@brief:初始化motor结构体，在此调参*/
void MOTOR_Init(MOTOR_MG513 * motor)    
{
    motor->pid_flag = 0;                //对MG513的结构体中参数和结构体进行初始化清零
    motor->motor_dutyfactor= 0.0f;
    motor->motor_position_ref = 0.0f;
    motor->motor_speed_ref = 0.0f;
    motor->motor_position_fdb = 0.0f;
    motor->motor_speed_fdb = 0.0f;
    motor->sum_pulse = 0;
    
    PID_Param_Init(&motor->pid_position_control, 150.0f, 0.0f, 0.0f, 900.0f); //50
    PID_Param_Init(&motor->pid_speed_control, 2.0f, 0.15f, 0.0f, 999.0f);
}

/*@brief:开启定时器和定时器中断，
         开启pwm(TIM1),
         给对应cnt，arr，crr分别赋初值为0，0，motor->dutyfactor*/
void MOTOR_Enable(MOTOR_MG513 * motor)  
{
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);  //使能STBY
    PID_Reset(&motor->pid_position_control);    //初始化两个pid结构体
    PID_Reset(&motor->pid_speed_control);
    motor->sum_pulse = 0;   //清零遗留的总脉冲数，防止再次启动时的position_fdb和speed_fdb用的是上次的

    __HAL_TIM_SET_COUNTER(&htim1, 0);   //设置cnt为0，从零开始计数
    __HAL_TIM_SET_COUNTER(&htim2, 0);   //设置cnt为0，从零开始计数
    encoder_count_last = 0; //上次的脉冲计数值
    motor->motor_position_fdb = 0.0f;   //钳位防止乱转
    motor->pid_flag = 1;
    
    HAL_TIM_Base_Start_IT(&htim2);  //MG513编码器
    HAL_TIM_Base_Start_IT(&htim4);  //开启1ms的定时器
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);   //pwm驱动MG513

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)motor->motor_dutyfactor);
}

/*@brief:根据状态变量调整转动方向*/
void MOTOR_SetDirection(uint8_t Direction)
{
    if(Direction)   //通过设置AIN1,AIN2对应电平进行电机旋转方向的控制
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);    //框架中对于实际电机转向仍需再测量
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);        
    }
    else
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);  //反转
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);        
    }

}

/*@brief:关闭定时器和定时器中断，
         关闭pwm,
         给cnt，arr，crr，motor_factor赋值为0，
         将AIN1,AIN2对应串口设置为低电平使其停止转动*/
void MOTOR_Disable(MOTOR_MG513 * motor) 
{
    motor->pid_flag = 0;
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);    //失能STBY  
    PID_Reset(&motor->pid_position_control);    //再次初始化两pid结构体，清楚积分项为下次启动做准备
    PID_Reset(&motor->pid_speed_control);

    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);    //关闭pwm输出

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);    //设置crr为0，对应占空比为0
    motor->motor_dutyfactor = 0.0f;

    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);    //AIN1,AIN2电平为00时停止旋转
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
}

/*@brief:双环进行位置控制，位置pid的输出作为增量pid的理想速度*/
void MOTOR_Position_Control(MOTOR_MG513 * motor)
{
    float pos_err = motor->motor_position_ref - motor->motor_position_fdb;   //位置误差（圈）
    if(fabsf(pos_err) <= 0.03f && fabsf(motor->motor_speed_fdb) <= 4.0f)
    {
        motor->pid_speed_control.output   = 0.0f;   //清速度环累积
        motor->pid_speed_control.error[0] = 0.0f;
        motor->pid_speed_control.error[1] = 0.0f;
        motor->motor_dutyfactor = 0.0f;
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        return;
    }

    motor->pid_position_control.ref = (float)motor->motor_position_ref; //把目标位置给位置式pid
    motor->pid_position_control.fdb = (float)motor->motor_position_fdb; //把编码器检测到的当前位置给位置式pid
    PID_Calc_P(&motor->pid_position_control);
    
    motor->pid_speed_control.ref = motor->pid_position_control.output;  //再把位置式pid的期望输出给增量式pid的期望速度
    motor->pid_speed_control.fdb = (float)motor->motor_speed_fdb;
    PID_Calc_I(&motor->pid_speed_control);

    float dead_zone = 20.0f; //死区阈值，视电机特性可调（比如 5~20）

    if(motor->pid_speed_control.output > dead_zone)
    {
        MOTOR_SetDirection(1);  //目标速度大于0对应正转
        motor->motor_dutyfactor = (float)(motor->pid_speed_control.output);
    }
    else if(motor->pid_speed_control.output < -dead_zone)
    {
        MOTOR_SetDirection(0);  //目标速度小于0对应反转
        motor->motor_dutyfactor = (float)(-motor->pid_speed_control.output);
    }
    else
    {
        motor->motor_dutyfactor = 0.0f;
    }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)motor->motor_dutyfactor);
}

/*@brief:使用增量式pid对电机进行速度控制*/
void MOTOR_Speed_Control(MOTOR_MG513 * motor)
{
    motor->pid_speed_control.ref = (float)motor->motor_speed_ref;   //读取对应速度和位置
    motor->pid_speed_control.fdb = (float)motor->motor_speed_fdb;
    PID_Calc_I(&motor->pid_speed_control);
    
    float dead_zone = 10.0f; //死区阈值，视电机特性可调

    if(motor->pid_speed_control.output > dead_zone)
    {
        MOTOR_SetDirection(1);  //输出速度大于0对应正转
        motor->motor_dutyfactor = (float)(motor->pid_speed_control.output);
    }
    else if(motor->pid_speed_control.output < -dead_zone)
    {
        MOTOR_SetDirection(0);  //输出速度小于0对应反转
        motor->motor_dutyfactor = (float)(-motor->pid_speed_control.output);  //加上负号令其占空比为正值
    }
    else
    {
        motor->motor_dutyfactor = 0.0f;
    }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)motor->motor_dutyfactor);    //设置对应crr，调整占空比
}

/*@brief:使电机停止转动*/
void MOTOR_Stop(MOTOR_MG513 * motor, volatile uint8_t * stop_flag)
{
    *stop_flag = 1;    //在定时器TIM4中进行扫描，当stop_flag为1时进行减速
    if(motor->pid_flag == 0) motor->pid_flag = 1;   //调整pid_flag的值为1，表示要进行pid运算
    motor->motor_speed_ref = 0.0f;  //增量式pid期望速度为0

    PID_Reset(&motor->pid_speed_control);
    motor->motor_dutyfactor = 0.0f;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
}

/*@brief:使电机转向翻转*/
void MOTOR_Direction_Switch(MOTOR_MG513 * motor)
{
    motor->motor_speed_ref = -motor->motor_speed_ref;
}

/*@brief:利用编码器进行速度和位置的读取(每10ms读取一次，对应定时器为10ms)*/
void MOTOR_Step_10ms(MOTOR_MG513 * motor, 
                     volatile int32_t * encoder_count_last,
                     volatile int32_t * encoder_count,
                     volatile int32_t * deffer)
{
      *encoder_count = __HAL_TIM_GET_COUNTER(&htim2);  //读取当前TIM2的cnt，对应四倍频计数

      /*在10ms周期内如果差值绝对值大于32768则视作进行了跳变（默认10内正常计数到达不了32768）
        当deffer>0时为正转，对应计算速度值
        当deffer<0时为逆转，对应计算速度值*/
      *deffer = *encoder_count - *encoder_count_last;
      if(*deffer > 32768)  
      {
        *deffer -= 65536;
      }
      if(*deffer < -32768)
      {
        *deffer += 65536;
      }

      *encoder_count_last = *encoder_count;
      motor->motor_speed_fdb = (float)(*deffer * (1500.0f / (PPR*GEAR_RATIO)));   //转化为此计算形式减小误差累积，单位是rpm
      motor->sum_pulse += *deffer;  //先用sum_pulse接受总脉冲数，再求motor_position_fdb，减小误差累积
      motor->motor_position_fdb = motor->sum_pulse*1.0f / (PPR * GEAR_RATIO * 4.0f);  //计算position_fdb，单位是圈
}