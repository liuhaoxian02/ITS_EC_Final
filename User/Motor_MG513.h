#ifndef MOTOR_MG513_H
#define GEAR_RATIO 30.0f  //减速比
#define PPR        13.0f  //电机转一圈所产生的脉冲数
#define MOTOR_MG513_H
    #include <stdint.h>
    #include "pid.h"
    #include <gpio.h>
    #include <main.h>
    
    typedef struct 
    {
        volatile uint8_t pid_flag;                  //pid控制标志，0表示不进行pid计算，1表示进行pid计算
        volatile float motor_dutyfactor;            //电机占空比
        volatile float motor_position_ref;          //电机目标位置（圈数）
        volatile float motor_speed_ref;             //电机目标速度（rpm）
        volatile float motor_position_fdb;          //电机反馈位置（已走过的圈数）
        volatile float motor_speed_fdb;             //电机范围速度（rpm）
        volatile int32_t sum_pulse;                 //总的脉冲数，用来计算当前速度rpm和已经走过的圈数
        volatile PID_t pid_position_control;        //位置环pid结构体
        volatile PID_t pid_speed_control;           //速度环pid结构体
    } MOTOR_MG513;

    extern MOTOR_MG513 motor;
    extern volatile int32_t encoder_count_last;
    extern volatile int32_t encoder_count;

    void MOTOR_Init(MOTOR_MG513 * motor);
    void MOTOR_Enable(MOTOR_MG513 * motor);
    void MOTOR_SetDirection(uint8_t Direction);
    void MOTOR_Disable(MOTOR_MG513 * motor);
    void MOTOR_Position_Control(MOTOR_MG513 * motor);
    void MOTOR_Speed_Control(MOTOR_MG513 * motor);

    void MOTOR_Stop(MOTOR_MG513 * motor, volatile uint8_t * stop_flag);
    void MOTOR_Direction_Switch(MOTOR_MG513 * motor);
    void MOTOR_Step_10ms(     MOTOR_MG513 * motor, 
                         volatile int32_t * encoder_count_last,
                         volatile int32_t * encoder_count,
                         volatile int32_t * deffer);
#endif