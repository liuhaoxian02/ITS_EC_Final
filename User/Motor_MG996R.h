#ifndef MOTOR_MG996R_H
#define MOTOR_MG996R_H
    #include <stdint.h>
    #include <main.h>
    
    typedef struct 
    {
        volatile uint8_t  revolve_flag;     //旋转标志位
        volatile uint16_t crr_MG996R;       //待设置的crr值，用以设置占空比
        volatile float    target_angle;     //目标角度
        volatile float    current_angle;    //当前角度
    } MOTOR_MG996R;

    extern MOTOR_MG996R MG996R;

    void MG996R_Init(MOTOR_MG996R * MG996R);
    void MG996R_Enable(MOTOR_MG996R * MG996R);
    void MG996R_Revolve(MOTOR_MG996R * MG996R);
    void MG996R_Disable(MOTOR_MG996R * MG996R);
    uint8_t MG996R_IsArrive(MOTOR_MG996R * MG996R);
#endif