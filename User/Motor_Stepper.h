#ifndef MOTOR_STEPPER_H
#define MOTOR_STEPPER_H
    #include <stdint.h>
    #include <main.h>
    
    typedef struct 
    {
        volatile uint8_t direction;     //旋转的方向
        volatile float target_angle;    //目标角度（要转换成高度）
        volatile float current_steps;   //当前角度（要转换成高度）
        volatile float speed;           //目标速度（单位°/s）
    } MOTOR_Stepper;

    extern MOTOR_Stepper stepper;

    void Stepper_Init(MOTOR_Stepper * motor);
    void Stepper_Enable();
    void Stepper_Direct_Set(MOTOR_Stepper * motor);
    uint8_t Stepper_Servo(MOTOR_Stepper * motor, volatile uint8_t * stepper_count_gap);
    void Stepper_Move(MOTOR_Stepper * motor, 
                      volatile uint8_t direction, 
                      volatile float target_angle,  
                      volatile float speed,
                      volatile uint8_t * stepper_count_gap);
    void Stepper_Disable(MOTOR_Stepper * motor);
#endif