#ifndef MOTOR_STEPPER_H
#define MOTOR_STEPPER_H
    #include <stdint.h>
    typedef struct 
    {
        volatile uint8_t direction;
        volatile float target_angle;
        volatile float current_steps;
        volatile float speed;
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