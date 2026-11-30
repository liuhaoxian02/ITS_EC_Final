#ifndef MOTOR_MG996R_H
#define MOTOR_MG996R_H
    #include <stdint.h>
    
    typedef struct 
    {
        volatile uint8_t  revolve_flag;
        volatile uint16_t crr_MG996R;
        volatile float    target_angle;
        volatile float    current_angle;
    } MOTOR_MG996R;

    extern MOTOR_MG996R MG996R;

    void MG996R_Init(MOTOR_MG996R * MG996R);
    void MG996R_Enable(MOTOR_MG996R * MG996R);
    void MG996R_Revolve(MOTOR_MG996R * MG996R);
    void MG996R_Disable(MOTOR_MG996R * MG996R);
    uint8_t MG996R_IsArrive(MOTOR_MG996R * MG996R);
#endif