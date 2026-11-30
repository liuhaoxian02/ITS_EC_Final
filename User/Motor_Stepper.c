#include <stdint.h>
#include "Motor_Stepper.h"
#include "gpio.h"
#include "tim.h"

void Stepper_Init(MOTOR_Stepper * motor)
{
    motor->current_steps = 0;
    motor->direction = 1;
    motor->speed = 1;
    motor->target_angle = 0;

    HAL_GPIO_WritePin(PUL_GPIO_Port, PUL_Pin, GPIO_PIN_RESET);
    Stepper_Enable();
}

void Stepper_Enable()
{
    HAL_GPIO_WritePin(ENA_GPIO_Port, ENA_Pin, GPIO_PIN_SET);
}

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

uint8_t Stepper_Servo(MOTOR_Stepper * motor, volatile uint8_t * stepper_count_gap)
{
    if(motor->speed <= 0) return 1;
    if(motor->speed >= 225.0f) motor->speed = 224.0f;

    uint16_t target_steps  = (uint16_t)(motor->target_angle * 4.0f / 1.8f + 0.5f);
    uint8_t  time_gap      = (uint8_t)(450.0f / (motor->speed * 2.0f) + 0.5f);
    
    if(target_steps <= 0) return 1;
    
    if(HAL_GPIO_ReadPin(ENA_GPIO_Port, ENA_Pin) == GPIO_PIN_RESET)
        Stepper_Enable();
    
    Stepper_Direct_Set(motor);

    if((uint16_t)(motor->current_steps) >= target_steps)
    {   
        return 1;   
    }
    else
    {
        if(*stepper_count_gap >= time_gap)
        {
            HAL_GPIO_TogglePin(PUL_GPIO_Port, PUL_Pin);
            *stepper_count_gap = 0;
            motor->current_steps += 0.5f;
        }   
        return 0;
    }
}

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

void Stepper_Disable(MOTOR_Stepper * motor)
{
    motor->target_angle = 0;
    motor->current_steps = 0;
    HAL_GPIO_WritePin(ENA_GPIO_Port, ENA_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PUL_GPIO_Port, PUL_Pin, GPIO_PIN_RESET);
}