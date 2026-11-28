#ifndef PID_H
#define PID_H
    typedef struct  //pid结构体
    {
        float KP;
        float KI;
        float KD;
        float fdb;
        float ref;
        float cur_error;
        float integral;
        float error[2];
        float output;
        float outputMax;
        float outputMin;
    } PID_t;

    void PID_Param_Init(volatile PID_t * pid, float kp, float ki, float kd, float maxOut);
    void PID_Calc_P(volatile PID_t * pid);
    void PID_Calc_I(volatile PID_t * pid);
    void PID_Reset(volatile PID_t * pid);
#endif