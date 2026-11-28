#include <math.h>
#include "pid.h"

void PID_Param_Init(volatile PID_t * pid, float kp, float ki, float kd, float maxOut)    //初始化函数
{
    pid->KP = kp;
    pid->KI = ki;
    pid->KD = kd;
    pid->fdb = 0.0f;
    pid->ref = 0.0f;
    pid->cur_error = 0.0f;
    pid->integral = 0.0f;
    pid->error[0] = 0.0f;
    pid->error[1] = 0.0f;
    pid->output = 0.0f;
    pid->outputMax = maxOut;
    pid->outputMin = 0.0f;
}

void PID_Calc_P(volatile PID_t * pid)    //位置式pid
{
    pid->cur_error = pid->ref - pid->fdb;
    pid->integral += pid->cur_error;
    pid->error[0] = pid->error[1];
    pid->error[1] = pid->cur_error;
    pid->output = pid->KP*pid->cur_error + 
                  pid->KI*pid->integral  +
                  pid->KD*(pid->error[1] - pid->error[0]);
    
    if(pid->output >  pid->outputMax) 
    {
        pid->output =  pid->outputMax;
        if(pid->cur_error > 0) pid->integral -= pid->cur_error; //防止积分项一直累积
    }
    if(pid->output < -pid->outputMax) 
    {
        pid->output = -pid->outputMax;
        if(pid->cur_error < 0) pid->integral -= pid->cur_error; //防止积分项一直累积
    }
    if(fabsf(pid->output) < pid->outputMin) 
    pid->output = 0;
}

void PID_Calc_I(volatile PID_t * pid)   //增量式pid
{
    pid->cur_error = pid->ref - pid->fdb;
    pid->output += pid->KP*(pid->cur_error-pid->error[1]) +
                  pid->KI*(pid->cur_error) +
                  pid->KD*(pid->cur_error-2*pid->error[1]+pid->error[0]);
    pid->error[0] = pid->error[1];
    pid->error[1] = pid->cur_error;

    if(pid->output >  pid->outputMax) pid->output =  pid->outputMax;
    if(pid->output < -pid->outputMax) pid->output = -pid->outputMax;
}

void PID_Reset(volatile PID_t * pid)
{
    pid->cur_error = 0;
    pid->error[0] = 0;
    pid->error[1] = 0;
    pid->integral = 0;

    pid->ref = 0;
    pid->fdb = 0;
    pid->output = 0;
}