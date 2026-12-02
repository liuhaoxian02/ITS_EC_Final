#include "app_task.h"
#include <math.h>
#include "gpio.h"
#include "Motor_MG513.h"
#include "Motor_MG996R.h"
#include "Motor_Stepper.h"

static TaskState_t current_state = STATE_WAIT_START;    //当前状态机状态
static uint8_t     selected_task = 0;                   //1:任务一  2:任务二

//@brief:判断底盘MG513是否停稳到位（位置误差<=0.03圈且转速<=3rpm并持续50ms）/
static uint8_t Chassis_IsArrived(void)
{
float position_error = fabsf(motor.motor_position_ref - motor.motor_position_fdb);  //读取与目标位置的差值
float current_speed  = fabsf(motor.motor_speed_fdb);                                //读取当前速度

if (position_error <= 0.03f && current_speed <= 3.0f)
{
    stable_count_begin = 1;
    if (stable_count_50ms >= 50)    //当计时到50ms时标志着已经停稳到位
    {
        stable_count_50ms = 0;      //清零计数值和标志位
        stable_count_begin = 0;
        return 1;
    }
}
else    //还没停稳到达不做处理继续扫描等待
{
    stable_count_50ms = 0;          //清零计数值和标志位
    stable_count_begin = 0;
}

return 0;


}

//@brief:判断步进电机是否走完目标步数/
static uint8_t Stepper_IsArrived(void)
{
uint16_t target_steps = (uint16_t)(stepper.target_angle * 4.0f / 1.8f + 0.5f);
return ((uint16_t)(stepper.current_steps) >= target_steps) ? 1 : 0; //到达时返回1，反之为0
}

//@brief:设置底盘位置环最高输出转速（rpm）/
static void Chassis_SetMaxSpeed(float max_rpm)
{
motor.pid_position_control.outputMax = max_rpm;
}

//@brief:按键触发后复位三轴并启动阶段一：缓慢前进同时上升和旋转钩子对准/
static void Mission_Start(uint8_t task_id)
{
selected_task = task_id;    //根据按下的是SW1还是SW2给定1还是2

//先清零目标位置再使能，防止二次启动用残留目标位置暴冲
stop_flag = 0;
stable_count_50ms = 0;
stable_count_begin = 0;
motor.motor_position_ref = 0.0f;
MOTOR_Enable(&motor);

//起点同时发起：步进上升+舵机旋转对准+底盘缓慢前进直接向货物位置移动
Stepper_Move(&stepper, STEPPER_DIR_UP, STAGE1_STEPPER_LIFT_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);

MG996R.target_angle = STAGE1_SERVO_ALIGN_ANGLE;
MG996R_Enable(&MG996R);

Chassis_SetMaxSpeed(CHASSIS_ALIGN_SPEED_RPM);
motor.motor_position_ref = STAGE1_HOOK_CARGO_TURNS;

current_state = STATE_STAGE1_ALIGN_MOVE;


}

/* 状态机对外接口 */

//@brief:初始化状态为等待SW1、SW2按下启动/
void App_Task_Init(void)
{
current_state = STATE_WAIT_START;   //令当前状态为初始等待指令状态
selected_task = 0;
}

//@brief:紧急停止函数，Disable三个电机/
void App_Emergency_Stop(void)
{
stop_flag = 0;
stable_count_50ms = 0;              //清零计数值和标志位
stable_count_begin = 0;
MOTOR_Disable(&motor);

MG996R.target_angle = MG996R.current_angle;
MG996R_Disable(&MG996R);

Stepper_Disable(&stepper);
current_state = STATE_WAIT_START;


}

//@brief:状态机主调度切换函数/
void App_Task_Run(void)
{
//急停按键SW3检测（优先级最高）
if (HAL_GPIO_ReadPin(KEY_ESTOP_PORT, KEY_ESTOP_PIN) == GPIO_PIN_RESET)
{
App_Emergency_Stop();
return;
}

//时序逻辑
switch (current_state)
{
    case STATE_WAIT_START:  //初始等待指令阶段
        if (HAL_GPIO_ReadPin(KEY_TASK1_PORT, KEY_TASK1_PIN) == GPIO_PIN_RESET)
        {
            HAL_Delay(20);
            if (HAL_GPIO_ReadPin(KEY_TASK1_PORT, KEY_TASK1_PIN) == GPIO_PIN_RESET)
            {
                Mission_Start(1);   //分配任务1
            }
        }
        else if (HAL_GPIO_ReadPin(KEY_TASK2_PORT, KEY_TASK2_PIN) == GPIO_PIN_RESET)
        {
            HAL_Delay(20);
            if (HAL_GPIO_ReadPin(KEY_TASK2_PORT, KEY_TASK2_PIN) == GPIO_PIN_RESET)
            {
                Mission_Start(2);   //分配任务2
            }
        }
        break;

    /*公共前半段：缓慢前进对准，对准后不停止直接撞上货物勾住*/
    case STATE_STAGE1_ALIGN_MOVE:   //阶段1a：等待上升和旋转钩子对准完成（底盘保持缓慢前进不停止）
        if (Stepper_IsArrived() && MG996R_IsArrive(&MG996R))
        {
            //钩子已对准，底盘不停继续前进直到撞上货物勾住
            current_state = STATE_STAGE1_HOOK_CARGO;
        }
        break;

    case STATE_STAGE1_HOOK_CARGO:   //阶段1b：到达货物水平垂直位置直接撞上勾住
        if (Chassis_IsArrived())
        {
            //已勾住货物，根据按键记录加速前往对应置物区
            if (selected_task == 1)
            {
                //任务一：加速前进到置物区，同时钩子保持固定角度缓缓下降
                Chassis_SetMaxSpeed(CHASSIS_FAST_SPEED_RPM);
                motor.motor_position_ref += TASK1_ADVANCE_TURNS;
                MG996R.target_angle = TASK1_SERVO_HOLD_ANGLE;
                Stepper_Move(&stepper, STEPPER_DIR_DOWN, TASK1_STEPPER_TRANSIT_DOWN_ANGLE, STEPPER_SLOW_SPEED, &Stepper_count_gap);
                current_state = STATE_TASK1_FAST_ADVANCE;
            }
            else
            {
                //任务二：加速前进到置物区，同时旋转固定角度到另一边并下降
                Chassis_SetMaxSpeed(CHASSIS_FAST_SPEED_RPM);
                motor.motor_position_ref += TASK2_ADVANCE_TURNS;
                MG996R.target_angle = TASK2_SERVO_OTHER_ANGLE;
                Stepper_Move(&stepper, STEPPER_DIR_DOWN, TASK2_STEPPER_TRANSIT_DOWN_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);
                current_state = STATE_TASK2_FAST_ADVANCE;
            }
        }
        break;

    /*任务一分支*/
    case STATE_TASK1_FAST_ADVANCE:  //任务1a：加速前进至置物区，同时钩子保持固定旋转角度缓缓下降
        if (Chassis_IsArrived() && Stepper_IsArrived() && MG996R_IsArrive(&MG996R))
        {
            //到达置物区触发刹车
            MOTOR_Stop(&motor, &stop_flag);
            current_state = STATE_TASK1_BRAKE;
        }
        break;

    case STATE_TASK1_BRAKE:         //任务1b：等待底盘刹车完全停稳
        if (stop_flag == 0 && motor.pid_flag == 0)
        {
            //刹车停稳后，步进电机下降放置货物
            Stepper_Move(&stepper, STEPPER_DIR_DOWN, TASK1_STEPPER_PLACE_DOWN_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);
            current_state = STATE_TASK1_PLACE_CARGO;
        }
        break;

    case STATE_TASK1_PLACE_CARGO:   //任务1c：步进电机下降放置货物
        if (Stepper_IsArrived())
        {
            //放置完成后，钩子旋转回去初始角度
            MG996R.target_angle = SERVO_INIT_ANGLE;
            current_state = STATE_TASK1_RESET_SERVO;
        }
        break;

    case STATE_TASK1_RESET_SERVO:   //任务1d：钩子旋转回到初始角度
        if (MG996R_IsArrive(&MG996R))
        {
            //重新使能底盘后退返回起点，同时步进电机上升
            stop_flag = 0;
            motor.motor_position_ref = 0.0f;
            MOTOR_Enable(&motor);
            Chassis_SetMaxSpeed(CHASSIS_RETURN_SPEED_RPM);
            motor.motor_position_ref = -TASK1_RETURN_BACK_TURNS;

            Stepper_Move(&stepper, STEPPER_DIR_UP, TASK1_STEPPER_RETURN_UP_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);
            current_state = STATE_RETURN_TO_ORIGIN;
        }
        break;

    /*任务二分支*/
    case STATE_TASK2_FAST_ADVANCE:  //任务2a：加速前进至置物区，同时旋转固定角度到另一边并下降
        if (Chassis_IsArrived() && Stepper_IsArrived() && MG996R_IsArrive(&MG996R))
        {
            //到达置物区触发刹车
            MOTOR_Stop(&motor, &stop_flag);
            current_state = STATE_TASK2_BRAKE;
        }
        break;

    case STATE_TASK2_BRAKE:         //任务2b：等待底盘刹车完全停稳
        if (stop_flag == 0 && motor.pid_flag == 0)
        {
            //刹车停稳后，步进电机下降放置货物
            Stepper_Move(&stepper, STEPPER_DIR_DOWN, TASK2_STEPPER_PLACE_DOWN_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);
            current_state = STATE_TASK2_PLACE_CARGO;
        }
        break;

    case STATE_TASK2_PLACE_CARGO:   //任务2c：步进电机下降放置货物
        if (Stepper_IsArrived())
        {
            //放置完成后，钩子旋转回去初始角度
            MG996R.target_angle = SERVO_INIT_ANGLE;
            current_state = STATE_TASK2_RESET_SERVO;
        }
        break;

    case STATE_TASK2_RESET_SERVO:   //任务2d：钩子旋转回到初始角度
        if (MG996R_IsArrive(&MG996R))
        {
            //重新使能底盘后退返回起点，同时步进电机上升
            stop_flag = 0;
            motor.motor_position_ref = 0.0f;
            MOTOR_Enable(&motor);
            Chassis_SetMaxSpeed(CHASSIS_RETURN_SPEED_RPM);
            motor.motor_position_ref = -TASK2_RETURN_BACK_TURNS;

            Stepper_Move(&stepper, STEPPER_DIR_UP, TASK2_STEPPER_RETURN_UP_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);
            current_state = STATE_RETURN_TO_ORIGIN;
        }
        break;

    /*公共收尾：后退返回起点并刹车*/
    case STATE_RETURN_TO_ORIGIN:    //收尾a：后退返回起点，同时步进电机上升
        if (Chassis_IsArrived() && Stepper_IsArrived())
        {
            //回到起点触发软刹车减速
            MOTOR_Stop(&motor, &stop_flag);
            current_state = STATE_BRAKE_AND_STOP;
        }
        break;

    case STATE_BRAKE_AND_STOP:      //收尾b：等待起点刹车停稳结束
        if (stop_flag == 0 && motor.pid_flag == 0)
        {
            current_state = STATE_WAIT_START;
        }
        break;

    default:
        App_Emergency_Stop();
        break;
}


}