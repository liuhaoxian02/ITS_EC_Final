#include "app_task.h"
#include <math.h>
#include "gpio.h"
#include "Motor_MG513.h"
#include "Motor_MG996R.h"
#include "Motor_Stepper.h"

static TaskState_t current_state = STATE_WAIT_START;    // 当前状态机状态
static uint8_t     selected_task = 0;                   // 1:任务一  2:任务二

/*@brief：判断底盘MG513是否停稳到位（位置误差<=0.03圈且转速<=3rpm并持续 50ms）*/
static uint8_t Chassis_IsArrived(void)
{
    float position_error = fabsf(motor.motor_position_ref - motor.motor_position_fdb);  //读取与目标位置的差值
    float current_speed  = fabsf(motor.motor_speed_fdb);    //读取当前速度

    if (position_error <= 0.03f && current_speed <= 3.0f)
    {
        stable_count_begin = 1;
        if (stable_count_50ms >= 50)    //当计时到50ms时标志着已经停稳到位
        {
            stable_count_50ms = 0;  //清零计数值和标志位
            stable_count_begin = 0;
            return 1;
        }
    }
    else    //还没停稳到达不做处理继续扫描等待
    {
        stable_count_50ms = 0;  //清零计数值和标志位
        stable_count_begin = 0;
    }
    
    return 0;
}

/*@brief：判断步进电机是否走完目标步数 */
static uint8_t Stepper_IsArrived(void)
{
    uint16_t target_steps = (uint16_t)(stepper.target_angle * 4.0f / 1.8f + 0.5f);
    return ((uint16_t)(stepper.current_steps) >= target_steps) ? 1 : 0; //到达时返回1，反之为0
}

/*@brief:设置底盘位置环最高输出转速（rpm）*/
static void Chassis_SetMaxSpeed(float max_rpm)
{
    motor.pid_position_control.outputMax = max_rpm;
}

/*@brief:按键触发后复位三轴并启动阶段一同步动作*/
static void Mission_Start(uint8_t task_id)
{
    selected_task = task_id;    //根据按下的是SW1还是SW2给定1还是2

    //先清零目标位置再使能，防止二次启动用残留目标位置暴冲
    stop_flag = 0;
    motor.motor_position_ref = 0.0f;
    MOTOR_Enable(&motor);

    //起点同时发起：步进上升+舵机旋转+底盘前进
    Stepper_Move(&stepper, STEPPER_DIR_UP, STAGE1_STEPPER_LIFT_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);

    MG996R.target_angle = STAGE1_SERVO_ROTATE_ANGLE;
    MG996R_Enable(&MG996R);

    Chassis_SetMaxSpeed(CHASSIS_EMPTY_SPEED_RPM);
    motor.motor_position_ref += STAGE1_CHASSIS_FORWARD_TURNS;

    current_state = STATE_STAGE1_SYNC_MOVE;
}

/* 状态机对外接口  */

/*@brief:初始化状态为等待SW1，SW2按下启动*/
void App_Task_Init(void)
{
    current_state = STATE_WAIT_START;   //令当前状态为初始等待指令状态
    selected_task = 0;
}

/*@brief:紧急停止函数，Disable三个电机*/
void App_Emergency_Stop(void)
{
    stop_flag = 0;
    stable_count_50ms = 0;  //清零计数值和标志位
    stable_count_begin = 0;
    MOTOR_Disable(&motor);

    MG996R.target_angle = MG996R.current_angle;
    MG996R_Disable(&MG996R);

    Stepper_Disable(&stepper);
    current_state = STATE_WAIT_START;
}

/*@brief:状态切换函数*/
void App_Task_Run()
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

        /*公共前半段：同时前进、旋转、上升*/
        case STATE_STAGE1_SYNC_MOVE:    //等待起点同步的上升、旋转、前进全部到位
            if (Chassis_IsArrived() && Stepper_IsArrived() && MG996R_IsArrive(&MG996R))
            {
                //前进停止，钩子继续旋转钩货
                MG996R.target_angle = STAGE2_SERVO_HOOK_ANGLE;
                current_state = STATE_STAGE2_HOOK_CARGO;
            }
            break;

        case STATE_STAGE2_HOOK_CARGO:   //钩子对准钩住
            if (MG996R_IsArrive(&MG996R))
            {
                //勾中货物后步进上升
                Stepper_Move(&stepper, STEPPER_DIR_UP, STAGE2_STEPPER_LIFT_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);
                current_state = STATE_STAGE2_LIFT_CARGO;
            }
            break;

        case STATE_STAGE2_LIFT_CARGO:   //钩中后步进电机上升
            if (Stepper_IsArrived())
            {
                //切换到下一状态并继续前进到置物区
                Chassis_SetMaxSpeed(CHASSIS_LOADED_SPEED_RPM);
                motor.motor_position_ref += STAGE2_CHASSIS_FORWARD_TURNS;
                current_state = STATE_STAGE2_ADVANCE;
            }
            break;

        case STATE_STAGE2_ADVANCE:  //继续前进到置物区
            if (Chassis_IsArrived())
            {
                //根据之前按下的按键进入任务一或任务二
                if (selected_task == 1)
                {
                    //任务一：一边前进一边旋转到对应位置
                    Chassis_SetMaxSpeed(CHASSIS_LOADED_SPEED_RPM);  //设置最大速度
                    motor.motor_position_ref += TASK1_CHASSIS_FORWARD_TURNS;
                    MG996R.target_angle = TASK1_SERVO_TARGET_ANGLE;
                    current_state = STATE_TASK1_SYNC_MOVE;
                }
                else
                {
                    //任务二：一边旋转一边微降高度和前进
                    MG996R.target_angle = TASK2_SERVO_TARGET_ANGLE; //设置最大速度
                    Stepper_Move(&stepper, STEPPER_DIR_DOWN, TASK2_STEPPER_PREDROP_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);
                    Chassis_SetMaxSpeed(CHASSIS_LOADED_SPEED_RPM);
                    motor.motor_position_ref += TASK2_CHASSIS_FORWARD_TURNS;
                    current_state = STATE_TASK2_SYNC_MOVE;
                }
            }
            break;

        /*任务一分支*/
        case STATE_TASK1_SYNC_MOVE: //一边前进一边旋转（微调）到置物区
            if (Chassis_IsArrived() && MG996R_IsArrive(&MG996R))
            {
                //到达后下降放货
                Stepper_Move(&stepper, STEPPER_DIR_DOWN, TASK1_STEPPER_DROP_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);
                current_state = STATE_TASK1_DROP_CARGO;
            }
            break;

        case STATE_TASK1_DROP_CARGO:    //步进电机下降放置货物
            if (Stepper_IsArrived())
            {
                //旋转对应角度使钩子脱离
                MG996R.target_angle = TASK1_SERVO_UNHOOK_ANGLE;
                current_state = STATE_TASK1_UNHOOK_SERVO;
            }
            break;

        case STATE_TASK1_UNHOOK_SERVO:  //舵机旋转对应角度使钩子脱离
            if (MG996R_IsArrive(&MG996R))
            {
                //上升钩子防止碰到货物
                Stepper_Move(&stepper, STEPPER_DIR_UP, TASK1_STEPPER_CLEAR_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);
                current_state = STATE_TASK1_LIFT_CLEAR;
            }
            break;

        case STATE_TASK1_LIFT_CLEAR:    //步进电机上升钩子防止碰到货物
            if (Stepper_IsArrived())
            {
                //任务一完成，后退返回起点
                Chassis_SetMaxSpeed(CHASSIS_EMPTY_SPEED_RPM);
                motor.motor_position_ref = RETURN_ORIGIN_TURNS;
                current_state = STATE_RETURN_TO_ORIGIN;
            }
            break;

        /*任务二分支*/
        case STATE_TASK2_SYNC_MOVE: //一边前进一边微降高度一边旋转舵机
            if (Chassis_IsArrived() && Stepper_IsArrived() && MG996R_IsArrive(&MG996R))
            {
                //到达对应位置后继续下降放置货物
                Stepper_Move(&stepper, STEPPER_DIR_DOWN, TASK2_STEPPER_DROP_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);
                current_state = STATE_TASK2_DROP_CARGO;
            }
            break;

        case STATE_TASK2_DROP_CARGO:    //步进电机下降放置货物
            if (Stepper_IsArrived())
            {
                //舵机旋转使钩子脱离
                MG996R.target_angle = TASK2_SERVO_UNHOOK_ANGLE;
                current_state = STATE_TASK2_UNHOOK_SERVO;
            }
            break;

        case STATE_TASK2_UNHOOK_SERVO:  //舵机旋转使钩子脱离
            if (MG996R_IsArrive(&MG996R))
            {
                //上升防止碰到货物
                Stepper_Move(&stepper, STEPPER_DIR_UP, TASK2_STEPPER_CLEAR_ANGLE, STEPPER_DEFAULT_SPEED, &Stepper_count_gap);
                current_state = STATE_TASK2_LIFT_CLEAR;
            }
            break;

        case STATE_TASK2_LIFT_CLEAR:    //步进电机使钩子上升防止撞到货物
            if (Stepper_IsArrived())
            {
                //任务二完成，后退返回起点
                Chassis_SetMaxSpeed(CHASSIS_EMPTY_SPEED_RPM);
                motor.motor_position_ref = RETURN_ORIGIN_TURNS;
                current_state = STATE_RETURN_TO_ORIGIN;
            }
            break;

        /*公共收尾：返回起点*/
        case STATE_RETURN_TO_ORIGIN:    //后退返回起点
            if (Chassis_IsArrived())
            {
                //回到起点，触发软刹车减速
                MOTOR_Stop(&motor, &stop_flag);
                current_state = STATE_BRAKE_AND_STOP;
            }
            break;

        case STATE_BRAKE_AND_STOP:  //先减速后刹车
            if (stop_flag == 0 && motor.pid_flag == 0)
            {
                MG996R.target_angle = SERVO_INIT_ANGLE;
                current_state = STATE_WAIT_START;
            }
            break;

        default:
            App_Emergency_Stop();
            break;
    }
}