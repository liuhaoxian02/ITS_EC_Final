#ifndef APP_TASK_H
#define APP_TASK_H

#include <stdint.h>

//板载按键引脚定义（按下为低电平）
#define KEY_TASK1_PORT                  GPIOB
#define KEY_TASK1_PIN                   GPIO_PIN_8      // SW1：任务一启动按键
#define KEY_TASK2_PORT                  GPIOB
#define KEY_TASK2_PIN                   GPIO_PIN_9      // SW2：任务二启动按键
#define KEY_ESTOP_PORT                  GPIOB
#define KEY_ESTOP_PIN                   GPIO_PIN_14     // SW3：全局急停按键

//初始参数
#define STEPPER_DIR_UP                  1               // 步进电机上升方向（若与实际相反改为 0）
#define STEPPER_DIR_DOWN                0               // 步进电机下降方向
#define STEPPER_DEFAULT_SPEED           150.0f          // 步进电机升降速度（°/s，上限 224）

#define CHASSIS_EMPTY_SPEED_RPM         110.0f          // 空载时底盘MG513最高转速（rpm）
#define CHASSIS_LOADED_SPEED_RPM        60.0f           // 带货时MG996R最高转速（rpm，防甩货）
#define SERVO_INIT_ANGLE                1.0f            // 舵机初始/结束复位角度（范围 1.0~179.0°）

//阶段一：同时上升、旋转、前进
#define STAGE1_STEPPER_LIFT_ANGLE       180.0f          // 起点同步上升高度（步进相对角度 °）
#define STAGE1_SERVO_ROTATE_ANGLE       45.0f           // 起点同步旋转角度（舵机角度 °）
#define STAGE1_CHASSIS_FORWARD_TURNS    3.50f           // 起点同步前进距离（轮子圈数）

//阶段二：停车钩货-起吊-继续前进
#define STAGE2_SERVO_HOOK_ANGLE         90.0f           // 停车后钩子继续旋转钩货的角度（°）
#define STAGE2_STEPPER_LIFT_ANGLE       360.0f          // 勾中货物后步进上升高度（相对角度 °）
#define STAGE2_CHASSIS_FORWARD_TURNS    2.50f           // 勾起后继续前进的距离（圈数）

//任务一分支
#define TASK1_CHASSIS_FORWARD_TURNS     3.50f           // 任务一边旋转边前进的距离（圈数）
#define TASK1_SERVO_TARGET_ANGLE        120.0f          // 任务一边前进边旋转的目标角度（°）
#define TASK1_STEPPER_DROP_ANGLE        360.0f          // 到达后下降放货的高度（步进相对角度 °）
#define TASK1_SERVO_UNHOOK_ANGLE        45.0f           // 下降后旋转使钩子脱离的角度（°）
#define TASK1_STEPPER_CLEAR_ANGLE       200.0f          // 脱离后上升钩子防碰的高度（步进相对角度 °）

//任务二分支
#define TASK2_CHASSIS_FORWARD_TURNS     5.00f           // 任务二边旋转微降边前进的距离（圈数）
#define TASK2_SERVO_TARGET_ANGLE        135.0f          // 任务二边前进边旋转的目标角度（°）
#define TASK2_STEPPER_PREDROP_ANGLE     90.0f           // 任务二边前进边微降的一点点高度（步进相对角度 °）
#define TASK2_STEPPER_DROP_ANGLE        270.0f          // 到达后继续下降放置货物的高度（步进相对角度 °）
#define TASK2_SERVO_UNHOOK_ANGLE        45.0f           // 放置后旋转使钩子脱离的角度（°）
#define TASK2_STEPPER_CLEAR_ANGLE       200.0f          // 脱离后上升钩子防碰的高度（步进相对角度 °）

//收尾返航参数
#define RETURN_ORIGIN_TURNS             0.0f            // 后退返回起点的目标绝对圈数

//状态机状态
typedef enum
{
    STATE_WAIT_START = 0,           // 空闲等待按键启动

    // 公共前半段
    STATE_STAGE1_SYNC_MOVE,         // 阶段1 ：同时上升 + 旋转 + 前进
    STATE_STAGE2_HOOK_CARGO,        // 阶段2a：前进停止，钩子继续旋转钩货
    STATE_STAGE2_LIFT_CARGO,        // 阶段2b：勾中后上升
    STATE_STAGE2_ADVANCE,           // 阶段2c：继续前进至置物区

    // 任务一分支
    STATE_TASK1_SYNC_MOVE,          // 任务1a：一边前进一边旋转到对应位置
    STATE_TASK1_DROP_CARGO,         // 任务1b：到达后下降
    STATE_TASK1_UNHOOK_SERVO,       // 任务1c：旋转对应角度使钩子脱离
    STATE_TASK1_LIFT_CLEAR,         // 任务1d：上升钩子防止碰到

    // 任务二分支
    STATE_TASK2_SYNC_MOVE,          // 任务2a：一边旋转一边微降高度和前进
    STATE_TASK2_DROP_CARGO,         // 任务2b：到达后继续下降放置货物
    STATE_TASK2_UNHOOK_SERVO,       // 任务2c：旋转脱离
    STATE_TASK2_LIFT_CLEAR,         // 任务2d：上升防止碰到

    // 公共收尾
    STATE_RETURN_TO_ORIGIN,         // 后退返回起点
    STATE_BRAKE_AND_STOP            // 软刹车停稳结束
} TaskState_t;

extern volatile uint8_t stable_count_50ms;  //判断到达取货区时间是否够50ms
extern volatile uint8_t stable_count_begin;  //判断到达取货区开始标志
extern volatile uint8_t stop_flag;  //main.c中定义，用来判断MG513是否正在减速
extern volatile uint8_t Stepper_count_gap;  //main.c中定义，用来控制步进电机电平跳变的时间间隔（控制上升下降速度）

void App_Task_Init(void);
void App_Task_Run(void);
void App_Emergency_Stop(void);

#endif