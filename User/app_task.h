#ifndef APP_TASK_H
#define APP_TASK_H

#include <stdint.h>

//板载按键引脚定义（按下为低电平）
#define KEY_TASK1_PORT                      GPIOB
#define KEY_TASK1_PIN                       GPIO_PIN_8      //SW1：任务一启动按键
#define KEY_TASK2_PORT                      GPIOB
#define KEY_TASK2_PIN                       GPIO_PIN_9      //SW2：任务二启动按键
#define KEY_ESTOP_PORT                      GPIOB
#define KEY_ESTOP_PIN                       GPIO_PIN_14     //SW3：全局急停按键

//基础方向、速度与初始角度参数
#define STEPPER_DIR_UP                      1               //步进电机上升方向（若与实际相反改为0）
#define STEPPER_DIR_DOWN                    0               //步进电机下降方向
#define STEPPER_DEFAULT_SPEED               150.0f          //步进电机常规升降速度（°/s，上限224）
#define STEPPER_SLOW_SPEED                  60.0f           //步进电机缓缓下降速度（°/s，用于任务一）

#define CHASSIS_ALIGN_SPEED_RPM             45.0f           //阶段一缓慢前进对准时的底盘转速（rpm）
#define CHASSIS_FAST_SPEED_RPM              120.0f          //勾住货物后加速前往置物区的底盘转速（rpm）
#define CHASSIS_RETURN_SPEED_RPM            110.0f          //空载后退返回起点的底盘转速（rpm）
#define SERVO_INIT_ANGLE                    1.0f            //舵机初始/放货后复位角度（范围1.0~179.0°）

//阶段一：缓慢前进，同时上升和旋转钩子对准 -> 不停止直接撞上货物勾上
#define STAGE1_STEPPER_LIFT_ANGLE           180.0f          //起点同步上升对准高度（步进相对角度°）
#define STAGE1_SERVO_ALIGN_ANGLE            45.0f           //起点同步旋转对准角度（舵机角度°）
#define STAGE1_HOOK_CARGO_TURNS             4.00f           //从起点缓慢前进直接撞上并勾住货物的总圈数

//任务一分支：保持固定角度缓缓下降 -> 刹车到达 -> 下降放货 -> 钩子回初始角 -> 后退同时步进上升
#define TASK1_ADVANCE_TURNS                 5.50f           //勾住货物后加速前进到任务一置物区的圈数
#define TASK1_SERVO_HOLD_ANGLE              45.0f           //任务一前进过程中钩子保持的固定角度（°）
#define TASK1_STEPPER_TRANSIT_DOWN_ANGLE    90.0f           //任务一前进过程中步进缓缓下降的高度（°）
#define TASK1_STEPPER_PLACE_DOWN_ANGLE      270.0f          //任务一刹车停稳后继续下降放置货物的高度（°）
#define TASK1_STEPPER_RETURN_UP_ANGLE       180.0f          //任务一后退返回时步进电机上升的高度（°）
#define TASK1_RETURN_BACK_TURNS             9.50f           //任务一后退返回起点的总圈数（填正数，代码自动取负反转）

//任务二分支：边前进边旋转到另一边同时下降 -> 刹车到达 -> 下降放货 -> 钩子回初始角 -> 后退同时步进上升
#define TASK2_ADVANCE_TURNS                 7.00f           //勾住货物后加速前进到任务二置物区的圈数
#define TASK2_SERVO_OTHER_ANGLE             135.0f          //任务二前进过程中钩子旋转到另一边的固定角度（°）
#define TASK2_STEPPER_TRANSIT_DOWN_ANGLE    90.0f           //任务二前进过程中步进同时下降的高度（°）
#define TASK2_STEPPER_PLACE_DOWN_ANGLE      270.0f          //任务二刹车停稳后继续下降放置货物的高度（°）
#define TASK2_STEPPER_RETURN_UP_ANGLE       180.0f          //任务二后退返回时步进电机上升的高度（°）
#define TASK2_RETURN_BACK_TURNS             11.00f          //任务二后退返回起点的总圈数（填正数，代码自动取负反转）

//状态机状态枚举
typedef enum
{
STATE_WAIT_START = 0,               //空闲等待按键启动

//公共前半段：对准并直接撞上勾货
STATE_STAGE1_ALIGN_MOVE,            //阶段1a：缓慢前进，同时上升和旋转钩子对准
STATE_STAGE1_HOOK_CARGO,            //阶段1b：对准后不停止，继续前进到达位置直接撞上勾住货物

//任务一分支
STATE_TASK1_FAST_ADVANCE,           //任务1a：加速前进到置物区，同时钩子保持固定角度缓缓下降
STATE_TASK1_BRAKE,                  //任务1b：到达置物区刹车停稳
STATE_TASK1_PLACE_CARGO,            //任务1c：步进电机下降放置货物
STATE_TASK1_RESET_SERVO,            //任务1d：放置后钩子旋转回去初始角度

//任务二分支
STATE_TASK2_FAST_ADVANCE,           //任务2a：加速前进到置物区，同时旋转到另一边并下降
STATE_TASK2_BRAKE,                  //任务2b：到达置物区刹车停稳
STATE_TASK2_PLACE_CARGO,            //任务2c：步进电机下降放置货物
STATE_TASK2_RESET_SERVO,            //任务2d：放置后钩子旋转回去初始角度

//公共收尾：后退返航
STATE_RETURN_TO_ORIGIN,             //收尾a：后退返回起点，同时步进电机上升
STATE_BRAKE_AND_STOP                //收尾b：回到起点刹车停稳结束


} TaskState_t;

extern volatile uint8_t stable_count_50ms;  //判断到达目标区时间是否够50ms
extern volatile uint8_t stable_count_begin; //判断到达目标区开始标志
extern volatile uint8_t stop_flag;          //main.c中定义，用来判断MG513是否正在减速
extern volatile uint8_t Stepper_count_gap;  //main.c中定义，用来控制步进电机电平跳变的时间间隔

void App_Task_Init(void);
void App_Task_Run(void);
void App_Emergency_Stop(void);

#endif