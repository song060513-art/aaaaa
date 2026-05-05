#pragma once

#ifdef __cplusplus
extern "C" {
#endif
/* Includes ----------------------------------------------------------------- */
#include <cmsis_os2.h>
#include "FreeRTOS.h"
#include "task.h"

/* USER INCLUDE BEGIN */

/* USER INCLUDE END */
/* Exported constants ------------------------------------------------------- */
/* 任务运行频率 */
#define ATTI_ESTI_FREQ (500.0)
#define RC_FREQ (500.0)
#define CHASSIS_TASK_FREQ (500.0)
#define CMD_TASK_FREQ (500.0)
#define RC_UP_FREQ (500.0)
#define ARM_FREQ (500.0)
#define TASK7_FREQ (500.0)
#define TASK8_FREQ (500.0)
#define TASK9_FREQ (500.0)

/* 任务初始化延时ms */
#define TASK_INIT_DELAY (100u)
#define ATTI_ESTI_INIT_DELAY (0)
#define RC_INIT_DELAY (0)
#define CHASSIS_TASK_INIT_DELAY (0)
#define CMD_TASK_INIT_DELAY (0)
#define RC_UP_INIT_DELAY (0)
#define ARM_INIT_DELAY (0)
#define TASK7_INIT_DELAY (0)
#define TASK8_INIT_DELAY (0)
#define TASK9_INIT_DELAY (0)

/* Exported defines --------------------------------------------------------- */
/* Exported macro ----------------------------------------------------------- */
/* Exported types ----------------------------------------------------------- */

/* 任务运行时结构体 */
typedef struct {
    /* 各任务，也可以叫做线程 */
    struct {
        osThreadId_t atti_esti;
        osThreadId_t rc;
        osThreadId_t chassis_task;
        osThreadId_t cmd_task;
        osThreadId_t rc_up;
        osThreadId_t arm;
        osThreadId_t Task7;
        osThreadId_t Task8;
        osThreadId_t Task9;
    } thread;

    /* USER MESSAGE BEGIN */
    struct {
        osMessageQueueId_t user_msg; /* 用户自定义任务消息队列 */
            struct {
            osMessageQueueId_t rc; /* 遥控器数据消息队列 */
        } cmd;/**cmd 消息队列 */

        struct{
        osMessageQueueId_t assmble_cmd;
        }assmble; /* assemble 消息队列 */

        struct{
        osMessageQueueId_t up_cmd;
        }up; /* up 消息队列 */

        struct{
        osMessageQueueId_t cmd;
        }chassis; /* chassis 消息队列 */

        struct{
        osMessageQueueId_t arm_cmd;
        }arm; /* arm 消息队列 */
    } msgq;
    /* USER MESSAGE END */

    /* 机器人状态 */
    struct {
        float battery; /* 电池电量百分比 */
        float vbat; /* 电池电压 */
        float cpu_temp; /* CPU温度 */
    } status;

    /* USER CONFIG BEGIN */

    /* USER CONFIG END */

    /* 各任务的stack使用 */
    struct {
        UBaseType_t atti_esti;
        UBaseType_t rc;
        UBaseType_t chassis_task;
        UBaseType_t cmd_task;
        UBaseType_t rc_up;
        UBaseType_t arm;
        UBaseType_t Task7;
        UBaseType_t Task8;
        UBaseType_t Task9;
    } stack_water_mark;

    /* 各任务运行频率 */
    struct {
        float atti_esti;
        float rc;
        float chassis_task;
        float cmd_task;
        float rc_up;
        float arm;
        float Task7;
        float Task8;
        float Task9;
    } freq;

    /* 任务最近运行时间 */
    struct {
        float atti_esti;
        float rc;
        float chassis_task;
        float cmd_task;
        float rc_up;
        float arm;
        float Task7;
        float Task8;
        float Task9;
    } last_up_time;

} Task_Runtime_t;

/* 任务运行时结构体 */
extern Task_Runtime_t task_runtime;

/* 初始化任务句柄 */
extern const osThreadAttr_t attr_init;
extern const osThreadAttr_t attr_atti_esti;
extern const osThreadAttr_t attr_rc;
extern const osThreadAttr_t attr_chassis_task;
extern const osThreadAttr_t attr_cmd_task;
extern const osThreadAttr_t attr_rc_up;
extern const osThreadAttr_t attr_arm;
extern const osThreadAttr_t attr_Task7;
extern const osThreadAttr_t attr_Task8;
extern const osThreadAttr_t attr_Task9;

/* 任务函数声明 */
void Task_Init(void *argument);
void Task_atti_esti(void *argument);
void Task_rc(void *argument);
void Task_chassis_task(void *argument);
void Task_cmd_task(void *argument);
void Task_rc_up(void *argument);
void Task_arm(void *argument);
void Task_Task7(void *argument);
void Task_Task8(void *argument);
void Task_Task9(void *argument);

#ifdef __cplusplus
}
#endif