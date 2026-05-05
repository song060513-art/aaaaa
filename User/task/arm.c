/*
    arm Task
    取矿任务
*/

/* Includes ----------------------------------------------------------------- */
#include "task/user_task.h"
/* USER INCLUDE BEGIN */
#include "module/arm.h"
#include "module/config.h"
/* USER INCLUDE END */

/* Private typedef ---------------------------------------------------------- */
/* Private define ----------------------------------------------------------- */
/* Private macro ------------------------------------------------------------ */
/* Private variables -------------------------------------------------------- */
/* USER STRUCT BEGIN */
Arm_t arm;
Arm_CMD_t receive_cmd_arm;
/* USER STRUCT END */

/* Private function --------------------------------------------------------- */
/* USER PRIVATE CODE BEGIN */

/* USER PRIVATE CODE END */
/* Exported functions ------------------------------------------------------- */
void Task_arm(void *argument) {
  (void)argument; /* 未使用argument，消除警告 */

  
  /* 计算任务运行到指定频率需要等待的tick数 */
  const uint32_t delay_tick = osKernelGetTickFreq() / ARM_FREQ;

  osDelay(ARM_INIT_DELAY); /* 延时一段时间再开启任务 */

  uint32_t tick = osKernelGetTickCount(); /* 控制任务运行频率的计时 */
  /* USER CODE INIT BEGIN */
  Arm_Init(&arm, &Config_GetRobotParam()->arm, ARM_FREQ);
  /* USER CODE INIT END */
  
  while (1) {
    tick += delay_tick; /* 计算下一个唤醒时刻 */
    /* USER CODE BEGIN */
    if (osMessageQueueGet(task_runtime.msgq.arm.arm_cmd, &receive_cmd_arm, NULL, 0) == osOK) {
        const Arm_TargetAngle_t *t = &arm.param->arm_target_angle[receive_cmd_arm.pose];
        arm.setpoint.arm_lz_setpoint    = t->lz_target;
        arm.setpoint.arm_4340_setpoint  = t->dm4340_target;
        arm.setpoint.arm_3508_setpoint  = t->rm3508_target;
    }
    Arm_Update(&arm);
    Arm_Calc(&arm);
    // Arm_SetOutput(&arm);
    /* USER CODE END */
    osDelayUntil(tick); /* 运行结束，等待下一次唤醒 */
  }
  
}