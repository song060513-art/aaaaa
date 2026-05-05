/*
    rc_up Task
    
*/

/* Includes ----------------------------------------------------------------- */
#include "task/user_task.h"
/* USER INCLUDE BEGIN */
#include "module/assemble.h"
#include "module/config.h"
#include "module/cmd.h"
#include "module/up.h"
/* USER INCLUDE END */

/* Private typedef ---------------------------------------------------------- */
/* Private define ----------------------------------------------------------- */
/* Private macro ------------------------------------------------------------ */
/* Private variables -------------------------------------------------------- */
/* USER STRUCT BEGIN */
Assemble_t  assemble;
Assemble_CMD_t receive_cmd_assemble;
UP_t up;
UP_CMD_t receive_cmd_up;

/* USER STRUCT END */

/* Private function --------------------------------------------------------- */
/* USER PRIVATE CODE BEGIN */

/* USER PRIVATE CODE END */
/* Exported functions ------------------------------------------------------- */
void Task_rc_up(void *argument) {
  (void)argument; /* 未使用argument，消除警告 */

  
  /* 计算任务运行到指定频率需要等待的tick数 */
  const uint32_t delay_tick = osKernelGetTickFreq() / RC_UP_FREQ;

  osDelay(RC_UP_INIT_DELAY); /* 延时一段时间再开启任务 */

  uint32_t tick = osKernelGetTickCount(); /* 控制任务运行频率的计时 */
  /* USER CODE INIT BEGIN */
Assemble_Init(&assemble, &Config_GetRobotParam()->assemble, RC_UP_FREQ);
UP_Init(&up);
  /* USER CODE INIT END */
  
  while (1) {
    tick += delay_tick; /* 计算下一个唤醒时刻 */
    /* USER CODE BEGIN */
if (osMessageQueueGet(task_runtime.msgq.assmble.assmble_cmd, &receive_cmd_assemble, NULL, 0) != osOK) {
    receive_cmd_assemble.mode = Assemble_MODE_RELAX;
}
osMessageQueueGet(task_runtime.msgq.up.up_cmd, &receive_cmd_up, NULL, 0);

   Assemble_Update(&assemble);
   if (receive_cmd_assemble.mode == Assemble_MODE_RELAX) {
       assemble.assemble_out.assemble_4310 = 0.0f;
   } else {
       Assemble_Calc(&assemble, receive_cmd_assemble);
   }
   Assemble_SetOutput(&assemble);
   UP_Control(&up, receive_cmd_up);

    /* USER CODE END */
    osDelayUntil(tick); /* 运行结束，等待下一次唤醒 */
  }
  
}