#include "task/user_task.h"

Task_Runtime_t task_runtime;

const osThreadAttr_t attr_init = {
    .name = "Task_Init",
    .priority = osPriorityRealtime,
    .stack_size = 256 * 4,
};

/* User_task */
const osThreadAttr_t attr_atti_esti = {
    .name = "atti_esti",
    .priority = osPriorityNormal,
    .stack_size = 256 * 4,
};
const osThreadAttr_t attr_rc = {
    .name = "rc",
    .priority = osPriorityNormal,
    .stack_size = 256 * 4,
};
const osThreadAttr_t attr_chassis_task = {
    .name = "chassis_task",
    .priority = osPriorityNormal,
    .stack_size = 256 * 4,
};
const osThreadAttr_t attr_cmd_task = {
    .name = "cmd_task",
    .priority = osPriorityNormal,
    .stack_size = 256 * 4,
};
const osThreadAttr_t attr_rc_up = {
    .name = "rc_up",
    .priority = osPriorityNormal,
    .stack_size = 256 * 4,
};
const osThreadAttr_t attr_arm = {
    .name = "arm",
    .priority = osPriorityNormal,
    .stack_size = 256 * 4,
};
const osThreadAttr_t attr_Task7 = {
    .name = "Task7",
    .priority = osPriorityNormal,
    .stack_size = 256 * 4,
};
const osThreadAttr_t attr_Task8 = {
    .name = "Task8",
    .priority = osPriorityNormal,
    .stack_size = 256 * 4,
};
const osThreadAttr_t attr_Task9 = {
    .name = "Task9",
    .priority = osPriorityNormal,
    .stack_size = 256 * 4,
};