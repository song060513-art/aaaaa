
#include <stddef.h>
#include <stdint.h>
#include "module/up.h"
#include "bsp/gpio.h"

#ifndef BSP_GPIO_PIN_SET
#define BSP_GPIO_PIN_SET 1
#endif
#ifndef BSP_GPIO_PIN_RESET
#define BSP_GPIO_PIN_RESET 0
#endif

#include "module/cmd.h"

/* 气缸默认状态 */
int8_t UP_Init(UP_t *up) {
  if (up == NULL) {
    return -1; // 参数错误
  }

  up->assemble_mode = UP_assemble_out_mode;
  up->key_mode = UP_off_mode;
  up->rise_mode = UP_fall_mode;

  return 0; // 初始化成功
}

/* 气缸控制电平设置 */
int8_t UP_Control(UP_t *up, UP_CMD_t cmd) {
    if (up == NULL) return -1;

    up->assemble_mode = cmd.assemble_out_mode;
    up->key_mode = cmd.key_out_mode;
    up->rise_mode = cmd.rise_out_mode;

    if(up->assemble_mode == UP_assemble_in_mode)
    {
        BSP_GPIO_WritePin(BSP_GPIO_TUIGAN, BSP_GPIO_PIN_SET); /* 推杆推出 */ 
    }
    else
    {
        BSP_GPIO_WritePin(BSP_GPIO_TUIGAN, BSP_GPIO_PIN_RESET); /* 推杆收回 */
    }

    if(up->key_mode == UP_open_mode)
    {
        BSP_GPIO_WritePin(BSP_GPIO_ZHUA, BSP_GPIO_PIN_SET); /* 抓杆闭合 */
    }
    else
    {
        BSP_GPIO_WritePin(BSP_GPIO_ZHUA, BSP_GPIO_PIN_RESET); /* 抓杆张开 */
    }

    if(up->rise_mode == UP_rise_mode)
    {
        BSP_GPIO_WritePin(BSP_GPIO_TAISHENG, BSP_GPIO_PIN_SET); /* 抬升机构抬升 */
    }
    else
    {
        BSP_GPIO_WritePin(BSP_GPIO_TAISHENG, BSP_GPIO_PIN_RESET); /* 抬升机构下降 */
    }

    return 0;
}
