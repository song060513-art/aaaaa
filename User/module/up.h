#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "bsp/struct_typedef.h"
#include <stdint.h>

typedef enum
{
    UP_assemble_in_mode,  /*气缸推杆控制模式*/
    UP_assemble_out_mode,
} UP_assemble_Mode_t;
typedef enum
{
    UP_open_mode, /*抓杆结构控制*/
    UP_off_mode,
} UP_KEY_Mode_t;
typedef enum
{
    UP_rise_mode, /*抬升机构控制*/
    UP_fall_mode,
} UP_RISE_Mode_t;
typedef struct {
 UP_assemble_Mode_t assemble_mode;
 UP_KEY_Mode_t key_mode;
  UP_RISE_Mode_t rise_mode;

} UP_t;

typedef struct {
     UP_assemble_Mode_t assemble_out_mode;
    UP_KEY_Mode_t key_out_mode;
    UP_RISE_Mode_t rise_out_mode;
} UP_CMD_t;

int8_t UP_Init(UP_t *up);
int8_t UP_Control(UP_t *up, UP_CMD_t cmd);

#ifdef __cplusplus
}
#endif
