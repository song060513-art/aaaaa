/*
取杆机构模块

负责单个达妙 4310 电机驱动的取杆机构控制，
包括参数管理、反馈更新、双环 PID 计算以及输出下发。
*/
#pragma once


#ifdef __cplusplus
extern "C" {
#endif

/* Includes ----------------------------------------------------------------- */
#include "bsp/struct_typedef.h"
#include "component/pid.h"
#include "device/device.h"
#include "device/motor_dm.h"
#include "module/cmd.h"

/* Exported constants ------------------------------------------------------- */
/* 模块状态码 */
#define ASSEMBLE_OK (0)
#define ASSEMBLE_ERR (-1)
#define ASSEMBLE_ERR_NULL (-2)
#define ASSEMBLE_ERR_MODE (-3)
#define ASSEMBLE_ERR_TYPE (-4) 

/* Exported macro ----------------------------------------------------------- */

/*
 * @brief 取杆机构固定参数
 *
 * 包含：
 * - 电机注册参数
 * - 角度环和速度环 PID 参数
 */
typedef struct {
  struct
  {
     MOTOR_DM_Param_t assemble_4310_param;
  }motor_param;
  
  struct{
  KPID_Params_t assemble_4310_Angle_param;
  KPID_Params_t assemble_4310_Omega_param;
  }pid_param;

} Assemble_param_t;

/*
 * @brief 取杆机构输出量
 */
typedef struct {
  float assemble_4310;
} Assemble_out_t;

/*
 * @brief 取杆机构主控制结构体
 */
typedef struct {
  uint32_t last_wakeup;
  float dt;

struct{
 fp32 assemble_4310_setpoint;
}setpoint;

  struct {
    fp32 assemble_4310_speed;
    fp32 assemble_4310_angle;
  } feedback;

  struct {
    KPID_t assemble_4310_Angle_pid;
    KPID_t assemble_4310_Omega_pid;
  } pid;

  Assemble_param_t *param;
  Assemble_out_t assemble_out;
} Assemble_t;


/* 初始化取杆机构模块 */
int8_t Assemble_Init(Assemble_t *a, Assemble_param_t *param,
                     float target_freq);

/* 更新取杆机构电机反馈 */
int8_t Assemble_Update(Assemble_t *a);

/* 根据命令计算取杆机构输出 */
int8_t Assemble_Calc(Assemble_t *a,Assemble_CMD_t cmd_assemble);

/* 将控制输出发送给电机 */
int8_t Assemble_SetOutput(Assemble_t *a);

#ifdef __cplusplus
}
#endif
