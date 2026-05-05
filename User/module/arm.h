/* 
该部分具有三个电机，dji3508电机一个，灵足电机一个，达妙4340电机一个 
*/ 

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ----------------------------------------------------------------- */
#include "device/device.h"
#include "component/pid.h"
#include "device/motor.h"
#include "device/motor_dm.h"
#include "device/motor_lz.h"
#include "device/motor_rm.h"
#include "module/cmd.h"

/* Exported constants ------------------------------------------------------- */
#define ARM_OK (0)
#define ARM_ERR (-1)
#define ARM_ERR_NULL (-2)
#define ARM_ERR_MODE (-3)
#define ARM_ERR_TYPE (-4)

/*电机参数*/
typedef struct {
  MOTOR_DM_Param_t motor_4340_param;
  MOTOR_LZ_Param_t motor_lz_param;
  MOTOR_RM_Param_t motor_3508_param;  /* RM M3508电机 */
} Arm_MotorParam_t;

/* PID参数 */
typedef struct {
    KPID_Params_t arm_4340_Angle_param;
    KPID_Params_t arm_4340_Omega_param;
    KPID_Params_t arm_lz_Angle_param;
    KPID_Params_t arm_lz_Omega_param;
    KPID_Params_t arm_3508_Angle_param;
    KPID_Params_t arm_3508_Omega_param;
} Arm_PIDParam_t;

/* 机械臂目标角度参数（单位：rad，可在config中修改） */
typedef struct {
    fp32 lz_target;     /* 灵足电机目标角度 */
    fp32 dm4340_target; /* 达妙4340电机目标角度 */
    fp32 rm3508_target; /* RM 3508电机目标角度 */
} Arm_TargetAngle_t;

typedef struct {

    Arm_MotorParam_t arm_motor_param;
    Arm_PIDParam_t arm_pid_param;
    Arm_TargetAngle_t arm_target_angle[3]; /* 三组目标角度，对应 ARM_POSE_UP/MID/DOWN */
} Arm_Param_t;
/* 输出 */
typedef struct {
  float arm_4340;
  float arm_lz;
  float arm_3508;
} Arm_Out_t;

/* arm */
typedef struct {
  uint32_t last_wakeup;
  float dt;

  struct{
    fp32 arm_4340_setpoint;
    fp32 arm_lz_setpoint;
    fp32 arm_3508_setpoint;
  } setpoint;

  struct {
    fp32 arm_4340_speed;
    fp32 arm_4340_angle;
    fp32 arm_lz_speed;
    fp32 arm_lz_angle;
    fp32 arm_3508_speed;
    fp32 arm_3508_angle;
  } feedback;

  struct {
    KPID_t arm_4340_Angle_pid;
    KPID_t arm_4340_Omega_pid;
    KPID_t arm_lz_Angle_pid;
    KPID_t arm_lz_Omega_pid;
    KPID_t arm_3508_Angle_pid;
    KPID_t arm_3508_Omega_pid;
  } pid;

  Arm_MotorParam_t *motor_param;
  Arm_PIDParam_t *pid_param;
  Arm_Param_t *param;
  Arm_Out_t out;
} Arm_t;






/* Exported macro ----------------------------------------------------------- */



/* 初始化机械臂，注册电机并初始化PID */
int8_t Arm_Init(Arm_t *a, Arm_Param_t *param, float target_freq);

/* 更新电机反馈数据 */
int8_t Arm_Update(Arm_t *a);

/* 计算双环PID输出，setpoint 从 a->setpoint 读取 */
int8_t Arm_Calc(Arm_t *a);

/* 将计算结果发送给电机 */
int8_t Arm_SetOutput(Arm_t *a);

#ifdef __cplusplus
}
#endif

