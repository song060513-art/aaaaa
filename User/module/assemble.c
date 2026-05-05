/*
取杆机构模块实现

主要功能：
1. 初始化 4310 电机与双环 PID；
2. 更新取杆机构电机反馈；
3. 根据目标角度计算目标力矩；
4. 将输出通过 MIT 模式发送给电机。
*/

/* Includes ----------------------------------------------------------------- */
#include <stdint.h>

#include "bsp/can.h"
#include "bsp/time.h"

#include "component/pid.h"

#include "device/motor.h"

#include "module/assemble.h"


/* Private typedef ---------------------------------------------------------- */

/* Private define ----------------------------------------------------------- */

/* Private macro ------------------------------------------------------------ */

/* Private variables -------------------------------------------------------- */

/* Private function prototypes ---------------------------------------------- */

/* Export function --------------------------------------------------------- */

/*
 * @brief 初始化取杆机构
 * @param a           取杆机构主结构体
 * @param param       取杆机构参数
 * @param target_freq 控制频率
 * @return int8_t     初始化结果
 */
int8_t Assemble_Init(Assemble_t *a, Assemble_param_t *param,float target_freq) {
  if (a == NULL || param == NULL) {
    return ASSEMBLE_ERR; // 参数错误
  }

  a->param = param;

  /* 初始化 CAN */
  BSP_CAN_Init();

  /* 注册取杆机构使用的 4310 电机 */
  
    MOTOR_DM_Register(&a->param->motor_param.assemble_4310_param);
  
  /* 初始化角度环和速度环 PID */
    PID_Init(&a->pid.assemble_4310_Angle_pid, KPID_MODE_CALC_D, 
    target_freq,&a->param->pid_param.assemble_4310_Angle_param);
    PID_Init(&a->pid.assemble_4310_Omega_pid, KPID_MODE_CALC_D,
    target_freq,&a->param->pid_param.assemble_4310_Omega_param);
  
  /* 使能电机输出 */
    MOTOR_DM_Enable(&a->param->motor_param.assemble_4310_param);
  return ASSEMBLE_OK;
}

/*
 * @brief 更新取杆机构电机反馈
 * @param a 取杆机构主结构体
 * @return int8_t 更新结果
 */
int8_t Assemble_Update(Assemble_t *a) {
  if (a == NULL) {
    return ASSEMBLE_ERR; // 参数错误
  }

  /* 更新达妙电机反馈缓存 */
  MOTOR_DM_UpdateAll();

  /* 读取 4310 电机反馈并保存到模块结构体 */
  MOTOR_DM_t *motor_4310_1 = MOTOR_DM_GetMotor(&a->param->motor_param.assemble_4310_param);
  if (motor_4310_1 != NULL) {
    a->feedback.assemble_4310_angle =
        MOTOR_GetRotorAbsAngle(&motor_4310_1->motor);
    a->feedback.assemble_4310_speed = MOTOR_GetRotorSpeed(&motor_4310_1->motor);
  }


  return ASSEMBLE_OK;
}

/*
 * @brief 计算取杆机构输出
 * @param a            取杆机构主结构体
 * @param cmd_assemble 取杆机构命令
 * @return int8_t      计算结果
 *
 * 控制策略：
 * - 放松模式：直接输出 0；
 * - 控制模式：角度环输出目标速度，速度环输出目标力矩。
 */
int8_t Assemble_Calc(Assemble_t *a,Assemble_CMD_t cmd_assemble) 
{
  if (a == NULL) {
    return ASSEMBLE_ERR; // 参数错误
  }

  /* 放松模式下不输出力矩 */
  if (cmd_assemble.mode == Assemble_MODE_RELAX) {
    a->assemble_out.assemble_4310 = 0.0f;
    return ASSEMBLE_OK;
  }

  /* 计算两次控制调用之间的时间间隔 */
  a->dt = (BSP_TIME_Get_us() - a->last_wakeup) / 1000000.0f;
  a->last_wakeup = BSP_TIME_Get_us();

  /* 保存本次目标角度 */
  a->setpoint.assemble_4310_setpoint = cmd_assemble.setpoint.assemble_motor_4310_setpoint;

  /* 角度环输出目标角速度 */
  float angle_output_1 = PID_Calc(&a->pid.assemble_4310_Angle_pid,
                                  a->setpoint.assemble_4310_setpoint,
                                  a->feedback.assemble_4310_angle, 0.0f, a->dt);

  /* 速度环输出最终力矩控制量 */
  a->assemble_out.assemble_4310 =
      PID_Calc(&a->pid.assemble_4310_Omega_pid, angle_output_1,
               a->feedback.assemble_4310_speed, 0.0f, a->dt);



  return ASSEMBLE_OK;
}

/*
 * @brief 发送取杆机构控制输出
 * @param a 取杆机构主结构体
 * @return int8_t 发送结果
 *
 * 当前使用达妙电机 MIT 控制模式，
 * 将双环 PID 输出映射为力矩命令后发送给电机。
 */
int8_t Assemble_SetOutput(Assemble_t *a) {
  MOTOR_MIT_Output_t MOTOR_4310_output_1 = {0};

  /* 输出做比例放大后作为最终力矩命令 */
  MOTOR_4310_output_1.torque = a->assemble_out.assemble_4310 * 5.0f;
  // MOTOR_4310_output_1.kd=0.1f;

  MOTOR_DM_MITCtrl(&a->param->motor_param.assemble_4310_param, &MOTOR_4310_output_1);

  return ASSEMBLE_OK;
}