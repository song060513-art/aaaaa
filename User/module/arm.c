/*
用于R1机器人拿取KFS机构代码
*/
/* Includes ----------------------------------------------------------------- */
#include "arm.h"
#include "bsp/can.h"
#include "bsp/time.h"
#include "component/pid.h"
#include "device/motor.h"

/* Exported functions ------------------------------------------------------- */

/* 初始化 */
int8_t Arm_Init(Arm_t *a, Arm_Param_t *param, float target_freq) {
    if (a == NULL || param == NULL) return ARM_ERR_NULL;

    a->param      = param;
    a->motor_param = &param->arm_motor_param;
    a->pid_param   = &param->arm_pid_param;

    BSP_CAN_Init();

    /* 注册灵足电机 (ID=125) */
    MOTOR_LZ_Init();
    MOTOR_LZ_Register(&a->motor_param->motor_lz_param);
    MOTOR_LZ_Enable(&a->motor_param->motor_lz_param);

    /* 注册达妙4340电机 */
    MOTOR_DM_Register(&a->motor_param->motor_4340_param);
    MOTOR_DM_Enable(&a->motor_param->motor_4340_param);

    /* 注册RM M3508电机 */
    MOTOR_RM_Register(&a->motor_param->motor_3508_param);

    /* 初始化灵足电机 PID */
    PID_Init(&a->pid.arm_lz_Angle_pid, KPID_MODE_CALC_D,
             target_freq, &a->pid_param->arm_lz_Angle_param);
    PID_Init(&a->pid.arm_lz_Omega_pid, KPID_MODE_CALC_D,
             target_freq, &a->pid_param->arm_lz_Omega_param);

    /* 初始化4340电机 PID */
    PID_Init(&a->pid.arm_4340_Angle_pid, KPID_MODE_CALC_D,
             target_freq, &a->pid_param->arm_4340_Angle_param);
    PID_Init(&a->pid.arm_4340_Omega_pid, KPID_MODE_CALC_D,
             target_freq, &a->pid_param->arm_4340_Omega_param);

    /* 初始化3508电机 PID */
    PID_Init(&a->pid.arm_3508_Angle_pid, KPID_MODE_CALC_D,
             target_freq, &a->pid_param->arm_3508_Angle_param);
    PID_Init(&a->pid.arm_3508_Omega_pid, KPID_MODE_CALC_D,
             target_freq, &a->pid_param->arm_3508_Omega_param);

    a->last_wakeup = BSP_TIME_Get_us();
    return ARM_OK;
}

/* 更新电机反馈 */
int8_t Arm_Update(Arm_t *a) {
    if (a == NULL) return ARM_ERR_NULL;

    /* 更新灵足电机反馈 */
    MOTOR_LZ_UpdateAll();
    MOTOR_LZ_t *motor_lz = MOTOR_LZ_GetMotor(&a->motor_param->motor_lz_param);
    if (motor_lz != NULL) {
        a->feedback.arm_lz_angle = MOTOR_GetRotorAbsAngle(&motor_lz->motor);
        a->feedback.arm_lz_speed = MOTOR_GetRotorSpeed(&motor_lz->motor);
    }

    /* 更新达妙4340电机反馈 */
    MOTOR_DM_UpdateAll();
    MOTOR_DM_t *motor_4340 = MOTOR_DM_GetMotor(&a->motor_param->motor_4340_param);
    if (motor_4340 != NULL) {
        a->feedback.arm_4340_angle = MOTOR_GetRotorAbsAngle(&motor_4340->motor);
        a->feedback.arm_4340_speed = MOTOR_GetRotorSpeed(&motor_4340->motor);
    }

    /* 更新RM 3508电机反馈 */
    MOTOR_RM_UpdateAll();
    MOTOR_RM_t *motor_3508 = MOTOR_RM_GetMotor(&a->motor_param->motor_3508_param);
    if (motor_3508 != NULL) {
        a->feedback.arm_3508_angle = MOTOR_GetRotorAbsAngle(&motor_3508->motor);
        a->feedback.arm_3508_speed = MOTOR_GetRotorSpeed(&motor_3508->motor);
    }

    return ARM_OK;
}

/* 计算输出 */
int8_t Arm_Calc(Arm_t *a) {
    if (a == NULL) return ARM_ERR_NULL;

    a->dt = (BSP_TIME_Get_us() - a->last_wakeup) / 1000000.0f;
    a->last_wakeup = BSP_TIME_Get_us();

    /* 灵足电机双环PID */
    float lz_angle_out = PID_Calc(&a->pid.arm_lz_Angle_pid,
                                  a->setpoint.arm_lz_setpoint,
                                  a->feedback.arm_lz_angle, 0.0f, a->dt);
    a->out.arm_lz = PID_Calc(&a->pid.arm_lz_Omega_pid,
                             lz_angle_out,
                             a->feedback.arm_lz_speed, 0.0f, a->dt);

    /* 4340电机双环PID */
    float dm_angle_out = PID_Calc(&a->pid.arm_4340_Angle_pid,
                                  a->setpoint.arm_4340_setpoint,
                                  a->feedback.arm_4340_angle, 0.0f, a->dt);
    a->out.arm_4340 = PID_Calc(&a->pid.arm_4340_Omega_pid,
                               dm_angle_out,
                               a->feedback.arm_4340_speed, 0.0f, a->dt);

    /* 3508电机双环PID */
    float rm_angle_out = PID_Calc(&a->pid.arm_3508_Angle_pid,
                                  a->setpoint.arm_3508_setpoint,
                                  a->feedback.arm_3508_angle, 0.0f, a->dt);
    a->out.arm_3508 = PID_Calc(&a->pid.arm_3508_Omega_pid,
                               rm_angle_out,
                               a->feedback.arm_3508_speed, 0.0f, a->dt);

    return ARM_OK;
}

/* 设置输出 */
int8_t Arm_SetOutput(Arm_t *a) {
    if (a == NULL) return ARM_ERR_NULL;

    /* 灵足电机：运控模式，发送目标角度+速度+kp/kd */
    MOTOR_LZ_MotionParam_t lz_motion = {0};
    // lz_motion.target_angle    = a->setpoint.arm_lz_setpoint;
    // lz_motion.target_velocity = a->out.arm_lz;
    // lz_motion.kp              = a->pid_param->arm_lz_Angle_param.k;
    // lz_motion.kd              = a->pid_param->arm_lz_Omega_param.k;
    // lz_motion.torque          = 0.0f;
    lz_motion.target_angle    = 0.0f;
    lz_motion.target_velocity = 0.0f;
    lz_motion.kp              = 0.0f;
    lz_motion.kd              = 0.0f;
    lz_motion.torque          = 0.0f;
    MOTOR_LZ_MotionControl(&a->motor_param->motor_lz_param, &lz_motion);

    /* 4340电机：MIT模式，速度环输出作为力矩 */
    MOTOR_MIT_Output_t dm_output = {0};
    dm_output.torque = a->out.arm_4340*0.0f;
    MOTOR_DM_MITCtrl(&a->motor_param->motor_4340_param, &dm_output);

    /* 3508电机：设置归一化电流输出[-1,1]，再发送CAN帧 */
    MOTOR_RM_SetOutput(&a->motor_param->motor_3508_param, 0.0f);
    MOTOR_RM_Ctrl(&a->motor_param->motor_3508_param);

    return ARM_OK;
}
