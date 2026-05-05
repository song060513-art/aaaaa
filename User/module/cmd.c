/*
该文件用于对各类控制命令进行中转与整理。

主要功能：
1. 解析不同型号遥控器的摇杆通道；
2. 在失控时恢复系统到安全模式；
3. 根据拨杆/按键状态生成底盘、取杆机构、上层机构和机械臂指令。
*/

/* Includes ----------------------------------------------------------------- */
#include "cmd.h"
#include "string.h"
#include "device/device.h"


/* Private function  -------------------------------------------------------- */
/* Export function --------------------------------------------------------- */

/**
 * @brief 初始化命令结构体
 * @param cmd   底盘命令
 * @param g_cmd 取杆机构命令
 */
void CMD_Init(Chassis_CMD_t *cmd, Assemble_CMD_t *g_cmd)
{

    /* 上电默认未通过安全确认，底盘和机构均保持安全状态 */
    cmd->cmd_power_on_safe = 0;
    cmd->mode = STOP;
    g_cmd->mode = Assemble_MODE_RELAX;
}

/**
 * @brief 将遥控器摇杆原始值映射到底盘控制量
 * @param rc    遥控器数据
 * @param c_cmd 底盘命令
 * @param a_cmd 取杆机构命令，当前函数中未使用
 * @param u_cmd 上层机构命令，当前函数中未使用
 */
static void CMD_remote(const CMD_RC_t *rc, Chassis_CMD_t *c_cmd, Assemble_CMD_t *a_cmd, UP_CMD_t *u_cmd)
{

    (void)a_cmd;
    (void)u_cmd;

    if (rc->rc_type == RC_DR16)
    {

        /* DR16：右杆控制平移，左杆横轴控制旋转 */
        c_cmd->Vx = rc->DJ.ch_r_x;
        c_cmd->Vy = rc->DJ.ch_r_y;
        c_cmd->Vw = rc->DJ.ch_l_x;
        /* c_cmd->throttle = rc->DJ.ch_l_x; */
       
    }
    if (rc->rc_type == RC_ET16s)
    {

        /* ET16s：左杆控制平移，右杆横轴控制旋转 */
        c_cmd->Vx = rc->ET16s.ch_l_y;
        c_cmd->Vy = rc->ET16s.ch_l_x;
        c_cmd->Vw = rc->ET16s.ch_r_x;

        /* 额外保存左摇杆原始值，供其他模块复用 */
        c_cmd->x_l = rc->ET16s.ch_l_x;
        c_cmd->y_l = rc->ET16s.ch_l_y;

  
    }
}

/**
 * @brief 遥控器失控时恢复机器人到安全状态
 *
 * @param cmd   底盘命令
 * @param a_cmd 取杆机构命令
 * @param u_cmd 上层机构命令
 */
static void CMD_RcLostLogic(Chassis_CMD_t *cmd,Assemble_CMD_t *a_cmd,UP_CMD_t *u_cmd)
{
    /* 失控时底盘停止，取杆机构松弛，并将上层机构恢复到安全输出模式 */
    cmd->mode = STOP;
    a_cmd->mode = Assemble_MODE_RELAX;
    u_cmd->assemble_out_mode = UP_assemble_out_mode;

}

/**
 * @brief 解析遥控器基础状态
 * @param rc    遥控器数据
 * @param c_cmd 底盘命令
 * @param a_cmd 取杆机构命令
 * @param u_cmd 上层机构命令
 *
 * 本函数主要负责：
 * - 检查失控状态；
 * - 将摇杆通道值映射到底盘控制量。
 */
void CMD_ParseRc( CMD_RC_t *rc,Chassis_CMD_t *c_cmd, Assemble_CMD_t *a_cmd, UP_CMD_t *u_cmd)
{

    switch (rc->rc_type)
    {
    case RC_DR16:
        /* DR16 任一拨杆异常，判定为失控并恢复默认状态 */
        if ((rc->DJ.sw_l == CMD_SW_ERR) || (rc->DJ.sw_r == CMD_SW_ERR))
        {
            CMD_RcLostLogic(c_cmd,a_cmd,u_cmd);
            c_cmd->cmd_power_on_safe = 0;
        }
        else
        {
            CMD_remote(rc, c_cmd, a_cmd, u_cmd);
        }
        break;
    case RC_LD:
    case RC_ET16s:
        /* 当前未在此处处理，保留给其他逻辑扩展 */
        
        break;

    case Control_loss:
        /* 上层明确标记失控，直接执行安全恢复 */
        CMD_RcLostLogic(c_cmd,a_cmd,u_cmd);
        break;
    }
}

/**
 * @brief 根据遥控器按键设置机器人控制模式和目标值
 * @param c_cmd   底盘命令
 * @param rc      遥控器数据
 * @param a_cmd   取杆机构命令
 * @param u_cmd   上层机构命令
 * @param arm_cmd 机械臂命令
 * @return int8_t 0 表示处理完成
 */
int8_t CMD_CtrlSet(Chassis_CMD_t *c_cmd, const CMD_RC_t *rc, Assemble_CMD_t *a_cmd, UP_CMD_t *u_cmd, Arm_CMD_t *arm_cmd)
{

    /* 大疆 DR16：当前未定义独立按键模式逻辑 */
    if (rc->rc_type == RC_DR16)
    {


    }
    /* 天地飞 ET16s：使用拨杆/按键设置各模块目标状态 */
    else if (rc->rc_type == RC_ET16s)
    {

        /* key_E 控制底盘模式 */
        switch(rc->ET16s.key_E)
        {
            case CMD_SW_UP:
            c_cmd->mode = STOP;
             break;
            
            case CMD_SW_MID:
            c_cmd->mode = RC;
             break;
            
            case CMD_SW_DOWN:
            c_cmd->mode = RC;
             break;
           
            default:
            break;
        }

        /* key_A 控制取杆机构模式与目标角度 */
        switch(rc->ET16s.key_A)
        {
            case CMD_SW_UP:
            //a_cmd->mode = Assemble_MODE_RELAX;
            a_cmd->setpoint.assemble_motor_4310_setpoint = 2.83110094f;
             break;
           
            case CMD_SW_MID:
            a_cmd->mode = Assemble_MODE_CONTRAL;
            a_cmd->setpoint.assemble_motor_4310_setpoint = 1.60f;/*1.55*/
             break;
            
            case CMD_SW_DOWN:
            a_cmd->mode = Assemble_MODE_CONTRAL;
            a_cmd->setpoint.assemble_motor_4310_setpoint = 1.55f;/*1.60*/
             break;
            
            default:
            break;
        }

        /* key_D 控制上层机构伸缩状态与夹爪/输出状态 */
        switch(rc->ET16s.key_D)
        {
            case CMD_SW_UP:
            u_cmd->assemble_out_mode = UP_assemble_in_mode;
            u_cmd->key_out_mode = UP_off_mode;
             break;

            case CMD_SW_MID:
            u_cmd->assemble_out_mode = UP_assemble_out_mode;
            u_cmd->key_out_mode = UP_open_mode;
             break;

            case CMD_SW_DOWN:
            u_cmd->assemble_out_mode = UP_assemble_out_mode;
            u_cmd->key_out_mode = UP_off_mode;
             break;

            default:
            break;
        }

        /* key_B 控制机械臂姿态组 */
        switch(rc->ET16s.key_B)
        {
            case CMD_SW_UP:
            arm_cmd->pose = ARM_POSE_UP;
             break;
            case CMD_SW_MID:
            arm_cmd->pose = ARM_POSE_MID;
             break;
            case CMD_SW_DOWN:
            arm_cmd->pose = ARM_POSE_DOWN;
             break;
            default:
            break;
        }

    }
    
  return 0;
}