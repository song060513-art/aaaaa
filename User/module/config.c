#include "config.h"
#include "device/motor_lz.h"
#include "string.h"
#include <stdbool.h>

/* DEBUG模式下config为可写变量，方便调试时在线修改参数；
   正式版本下为const，存储在Flash中 */
#define DEBUG

#define CONFIG_BASE_ADDRESS (ADDR_FLASH_SECTOR_11)

#ifdef DEBUG
Config_Param_t config = {
#else
static const Config_Param_t config = {
#endif


/* ===================== 取杆机构参数 ===================== */
.assemble={

    /* --- 电机参数 --- */
    .motor_param={

        .assemble_4310_param={
            .can       = BSP_CAN_2,        /* CAN2总线 */
            .can_id    = 0x3,              /* 电机CAN ID */
            .master_id = 0x13,             /* 主机CAN ID */
            .module    = MOTOR_DM_J4310,   /* 达妙J4310电机 */
            .reverse   = false,            /* 不反向 */
        },

    },

    /* --- PID参数 --- */
    .pid_param={

        /* 4310角度环PID：输出为目标角速度(rad/s) */
        .assemble_4310_Angle_param={
            .k           = 5.0f,   /* 总增益 */
            .p           = 2.0f,   /* 比例系数 */
            .i           = 0.0f,   /* 积分系数 */
            .d           = 0.0f,   /* 微分系数 */
            .i_limit     = 1.0f,   /* 积分限幅 */
            .out_limit   = 10.0f,  /* 输出限幅（rad/s） */
            .d_cutoff_freq = 30.0f,/* 微分截止频率（Hz） */
            .range       = M_2PI,  /* 环形PID，范围2π */
        },

        /* 4310速度环PID：输出为归一化力矩 */
        .assemble_4310_Omega_param={
            .k           = 0.6f,   /* 总增益 */
            .p           = 0.55f,  /* 比例系数 */
            .i           = 0.85f,  /* 积分系数 */
            .d           = 0.0f,   /* 微分系数 */
            .i_limit     = 1.0f,   /* 积分限幅 */
            .out_limit   = 1.0f,   /* 输出限幅（归一化） */
            .d_cutoff_freq = 30.0f,/* 微分截止频率（Hz） */
            .range       = -1.0f,  /* 非环形PID */
        },

    },

},/*assemble_end*/


/* ===================== 机械臂电机参数 ===================== */
.arm={

    .arm_motor_param={

    /* 达妙J4340电机参数 */
    .motor_4340_param={
        .can       = BSP_CAN_2,        /* CAN总线，按实际接线修改 */
        .can_id    = 0x01,             /* 电机CAN ID，按实际拨码修改 */
        .master_id = 0x10,             /* 主机CAN ID */
        .module    = MOTOR_DM_J4340,   /* 达妙J4340电机 */
        .reverse   = false,            /* 是否反向 */
    },

    /* 灵足电机参数，CAN ID = 125 */
    .motor_lz_param={
        .can      = BSP_CAN_2,            /* 使用的CAN总线，按实际接线修改 */
        .motor_id = 125,                  /* 灵足电机CAN ID */
        .host_id  = 0xff,                 /* 主机CAN ID，按实际修改 */
        .module   = MOTOR_LZ_RSO3,        /* 电机型号 */
        .reverse  = false,                /* 是否反向 */
        .mode     = MOTOR_LZ_MODE_MOTION, /* 运控模式 */
    },

    /* RM M3508电机参数 */
    .motor_3508_param={
        .can     = BSP_CAN_2,      /* CAN总线，按实际接线修改 */
        .id      = 0x201,          /* 电机CAN ID，拨码为1对应0x201 */
        .module  = MOTOR_M3508,    /* M3508电机 */
        .reverse = false,          /* 是否反向 */
        .gear    = true,          /* 不使用多圈模式 */
    },

    },/*arm_motor_end*/

/* ===================== 机械臂PID参数 ===================== */

    .arm_pid_param={


    /* 4340电机角度环PID：输出为目标角速度(rad/s) */
    .arm_4340_Angle_param={
        .k           = 5.0f,   /* 总增益 */
        .p           = 2.0f,   /* 比例系数 */
        .i           = 0.0f,   /* 积分系数 */
        .d           = 0.0f,   /* 微分系数 */
        .i_limit     = 1.0f,   /* 积分限幅 */
        .out_limit   = 10.0f,  /* 输出限幅（rad/s） */
        .d_cutoff_freq = 30.0f,/* 微分截止频率（Hz） */
        .range       = M_2PI,  /* 环形PID，范围2π */
    },

    /* 4340电机速度环PID：输出为归一化力矩 */
    .arm_4340_Omega_param={
        .k           = 0.5f,   /* 总增益 */
        .p           = 0.5f,  /* 比例系数 */
        .i           = 0.0f,  /* 积分系数 */
        .d           = 0.0f,   /* 微分系数 */
        .i_limit     = 1.0f,   /* 积分限幅 */
        .out_limit   = 1.0f,   /* 输出限幅（归一化） */
        .d_cutoff_freq = 30.0f,/* 微分截止频率（Hz） */
        .range       = -1.0f,  /* 非环形PID */
    },

    /* 灵足电机角度环PID：输出为目标角速度(rad/s) */
    .arm_lz_Angle_param={
        .k           = 5.0f,   /* 总增益 */
        .p           = 1.0f,   /* 比例系数 */
        .i           = 0.0f,   /* 积分系数 */
        .d           = 0.0f,   /* 微分系数 */
        .i_limit     = 1.0f,   /* 积分限幅 */
        .out_limit   = 20.0f,  /* 输出限幅（rad/s），作为速度环设定值 */
        .d_cutoff_freq = 30.0f,/* 微分截止频率（Hz） */
        .range       = M_2PI,  /* 环形PID，范围2π */
    },

    /* 灵足电机速度环PID：输出为归一化力矩 */
    .arm_lz_Omega_param={
        .k           = 0.5f,   /* 总增益 */
        .p           = 0.5f,   /* 比例系数 */
        .i           = 0.5f,   /* 积分系数 */
        .d           = 0.0f,   /* 微分系数 */
        .i_limit     = 1.0f,   /* 积分限幅 */
        .out_limit   = 1.0f,   /* 输出限幅（归一化力矩） */
        .d_cutoff_freq = 30.0f,/* 微分截止频率（Hz） */
        .range       = -1.0f,  /* 非环形PID */
    },

    /* 3508电机角度环PID：输出为目标转速(rad/s) */
    .arm_3508_Angle_param={
        .k           = 5.0f,   /* 总增益 */
        .p           = 1.0f,   /* 比例系数 */
        .i           = 0.0f,   /* 积分系数 */
        .d           = 0.0f,   /* 微分系数 */
        .i_limit     = 1.0f,   /* 积分限幅 */
        .out_limit   = 30.0f,  /* 输出限幅（rad/s），作为速度环设定值 */
        .d_cutoff_freq = 30.0f,/* 微分截止频率（Hz） */
        .range       = M_2PI,  /* 环形PID，范围2π */
    },

    /* 3508电机速度环PID：输出为归一化电流[-1,1] */
    .arm_3508_Omega_param={
        .k           = 0.3f,   /* 总增益 */
        .p           = 0.5f,   /* 比例系数 */
        .i           = 0.0f,   /* 积分系数 */
        .d           = 0.0f,   /* 微分系数 */
        .i_limit     = 1.0f,   /* 积分限幅 */
        .out_limit   = 1.0f,   /* 输出限幅（归一化电流） */
        .d_cutoff_freq = 30.0f,/* 微分截止频率（Hz） */
        .range       = -1.0f,  /* 非环形PID */
    },

    },/*arm_pid_end*/

/* ===================== 机械臂目标角度 ===================== */
    .arm_target_angle={
        /* 姿态0：key_B 上位 */
        [0]={ .lz_target=0.0f, .dm4340_target=0.0f, .rm3508_target=0.0f },
        /* 姿态1：key_B 中位 */
        [1]={ .lz_target=0.0f, .dm4340_target=0.0f, .rm3508_target=0.0f },
        /* 姿态2：key_B 下位 */
        [2]={ .lz_target=0.0f, .dm4340_target=0.0f, .rm3508_target=0.0f },
    },

},/*arm_end*/


/* ===================== 底盘参数 ===================== */
.chassis={

    /* --- 电机参数 --- */
    .motor_param={

        /* VESC 5065无刷电机，CAN1总线，转速控制模式 */
        .motor_5065_param[0]={ .can=BSP_CAN_1, .id=VESC_1, .mode=RPM_CONTROL, .reverse=false },
        .motor_5065_param[1]={ .can=BSP_CAN_1, .id=VESC_2, .mode=RPM_CONTROL, .reverse=false },
        .motor_5065_param[2]={ .can=BSP_CAN_1, .id=VESC_3, .mode=RPM_CONTROL, .reverse=false },
        .motor_5065_param[3]={ .can=BSP_CAN_1, .id=VESC_4, .mode=RPM_CONTROL, .reverse=false },

        /* GM6020舵向电机，CAN2总线，ID 0x205~0x208 对应1~4号轮 */
        .motor_6020_param[0]={ .can=BSP_CAN_2, .id=0x205, .module=MOTOR_GM6020, .reverse=false, .gear=false },
        .motor_6020_param[1]={ .can=BSP_CAN_2, .id=0x206, .module=MOTOR_GM6020, .reverse=false, .gear=false },
        .motor_6020_param[2]={ .can=BSP_CAN_2, .id=0x207, .module=MOTOR_GM6020, .reverse=false, .gear=false },
        .motor_6020_param[3]={ .can=BSP_CAN_2, .id=0x208, .module=MOTOR_GM6020, .reverse=false, .gear=false },

    },

    /* --- PID参数 --- */
    .pid_param={

        /* 6020角度环PID：输出为目标角速度(rad/s) */
        .C6020Angle_param={
            .k           = 0.3f,   /* 总增益 */
            .p           = 0.4f,   /* 比例系数 */
            .i           = 0.0f,   /* 积分系数 */
            .d           = 0.0f,   /* 微分系数 */
            .i_limit     = 1.0f,   /* 积分限幅 */
            .out_limit   = 10.0f,  /* 输出限幅（rad/s） */
            .d_cutoff_freq = 30.0f,/* 微分截止频率（Hz） */
            .range       = M_2PI,  /* 环形PID，范围2π */
        },

        /* 6020速度环PID：输出为归一化电流 */
        .C6020Omega_param={
            .k           = 0.3f,   /* 总增益 */
            .p           = 0.5f,   /* 比例系数 */
            .i           = 0.0f,   /* 积分系数 */
            .d           = 0.0f,   /* 微分系数 */
            .i_limit     = 1.0f,   /* 积分限幅 */
            .out_limit   = 1.0f,   /* 输出限幅（归一化） */
            .d_cutoff_freq = 30.0f,/* 微分截止频率（Hz） */
            .range       = -1.0f,  /* 非环形PID */
        },

    },

},/*chassis_end*/


};

/**
 * @brief 获取机器人配置参数
 * @return 机器人配置参数指针
 */
Config_Param_t *Config_GetRobotParam(void)
{
    return &config;
}
