
/*
该文件用于对各类控制命令进行中转与整理，
将遥控器输入转换为底盘、取杆机构、上层机构和机械臂可直接使用的控制指令，
避免在遥控器任务中堆叠过多业务逻辑。
*/

#ifndef __CMD_H
#define __CMD_H

#include "bsp/struct_typedef.h"
#include "device/device.h"
#include "module/up.h"

/* 遥控器类型 */
typedef enum
{
    RC_DR16,
    RC_LD,
    RC_ET16s,
    Control_loss
} rc_type_t;

/*
 * @brief 拨杆 / 开关位置定义
 *
 * 注意：不同遥控器协议中，中位值可能编码为 3，下位编码为 2。
 */
typedef enum
{
    CMD_SW_ERR = 0,
    CMD_SW_UP = 1,
    CMD_SW_MID = 3,
    CMD_SW_DOWN = 2,
} CMD_SwitchPos_t;

/*
 * @brief 遥控器输入统一数据结构
 *
 * 根据 `rc_type` 选择对应子结构中的数据：
 * - `DJ`：大疆 DR16
 * - `ET16s`：天地飞 ET16s
 */
typedef struct
{

    /* 当前遥控器类型 */
    rc_type_t rc_type;

    /* 大疆 DR16 数据区 */
    struct
    {
        float ch_l_x; /* 遥控器左侧摇杆横轴值，上为正 */
        float ch_l_y; /* 遥控器左侧摇杆纵轴值，右为正 */
        float ch_r_x; /* 遥控器右侧摇杆横轴值，上为正 */
        float ch_r_y; /* 遥控器右侧摇杆纵轴值，右为正 */

        CMD_SwitchPos_t sw_r; /* 右侧拨杆位置 */
        CMD_SwitchPos_t sw_l; /* 左侧拨杆位置 */

    } __attribute__((packed)) DJ;

    /* 天地飞 ET16s 数据区 */
    struct
    {
        float ch_l_x; /* 遥控器左侧摇杆横轴值，上为正 */
        float ch_l_y; /* 遥控器左侧摇杆纵轴值，右为正 */
        float ch_r_x; /* 遥控器右侧摇杆横轴值，上为正 */
        float ch_r_y; /* 遥控器右侧摇杆纵轴值，右为正 */

        CMD_SwitchPos_t key_A;
        CMD_SwitchPos_t key_B;
        CMD_SwitchPos_t key_C;
        CMD_SwitchPos_t key_D;
        CMD_SwitchPos_t key_E;
        CMD_SwitchPos_t key_F;
        CMD_SwitchPos_t key_G;
        CMD_SwitchPos_t key_H;

        int16_t knob_left;  // 左旋钮
        int16_t knob_right; // 右旋钮
    } __attribute__((packed)) ET16s;

} __attribute__((packed)) CMD_RC_t;


/* 底盘控制模式 */
typedef enum
{
    STOP, // 底盘平行
    RC,   // 遥控模式
    // CHASSIS_MODE_BREAK, /* 刹车模式，电机闭环控制保持静止。用于机器人停止状态 */
    //  CHASSIS_MODE_RELAX, /* 放松模式，电机不输出。一般情况底盘初始化之后的模式 */
    //  CHASSIS_MODE_FOLLOW_GIMBAL, /* 通过闭环控制使车头方向跟随云台 */
    //  CHASSIS_MODE_ROTOR, /* 小陀螺模式，通过闭环控制使底盘不停旋转 */
    
} Chassis_mode_t;

/*
 * @brief 底盘控制指令
 */
typedef struct
{
    int cmd_power_on_safe; // 上电安全标志

    Chassis_mode_t mode;

    // 遥控器输出值
    fp32 Vx;
    fp32 Vy;
    fp32 Vw;
    fp32 throttle;

    fp32 x_l;
    fp32 y_l;
} Chassis_CMD_t;

/* 取杆机构模式 */
typedef enum
{
    Assemble_MODE_RELAX,    /* 放松模式，电机不输出 */
    Assemble_MODE_CONTRAL, /* 控制模式，按照目标位置输出 */
     /* 相对坐标系控制，控制相对于底盘的姿态 */
} Assemble_Mode_t;


/*
 * @brief 取杆机构控制指令
 */
typedef struct {
  Assemble_Mode_t mode;
    float delta_4310_1;

    struct{
    fp32 assemble_motor_4310_setpoint;
    }setpoint;
} Assemble_CMD_t;


/* 机械臂姿态枚举，对应 key_B 三个位置 */
typedef enum {
    ARM_POSE_UP   = 0, /* key_B 上位：姿态0 */
    ARM_POSE_MID  = 1, /* key_B 中位：姿态1 */
    ARM_POSE_DOWN = 2, /* key_B 下位：姿态2 */
} Arm_Pose_t;

/*
 * @brief 机械臂控制指令
 */
typedef struct {
    Arm_Pose_t pose; /* 当前选中的姿态组 */
} Arm_CMD_t;

/* 对外接口 */

/**
 * @brief 初始化命令结构体默认值
 * @param cmd   底盘控制指令
 * @param g_cmd 取杆机构控制指令
 */
void CMD_Init(Chassis_CMD_t *cmd, Assemble_CMD_t *g_cmd);

/**
 * @brief 解析遥控器基础通道值
 * @param rc    遥控器数据
 * @param c_cmd 底盘控制指令
 * @param a_cmd 取杆机构控制指令
 * @param u_cmd 上层机构控制指令
 */
void CMD_ParseRc( CMD_RC_t *rc,Chassis_CMD_t *c_cmd, Assemble_CMD_t *a_cmd, UP_CMD_t *u_cmd);

/**
 * @brief 根据遥控器按键设置各模块模式与目标值
 * @param c_cmd   底盘控制指令
 * @param rc      遥控器数据
 * @param g_cmd   取杆机构控制指令
 * @param u_cmd   上层机构控制指令
 * @param arm_cmd 机械臂控制指令
 * @return int8_t 0 表示处理完成
 */
int8_t CMD_CtrlSet(Chassis_CMD_t *c_cmd, const CMD_RC_t *rc, Assemble_CMD_t *g_cmd, UP_CMD_t *u_cmd, Arm_CMD_t *arm_cmd);


#endif