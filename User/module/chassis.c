/*
 底盘模块

 该文件实现舵轮底盘控制逻辑，主要包括：
 1. 电机注册与 PID 初始化；
 2. 读取 6020 / VESC 电机反馈；
 3. 根据底盘模式进行速度分解与舵轮角度解算；
 4. 通过双环 PID 计算舵向输出，并向驱动电机下发控制量。
*/
/*
舵轮底盘模组
example：
Chassis_t chassis;
Chassis_CMD_t cmd_chassis;

chassis_init(&chassis,&Config_GetRobotParam()->chassis,CHASSIS_FREQ);

 osMessageQueueGet(task_runtime.msgq.imu.eulr, &chassis.pos088.imu_eulr, NULL, 0);
 osMessageQueueGet(task_runtime.msgq.imu.gyro, &chassis.pos088.bmi088.gyro, NULL, 0);
 这个是用来调防翻的，可以不用，而且需要c板放在地盘不能在云台上面

 osMessageQueueGet(task_runtime.msgq.gimbal.yaw6020,&chassis.motorfeedback.gimbal_yaw_encoder,NULL,0);
    
    if(osMessageQueueGet(task_runtime.msgq.cmd.chassis, &cmd_chassis, NULL, 0)==osOK)
    {
      Chassis_update(&chassis);
      Chassis_Control(&chassis, &cmd_chassis,tick);
    }else
{
	 Chassis_CMD_t safe_cmd = {.mode = STOP, .Vx = 0, .Vy = 0, .Vw = 0};
    Chassis_Control(&chassis, &safe_cmd);
}
    Chassis_Setoutput(&chassis);


*/



/* Includes ----------------------------------------------------------------- */
#include "math.h"
#include "stdlib.h"

#include "bsp/can.h"
#include "bsp/time.h"

#include "component/filter.h"
#include "component/pid.h"

#include "device/motor_rm.h"
#include "device/motor_vesc.h"

#include "module/cmd.h"

#include "chassis.h"

/*
 * 舵轮舵向校准方法：
 * 1. 临时屏蔽 6020 反馈角度处理和 6020 输出发送；
 * 2. 将四个轮子机械朝向统一摆正；
 * 3. 读取当前反馈角度并写入 `motor_offset` 作为零位补偿。
 */

/*
 * chassis_t 结构体中主要包含：
 * - move_vec：底盘最终期望速度输入；
 * - hopemotorout：运动学解算后的各轮目标值；
 * - final_out：PID 计算后的实际输出值；
 * - motorfeedback：各电机实时反馈；
 * - pid：舵向电机控制器；
 * - pos088：姿态数据；
 * - motoroffset：舵向零位补偿；
 * - filled：低通滤波器；
 * - keep_angle：静止保持角度。
 */

/* Private typedef ---------------------------------------------------------- */


static int8_t Chassis_SetMode(Chassis_t *c, Chassis_mode_t mode ,uint32_t now)
{
  (void)now;

  if (c == NULL)
    return CHASSIS_ERR_NULL; /* 主结构体不能为空 */
  if (mode == c->mode) return CHASSIS_OK; /* 模式未改变直接返回 */

  /* 模式切换时清空舵向环和速度环 PID 状态，防止积分残留 */
  for (int i = 0; i < 4; i++)
  {
    PID_Reset(&c->pid.chassis_6020OmegaPid[i]);
    PID_Reset(&c->pid.chassis_6020anglePid[i]);
  }

  c->mode = mode;
  return CHASSIS_OK;
}



/*
 * @brief 底盘初始化
 * @param c           底盘主结构体
 * @param param       底盘配置参数
 * @param target_freq 控制频率
 * @return int8_t     初始化结果
 */

int8_t Chassis_init(Chassis_t *c, Chassis_Param_t *param, float target_freq)
{
  if (c == NULL || param == NULL || target_freq <= 0.0f)
  {
    return CHASSIS_ERR; // 参数错误
  }
  c->param = param;
  c->mode = STOP; // 默认模式为停止锁死底盘

  /* 初始化 CAN */
  BSP_CAN_Init();

  /* 注册四个 VESC 轮向电机 */
  for (int i = 0; i < 4; i++)
  {
    VESC_Register(&(c->param->motor_param.motor_5065_param[i]));
  }

  /* 注册四个 6020 舵向电机 */
  for (int i = 0; i < 4; i++)
  {
    MOTOR_RM_Register(&(c->param->motor_param.motor_6020_param[i]));
  }

  // 舵轮安装时的6020机械误差，机械校准时1号轮在左前方，所有轮的编码器朝向右面
  MotorOffset_t motor_offset = {{0.707165182 / M_PI * 180.0f, 2.07701015 / M_PI * 180.0f, 
                                 4.59734058 / M_PI * 180.0f, 1.52477694 / M_PI * 180.0f}}; // 右右右右
  
  c->motoroffset = motor_offset;

  /* 初始化 6020 的角度环和速度环 PID */

  for (int i = 0; i < 4; i++)
  {
    PID_Init(&c->pid.chassis_6020OmegaPid[i], KPID_MODE_CALC_D, target_freq, &c->param->pid_param.C6020Omega_param);
    PID_Init(&c->pid.chassis_6020anglePid[i], KPID_MODE_CALC_D, target_freq, &c->param->pid_param.C6020Angle_param);
  }

  /* 低通滤波器初始化 */
  LowPassFilter2p_Init(&c->filled[0], target_freq, 20.0f); // vx
  LowPassFilter2p_Init(&c->filled[1], target_freq, 20.0f); // vy
  LowPassFilter2p_Init(&c->filled[2], target_freq, 20.0f); // vw

  LowPassFilter2p_Init(&c->filled[3], target_freq, 20.0f); // 3508-1
  LowPassFilter2p_Init(&c->filled[4], target_freq, 20.0f); // 3508-2
  LowPassFilter2p_Init(&c->filled[5], target_freq, 20.0f); // 3508-3  
  LowPassFilter2p_Init(&c->filled[6], target_freq, 20.0f); // 3508-4

  LowPassFilter2p_Init(&c->filled[7], target_freq, 20.0f); // 6020-1
  LowPassFilter2p_Init(&c->filled[8], target_freq, 20.0f); // 6020-2
  LowPassFilter2p_Init(&c->filled[9], target_freq, 20.0f); // 6020-3
  LowPassFilter2p_Init(&c->filled[10], target_freq, 20.0f); // 6020-4 

  
  return CHASSIS_OK;
}



/*
 * @brief 底盘运动学解算
 * @param c     底盘结构体
 * @param c_cmd 底盘命令
 *
 * 主要完成：
 * - 根据底盘模式计算四个舵轮的目标速度与角度；
 * - 在静止时保持舵向角，避免轮子自动回正导致侧翻；
 * - 将目标角度映射到最短转向路径。
 */
void Chassis_speed_calculate(Chassis_t *c, Chassis_CMD_t *c_cmd)
{

  (void)c_cmd;

  // RC模式下松开遥控器防止6020回到默认位置导致侧翻
  if (c->mode == RC && fabs(c->move_vec.Vx) < 0.1 && fabs(c->move_vec.Vy) < 0.1 && fabs(c->move_vec.Vw) < 0.1)
  {
    // 如果之前不处于保持模式，则记录当前角度
    if (!c->keeping_angle_flag)
    {
      c->keeping_angle_flag = 1; // 进入保持模式
    }
    // 使用保持的角度，而不是实时反馈值,速度为0
    for (uint8_t i = 0; i < 4; i++)
    {
      c->hopemotorout.rotor6020_jiesuan_1[i] = c->keep_angle[i];
      c->hopemotorout.rotor5065_jiesuan_1[i] = 0;
    }
      // c->hopemotorout.rotor6020_jiesuan_1[0] = 315;
      // c->hopemotorout.rotor6020_jiesuan_1[1] = 45;
      // c->hopemotorout.rotor6020_jiesuan_1[2] = 315;
      // c->hopemotorout.rotor6020_jiesuan_1[3] = 45;
  }
  else
  {
    // 如果有速度输入，则退出保持模式
    c->keeping_angle_flag = 0;
    // 让保持角度实时等于进入保持阈值前的最后一次角度值
    for (uint8_t i = 0; i < 4; i++)
    {
      c->keep_angle[i] = c->hopemotorout.rotor6020_jiesuan_1[i];
    }
    switch (c->mode)
    {
    case RC:
      // const double radians = atan(1.0f * 330 / 330);

      c->hopemotorout.rotor5065_jiesuan_1[0] = -sqrt(
          (c->move_vec.Vx - c->move_vec.Vw * cos(radians)) * (c->move_vec.Vx - c->move_vec.Vw * cos(radians)) + (c->move_vec.Vy + c->move_vec.Vw * sin(radians)) * (c->move_vec.Vy + c->move_vec.Vw * sin(radians)));

      c->hopemotorout.rotor5065_jiesuan_1[1] = sqrt(
          (c->move_vec.Vx - c->move_vec.Vw * cos(radians)) * (c->move_vec.Vx - c->move_vec.Vw * cos(radians)) + (c->move_vec.Vy - c->move_vec.Vw * sin(radians)) * (c->move_vec.Vy - c->move_vec.Vw * sin(radians)));

      c->hopemotorout.rotor5065_jiesuan_1[2] = sqrt(
          (c->move_vec.Vx + c->move_vec.Vw * cos(radians)) * (c->move_vec.Vx + c->move_vec.Vw * cos(radians)) + (c->move_vec.Vy - c->move_vec.Vw * sin(radians)) * (c->move_vec.Vy - c->move_vec.Vw * sin(radians)));

      c->hopemotorout.rotor5065_jiesuan_1[3] = sqrt(
          (c->move_vec.Vx + c->move_vec.Vw * cos(radians)) * (c->move_vec.Vx + c->move_vec.Vw * cos(radians)) + (c->move_vec.Vy + c->move_vec.Vw * sin(radians)) * (c->move_vec.Vy + c->move_vec.Vw * sin(radians)));

      c->hopemotorout.rotor6020_jiesuan_1[0] = atan2((c->move_vec.Vy + c->move_vec.Vw * cos(radians)),
                                                     (c->move_vec.Vx - c->move_vec.Vw * sin(radians))) *
                                               (180.0f / M_PI);
      c->hopemotorout.rotor6020_jiesuan_1[1] = atan2((c->move_vec.Vy - c->move_vec.Vw * cos(radians)),
                                                     (c->move_vec.Vx - c->move_vec.Vw * sin(radians))) *
                                               (180.0f / M_PI);
      c->hopemotorout.rotor6020_jiesuan_1[2] = atan2((c->move_vec.Vy - c->move_vec.Vw * cos(radians)),
                                                     (c->move_vec.Vx + c->move_vec.Vw * sin(radians))) *
                                               (180.0f / M_PI);
      c->hopemotorout.rotor6020_jiesuan_1[3] = atan2((c->move_vec.Vy + c->move_vec.Vw * cos(radians)),
                                                     (c->move_vec.Vx + c->move_vec.Vw * sin(radians))) *
                                               (180.0f / M_PI);
      break;

    
    case STOP:
   

      for (int i = 0; i < 4; i++)
      {
        c->hopemotorout.rotor5065_jiesuan_1[i] = 0.0f;
      }
      //      c->hopemotorout.rotor6020_jiesuan_1[0] = 6.26554489/M_PI*180.0f;
      //      c->hopemotorout.rotor6020_jiesuan_1[1] = 2.1099906/M_PI*180.0f;
      //      c->hopemotorout.rotor6020_jiesuan_1[2] = 2.08391285/M_PI*180.0f;
      //      c->hopemotorout.rotor6020_jiesuan_1[3] = 5.26845694/M_PI*180.0f;
      // c->hopemotorout.rotor6020_jiesuan_1[0] = 315;
      // c->hopemotorout.rotor6020_jiesuan_1[1] = 45;
      // c->hopemotorout.rotor6020_jiesuan_1[2] = 315;
      // c->hopemotorout.rotor6020_jiesuan_1[3] = 45;

      c->hopemotorout.rotor6020_jiesuan_1[0] = 0;
      c->hopemotorout.rotor6020_jiesuan_1[1] = 0;
      c->hopemotorout.rotor6020_jiesuan_1[2] = 0;
      c->hopemotorout.rotor6020_jiesuan_1[3] = 0;
      break;

  
    }
  }

  /* 角度归一化到 0° ~ 360° */

  for (uint8_t i = 0; i < 4; i++)
  {
    if (c->hopemotorout.rotor6020_jiesuan_1[i] < 0)
    {
      c->hopemotorout.rotor6020_jiesuan_1[i] += 360;
    }
  }

  for (uint8_t i = 0; i < 4; i++)
  {
    float angle_error[4]; // 角度误差
     angle_error[i] = c->hopemotorout.rotor6020_jiesuan_1[i] - c->motorfeedback.rotor_angle6020[i];

    /* 误差角度归一化到 -180° ~ +180° */
    while (angle_error[i] > 180)
      angle_error[i] -= 360;
    while (angle_error[i] < -180)
      angle_error[i] += 360;

    /*这里发现如果下面的c->motorfeedback.rotor_angle6020[i]+angle_error[i]变为
        c->hopemotorout.rotor6020_jiesuan_1[i]会导致6020出现故障*/

    /*
     * 若目标角度偏差超过 90°，则通过反转驱动轮方向来减少舵向电机旋转角度，
     * 以获得更快、更平滑的转向效果。
     */
    if (angle_error[i] > 90 && angle_error[i] <= 180)
    {
      c->hopemotorout.rotor5065_jiesuan_2[i] = c->hopemotorout.rotor5065_jiesuan_1[i];
      c->hopemotorout.rotor6020_jiesuan_2[i] = c->motorfeedback.rotor_angle6020[i] + angle_error[i] - 180;
    }
    else if (angle_error[i] < -90 && angle_error[i] >= -180)
    {
      c->hopemotorout.rotor5065_jiesuan_2[i] = c->hopemotorout.rotor5065_jiesuan_1[i];
      c->hopemotorout.rotor6020_jiesuan_2[i] = c->motorfeedback.rotor_angle6020[i] + angle_error[i] + 180;
    }
    else
    {
      c->hopemotorout.rotor5065_jiesuan_2[i] = -c->hopemotorout.rotor5065_jiesuan_1[i];
      c->hopemotorout.rotor6020_jiesuan_2[i] = c->motorfeedback.rotor_angle6020[i] + angle_error[i];
    }
  }
}

/*
更新底盘电机反馈，并且进行归一化处理，但是这里的归一化是我自己测的电机最大转速
近似于一进行处理，并不是准确的-1到1
*/

int8_t Chassis_update(Chassis_t *c)
{
  if (c == NULL)
  {
    return CHASSIS_ERR_NULL; // 参数错误
  }
  /* 更新所有电机反馈缓存 */
  MOTOR_RM_UpdateAll();
  VESC_UpdateAll();
  

  /* 更新各个电机反馈到 chassis 主结构体 */
  for (int i = 0; i < 4; i++)
  {
    // c->motorfeedback.rotor_angle6020[i] = (MOTOR_GetRotorAbsAngle(&(MOTOR_RM_GetMotor(&c->param->motor_6020_param[i])->motor)) );
    c->motorfeedback.rotor_angle6020[i] = (MOTOR_GetRotorAbsAngle(&(MOTOR_RM_GetMotor(&c->param->motor_param.motor_6020_param[i])->motor)) / M_PI * 180.0f ) ;// 
    c->motorfeedback.rotor_rpm6020[i] = (MOTOR_GetRotorSpeed(&(MOTOR_RM_GetMotor(&c->param->motor_param.motor_6020_param[i])->motor)) / 320);
   
        //  c->motorfeedback.rotor_angle6020[i] = MOTOR_GetRotorAbsAngle(&(MOTOR_RM_GetMotor(&c->param->motor_6020_param[i])->motor));

    c->motorfeedback.rotor_angle6020[i] = fmod(c->motorfeedback.rotor_angle6020[i] - c->motoroffset.MOTOR_OFFSET[i], 360.0);
    if (c->motorfeedback.rotor_angle6020[i] < 0)
    {
      c->motorfeedback.rotor_angle6020[i] += 360;
    }

    /* VESC 轮向电机反馈 */
    for(int i=0;i<4;i++)
    {
    c->motorfeedback.rotor_rpm5065[i] = VESC_GetMotor(&(c->param->motor_param.motor_5065_param[i]))->motor.feedback.rotor_speed;
    c->motorfeedback.rotor_current5065[i] = VESC_GetMotor(&(c->param->motor_param.motor_5065_param[i]))->motor.feedback.torque_current;
    c->motorfeedback.rotor_angle5065[i] = VESC_GetMotor(&(c->param->motor_param.motor_5065_param[i]))->motor.feedback.rotor_abs_angle;
    }
    
  }

  return CHASSIS_OK;
}

/* 防止侧翻，当前预留接口 */
/*具体开始上车实验之后在进行编写修改，先暂时不使用*/
void ChassisrolPrevent(Chassis_t *c)
{

  (void)c;
}

/*
 * @brief 底盘主控制函数
 * @param c     底盘主结构体
 * @param c_cmd 底盘命令
 * @param now   当前时间戳，单位 ms
 * @return int8_t 控制结果
 */
int8_t Chassis_Control(Chassis_t *c, Chassis_CMD_t *c_cmd,uint32_t now)
{

  if (c == NULL || c_cmd == NULL)
  {
    return CHASSIS_ERR_NULL; // 参数错误
  }

  // c->dt = (BSP_TIME_Get_us() - c->last_wakeup) / 1000000.0f; /* 计算两次调用的时间间隔，单位秒 */
  // c->last_wakeup = BSP_TIME_Get_us();
  c->dt = (float)(now - c->last_wakeup) / 1000.0f; /* 计算两次调用的时间间隔，单位秒 */
  c->last_wakeup = now;

  /* 设置底盘模式 */
  if (Chassis_SetMode(c, c_cmd->mode,now) != CHASSIS_OK)
  {
    return CHASSIS_ERR_MODE; /* 设置模式失败 */
  }

  
  /* 根据底盘模式生成运动向量 */
  switch (c->mode)
  {
  case STOP:
    // 停止模式
    c->move_vec.Vx = 0.0f;
    c->move_vec.Vy = 0.0f;
    c->move_vec.Vw = 0.0f;
    break;

  case RC:
    // 遥控模式
    // c->move_vec.Vx = c_cmd->Vx * c_cmd->throttle * 1000.0f;
    // c->move_vec.Vy = c_cmd->Vy * c_cmd->throttle * 1000.0f;
    c->move_vec.Vx = c_cmd->Vx ;
    c->move_vec.Vy = c_cmd->Vy ;
    c->move_vec.Vw = c_cmd->Vw ;
    // c->move_vec.mul = c_cmd->throttle;
    break;

  default:
    return CHASSIS_ERR_MODE; /* 未知模式 */
  }

  /* 对底盘输入速度进行低通滤波 */
  c->move_vec.Vx = LowPassFilter2p_Apply(&c->filled[0], c->move_vec.Vx);
  c->move_vec.Vy = LowPassFilter2p_Apply(&c->filled[1], c->move_vec.Vy);
  c->move_vec.Vw = LowPassFilter2p_Apply(&c->filled[2], c->move_vec.Vw);

  /* 进行舵轮运动学解算 */
  Chassis_speed_calculate(c, c_cmd);

  for (int i = 0; i < 4; i++)
  {
    float chassis6020_detangle[4]; // 6020 角度环输出（目标角速度）                  

    /* 6020 双环控制：角度环输出角速度，速度环输出电流指令 */
    c->hopemotorout.motor6020_target[i] = c->hopemotorout.rotor6020_jiesuan_2[i];
    chassis6020_detangle[i] = PID_Calc(&(c->pid.chassis_6020anglePid[i]), c->hopemotorout.motor6020_target[i],
                                       c->motorfeedback.rotor_angle6020[i], 0.0f, c->dt);
    // c->final_out.final_6020out[i] = chassis6020_detangle[i] ; //单环控制就用这个
    c->final_out.final_6020out[i] = PID_Calc(&(c->pid.chassis_6020OmegaPid[i]), chassis6020_detangle[i],
                                             c->motorfeedback.rotor_rpm6020[i], 0.0f, c->dt);

    c->out.rotor6020_out[i] = LowPassFilter2p_Apply(&c->filled[7+i], c->final_out.final_6020out[i]);

    /* 5065 当前直接使用解算结果作为目标输出 */
    c->hopemotorout.motor5065_target[i] = c->hopemotorout.rotor5065_jiesuan_2[i];
    c->final_out.final_5065out[i] = c->hopemotorout.motor5065_target[i];
    c->out.rotor5065_out[i] = LowPassFilter2p_Apply(&c->filled[3+i], c->final_out.final_5065out[i]);
  }
  return CHASSIS_OK;
}

/*
 * @brief 下发底盘控制输出
 * @param c 底盘主结构体
 *
 * - 6020：先写入 4 个电机输出，再统一发送控制帧；
 * - VESC：逐个发送转速控制命令。
 */
void Chassis_Setoutput(Chassis_t *c)
{
  for (int i = 0; i < 4; i++)
  {
     
    MOTOR_RM_SetOutput(&(c->param->motor_param.motor_6020_param[i]), c->out.rotor6020_out[i]);
  }
  
  for(int i=0;i<4;i++)
  {
    VESC_SetOutput(&(c->param->motor_param.motor_5065_param[i]), 9000*c->out.rotor5065_out[i]);
  }

  MOTOR_RM_Ctrl(&(c->param->motor_param.motor_6020_param[0]));

}
