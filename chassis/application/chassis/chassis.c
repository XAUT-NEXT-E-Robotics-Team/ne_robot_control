/**
 * @file chassis.c
 * @author cherishQA
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2025-7-14
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "chassis.h"
#include "robot_def.h"
#include "usart.h"

#include "message_center.h"
#include "dji_motor.h"
#include "arm_math.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee.h"

#include "motor_def.h"
#include "can_comm.h"

#include "Slope_Plan.h"
#include "POWER_LIMIT.h"
extern UART_HandleTypeDef huart6; // 裁判系统USART句柄

//斜坡规划器
slop_plan_e Slop_Plan ;

/*双机通信*/
CANCommInstance *chassis_can_comm ; 

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */

// Publisher_t *chassis_pub;                            // 地盘信息发布者
// Subscriber_t *chassis_sub;                           // 地盘信息订阅者
Chassis_Ctrl_Cmd_s chassis_cmd_recv;                 // 底盘接收控制命令
Chassis_Upload_Data_s chassis_feedback_date;         // 底盘上传数据
DJIMotorInstance *MOTOR1, *MOTOR2, *MOTOR3, *MOTOR4; // 四个电机实例
/*                                    __
 *                          x        |\
 *                          |          \ (w旋转速度方向)
 *                MOTOR2    |   MOTOR1  \
 *                          |
 *                ——————————|————————————y
 *                          |
 *                MOTOR3    |   MOTOR4
 */
// float ZiZhuan_t;                                                                              // 小陀螺自转的时间标志
float chassis_vx, chassis_vy, chassis_vw;                                                     // 云台速度的投影，平移速度，前进速度，旋转速度
float chassis_motor1_speed, chassis_motor2_speed, chassis_motor3_speed, chassis_motor4_speed; // 解算到四个电机的速度

void ChassisInit()
{
  // 4个地盘轮子的参数相同，只有ID不同和正反转标志不同
  Motor_Init_Config_s chassis_motor_config = {
      .can_init_config.can_handle = &hcan2,
      .controller_param_init_config = {
          .speed_PID = {
              .Kp = 5.0f, 
              .Kd = 0.005f,
              .Ki = 0.0f,
              .IntegralLimit = 0.0f,
              .Improve = (PID_Improvement_e)(PID_Trapezoid_Intergral | PID_Integral_Limit | PID_DerivativeFilter ),
              .MaxOut = 15000.0f,
          },
      },
      .controller_setting_init_config = {
          .speed_feedback_source = MOTOR_FEED,
          .outer_loop_type = SPEED_LOOP,
          .close_loop_type = SPEED_LOOP,
      },
      .motor_type = M3508, // 电机类型
  };
  chassis_motor_config.can_init_config.tx_id = 3; // 电机1的发送ID
  MOTOR1 = DJIMotorInit(&chassis_motor_config);   // 电机1实例化

  chassis_motor_config.can_init_config.tx_id = 2; // 电机2的发送ID
  MOTOR2 = DJIMotorInit(&chassis_motor_config);   // 电机2实例化

  chassis_motor_config.can_init_config.tx_id = 1; // 电机3的发送ID
  MOTOR3 = DJIMotorInit(&chassis_motor_config);   // 电机3实例化

  chassis_motor_config.can_init_config.tx_id = 4; // 电机4的发送ID
  MOTOR4 = DJIMotorInit(&chassis_motor_config);   // 电机4实例化

  //双机通信CAN_comm初始化
  CANComm_Init_Config_s config = {
      .can_config = {
        .can_handle = &hcan1 ,
        .rx_id = 0x311,
        .tx_id = 0x312,
      },
      .send_data_len = sizeof(Chassis_Upload_Data_s) , //底盘上传数据
      .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),     //底盘接受云台CMD数据
  };
  chassis_can_comm = CANCommInit(&config);   // CHASSIS_BOARD
	
  RefereeInit(&huart6); // 初始化裁判系统,传入裁判系统的USART句柄

}

/**
 *
 * @brief 计算每个轮毂电机的输出,正运动学解算
 */
static void MecanumCalculate()
{  
  if( chassis_cmd_recv.chassis_mode == CHASSIS_ZiZhua ){  //小陀螺不开斜坡规划器
   chassis_motor1_speed =  ( (-0.707107f * chassis_vx) + (0.707107f  * chassis_vy) + chassis_vw*R) *1273.0f ;  
   chassis_motor2_speed =  ( (-0.707107f * chassis_vx) + (-0.707107f * chassis_vy) + chassis_vw*R) *1273.0f ;    
   chassis_motor3_speed =  ( (0.707107f  * chassis_vx) + (-0.707107f * chassis_vy) + chassis_vw*R) *1273.0f ; 
   chassis_motor4_speed =  ( (0.707107f  * chassis_vx) + (0.707107f  * chassis_vy) + chassis_vw*R) *1273.0f ;
  }
  else if( chassis_cmd_recv.chassis_mode == CHASSIS_FOLLOW ){ //跟随模式开斜坡规划器
	 chassis_motor1_speed =  ( (-0.707107f * Slop_Plan.XYSpeed_Plan[0]) + (0.707107f  * Slop_Plan.XYSpeed_Plan[1]) + chassis_vw*R) *1273.0f ;  
   chassis_motor2_speed =  ( (-0.707107f * Slop_Plan.XYSpeed_Plan[0]) + (-0.707107f * Slop_Plan.XYSpeed_Plan[1]) + chassis_vw*R) *1273.0f ;    
   chassis_motor3_speed =  ( (0.707107f  * Slop_Plan.XYSpeed_Plan[0]) + (-0.707107f * Slop_Plan.XYSpeed_Plan[1]) + chassis_vw*R) *1273.0f ;
   chassis_motor4_speed =  ( (0.707107f  * Slop_Plan.XYSpeed_Plan[0]) + (0.707107f  * Slop_Plan.XYSpeed_Plan[1]) + chassis_vw*R) *1273.0f ;
  }
	
}

/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
static void LimitChassisOutput()
{
	//功率限制在DJI_MOTOR
  // 完成功率限制后进行电机参考输入设定
  DJIMotorSetRef(MOTOR1, (float )chassis_motor1_speed);
  DJIMotorSetRef(MOTOR2, (float )chassis_motor2_speed);
  DJIMotorSetRef(MOTOR3, (float )chassis_motor3_speed);
  DJIMotorSetRef(MOTOR4, (float )chassis_motor4_speed);
	
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
  //上板命令传入下板
  chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s*)CANCommGet(chassis_can_comm);

  if (chassis_cmd_recv.chassis_mode == CHASSIS_STOP)
  { // STOP_MODE
    DJIMotorStop(MOTOR1);
    DJIMotorStop(MOTOR2);
    DJIMotorStop(MOTOR3);
    DJIMotorStop(MOTOR4);
		MOTOR1->motor_controller.speed_PID.Output = 0.0f ;
		MOTOR2->motor_controller.speed_PID.Output = 0.0f ;
		MOTOR3->motor_controller.speed_PID.Output = 0.0f ;
		MOTOR4->motor_controller.speed_PID.Output = 0.0f ;
  }
  else
  { // WORK_MODE
    DJIMotorEnable(MOTOR1);
    DJIMotorEnable(MOTOR2);
    DJIMotorEnable(MOTOR3);
    DJIMotorEnable(MOTOR4);
  }

  switch (chassis_cmd_recv.chassis_mode)
  {
		case CHASSIS_UNFOLLOW:   // 不跟随
    chassis_vw = 0; // 角速度
    break;
  case CHASSIS_FOLLOW:       // 跟随
    chassis_vw = chassis_cmd_recv.WZ; // 角速度
    break;
  case CHASSIS_ZiZhua:
    chassis_vw =  50 ; // 角速度 
    break; // 小陀螺模式
  default:
    break; 
  }
	
  // | cos0  -sin0| . |x| 
  // | sin0   cos0|   |Y|
  //坐标系转换
	static float cos_theta , sin_theta ;
	cos_theta = cosf( chassis_cmd_recv.offset_angle * DEGREE_2_RAD );
  sin_theta = sinf( chassis_cmd_recv.offset_angle * DEGREE_2_RAD );
  chassis_vx =  chassis_cmd_recv.VX * cos_theta  - chassis_cmd_recv.VY * sin_theta ;
  chassis_vy =  chassis_cmd_recv.VX * sin_theta  + chassis_cmd_recv.VY * cos_theta ;  
  //4电机的转速
	static float Motor_Speed_Rpm[4];
	Motor_Speed_Rpm[0] = MOTOR1->measure.speed_rpm ;
  Motor_Speed_Rpm[1] = MOTOR2->measure.speed_rpm ;
  Motor_Speed_Rpm[2] = MOTOR3->measure.speed_rpm ;
  Motor_Speed_Rpm[3] = MOTOR4->measure.speed_rpm ; 
  //运动学反解算，得到当前的VX,VY
  Kinematics_Reverse_Work( Motor_Speed_Rpm , &Slop_Plan );
  //斜坡规划器
	Slop_Plan_work( &Slop_Plan,chassis_vx ,chassis_vy ,0.1f);


  //根据控制模式进行正运动学解算,计算底盘输出
  MecanumCalculate();

  //根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
  LimitChassisOutput();

  //反馈数据给上板
  CANCommSend(chassis_can_comm,(void *)&chassis_feedback_date);

}
