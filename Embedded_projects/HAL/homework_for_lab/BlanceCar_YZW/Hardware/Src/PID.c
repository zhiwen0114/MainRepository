//
// Created by YZW on 2026/5/17.
//

#include "PID.h"

#define Middle_Angle -5.22 //机械中值角度
int MOVE = 5; //加减速、转向的基础幅值
float Balance_Kp=-9,Balance_Kd=-0.2; //直立环 PD 参数

float Velocity_Kp=-0.20,Velocity_Ki=-0.05; //速度环 PI 参数 -200 -1
float Turn_Kp=-40,Turn_Kd=-0.6; //转向环 PD 参数
uint8_t Flag_Stop = 0; //停止标志位 1-停 0-平衡调控
uint8_t Flag_Control = 1; //平衡控制标志 1 进行控制 0 不控制
/*
Input : angle:姿态角(Pitch 俯仰角, 卡尔曼输出) gyro_y:角速度(y 轴角速度)
Output : balance:直立控制的 PWM 分量
功能说明: 小车核心直立环控制，采用 PD 算法抑制前倾后仰，无积分防止静差累积
*/
int Balance(float angle, float gyro_x)
{
 float angle_bias, gyro_bias;
 int balance;
 angle_bias=Middle_Angle-angle; //计算平衡角度偏差 = 机械中值 - 当前俯仰角
 gyro_bias=0-gyro_x; //计算角速度偏差，抑制倾角变化趋势
 balance=Balance_Kp*angle_bias+gyro_bias*Balance_Kd; //直立 PD 公式，除以 100 做参数缩放
 return balance;
}
/*
Input : encoder_left:左轮编码器读数 encoder_right:右轮编码器读数
	move_cmd:运动指令幅值(-MOVE~MOVE)
Output : 速度控制 PWM 速度环补偿 PWM 分量
功能说明: 基于左右轮编码器差值做速度闭环，PI 算法保证匀速行驶+消除静差，带积分限
幅防飞车
*/
int Velocity(int encoder_left, int encoder_right, int move_cmd)
{
 static float velocity, encoder_least, encoder_bias, movement;
 static float encoder_integral; //速度环积分项，静态变量保持值不丢失
//====================小车运动控制======================
if(move_cmd > MOVE) move_cmd = MOVE;
if(move_cmd < -MOVE) move_cmd = -MOVE;
movement = move_cmd; //移动指令幅值
//================速度 PI 控制核心区=====================//
encoder_least =0-(encoder_left+encoder_right); //速度偏差=目标速度(0)-实际速度(左右轮和值)
encoder_bias *= 0.7; //一阶低通滤波，滤除编码器高频噪声
encoder_bias += encoder_least*0.3; //滤波后更新速度偏差值
encoder_integral += encoder_bias; //积分累积，消除速度静差，周期 10ms
encoder_integral=encoder_integral+movement; //叠加手动运动指令的速度幅值
//积分限幅，防止积分饱和导致的飞车/失控
if(encoder_integral>10000) encoder_integral=10000;
if(encoder_integral<-10000) encoder_integral=-10000;
//速度环 PI 计算公式，负号为速度负反馈
velocity=encoder_bias*Velocity_Kp+encoder_integral*Velocity_Ki;
if(Flag_Stop==1) encoder_integral=0; //急停时清零积分，防止重启飞车
 return velocity;
}
/*
Input : gyro_z:Z 轴角速度(陀螺仪) turn_cmd:转向指令幅值(正左转)
Output : Turn control PWM 转向补偿 PWM 分量
功能说明: 基于 Z 轴角速度做转向闭环，PD 算法保证转向精准无超调，直行时增强阻尼防
跑偏
*/
int Turn(float gyro_z, int turn_cmd)
{
 static float turn_target, turn;
 float kp=Turn_Kp,kd; //转向环比例+微分参数，微分系数动态调整
//====================小车转向控制=======================
if(turn_cmd > MOVE) turn_cmd = MOVE;
if(turn_cmd < -MOVE) turn_cmd = -MOVE;
turn_target = (float)turn_cmd; //转向指令幅值, 正为左转
kd = (turn_cmd == 0) ? Turn_Kd : 0; //直行时增强阻尼, 转向时减小阻尼
//===================转向 PD 控制区=================//
turn=turn_target*kp + gyro_z*kd; //转向 PD 公式，Z 轴角速度负反馈抑制转向过度
return turn; //返回转向 PWM 分量：正=左轮减速 负=右轮减速
}
/**************************************************************************
Function: Control 总控制函数
功能说明: 整合直立、速度、转向三环 PID，计算最终左右轮 PWM 值，包含硬件保护逻辑
		  姿态角来自卡尔曼滤波输出，运动/转向指令由外部传入
**************************************************************************/
void Control(const MPU6050_t *mpu, int move_cmd, int turn_cmd)
{
//读取左右轮编码器值
int encoder_left = Read_Encoder(3); //左轮编码器-定时器 3
int encoder_right = Read_Encoder(4); //右轮编码器-定时器 4
//计算三环 PWM 分量
int balance_pwm = Balance((float)mpu->KalmanAngleY, (float)mpu->Gy); //直立环: Pitch + X 轴角速度
int velocity_pwm = 0; //Velocity(encoder_left, encoder_right, move_cmd); //速度环
int turn_pwm = 0; //Turn((float)mpu->Gz, turn_cmd); //转向环: Z 轴角速度
//总 PWM 计算：直立+速度 为基础，转向分量左右轮相反抵消
int left_pwm = balance_pwm + velocity_pwm + turn_pwm;
int right_pwm = balance_pwm + velocity_pwm - turn_pwm;
//硬件保护逻辑 - 触发任意条件则急停 小车拿起处理
//if(abs(encoder_left) > 40 || abs(encoder_right) > 40) Flag_Stop = 1; //编码器超速保护
if(abs(right_pwm) > 130 || abs(left_pwm) > 130) Flag_Stop = 1; //PWM 超幅值保护
//输出 PWM 或急停
if(Flag_Stop == 0 && Flag_Control == 1) Set_pwm(left_pwm, right_pwm);
else Set_pwm(0, 0);
}