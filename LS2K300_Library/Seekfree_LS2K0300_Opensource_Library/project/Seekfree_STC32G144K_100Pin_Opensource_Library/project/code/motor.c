/*
 * motor.c
 *
 *  Created on: 2026年3月10日
 *      Author: fengyuling
 */
#include "motor.h"
float p_motor_1 = 1.58f, d_motor_1 = 0.1f, i_motor_1 = 1.12f;  // 左轮
float p_motor_2 = 1.58f, d_motor_2 = 0.1f, i_motor_2 = 1.12f;  // 右轮


PID MOTOR_LEFT_PID,MOTOR_RIGHT_PID;//定义左右轮结构体变量
int32 speed1_power = 100;//左pwm输出值
int32 speed2_power = 100;//右pwm输出值

int32 set_point_1 = 350;//左期望值
int32 set_point_2 = 350;//右期望值


void motor_Init(void)
{
    //pwm初始化
    pwm_init(R_motor_PWM, 17000, 1850);//右1550
    pwm_init(L_motor_PWM, 17000, 1850);//左1550
    //方向控制IO口初始化
    gpio_init(R_motor_ENABLE, GPO, 0, GPO_PUSH_PULL);//右
    gpio_init(L_motor_ENABLE, GPO, 1, GPO_PUSH_PULL);//左
    //舵机初始化
    pwm_init(SERVO_MOTOR_PWM,100,0);
}
/*********************功能说明：PID变量初始化 **************************/
void PID_Init(PID *sptr)
{
    sptr->LastError_1 = 0;    //当前误差
    sptr->PrevError_1 = 0;    //上次误差
    sptr->LastError_2 = 0;    //当前误差
    sptr->PrevError_2 = 0;    //上次误差
}

int16 encoder_data_dir_1 = 0;
int16 encoder_data_dir_2 = 0;
void ENCODER_Init(void)
{
    encoder_quad_init(ENCODER_1, ENCODER_1_A, ENCODER_1_B);   // 初始化编码器模块与引脚 正交解码编码器模式
    encoder_quad_init(ENCODER_2, ENCODER_2_A, ENCODER_2_B);   // 初始化编码器模块与引脚 正交解码编码器模式

    
        

}


/*********************功能说明：电机1PID控制**************************/

float motor_control_PID1(PID *sptr,int16 encoder_L,int32 set_point_1)
{
  float iError,//当前误差
  Increase;//输出增量
  iError=(float)(set_point_1-encoder_L);
  Increase = ((p_motor_1)* (iError - sptr->LastError_1)+ d_motor_1* (iError - 2 * sptr->LastError_1 + sptr->PrevError_1)+i_motor_1*1*iError);//增量式PID
  sptr->PrevError_1 = sptr->LastError_1;    //更新前次误差
  sptr->LastError_1 = iError;         //更新上次误差
  if(Increase>0)    Increase*=1.08f;
  if(Increase<0)    Increase*=1.08f;
  return Increase;//加速度
}
//************电机2pid*************//
float motor_control_PID2(PID *sptr,int16 encoder_R,int32 set_point_2)
{
  float iError,//当前误差
  Increase;//输出增量
  iError=(float)(set_point_2-encoder_R);//期望着-----真实值===当前误差
  Increase = ((p_motor_2)* (iError - sptr->LastError_2)+ d_motor_2* (iError - 2 * sptr->LastError_2 + sptr->PrevError_2)+i_motor_2*1*iError);//增量式PID
  sptr->PrevError_2 = sptr->LastError_2;    //更新前次误差     //下两行是更新误差 把当前误差更新在LastError_2
  sptr->LastError_2 = iError;         //更新上次误差
  if(Increase>0)    Increase*=1.08f;
  if(Increase<0)    Increase*=1.08f;
  return Increase;
}


void motor_control(void)
{
    //计算PWM输出值
    speed1_power+=motor_control_PID1(&MOTOR_LEFT_PID,encoder_data_dir_1,set_point_1);//左轮
    speed2_power+=motor_control_PID2(&MOTOR_RIGHT_PID,-encoder_data_dir_2,set_point_2);//右轮

    if(speed1_power>=0)
		{gpio_set_level(L_motor_ENABLE,1);}//左
		else{gpio_set_level(L_motor_ENABLE,0);}
		
		if(speed2_power>=0)
		{gpio_set_level(R_motor_ENABLE,0);}//右
		else{gpio_set_level(R_motor_ENABLE,1);}
    //设置PWM
    if(speed1_power>=5000)
    {
        speed1_power=5000;
    }else if(speed1_power<=100)
    {speed1_power=100;}
    if(speed2_power>=4000)
    {
        speed2_power=4000;
    }else if(speed2_power<=100)
    {speed2_power=100;}
//    tft180_show_int16(50,100,encoder_data_dir_1);
//    tft180_show_int16(50,120,encoder_data_dir_2);
    pwm_set_duty(L_motor_PWM,speed1_power);
    pwm_set_duty(R_motor_PWM,speed2_power);
     
}   

