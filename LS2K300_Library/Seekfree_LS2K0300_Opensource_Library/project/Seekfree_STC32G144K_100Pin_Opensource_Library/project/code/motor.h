/*
 * motor.h
 *
 *  Created on: 2026年3月10日
 *      Author: fengyuling
 */
#include "headfile.h"
#ifndef CODE_MOTOR_H_
#define CODE_MOTOR_H_

#define L_motor_PWM     (PWMB_CH2_P75)
#define R_motor_PWM     (PWMB_CH4_P77)

#define L_motor_ENABLE  (IO_P74)
#define R_motor_ENABLE  (IO_P76)

#define PIT_CH                          (TIM1_PIT )                 // 使用的周期中断编号 如果修改 需要同步对应修改周期中断编号与 isr.c 中的调用

#define ENCODER_1                   (PWMA_ENCODER)
#define ENCODER_1_A                 (PWMA_ENCODER_CH1P_P60)
#define ENCODER_1_B                 (PWMA_ENCODER_CH2P_P62)

#define ENCODER_2                   (PWMC_ENCODER)
#define ENCODER_2_A                 (PWMC_ENCODER_CH1P_P40)
#define ENCODER_2_B                 (PWMC_ENCODER_CH2P_P42)

#define SERVO_MOTOR_PWM                 (PWME_CH1P_PA0) // 定义主板上舵机对应引脚                    
typedef struct PID//定义结构体
{
    int32 LastError_1;    //Error[-1]  当前误差
    int32 PrevError_1;    //Error[-2]  上次误差
    int32 LastError_2;    //Error[-1]
    int32 PrevError_2;    //Error[-2]
} PID;

void motor_Init(void);
void PID_Init(PID *sptr);
void ENCODER_Init(void);

float motor_control_PID1(PID *sptr,int16 encoder_L,int32 set_point_1);
float motor_control_PID2(PID *sptr,int16 encoder_R,int32 set_point_2);

void motor_control(void);


extern PID MOTOR_LEFT_PID,MOTOR_RIGHT_PID;//定义左右轮结构体变量
extern int16 encoder_data_dir_1;
extern int16 encoder_data_dir_2;   
extern int32 speed1_power ;//左pwm输出值
extern int32 speed2_power;//右pwm输出值 
extern int32 set_point_1 ;//左期望值
extern int32 set_point_2 ;//右期望值
extern float i_motor_1;
extern float i_motor_2;
#endif /* CODE_MOTOR_H_ */
