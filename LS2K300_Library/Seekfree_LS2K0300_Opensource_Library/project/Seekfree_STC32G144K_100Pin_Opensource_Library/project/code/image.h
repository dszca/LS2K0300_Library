/*
 * image.h
 *
 *  Created on: 2026年1月26日
 *      Author: fengyuling
 */

#ifndef CODE_IMAGE_H_
#define CODE_IMAGE_H_

#include "headfile.h"
//方向向量数组

#define SERVO_MOTOR_L_MAX           (50 )                                       // 定义主板上舵机活动范围 角度
#define SERVO_MOTOR_R_MAX           (130)                                       // 定义主板上舵机活动范围 角度

#define SERVO_FREQ              (50 )                                           // 定义主板上舵机频率  请务必注意范围 50-300

#define SERVO_DUTY(x)         ((float)PWM_DUTY_MAX / (1000.0 / (float)SERVO_FREQ) * (0.5 + (float)(x) / 90.0))

//******************对比度算法*******************//
#define		SEARCH_IMAGE_H 	(120) 	//搜线图像高度
#define 	SEARCH_IMAGE_W	(188) 	//搜线图像宽度
#define 	REFERENCE_COL_SET	 10		//最长白列搜索的偏移量
#define 	WHITMAXMUL		13		//白点最大值基于参考点乘数（10为不放大）
#define 	WHITMINMUL		7		//白点最小值乘数（10为不放大）
#define		BLACKPOINT 		95		//黑点阈值
#define 	REFRENCEROW		 5		//参考行and//参考列搜行最远端
#define 	SEARCHRANGE 	3		//搜线半径
#define 	RESOLUTION  1 //丢线后的搜线分辨率
#define 	LOSS_RESOLUTION  3 //丢线后的搜线分辨率
#define 	STOPROW			10		//停车行
#define 	CONTRASTOFFSET	 3		//搜线对比偏移量
#define		LOSS_COL_L			4				//左丢线判定行
#define		LOSS_COL_R			183			//右丢线判定行

extern uint8 reference_point;//动态参考点
extern uint8 reference_col;//动态参考列
extern uint8 white_max_point;//动态白点最大值
extern uint8 white_min_point;//动态白点最小值	
extern uint8 reference_contrast_ratio;//动态参考对比度

extern uint8 loss_L;//左丢线次数
extern uint8 loss_R;//右丢线次数



extern uint8 remote_distance[SEARCH_IMAGE_W];//白点远端距离
extern uint8 L_edge_line[SEARCH_IMAGE_H];//左边线点坐标
extern uint8 R_edge_line[SEARCH_IMAGE_H];//右边线点坐标
extern uint8 reference_col_line[SEARCH_IMAGE_H];//参考列坐标

uint8 find_extreme_value(uint8*array_value,uint8 num0,uint8  num1,uint8 model);//寻找极值函数
uint8 find_jump_point(uint8*array_value,uint8 num0,uint8  num1,uint8 jump_num,uint8 model);//寻找跳变点函数
void connect_point(uint8*array_value,uint8 num0,uint8  num1);//连接点函数
void get_reference_point(const uint8*image);//获取动态参考点函数
void get_reference_line(const uint8*image);//获取动态参考列函数
void search_line(const uint8*image);//搜线函数
void cross_analysis(void);//十字补线函数

//****************圆环*******************************//
// ====================结构体封装====================
typedef struct {
    // 状态变量
    uint8  state;          // 圆环状态（0~6）
    uint8  time;          // 出圆环计时
    int16  gray_flag;      // 陀螺仪标志位
    float    gray_Z;         // 陀螺仪角度积分
    
    // 关键点坐标
    float    A_y, A_x;       // A点
    float    P_y, P_x;       // P点
    float    V_y, V_x;       // V点
    
    // 历史数据
    float    last_P_y;
    float    last_P_x;
    float    last_V_y;
    float    last_V_x;
} RingControl;



void Yuan_Huan1(uint8 (*bin_image)[MT9V03X_W],uint8 *l_border, uint8 *r_border, uint16 total_num_l, uint16 total_num_r);
void Yuan_Huan2(uint8 (*bin_image)[MT9V03X_W],uint8 *l_border, uint8 *r_border, uint16 total_num_l, uint16 total_num_r);
extern RingControl yuan;
extern RingControl yuan1;
//************************************************** */
//**********************图像显示函数*******************************//

void Hei_Kuang(void);//黑框
void Zhong_Xian(void);//中线
void bianjie(void);//显示边界
//**********************数学函数*******************************//

int16 min(int16 x, int16 y);
int16 max(int16 a, int16 b);

int clip(int x, int low, int up) ;
float fclip(float x, float low, float up);

void local_angle_points(float pts_in[][2], int num, float angle_out[], int dist);//求角度
void nms_angle(float angle_in[], int num, float angle_out[], int kernel);// 角度变化率非极大抑制   CYH-NYY

float Slope_Calculate(uint8 begin, uint8 end, uint8 *border);//最小二乘法计算边界斜率和截距
void calculate_s_i(uint16 start, uint16 end, uint8 *border, float *slope_rate, float *intercept);//计算边界斜率和截距
//void guai_mum(float Edge[][2], int num, float ang_out[],int *posi,int *if_zhi);
//************************控制函数**********************///
#define	 qianzhan	 70		//前瞻系数
#define  STOPCHECK_ROW   SEARCH_IMAGE_H/2  //斑马线检测行
#define  DYNAMIC_ERR     6//动态误差阈值
int16 Car_sum();
void Rudder_dir(void);
void motor_sudu(void);
void Rudder_ceshi(void);
void stop_diuxian(const uint8*image);
extern float Kp_D; //比例                  //1.1	//1.20f
extern float Kp_D2; //平方比例
extern float Kd_D; //微分               //0.20 //0.55f
extern float YKp; //2.4//1.0f
extern float YKd; //0.8,pwm1100,电池8.0 //1.2f	pwm1400,电池8.2
extern int16 ERR;
extern uint8 stop_flag;
#endif /* CODE_IMAGE_H_ */

