/*
 * All_Init.c
 *
 *  Created on: 2026年3月13日
 *      Author: fengyuling
 */
#include "All_Init.h"
uint8 imu_flage = 0;//IMU初始化标志
//-------------------------------------------------------------------------------------------------------------------
void all_Init(void)
{
    
//    ips200_init();//屏幕初始化

    PID_Init(&MOTOR_LEFT_PID);
    PID_Init(&MOTOR_RIGHT_PID);
    ENCODER_Init();
    motor_Init();
   imu_flage = imu660ra_init();
   if(imu_flage)
   {
       ips200_show_string(40, 140, "IMU init f.");
   } else
   {
       ips200_show_string(40, 140, "IMU init s.");
   } 
		wireless_uart_init();
   //逐飞助手初始化
//    wireless_uart_init();//无线转串口模块 初始化
//    seekfree_assistant_init ();//逐飞助手 初始化
   
//    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIRELESS_UART);//逐飞助手接口初始化
// seekfree_assistant_camera_config(X_BOUNDARY, MT9V03X_H, x1_boundary, x2_boundary, x3_boundary, NULL, NULL, NULL);     // 图像发送时包含三条边线，边线只有横坐标   seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, mt9v03x_image[0], MT9V03X_W, MT9V03X_H);//逐飞助手图像信息配置函数
    // system_delay_ms(100);
//	wifi_spi_init("iQOO 12", "12345678");
//	wifi_spi_wifi_connect("iQOO 12", "12345678");

}


