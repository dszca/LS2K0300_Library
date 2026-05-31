/*********************************************************************************************************************
* STC32G144K Opensourec Library 即（STC32G144K 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2025 SEEKFREE 逐飞科技
*
* 本文件是STC32G144K开源库的一部分
*
* STC32G144K 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          MDK FOR C251
* 适用平台          STC32G144K
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者           备注
* 2025-11-20        大W            first version
********************************************************************************************************************/
#include "zf_common_headfile.h"
#include "headfile.h"
#define LED1                    (IO_P52 )
#define BEEP_PIN IO_P65
void pit_handler (void);
void pit1_handler (void);
void pit3_handler (void);
uint8 image_falge = 0;//图像处理标志

void main(void)
{
    clock_init(SYSTEM_CLOCK_96M); 				// 时钟配置及系统初始化<务必保留>
    debug_init();                       		// 调试串口信息初始化
    // 此处编写用户代码 例如外设初始化代码等

    // 此处编写用户代码 例如外设初始化代码等
		ips200_init();
		gpio_init(LED1, GPO, 0, GPO_PUSH_PULL);// LED1 初始化
    
    gpio_init(BEEP_PIN, GPO, 0, GPO_PUSH_PULL);
  //摄像头初始化
    ips200_show_string(0, 0, "mt9v03x init.");
	
		while(1)
    {
        system_delay_ms(100);   
        if(mt9v03x_init())
            ips200_show_string(0, 16, "mt9v03x reinit.");
        else
            break;
		// gpio_toggle_level(LED1);                                // 短延时快速闪灯表示异常			 
    }
    ips200_show_string(0, 16, "init success."); 
//		system_delay_ms(3000);
		all_Init();//外设初始化
		pit_ms_init(TIM0_PIT, 15, pit1_handler);// PIT 定时器初始化 20ms中断一次 用于图像处理计数
    pit_ms_init(PIT_CH, 10, pit_handler); // PIT 定时器初始化 30ms中断一次 用于编码器计数和陀螺仪数据采集	
    pit_ms_init(TIM2_PIT,100,pit3_handler);
    while(1)
    { 
			key();
			//测试处理速度
	//
    // seekfree_assistant_data_analysis();//逐飞助手数据解析函数，解析接收到的数据
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     PIT 的周期中断处理函数 这个函数将在 PIT 对应的定时器中断调用 详见 isr.c
// 参数说明     void
// 返回参数     void
// 使用示例     pit_handler();
//-------------------------------------------------------------------------------------------------------------------

void pit_handler (void)
{

    encoder_data_dir_1 = encoder_get_count(ENCODER_1);                  
    encoder_data_dir_2 = encoder_get_count(ENCODER_2);                  
    encoder_clear_count(ENCODER_1);                                		
    encoder_clear_count(ENCODER_2);
		motor_control();
//	ips200_show_int16(50,60,encoder_data_dir_1);
//	ips200_show_int16(50,180,encoder_data_dir_2);
	
//		  printf("%d,%d\n", encoder_data_dir_1,encoder_data_dir_2);
			
	

}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     PIT 的周期中断处理函数 这个函数将在 PIT 对应的定时器中断调用 详见 isr.c
// 参数说明     void
// 返回参数     void
// 使用示例     pit_handler();
//-------------------------------------------------------------------------------------------------------------------
uint16 c=0;
void pit1_handler (void)
{
	
  if(mt9v03x_finish_flag) //图像处理与舵机反应	
  {	
    get_reference_point(mt9v03x_image[0]);//获取动态参考点
    get_reference_line(mt9v03x_image[0]);///获取动态参考列
//		gpio_set_level(LED1,1);
    search_line(mt9v03x_image[0]);//搜线函数，获取边界坐标
//		gpio_set_level(LED1,0);
		Yuan_Huan1(mt9v03x_image[0],L_edge_line,R_edge_line,SEARCH_IMAGE_H,SEARCH_IMAGE_H);	
//		Yuan_Huan2(mt9v03x_image[0],L_edge_line,R_edge_line,SEARCH_IMAGE_H,SEARCH_IMAGE_H);
		if(yuan.state<1&&yuan1.state<1){cross_analysis();}//十字补线函数，分析是否出现十字路口，并对十字路口边界进行修正		
		Rudder_dir();
		//显示调试界面
		if(Model==1)
		{
			 ips200_displayimage03x(mt9v03x_image[0], 188, 120);
			 bianjie();//显示边界函数，根据边界坐标在屏幕上画出边界
		}			
    mt9v03x_finish_flag = 0;
  }
	
	 	

}

void pit3_handler()
{
  if(yuan.gray_flag==1||yuan1.gray_flag==1)
  {
    imu660ra_get_gyro();
//    if(imu660ra_gyro_z<=10&&imu660ra_gyro_z>=-10){imu660ra_gyro_z=0;}
     yuan.gray_Z += imu660ra_gyro_transition(imu660ra_gyro_z)*0.1; 
  }
	stop_diuxian(mt9v03x_image[0]);
	if(stop_flag==1)
	{
		i_motor_1=3.2;
		i_motor_2=3.2;
		set_point_1=0;
		set_point_2=0;
	}else if((yuan.state>=1&&yuan.state<=3)||yuan1.state>=1)
  {
    gpio_set_level(BEEP_PIN,1);
		 set_point_1 = 280;//左期望值
			set_point_2 = 280;//右期望值
  }else {gpio_set_level(BEEP_PIN,0);
		 set_point_1 = 320;//左期望值
			set_point_2 = 320;//右期望值		
	}
	
}
