

#include "key.h"
// 使用联合体确保类型安全转换
typedef union 
{
    float f_val;
    uint8 bytes[4];
} FloatUnion;

typedef union 
{
    int32 i_val;
    uint8 bytes[4];
} Int32Union;

// 扩大缓冲区并添加类型标识
#define PARAM_COUNT 8  // 8个需要存储的参数
uint8 data_buff[1 + PARAM_COUNT * 5] = {0}; // [类型标记] + [类型+数据]*8

//开关状态变量
uint8 key1_status = 1;
uint8 key2_status = 1;
uint8 key3_status = 1;
uint8 key4_status = 1;
uint8 key5_status = 1;

//上一次开关状态变量
uint8 key1_last_status;
uint8 key2_last_status;
uint8 key3_last_status;
uint8 key4_last_status;
uint8 key5_last_status;

//开关标志位
uint8 key1_flag;
uint8 key2_flag;
uint8 key3_flag;
uint8 key4_flag;
uint8 key5_flag;

uint8 grade_flag=0;     //确认标志位
uint8 ck_flag = 0;
uint8 start_flag=0;     
uint8 go_flag = 0;		//发车标志位
uint8 flag_xuan=0; 		//圆环选择
uint8 show_flag=0;		//

uint8 Model = 0;//光标与数据选择
uint8 menu=0;
uint8 plus = 0;//加
uint8 lose = 0;//减

void key(void)
{      
	//使用此方法优点在于，不需要使用while(1) 等待，避免处理器资源浪费
	//保存按键状态
	key1_last_status = key1_status;
	key2_last_status = key2_status;
	key3_last_status = key3_status;
	key4_last_status = key4_status;
	
	//读取当前按键状态
	key1_status = gpio_get_level(IO_P32);
	key2_status = gpio_get_level(IO_PB4);
	key3_status = gpio_get_level(IO_PB3);
	key4_status = gpio_get_level(IO_PB2);
	//检测到按键按下之后  并放开置位标志位
	if(key1_status && !key1_last_status)    key1_flag = 1;    //左下
	if(key2_status && !key2_last_status)    key2_flag = 1;    //按下
	if(key3_status && !key3_last_status)    key3_flag = 1;    //左上
	if(key4_status && !key4_last_status)    key4_flag = 1; 	  //右上
	//标志位置位之后，可以使用标志位执行自己想要做的事件
	if(key1_flag==1)   
	{
		key1_flag = 0;//使用按键之后，应该清除标志位
       Model++;
		Model%=2;
		stop_flag=0;

	}
	if(key2_flag==1)   
	{
        Kp_D+=0.01f;
				ips200_show_float(100,180,Kp_D,2,2);
		key2_flag = 0;//使用按键之后，应该清除标志位

	}
	if(key3_flag==1)   
	{
        Kp_D-=0.01f;
		ips200_show_float(100,180,Kp_D,2,2);
		key3_flag = 0;//使用按键之后，应该清除标志位

	}
	if(key4_flag==1)   
	{
		Kd_D-=0.05f;//使用按键之后，应该清除标志位
        YKd+=0.05f;
	}

}
// void ParameterExchange(void)
// {
// 	if(grade_flag==1)
// 	{
// 		go_flag = 1;
// 	}
// 	if(plus==1)
// 	{
// 		switch(Model)
// 		{
// 			case 1:    set_point_1 += 10;                     break; 
// 			case 2:    p_motor_1 += 0.1;                      break; 
// 			case 3:    i_motor_1 += 0.1;                      break; 
// 			case 4:    ad_p += 0.1;                           break; 
// 			case 5:    ad_d += 0.1;							  break; 
// 			case 6:    GKD += 0.1;  		                  break;
// 			case 7:    p_motor_2 += 0.1;                      break; 
// 			case 8:    i_motor_2 += 0.1;                      break; 
// 			default:Model=1;                                  break;
// 		}
// 		plus=0;
// //		EepromWrite();
// 	}
// 	if(lose==1)
// 	{
// 		switch(Model)
// 		{
// 			case 1:    set_point_1 -= 10;                     break; 
// 			case 2:    p_motor_1 -= 0.1;                      break; 
// 			case 3:    i_motor_1 -= 0.1;                      break; 
// 			case 4:    ad_p -= 0.1;                           break; 
// 			case 5:    ad_d -= 0.1;							  break; 
// 			case 6:    GKD -= 0.1;  		                  break;
// 			case 7:    p_motor_2 -= 0.1;                      break; 
// 			case 8:    i_motor_2 -= 0.1;                      break; 			
// 			default:Model=1;                                  break;
// 		}
// 		lose=0; 
// //		EepromWrite();		
// 	}
// //	if(start_flag==1)
// //	{
// //		flag_xuan++;
// //		if(flag_xuan==5)	flag_xuan=1;
// //		start_flag = 0;
// //	}
// //	if(ck_flag==1)
// //	{
// //		chuku_flag++;
// //		if(chuku_flag==3)	chuku_flag=0;
// //		ck_flag = 0;
// //	}
// 	if(show_flag==1)
// 	{
// 		show_flag=0;
// 		menu++;
// 	}
// }
// /******************************************/
// /**************eeprom 写数据***************/
// /******************************************/
// void EepromWrite(void) 
// {
//     uint8 index = 0;
//     FloatUnion fu;
//     Int32Union iu;
    
//     // 版本标记
//     data_buff[index++] = 0xAA; // 标识新数据格式
    
//     // 存储p_motor_1 (float)
//     data_buff[index++] = 'f';  // 类型标记
//     fu.f_val = p_motor_1;
//     memcpy(&data_buff[index], fu.bytes, 4);
//     index += 4;
    
//     // 存储i_motor_1 (float)
//     data_buff[index++] = 'f';
//     fu.f_val = i_motor_1;
//     memcpy(&data_buff[index], fu.bytes, 4);
//     index += 4;
	
// 	// 存储p_motor_2 (float)
//     data_buff[index++] = 'f';  // 类型标记
//     fu.f_val = p_motor_2;
//     memcpy(&data_buff[index], fu.bytes, 4);
//     index += 4;
    
//     // 存储i_motor_2 (float)
//     data_buff[index++] = 'f';
//     fu.f_val = i_motor_2;
//     memcpy(&data_buff[index], fu.bytes, 4);
//     index += 4;
    
//     // 存储ad_p (float)
//     data_buff[index++] = 'f';
//     fu.f_val = ad_p;
//     memcpy(&data_buff[index], fu.bytes, 4);
//     index += 4;
    
//     // 存储ad_d (float)
//     data_buff[index++] = 'f';
//     fu.f_val = ad_d;
//     memcpy(&data_buff[index], fu.bytes, 4);
//     index += 4;
    
//     // 存储GKD (float)
//     data_buff[index++] = 'f';
//     fu.f_val = GKD;
//     memcpy(&data_buff[index], fu.bytes, 4);
//     index += 4;
    
//     // 存储set_point_1 (int32)
//     data_buff[index++] = 'i';
//     iu.i_val = set_point_1;
//     memcpy(&data_buff[index], iu.bytes, 4);
//     index += 4;

//     // 正确写入EEPROM
//     iap_erase_page(0x0000);  // 先擦除扇区
//     iap_write_bytes(0x0000, data_buff, sizeof(data_buff));
// }
// /*************************************************************************
// * 函数名称： Flash_Read
// * 功能说明： 读数据
// * 修改时间： 2025-8-7
// *************************************************************************/

// FloatUnion fu;
// Int32Union iu;
// void EepromRead(void) 
// {
// 	uint8 index = 1;
//     iap_read_bytes(0x0000, data_buff, sizeof(data_buff));
//     // 检查数据有效性
//     if(data_buff[0] != 0xAA) 
// 	{
//         // 无效数据，加载默认值
//         LoadDefaultParameters();
//         return;
//     }
  
//     // 读取p_motor_1
//     if(data_buff[index++] == 'f') 
// 	{
//         memcpy(fu.bytes, &data_buff[index], 4);
//         p_motor_1 = fu.f_val;
//         index += 4;
//     }
    
//     // 读取i_motor_1
//     if(data_buff[index++] == 'f') 
// 	{
//         memcpy(fu.bytes, &data_buff[index], 4);
//         i_motor_1 = fu.f_val;
//         index += 4;
//     }
	
// 	// 读取p_motor_2
//     if(data_buff[index++] == 'f') 
// 	{
//         memcpy(fu.bytes, &data_buff[index], 4);
//         p_motor_2 = fu.f_val;
//         index += 4;
//     }
    
//     // 读取i_motor_2
//     if(data_buff[index++] == 'f') 
// 	{
//         memcpy(fu.bytes, &data_buff[index], 4);
//         i_motor_2 = fu.f_val;
//         index += 4;
//     }
	
// 	// 读取ad_p
//     if(data_buff[index++] == 'f') 
// 	{
//         memcpy(fu.bytes, &data_buff[index], 4);
//         ad_p = fu.f_val;
//         index += 4;
//     }
    
//     // 读取ad_d
//     if(data_buff[index++] == 'f') 
// 	{
//         memcpy(fu.bytes, &data_buff[index], 4);
//         ad_d = fu.f_val;
//         index += 4;
//     }
	
// 	// 读取GKD
//     if(data_buff[index++] == 'f') 
// 	{
//         memcpy(fu.bytes, &data_buff[index], 4);
//         GKD = fu.f_val;
//         index += 4;
//     }

// 	 // 读取set_point_1
//     if(data_buff[index++] == 'i') 
// 	{
//         memcpy(iu.bytes, &data_buff[index], 4);
//         set_point_1 = iu.i_val;
//         index += 4;
//     }
// }

// void LoadDefaultParameters(void) 
// {
//     p_motor_1 = 9.0f;
//     i_motor_1 = 0.4f;
// 	p_motor_2 = 9.0f;
//     i_motor_2 = 0.35f;
//     ad_p = 1.45f;
//     ad_d = 2.2f;
//     GKD = 0.5f;
//     set_point_1 = 200;
// 	set_point_2 = 200;
// }
