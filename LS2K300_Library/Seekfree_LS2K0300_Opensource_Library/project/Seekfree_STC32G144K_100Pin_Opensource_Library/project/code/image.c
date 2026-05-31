/*
 * image.c
 *
 *  Created on: 2026年1月26日
 *      Author: fengyuling
 */
#include "image.h"


///*取绝对值*/
//int16 abs(int16 value)
//{
// if(value>=0) return value;
// else return -value;

//}
/*
函数名称：int16 limit(int16 x, int16 y)
功能说明：求x,y中的最小值
参数说明：
函数返回：返回两值中的最小值
修改时间：2022年9月8日
备    注：
example：  limit( x,  y)
 */
int16 min(int16 x, int16 y)
{
    return (x < y) ? x : y;
}
// 函数：返回两个数中的最大值
int16 max(int16 a, int16 b)
{
    return (a > b) ? a : b;
}
//限幅函数
int clip(int x, int low, int up)
{
    return x > up ? up : x < low ? low : x;
}

float fclip(float x, float low, float up)
{
    return x > up ? up : x < low ? low : x;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     求夹角 CYH-NYY
// 参数说明
// 返回参数
// 使用示例     local_angle_points(输入点集,输入点集数量,输出角集，点间距);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------

void local_angle_points(float pts_in[][2], int num, float angle_out[], int dist)
{
		int16 i = 0;
	  float dx1,dy1,dn1,dx2,dy2,dn2,c1,s1,c2,s2 ;
    for ( i = 0; i < num; i++)
	{
        if (i <= 0 || i >= num - 1)
					{
            angle_out[i] = 0;
            continue;
					}
         dx1 = pts_in[i][0] - pts_in[clip(i - dist, 0, num - 1)][0];
         dy1 = pts_in[i][1] - pts_in[clip(i - dist, 0, num - 1)][1];
         dn1 = sqrt(dx1 * dx1 + dy1 * dy1);
         dx2 = pts_in[clip(i + dist, 0, num - 1)][0] - pts_in[i][0];
         dy2 = pts_in[clip(i + dist, 0, num - 1)][1] - pts_in[i][1];
         dn2 = sqrt(dx2 * dx2 + dy2 * dy2);
         c1 = dx1 / dn1;
         s1 = dy1 / dn1;
         c2 = dx2 / dn2;
         s2 = dy2 / dn2;
        angle_out[i] = atan2(c1 * s2 - c2 * s1, c2 * c1 + s2 * s1);//警告替换过数学模型
    }
}
// 角度变化率非极大抑制   CYH-NYY
void nms_angle(float angle_in[], int num, float angle_out[], int kernel)
{
		uint8 i,j;
    int half = kernel / 2;
    for ( i = 0; i < num; i++) {
        angle_out[i] = angle_in[i];
        for ( j = -half; j <= half; j++) {
            if (fabs(angle_in[clip(i + j, 0, num - 1)]) > fabs(angle_out[i])) {
                angle_out[i] = 0;
                break;
            }
        }
    }
}
/**
* @brief 最小二乘法
* @param uint8 begin                输入起点
* @param uint8 end                  输入终点
* @param uint8 *border              输入需要计算斜率的边界首地址
*  @see CTest       Slope_Calculate(start, end, border);//斜率
* @return 返回说明
*     -<em>false</em> fail
*     -<em>true</em> succeed
*/
float Slope_Calculate(uint8 begin, uint8 end, uint8 *border)
{
    float xsum = 0, ysum = 0, xysum = 0, x2sum = 0;
    int16 i = 0;
    float result = 0;
    static float resultlast;

    for (i = begin; i < end; i++)
    {
        xsum += i;
        ysum += border[i];
        xysum += i * (border[i]);
        x2sum += i * i;

    }
    if ((end - begin)*x2sum - xsum * xsum) //判断除数是否为零
    {
        result = ((end - begin)*xysum - xsum * ysum) / ((end - begin)*x2sum - xsum * xsum);
        resultlast = result;
    }
    else
    {
        result = resultlast;
    }
    return result;
}

/**
* @brief 计算斜率截距
* @param uint8 start                输入起点
* @param uint8 end                  输入终点
* @param uint8 *border              输入需要计算斜率的边界
* @param float *slope_rate          输入斜率地址
* @param float *intercept           输入截距地址
*  @see CTest       calculate_s_i(start, end, r_border, &slope_l_rate, &intercept_l);
* @return 返回说明
*     -<em>false</em> fail
*     -<em>true</em> succeed
*/
void calculate_s_i(uint16 start, uint16 end, uint8 *border, float *slope_rate, float *intercept)
{
    uint16 i, num = 0;
    uint16 xsum = 0, ysum = 0;
    float y_average, x_average;

    num = 0;
    xsum = 0;
    ysum = 0;
    y_average = 0;
    x_average = 0;
    for (i = start; i < end; i++)
    {
        xsum += i;
        ysum += border[i];
        num++;
    }

    //计算各个平均数
    if (num)
    {
        x_average = (float)(xsum / num);
        y_average = (float)(ysum / num);

    }

    /*计算斜率*/
    *slope_rate = Slope_Calculate((uint8)start,(uint8)end,border);//斜率
    *intercept = y_average - (*slope_rate)*x_average;//截距
}





//****给图像加黑框****//
//
void Hei_Kuang(void)
{
		int j=0;
		int i=0;
    for(j=0;j<MT9V03X_H;j++)
    {
        mt9v03x_image[j][5]=0;
        mt9v03x_image[j][6]=0;
        mt9v03x_image[j][MT9V03X_W-5]=0;
        mt9v03x_image[j][MT9V03X_W-6]=0;
    }
    for( i=0;i<MT9V03X_W;i++)
    {
        mt9v03x_image[3][i]=0;
        mt9v03x_image[MT9V03X_H-5][i]=0;
    }
}


//
//-------------------------------------------------------------------------------------------------------------------
//***************对比度算法******************************//
//**************************************************** */
//**************************************************** */
uint8 reference_point;//动态参考点
uint8 reference_col=SEARCH_IMAGE_W/2;//动态参考列

uint8 white_max_point;//动态白点最大值
uint8 white_min_point;//动态白点最小值	

uint8 reference_contrast_ratio=20;//动态参考对比度
uint8 remote_distance[SEARCH_IMAGE_W];//白点远端距离
uint8 L_edge_line[SEARCH_IMAGE_H];//左边线点坐标
uint8 R_edge_line[SEARCH_IMAGE_H];//右边线点坐标
uint8 reference_col_line[SEARCH_IMAGE_H];//参考列坐标

uint8 loss_L=0;//左丢线次数
uint8 loss_R=0;//右丢线次数

uint8 stop=0;//停车
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     遍历寻找极值
// 参数说明      array_value：数组首地址  num0：起始位置  num1：结束位置  model：0找最小值 1找最大值
// 返回参数      极值
// 使用示例      find_extreme_value(数组首地址,起始位置,结束位置,0或1);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
uint8 find_extreme_value(uint8*array_value,uint8 num0,uint8  num1,uint8 model)
{
    uint8 i=0,temp=0,temp1=0,temp2=0,value=0;
    if(num0>num1){
        temp1=num0-num1;
        temp2=num1;
        array_value+=num0;
        value=*array_value;
        if(model)
        {
            for(i=0;i<=temp1;i++)
            {
               temp=*(array_value-i);
               if(temp>value) {temp2=num0-i;value=temp;}
            }
        }
        else{
            for(i=0;i<=temp1;i++)
            {
               temp=*(array_value-i);
               if(temp<value) {temp2=num0-i;value=temp;}
            }
        }
    }
    else{
        temp1=num1-num0;
        temp2=num0;
        array_value+=num0;
        value=*array_value;
        if(model)
        {
            for(i=0;i<=temp1;i++)
            {
               temp=*(array_value+i);
               if(temp>value) {temp2=num0+i;value=temp;}
            }
        }
        else{
            for(i=0;i<=temp1;i++)
            {
               temp=*(array_value+i);
               if(temp<value) {temp2=num0+i;value=temp;}
            }
        }
    }
    return temp2;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     寻找跳变点  
// 参数说明      array_value：数组首地址  num0：起始位置  num1：结束位置  jump_num：跳变阈值  model：0反向遍历 1正向遍历
// 返回参数      跳变点位置
// 使用示例      find_jump_point(数组首地址,起始位置,结束位置,跳变阈值,0或1);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
uint8 find_jump_point(uint8*array_value,uint8 num0,uint8  num1,uint8 jump_num,uint8 model)
{
    uint8 temp_jump_point=0;
    uint8 temp_data;
    uint8 i=0;
    if(model)
    {
        temp_jump_point=num0;
        for(i=0;i<(num0-num1);i++)
        {
            temp_data=abs(array_value[num0-i]-array_value[num0-i-1]);
            if(temp_data>jump_num)
            {
                temp_jump_point=(uint8)(num0-i);
                break;
            }
        }
       
    }
    else{
        temp_jump_point=num1;
        for(i=0;i<(num0-num1);i++)
        {
            temp_data=abs(array_value[num1+i]-array_value[num1+i+1]);
            if(temp_data>jump_num)
            {
                temp_jump_point=(uint8)(num1+i);
                break;
            }
        }
    }
    return temp_jump_point;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     连接两点
// 参数说明      array_value：数组首地址  num0：起始位置  num1：结束位置
// 返回参数      无
// 使用示例      connect_point(数组首地址,起始位置,结束位置);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void connect_point(uint8*array_value,uint8 num0,uint8  num1)
{
    uint8 i;
    float point_1=(float)array_value[num0];
    float point_2=(float)array_value[num1];
    float temp_slope=(point_2-point_1)/(num0-num1);

    for(i=0;i<(num0-num1);i++)
    {
        array_value[num0-i]=(int8)(temp_slope*i)+array_value[num0];
    }
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取参考点
// 参数说明      image：输入图像首地址
// 返回参数      无
// 使用示例      get_reference_point(输入图像首地址);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void get_reference_point(const uint8*image)
{
    int i;
    uint8 *p=(uint8 *)&image[(SEARCH_IMAGE_H-REFRENCEROW)*SEARCH_IMAGE_W];
    uint16 temp=0;
    uint32 temp1=0;
    temp=REFRENCEROW*SEARCH_IMAGE_W;
    for(i=0;(uint16)i<temp;i++)
    {
        temp1+=*(p+i);
    }
    reference_point=(uint8)(temp1/temp);
		
		if(reference_point<=BLACKPOINT)//停车条件
		{stop++;}
    white_max_point=(uint8)clip(reference_point*WHITMAXMUL/10, BLACKPOINT, 255);//动态白点最大值
    white_min_point=(uint8)clip(reference_point*WHITMINMUL/10, BLACKPOINT, 255);//动态白点最小值
}
//-----------------------------------------------------------------------------------------------------------------------
// 函数简介     获取参考列
// 参数说明      image：输入图像首地址
// 返回参数      无
// 使用示例      get_reference_line(输入图像首地址);
// 备注信息
//-----------------------------------------------------------------------------------------------------------------------
void get_reference_line(const uint8*image)
{
    int i,j;
    int col,row;
		uint8 row_start=SEARCH_IMAGE_H-1;//每一列起始寻找行
		uint8 col_start=clip(reference_col-10*CONTRASTOFFSET,1,SEARCH_IMAGE_W-1);
		uint8 col_end=clip(reference_col+10*CONTRASTOFFSET,1,SEARCH_IMAGE_W-1);
	
    int16 temp1=0,temp2=0,temp3=0;
    for(col=0;col<SEARCH_IMAGE_W;col++)   
    {
        remote_distance[col]=SEARCH_IMAGE_H-1;//数据清除还原最近端
    }

    for(col=col_start;col<col_end;col+=CONTRASTOFFSET)
    {
//				row_start=remote_distance[col-CONTRASTOFFSET]+REFERENCE_COL_SET;
//				row_start=clip(row_start,STOPROW,SEARCH_IMAGE_H-1);//起始行更新
        for(row=row_start;row>REFRENCEROW;row-=CONTRASTOFFSET)
        {
            temp1=*(image+row*SEARCH_IMAGE_W+col);
            temp2=*(image+(row-CONTRASTOFFSET)*SEARCH_IMAGE_W+col);
            if(temp2>white_max_point)
            {
                continue;
            }
            if(temp1<white_min_point)
            {
                remote_distance[col]=(uint8)row;
                break;
            }
            temp3=(temp1-temp2)*200/(temp1+temp2);
            if(temp3>reference_contrast_ratio||row==STOPROW)
            {
                remote_distance[col]=(uint8)row;
                break;
            }
//						ips200_draw_point(col,row,RGB565_GREEN);//搜线显示
        }
    }

    reference_col=find_extreme_value(remote_distance,10,SEARCH_IMAGE_W-10,0);//获取参考列+CONTRASTOFFSET
    reference_col=(uint8)clip(reference_col,1,SEARCH_IMAGE_W-2);
			

    //如果处于圆环状态,强制将参考列固定在右边
    if(yuan.state==3)//||yuanhuai==4
    {
        reference_col=100;
        for(i=0;i<SEARCH_IMAGE_H;i++)
        {
            reference_col_line[i]=reference_col;
        }
    }else
    {
        for(i=0;i<SEARCH_IMAGE_H;i++)
        {
            reference_col_line[i]=reference_col;
        }
    }
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     搜线函数
// 参数说明      image：输入图像首地址
// 返回参数      无
// 使用示例      search_line(输入图像首地址);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------

void search_line(const uint8*image)
{
    uint8 *p=(uint8 *)image[0];//输入图像首地址
    uint8  row_max=SEARCH_IMAGE_H-1;//搜索行范围
    uint8  row_min=STOPROW;//搜索行范围remote_distance[reference_point]
    uint8  col_max=SEARCH_IMAGE_W-CONTRASTOFFSET;//搜索列范围
    uint8  col_min=CONTRASTOFFSET;//搜索列范围 
    int16 leftstartcol=reference_col;//搜索左起始列
    int16 rightstartcol=reference_col;//搜索右起始列
    int16 leftendcol=col_min;//左终止边界列
    int16 rightendcol=SEARCH_IMAGE_W-CONTRASTOFFSET;//右终止边界列
    uint8 search_time=0;//单次搜索次数
		uint8 resolution =RESOLUTION;//搜线分辨率
    uint8 temp1=0,temp2=0;//临时变量存储图像数据
    int temp3=0;//临时变量存储对比度
    int leftstop=0,rightstop=0,stoppoint=0;//搜线自锁变量   
    int col,row;
		loss_L=0;//丢线次数清零
		loss_R=0;//丢线次数清零
    for(row=row_max;row>=row_min;row--)
    {
        L_edge_line[row]=col_min-CONTRASTOFFSET;//数据清除还原左边线点坐标
        R_edge_line[row]=col_max+CONTRASTOFFSET;//数据清除还原右边       
    }
    for(row=row_max;row>=row_min;row--)
    {
        p=(uint8 *)&image[row*SEARCH_IMAGE_W];//当前行首地址
        if(!leftstop)
        {
            search_time=2;
            do
            {
                if(search_time==1)
                {
                   leftstartcol=reference_col;
                   leftendcol=col_min;
										resolution =LOSS_RESOLUTION;//更改丢线时搜线分辨率
									
                }
                search_time--;
								//遍历一行中所有列搜边缘
                for(col=leftstartcol;col>=leftendcol+resolution;col-=resolution)
                {
                    temp1=*(p+col);//当前点
                    temp2=*(p+col-CONTRASTOFFSET);//获取对比点
										
                    if(temp1<white_min_point&&col==leftstartcol&&leftstartcol==reference_col)
                    {
                        leftstop=1;//如果起始点就是黑点，直接锁定边界，防止参考列在路径边界上时搜线失败																		
                        for(stoppoint=row;stoppoint>=STOPROW;stoppoint--)
                        {
                            L_edge_line[stoppoint]=col_min;                          
                        }
												
                        search_time=0;//停止搜线
                        break;
                    }
										if(col-CONTRASTOFFSET<=LOSS_COL_L)//对比点超出中止列，初次认为丢线
										{									
											if(search_time==0)//第二次搜线依然丢线
											{
													loss_L++;//丢线计数
													leftstartcol=(uint8)clip(col+SEARCHRANGE,col,col_max);//下一行起始列更新
													leftendcol=(uint8)clip(col-SEARCHRANGE,col_min,col);//下一行终止列更新
												}
											break;											
										}
                    if(temp1<white_min_point)//||col-CONTRASTOFFSET<=leftendcol
                    {
                        L_edge_line[row]=(uint8)col;
                       
                        break;
                    }
                    if(temp2>white_max_point)
                    {
                        continue;
                    }
                    temp3=(temp1-temp2)*200/(temp1+temp2);//对比度计算
                    
                    if(temp3>reference_contrast_ratio||col==col_min)
                    {
                        L_edge_line[row]=(uint8)(col-CONTRASTOFFSET);//边界点坐标赋值
											
                        leftstartcol=(uint8)clip(col+SEARCHRANGE,col,col_max);//下一行起始列更新
                        leftendcol=(uint8)clip(col-SEARCHRANGE,col_min,col);//下一行终止列更新
                        search_time=0;//停止搜线
                        break;
                    }
										
//										ips200_draw_point(col,row,RGB565_GREEN);//搜线显示
									
                }
                /* code */
								
            } while (search_time);
						resolution =RESOLUTION;//每一行分辨率还原						
        }
        if(!rightstop)
        {
            search_time=2;
            do
            {
                if(search_time==1)
                {
                   rightstartcol=reference_col;
                   rightendcol=col_max;
									 resolution =LOSS_RESOLUTION;//更改丢线时搜线分辨率
									
                }
                search_time--;								
                for(col=rightstartcol;col<=rightendcol-resolution;col+=resolution)
                {
                    temp1=*(p+col);//当前点
                    temp2=*(p+col+CONTRASTOFFSET);//获取对比点
                    if(temp1<white_min_point&&col==rightstartcol&&rightstartcol==reference_col)
                    {
                        rightstop=1;//如果起始点就是黑点，直接锁定边界，防止参考列在路径边界上时搜线失败
                        for(stoppoint=row;stoppoint>=STOPROW;stoppoint--)
                        {
                            R_edge_line[stoppoint]=col_max;
								
                        }
												
                        search_time=0;//停止搜线
                        break;
                    }
										
										if(col+CONTRASTOFFSET>=LOSS_COL_R)//对比点超出中止列，初次认为丢线
										{														
											if(search_time==0)//第二次搜线依然丢线
											{
												loss_R++;//丢线计数
                        rightstartcol=(uint8)clip(col-SEARCHRANGE,col_min,col);//下一行起始列更新
                        rightendcol=(uint8)clip(col+SEARCHRANGE,col,col_max);//下一行终止列更新
												
											}
											break;											
										}
										
                    if(temp1<white_min_point)//当前点是黑点
                    {
                        R_edge_line[row]=(uint8)col;
 
                        break;
                    }																				
                    if(temp2>white_max_point)//对比点是白点直接跳过
                    {
                        continue;
                    }
                    temp3=(temp1-temp2)*200/(temp1+temp2);//对比度计算
                    
                    if(temp3>reference_contrast_ratio||col==col_max)
                    {
                        R_edge_line[row]=(uint8)(col+CONTRASTOFFSET);//边界点坐标赋值
                        rightstartcol=(uint8)clip(col-SEARCHRANGE,col_min,col);//下一行起始列更新
                        rightendcol=(uint8)clip(col+SEARCHRANGE,col,col_max);//下一行终止列更新
                        search_time=0;//停止搜线
                        break;
											
                    }
//										ips200_draw_point(col,row,RGB565_GREEN);//搜线显示

                }
                /* code */
								
            } while (search_time);
							resolution =RESOLUTION;//每一行分辨率还原
        }
				
    }

}

uint8 cross_flag=0;//十字标志位
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     十字补线函数
// 参数说明      无
// 返回参数      无
// 使用示例      cross_analysis();
// 备注信息      在搜线函数后调用，分析是否出现十字路口，并对十字路口边界进行修正
//-------------------------------------------------------------------------------------------------------------------
void cross_analysis(void)
{
    int i;
    uint32 track_width=0;
    uint8 start_point;
    uint8 end_point;
		uint8* L=&L_edge_line[0];
		uint8* R=&R_edge_line[0];
    for(i=(MT9V03X_H*2/3);i>(MT9V03X_H/3);i--)
    {
        track_width+=(*(R+i)-*(L+i));      
    }

    if(track_width>(MT9V03X_W*(MT9V03X_H*4/15)))
    {
        cross_flag=1;
    }

    if(cross_flag==1)
    {
        start_point=find_jump_point(L_edge_line,MT9V03X_H-5,10,30,1)+2;//寻找左边界跳变点
        end_point=find_jump_point(L_edge_line,MT9V03X_H-5,30,30,0)-2;//寻找左边界跳变点反向
        connect_point(L_edge_line,start_point,end_point);

        start_point=find_jump_point(R_edge_line,MT9V03X_H-5,10,30,1)+2;//寻找右边界跳变点
        end_point=find_jump_point(R_edge_line,MT9V03X_H-5,30,30,0)-2;//寻找右边界跳变点
        connect_point(R_edge_line,start_point,end_point);
        if(track_width<(MT9V03X_W*(MT9V03X_H*3/15)))
        {
            cross_flag=0;
        }
    }
}




//圆环状态机相关变量
#define gray_buchang 0.2    //0.2
RingControl yuan={0};


//
//int16 w=0,jiaodu=0;
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     右圆环状态机
// 参数说明      bin_image：二值图像首地址  l_border：左边界数组首地址  r_border：右边界数组首地址  total_num_l：左边界点数量  total_num_r：右边界点数量  dir_l：左边界方向数组首地址  dir_r：右边界方向数组首地址  points_l：左边界点坐标数组首地址  points_r：右边界点坐标数组首地址
// 返回参数      无
// 使用示例      Yuan_Huan1(输入二值图像首地址,输入左边界数组首地址,输入右边界数组首地址,输入左边界点数量,输入右边界点数量,输入左边界方向数组首地址,输入右边界方向数组首地址,输入左边界点坐标数组首地址,输入右边界点坐标数组首地址);
// 备注信息      在搜线函数后调用，分析是否进入圆环，并记录
//              圆环状态，圆环A点坐标，圆环P点坐标，圆环斜率等信息，为后续圆环控制提供数据支持
//-------------------------------------------------------------------------------------------------------------------
void Yuan_Huan1(uint8 (*bin_image)[MT9V03X_W],uint8 *l_border, uint8 *r_border, uint16 total_num_l, uint16 total_num_r)
{
	  uint8 i;
		uint8 falg=0; //边界连续标志位 
		uint8 P_y_hig=0;
		uint8 border_min=0,border_max=188;
		float slope_rate = 0, intercept = 0;

		switch (yuan.state)
		{
			case 0:
			{
				falg=find_jump_point(l_border, MT9V03X_H-5, 15, 6, 1)+2;//左边界连续性
        yuan.A_y=find_jump_point(r_border, MT9V03X_H-5, 35, 25, 1)+2;//寻找A点跳变点
				P_y_hig=find_jump_point(r_border, 35, 15, 25, 0)+5;//寻找P点搜索终点
        yuan.P_y=find_extreme_value(r_border,yuan.A_y-5,P_y_hig,0);//从A_y点向上遍历找极小值(p点)
        //判断进入状态1，只有在A点下方才有意义，且P点与A点的距离不能太近（至少10像素），A点也不能太靠上（至少55行），以免误检
				if(loss_L<=55&&falg>=115&&ERR<50&&l_border[STOPROW+8]<=135
					&&l_border[STOPROW+8]>=20&&yuan.P_y&&yuan.A_y-yuan.P_y>=25&&yuan.A_y>=40
					&&yuan.A_y<=115)//误差比较小
				{		
	    			yuan.state=1;										
				}
				yuan.last_P_y=yuan.P_y;
			}
			break;
			
			case 1:
			{
				//遍历找A，P点
               yuan.A_y=find_jump_point(r_border, MT9V03X_H-5, 35, 25, 1)+2;//寻找A点跳变点
                yuan.P_y=find_extreme_value(r_border,yuan.A_y-5,yuan.last_P_y,0);//从A_y点向上到上一次P点位置遍历找极小值(p点)
        if(r_border[(int16)yuan.P_y]>=160)
				{
					if(r_border[(int16)yuan.last_P_y]<=160)	r_border[(int16)yuan.P_y]=r_border[(int16)yuan.last_P_y];
					else r_border[(int16)yuan.P_y]=110;
				}
				if(yuan.P_y<=110&&yuan.A_y>=116)//持续丢失A点，进入状态2
				{
						yuan.state=2;	
						yuan.time=0;
				}
				
				yuan.last_P_y=yuan.P_y;
				yuan.time++;
			}
            break;

            case 2:
            {
                 yuan.V_y=find_jump_point(r_border, MT9V03X_H-60, 20, 30, 0)-2;
               yuan.P_y=find_extreme_value(r_border,SEARCH_IMAGE_H-5,yuan.last_P_y,0);//从A_y点向上到上一次P点位置遍历找极小值(p点)
				if(yuan.V_y<=100&&yuan.V_y>=35&&yuan.P_y>=95&&yuan.P_y-yuan.V_y>=25)
                {
                    yuan.state=3;
                    yuan.gray_flag=1;
										yuan.gray_Z=0;
									yuan.time=0;
									yuan.last_V_y=yuan.V_y;
                }//判断进入状态3
                yuan.last_P_y=yuan.P_y;	
								yuan.time++;
            }
            break;

            case 3:
            {
                if(yuan.last_V_y==0)
                {yuan.V_y=find_jump_point(r_border, MT9V03X_H-60, 20, 30, 0)-2;}
                else{yuan.V_y=yuan.last_V_y;}
								yuan.V_y=clip(yuan.V_y,1,SEARCH_IMAGE_H-60);
                yuan.last_V_y=yuan.V_y;
								yuan.time++;
								
               if(yuan.gray_Z>=40)
                {
                    yuan.gray_Z=0;//角度积分清零
                    yuan.state=4;
										yuan.time=0;
                }   
            }
            break;

            case 4:
            {
                if(yuan.gray_Z>=185)
                {
                    yuan.gray_Z=0;//角度积分清零
                   yuan.state=5;
									yuan.time=0;
                }
								yuan.time++;
            }
            break;

            case 5:
            {
                if(yuan.gray_Z>=65)
                {
                    yuan.state=6;
                    yuan.V_y=0;
									yuan.time=0;
                }
								yuan.time++;
            }
            break;

            case 6:
            {
                 yuan.V_y=find_jump_point(r_border, MT9V03X_H-20, 25, 30, 0)-2;
                if(yuan.V_y>=70||r_border[SEARCH_IMAGE_H-30]<=180)
                {
                    yuan.state=0;
										yuan.time=0;
                }
								yuan.time++;
            }
            break;


		}
		yuan.last_P_y=yuan.P_y;
        yuan.last_P_x=yuan.P_x;
		
		            //调试显示
						if(Model==1)
						{
							ips200_show_int16(50,160,yuan.A_y);
							ips200_show_uint8(50,180,yuan.P_y);ips200_show_string(0,180,"P_y");
							ips200_show_uint8(70,180,yuan.last_P_y);
							ips200_show_uint8(50,200,yuan.V_y);
//         	 ips200_show_uint8(0,220,gray_Z);
							ips200_show_uint8(0,220,yuan.state);
			// 			ips200_show_uint8(50,80,V_x);
//			` 			ips200_show_uint8(50,80,P_x);
			
						}
        //状态反应
        switch (yuan.state)
        {
            case 1:
            {
              connect_point(r_border,yuan.A_y, yuan.P_y);//连接P点和A点，补全圆环边界
							if(yuan.time>=35)
							{yuan.state=0;yuan.time=0;}
            }
            break;
							
            case 2:
            {
                if(yuan.P_y<SEARCH_IMAGE_H-5)
							{
								connect_point(r_border,  SEARCH_IMAGE_H-5, yuan.P_y);	
							}
							if(yuan.time>=35)
							{yuan.state=0;yuan.time=0;}
            }
            break;

            case 3:
            {
              if(yuan.last_V_x==0)
							{yuan.V_x=r_border[(uint16)yuan.V_y]-2;}
							else{yuan.V_x=yuan.last_V_x;}	
							yuan.V_x=clip(yuan.V_x,SEARCH_IMAGE_W/2,(SEARCH_IMAGE_W*5)/6);					
							if(yuan.V_y<=110)
							{
							slope_rate=(yuan.V_y-(SEARCH_IMAGE_H-15))/(yuan.V_x-5);//计算斜率(右)
							intercept=(yuan.V_x-slope_rate*yuan.V_y);
							for (i = yuan.V_y; i < (SEARCH_IMAGE_H-20); i++)
							{
								l_border[i] = (float)(slope_rate * (i)+intercept);//y=kx+b
								l_border[i] = (float)clip(l_border[i], border_min, border_max);//限幅
							}
                   
							}
							yuan.last_V_x=yuan.V_x;
							if(yuan.time>=35)
							{yuan.state=0;yuan.time=0;}
            }
            break;

            case 4:
            {
							if(yuan.time>=200)
							{yuan.state=0;yuan.time=0;}
            }
            break;

            case 5:
            {
                for(i=STOPROW+10;i<=SEARCH_IMAGE_H-20-1;i++)
                {
                    l_border[i]=130-i;
                }
								if(yuan.time>=25)
								{yuan.state=0;yuan.time=0;}
            }
            break;

            case 6:
            {              
                connect_point(r_border,  SEARCH_IMAGE_H-5, yuan.V_y);
								if(yuan.time>=28)
								{yuan.state=0;yuan.time=0;}
            }
        }	
}

RingControl yuan1={0};
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     左圆环状态机
// 参数说明      bin_image：二值图像首地址  l_border：左边界数组首地址  r_border：右边界数组首地址  total_num_l：左边界点数量  total_num_r：右边界点数量  dir_l：左边界方向数组首地址  dir_r：右边界方向数组首地址  points_l：左边界点坐标数组首地址  points_r：右边界点坐标数组首地址
// 返回参数      无
// 使用示例      Yuan_Huan1(输入二值图像首地址,输入左边界数组首地址,输入右边界数组首地址,输入左边界点数量,输入右边界点数量,输入左边界方向数组首地址,输入右边界方向数组首地址,输入左边界点坐标数组首地址,输入右边界点坐标数组首地址);
// 备注信息      在搜线函数后调用，分析是否进入圆环，并记录
//              圆环状态，圆环A点坐标，圆环P点坐标，圆环斜率等信息，为后续圆环控制提供数据支持
//-------------------------------------------------------------------------------------------------------------------
void Yuan_Huan2(uint8 (*bin_image)[MT9V03X_W],uint8 *l_border, uint8 *r_border, uint16 total_num_l, uint16 total_num_r)
{
	     uint8 i;
//		float A_y=0;,j
//		float   A_x=0;
//		float P_y=0;
//		float	P_x=0;
//		float V_y=0;
//		float	V_x=0;
//        uint8 zuo_jizhi;
		uint8 falg=0; //边界连续标志位
            
//		uint16 start, end;//斜率计算起点和终点
        
		uint8 border_min=0,border_max=188;
		float slope_rate = 0, intercept = 0;

		switch (yuan.state)
		{
			case 0:
			{
				falg=find_jump_point(r_border, MT9V03X_H-5, 15, 6, 1)+2;//右边界连续性
//        zuo_jizhi=find_extreme_value(l_border,MT9V03X_H-10,STOPROW+20,0);&&falg>=110
        yuan1.A_y=find_jump_point(l_border, MT9V03X_H-10, 35, 25, 1)+2;//寻找A点跳变点
        yuan1.P_y=find_extreme_value(l_border,yuan1.A_y-5,20,1);//从A_y点向上遍历找极小值(p点)
//				ips200_show_uint8(0,240,falg);
//				ips200_show_uint8(0,260,loss_L);
        //判断进入状态1，只有在A点下方才有意义，且P点与A点的距离不能太近（至少10像素），A点也不能太靠上（至少55行），以免误检
				if(loss_R<=10&&falg>=115&&ERR<50&&yuan1.P_y
					&&yuan1.A_y-yuan1.P_y>=30&&yuan1.A_y>=45&&yuan1.A_y<=110)//误差比较小	&&r_border[STOPROW+8]<=100 &&r_border[STOPROW+8]>=40
				{		
	    			yuan1.state=1;										
				}
				yuan1.last_P_y=yuan1.P_y;
			}
			break;
			
			case 1:
			{
				//遍历找A，P点
               yuan1.A_y=find_jump_point(l_border, MT9V03X_H-5, 35, 25, 1)+2;//寻找A点跳变点
                yuan1.P_y=find_extreme_value(l_border,yuan1.A_y-5,yuan1.last_P_y,1);//从A_y点向上到上一次P点位置遍历找极小值(p点)
//        if(l_border[(int16)yuan.P_y]>=30)
//				{
//					if(l_border[(int16)yuan.last_P_y]>=30)	l_border[(int16)yuan.P_y]=l_border[(int16)yuan.last_P_y];
//					else l_border[(int16)yuan.P_y]=80;
//				}

				if(yuan1.P_y<=110&&yuan1.A_y>=110)//持续丢失A点，进入状态2
				{
						yuan1.state=2;	
						yuan1.time=0;
				}
				
				yuan1.last_P_y=yuan1.P_y;
				yuan1.time++;
			}
            break;

            case 2:
            {
                 yuan1.V_y=find_jump_point(l_border, MT9V03X_H-60, 20, 30, 0)-2;
               yuan1.P_y=find_extreme_value(l_border,SEARCH_IMAGE_H-5,yuan1.last_P_y,1);//从A_y点向上到上一次P点位置遍历找极小值(p点)
				if(yuan1.V_y<=100&&yuan1.V_y>=25&&yuan1.P_y>=95&&yuan1.P_y-yuan1.V_y>=25)
                {
                    yuan1.state=3;
                    yuan1.gray_flag=1;
										yuan1.gray_Z=0;
									yuan1.time=0;
									yuan1.last_V_y=yuan1.V_y;
                }//判断进入状态3
                yuan1.last_P_y=yuan1.P_y;	
								yuan1.time++;
            }
            break;

            case 3:
            {
                if(yuan1.last_V_y==0)
                {yuan.V_y=find_jump_point(l_border, MT9V03X_H-60, 20, 30, 0)-2;}
                else{yuan.V_y=yuan1.last_V_y;}
								yuan1.V_y=clip(yuan1.V_y,1,SEARCH_IMAGE_H-60);
                yuan1.last_V_y=yuan1.V_y;
								yuan1.time++;
               if(yuan1.gray_Z<=-40)
                {
                    yuan1.gray_Z=0;//角度积分清零
                    yuan1.state=4;
										yuan1.time=0;
                }   
            }
            break;

            case 4:
            {
                if(yuan1.gray_Z<=-185)
                {
                    yuan1.gray_Z=0;//角度积分清零
                   yuan1.state=5;
									yuan1.time=0;
                }
								yuan1.time++;
            }
            break;

            case 5:
            {
                if(yuan1.gray_Z<=-65)
                {
                    yuan1.state=6;
                    yuan1.V_y=0;
									yuan1.time=0;
                }
								yuan1.time++;
            }
            break;

            case 6:
            {
                 yuan1.V_y=find_jump_point(l_border, MT9V03X_H-20, 25, 30, 0)-2;
                if(yuan1.V_y>=70||l_border[SEARCH_IMAGE_H-30]>=10)
                {
                    yuan1.state=0;
										yuan1.time=0;
                }
								yuan1.time++;
            }
            break;


		}
		yuan1.last_P_y=yuan1.P_y;
        yuan1.last_P_x=yuan1.P_x;
//													ips200_show_int16(50,160,yuan1.A_y);
//							ips200_show_uint8(50,180,yuan1.P_y);
		            //调试显示
						if(Model==1)
						{
							ips200_show_int16(0,160,yuan1.A_y);
							ips200_show_uint8(0,180,yuan1.P_y);
							ips200_show_uint8(50,180,yuan1.P_x);
							ips200_show_uint8(0,200,yuan1.V_y);
//         	 ips200_show_uint8(0,220,gray_Z);
							ips200_show_uint8(0,220,yuan1.state);
			// 			ips200_show_uint8(50,80,V_x);
//			` 			ips200_show_uint8(50,80,P_x);
			
						}
        //状态反应
        switch (yuan1.state)
        {
            case 1:
            {
              connect_point(l_border,yuan1.A_y, yuan1.P_y);//连接P点和A点，补全圆环边界
							if(yuan1.time>=30)
							{yuan1.state=0;yuan1.time=0;}
            }
            break;
							
            case 2:
            {
                if(yuan1.P_y<SEARCH_IMAGE_H-5)
							{
								connect_point(l_border,  SEARCH_IMAGE_H-5, yuan1.P_y);	
							}
							if(yuan1.time>=30)
							{yuan1.state=0;yuan1.time=0;}
            }
            break;

            case 3:
            {
              if(yuan1.last_V_x==0)
							{yuan1.V_x=l_border[(uint16)yuan1.V_y]-2;}
							else{yuan1.V_x=yuan1.last_V_x;}	
							yuan1.V_x=clip(yuan1.V_x,SEARCH_IMAGE_W/6,SEARCH_IMAGE_W/2);					
							if(yuan1.V_y<=110)
							{
							slope_rate=(yuan1.V_y-(SEARCH_IMAGE_H-15))/(yuan1.V_x-5);//计算斜率(右)
							intercept=(yuan1.V_x-slope_rate*yuan1.V_y);
							for (i = yuan1.V_y; i < (SEARCH_IMAGE_H-20); i++)
							{
								r_border[i] = (float)(slope_rate * (i)+intercept);//y=kx+b
								r_border[i] = (float)clip(r_border[i], border_min, border_max);//限幅
							}
                   
							}
							yuan1.last_V_x=yuan1.V_x;
							if(yuan1.time>=30)
							{yuan1.state=0;yuan1.time=0;}
            }
            break;

            case 4:
            {
							if(yuan1.time>=180)
							{yuan1.state=0;yuan1.time=0;}
            }
            break;

            case 5:
            {
                for(i=STOPROW+10;i<=SEARCH_IMAGE_H-20-1;i++)
                {
                    r_border[i]=i;
                }
								if(yuan1.time>=25)
								{yuan1.state=0;yuan1.time=0;}
            }
            break;

            case 6:
            {              
                connect_point(l_border,  SEARCH_IMAGE_H-5, yuan1.V_y);
								if(yuan1.time>=26)
								{yuan1.state=0;yuan1.time=0;}
            }
        }	
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停车检测函数
// 参数说明     图像数组首地址
// 返回参数      无
// 使用示例      stop_diuxian(mt9v03x_image[0]);
// 备注信息      定时器调用检测
//------------------------------------------------------------------------
uint8 stop_flag=0;//斑马线停车标志位
void stop_diuxian(const uint8*image)
{
	int16 temp1,temp2,temp3;
	int col;
	uint8 stopcol_start=SEARCH_IMAGE_W/5;
	uint8 stopcol_end=SEARCH_IMAGE_W*4/5;
	uint8 stop_count;//斑马线跳变计数
	
	//斑马线检测
	for(col=stopcol_start;col<=stopcol_end-CONTRASTOFFSET;col++)
	{
		
		temp1=*(image+STOPCHECK_ROW*SEARCH_IMAGE_W+col);
		temp2=*(image+STOPCHECK_ROW*SEARCH_IMAGE_W+col+CONTRASTOFFSET);
		if(temp2>white_max_point)
		{
			continue;
		}
		if(temp1>white_max_point&&temp2<white_min_point)
		{
			stop_count++;
		}
		temp3=(temp1-temp2)*200/(temp1+temp2);
		if(temp3>reference_contrast_ratio)
		{
			stop_count++;
		}
		if(stop_count>20)
		{stop_flag=1;break;}
//		ips200_draw_point(col,STOPCHECK_ROW,RGB565_GREEN);//搜线显示
	}
	//出赛道外检测
	if(stop>=10)
	{
		stop_flag=1;
	}

	stop_count=0;
}

uint16 ZHONG_XIAN[SEARCH_IMAGE_H][2];//中线坐标数组
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     生成中线坐标数组
// 参数说明      无
// 返回参数      无
// 使用示例      Zhong_Xian();
// 备注信息      在搜线函数后调用，根据左右边线坐标生成中线坐标数组
//------------------------------------------------------------------------
void Zhong_Xian(void)
{
		int16 i=0;
    for( i=SEARCH_IMAGE_H-1;i>=STOPROW;i--)
    {
        //提取左右边线的坐标
        //计算中点
        ZHONG_XIAN[i][0]=(L_edge_line[i]+R_edge_line[i])/2;
        ZHONG_XIAN[i][1]=i;
    }
    //
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     画边界函数
// 参数说明      无
// 返回参数      无
// 使用示例      bianjie();
// 备注信息      在搜线函数后调用，根据左右边线坐标和中线坐标在屏幕上画出边界和中线
//-------------------------------------------------------------------------------------------------------------------
void bianjie(void)
{
    uint8 i=0;
    uint16 x_L;//
    uint16 y_L;
    uint16 x_R;//
    uint16 y_R;
    uint16 x,y;
    Zhong_Xian();//生成中线坐标数组  
 //    右边界（蓝色）
   for( i=STOPROW; i<SEARCH_IMAGE_H; i++)//resample_R
   {
        x_L = L_edge_line[i]; //L_border[i]
        y_L = i;//
        x_R = R_edge_line[i];///R_border[i]
        y_R = i;
       if (x_L < MT9V03X_W && y_L < MT9V03X_H)  // 边界过滤：确保坐标在屏幕范围内&&L_border[i]>1
       {
           ips200_draw_point(x_L, y_L, RGB565_RED);
           ips200_draw_point((x_L+1), y_L, RGB565_RED);
       }
       if (x_R < MT9V03X_W && y_R < MT9V03X_H)//&&R_border[i]>1
       {
           ips200_draw_point(x_R, y_R, RGB565_BLUE);
           ips200_draw_point((x_R-1), y_R, RGB565_BLUE);
       }
   }
//    //中线
    for( i=STOPROW; i<SEARCH_IMAGE_H; i++)
    {
         x = ZHONG_XIAN[i][0];
         y = ZHONG_XIAN[i][1];
        if (x < MT9V03X_W && y < MT9V03X_H)
        {
            ips200_draw_point(x, y, RGB565_MAGENTA);
        }
    }
	    for( i=STOPROW; i<SEARCH_IMAGE_H; i++)
    {
        ips200_draw_point(reference_col, i, RGB565_GREEN);
    }

}




/******************图像处理**********************************/


/********************求车身偏差******************/
int16 ERR=0;
int16 l_ERR=0;


//加权控制算法
//权重数组，前瞻点权重越大，误差对控制的影响越大

const uint8 Weight1[MT9V03X_H]=
{    	 
					 
				0, 0,0,0, 0,0,   0,0,0, 0, 
				0, 0, 0, 0, 0, 0, 0, 0, 0, 0,               
        0, 0, 0, 0, 0, 1, 1, 1, 1, 1,//
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1,                            
        1, 1, 1, 1, 1, 1, 3, 5, 5, 6,              
        7, 9, 11,12,12,15,17,19,21,21,                            
        19,17,12,11,10,9, 9, 7, 7, 5,
        3, 1, 1, 1, 1, 1, 1, 1, 1, 1,           
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1,              
        1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 
        0, 0, 0, 0, 0, 0,0,0, 0,  0,
				
			 
                     //图像最远端90 ——99 行权重       
        //
        
};



//---------------------------------------------------------------------------------------------------
// 函数简介     计算车身偏差    
// 参数说明      无
// 返回参数      车身权重偏差值
// 使用示例      Car_Err();
// 备注信息      在搜线函数后调用，根据中线坐标数组计算车身偏差，返回值有正负，注意数据类型
//-------------------------------------------------------------------------------------------------------------------
int16 Car_sum()
{
    int i;
    int16 err=0;
		int16 err_row_sum=0;
		int16 err_flag=0;
		int16 weight=0;
		uint8 quanzhong_row;
		uint8 weight_flag=1;
    float weight_count=0;
    //常规误差

    for(i=STOPROW+10;i<=MT9V03X_H-20;i++)//常规误差计算i=MT9V03X_H-20;i>=STOPROW+10;i--
    {	
				err_row_sum=MT9V03X_W/2-(R_edge_line[i]+L_edge_line[i])/2;
				if((R_edge_line[i]+L_edge_line[i])/2==94&&weight_flag==1)
				{
					weight+=Weight1[i];
					quanzhong_row=i;
					continue;
				}
				weight_flag=0;						
        err+=err_row_sum*Weight1[i];//误差乘以权重，前瞻点权重越大
        weight_count+=Weight1[i];//权重累加，最后除以权重总和，得到加权平均误差
        
    }
//		if(quanzhong_row>=70)
//		{
		err+=(MT9V03X_W/2-(R_edge_line[quanzhong_row+1]+L_edge_line[quanzhong_row+1])/2)*weight;
//		}else{weight=0;}
    err=err/(int16)(weight_count+weight);
		if(err<=DYNAMIC_ERR&&err>=-DYNAMIC_ERR){err=err*abs(err)/DYNAMIC_ERR;}
    return err;//注意此处，误差有正负，还有小数，注意数据类型
    
}
/********************方向PID控制*************************/
#define Duoji_ZhongZhi   1480//舵机中值，根据实际情况调整

float Kp_D=7.00f; //比例 85                 //1.1	//1.20f
float Kp_D2=0.00f;//平方比例
float Kd_D=21.85f; //微分   48            //0.20 //0.55f
float YKp=1.01f;//2.4//1.0f0.8f
float YKd=0.85f;//0.8,pwm1100,电池8.0 //1.2f	pwm1400,电池8.2

int16 Duoji_PWM=Duoji_ZhongZhi;
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     方向PID控制函数
// 参数说明      无
// 返回参数      无
// 使用示例      Rudder_dir();
// 备注信息      在搜线函数后调用，根据车身偏差计算舵机PWM值，并进行限幅，最后输出PWM控制舵机
//              注意PID参数的调整，权重数组的设计，以及误差计算方式都会对控制效果产生较大影响，需要根据实际情况进行调试和优化
//-------------------------------------------------------------------------------------------------------------------
void Rudder_dir(void)
{
   
    ERR=Car_sum();//计算车身偏差
    Duoji_PWM=Duoji_ZhongZhi+Kp_D*ERR+Kp_D2*ERR*abs(ERR)+Kd_D*(ERR-l_ERR);//+Kp_D2*ERR*abs(ERR)+Kd_D*(ERR-l_ERR)-(YKp*YERR+YKd*(YERR-l_YERR))

	//限幅		
    if(Duoji_PWM>=1660){Duoji_PWM=1660;}
    if(Duoji_PWM<=1330){Duoji_PWM=1330;}
    //舵机PWM设置
    pwm_set_duty(SERVO_MOTOR_PWM, Duoji_PWM);
    // 更新历史偏差
    l_ERR = ERR;
}


//------------------------------舵机测试函数-------------------------------
uint16 duoji_zhongzhi=700;
void Rudder_ceshi(void)
{
	pwm_set_duty(SERVO_MOTOR_PWM, Duoji_ZhongZhi);
//	for(duoji_zhongzhi=610;duoji_zhongzhi<=830;duoji_zhongzhi+=20)
//	{
//			pwm_set_duty(SERVO_MOTOR_PWM,  duoji_zhongzhi);
//			tft180_show_uint16(0,100,duoji_zhongzhi);
//			system_delay_ms(1000);
//	}
//	pwm_set_duty(SERVO_MOTOR_PWM,SERVO_DUTY(95));
//	system_delay_ms(1000);
//	pwm_set_duty(SERVO_MOTOR_PWM,SERVO_DUTY(50));
//	system_delay_ms(1000);
//	pwm_set_duty(SERVO_MOTOR_PWM,SERVO_DUTY(130));
//	system_delay_ms(1000);
}

void motor_sudu()
{
	if(yuan.state>=1){ pwm_set_duty(L_motor_PWM,1500); pwm_set_duty(R_motor_PWM,1500);}
	else if(ERR>=20||ERR<=-20){pwm_set_duty(L_motor_PWM,1600); pwm_set_duty(R_motor_PWM,1600);}
	else if((ERR<=3||ERR>=-3)&&remote_distance[reference_col]<20)
		{pwm_set_duty(L_motor_PWM,1700); pwm_set_duty(R_motor_PWM,1700);}
}






