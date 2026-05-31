#ifndef KEY__H__
#define KEY__H__

#include "headfile.h"
#define KEY1_PIN    P32  //左下
#define KEY2_PIN    B4  //按下
#define KEY3_PIN    B3  //左上
#define KEY4_PIN    B2  //右上

void key(void);
// void ParameterExchange(void);
// void EepromWrite(void);
// void EepromRead(void);
// void LoadDefaultParameters(void);


extern uint8 Model;
// extern uint8 grade_flag,go_flag,flag_xuan,ck_flag,show_flag,menu,plus,lose,Model; //调参标志位
#endif
