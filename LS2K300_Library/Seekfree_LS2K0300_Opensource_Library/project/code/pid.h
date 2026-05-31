#ifndef PID_H // 头文件保护开始
#define PID_H // 头文件保护宏

#include "zf_common_headfile.hpp" // 引入逐飞通用头文件(硬件/类型)

class IncrementalPIDController // 增量式串级PID控制器
{ // 类体开始
public: // 公有成员
    // 输出与测量
    float Speed_Goal_l = 0.0f; // 左轮目标速度，单位：编码器计数/控制周期，方向环差速映射后的结果
    float Speed_Goal_r = 0.0f; // 右轮目标速度，单位：编码器计数/控制周期，方向环差速映射后的结果
    int pwml = 0;              // 左轮 PWM 输出，单位：占空比计数值，范围受 speed_base 限制
    int pwmr = 0;              // 右轮 PWM 输出，单位：占空比计数值，范围受 speed_base 限制
    int encoder_left = 0;      // 左编码器本周期计数，单位：控制周期内脉冲数，读取后即清零
    int encoder_right = 0;     // 右编码器本周期计数，单位：控制周期内脉冲数，读取后即清零
    int encoder_all = 0;       // 左右编码器平均值，单位：控制周期内脉冲数，用于整车平均速度观察

    // 采样速度并更新编码器计数（会清零编码器计数）
    void Speed_Measure(); // 采样速度：当前在 2ms 内环调用，直接使用 2ms 编码器增量口径
    // 串级 PID：目标角速度 -> 转向差速 -> 左右轮目标速度 -> 电机 PWM（增量式）
    void madasudu(float temp); // 2ms 内环主计算入口：角速度环 + 速度环

private: // 私有成员
    float last_err_l = 0.0f;     // 左速度环上一帧误差 e(k-1)
    float last_err2_l = 0.0f;    // 左速度环上上帧误差 e(k-2)
    float last_err_r = 0.0f;     // 右速度环上一帧误差 e(k-1)
    float last_err2_r = 0.0f;    // 右速度环上上帧误差 e(k-2)
    float last_yaw_rate_err = 0.0f; // 上一拍角速度误差 e(k-1)，单位：IMU Z 轴原始角速度计数，仅在 2ms 角速度环内部使用
    float yaw_rate_err_i = 0.0f;    // 角速度环积分累加值，单位：IMU Z 轴原始角速度计数的离散累计，仅在 2ms 角速度环内部使用
}; // 类体结束

// 方向外环：8ms 周期把图像偏差转换为目标角速度，供 2ms 角速度环读取
void update_direction_outer_loop_8ms();

extern IncrementalPIDController incremental_pid; // 全局PID实例(在pid.cpp定义)

#endif // 头文件保护结束
