#include "pid_fuzzy.h" // 引入模糊PID声明
#include <cmath> // 引入数学函数(fabsf)

extern zf_driver_encoder encoder_dir_1; // 左轮编码器实例(外部定义)
extern zf_driver_encoder encoder_dir_2; // 右轮编码器实例(外部定义)

class PIDController // 纯跟踪误差类前向声明
{ // 类体开始
public: // 公有接口
    void get_error(void); // 计算纯跟踪误差并写入全局 error
}; // 类体结束
static PIDController g_pid; // 复用你已有的纯跟踪误差计算接口
extern float error;         // 纯跟踪误差(由 PIDController::get_error 写入)

extern float P_fx;               // 方向环P系数
extern float D_fx;               // 方向环D系数
extern float P_fx1;              // 速度环P系数
extern float I_fx1;              // 速度环I系数
extern float D_fx1;              // 速度环D系数
extern float Speed_Diffen_xishu; // 转向到差速的缩放系数
extern float Speed_Goal;         // 基准目标速度
extern float Speed_Goal_l;       // 左轮目标速度(含差速)
extern float Speed_Goal_r;       // 右轮目标速度(含差速)
extern int speed_base;           // PWM/速度输出限幅
extern float Det_True;           // 当前误差(显示/调试)
extern float speed_act;          // 当前速度估计(左右均值)

static inline float clampf(float v, float lo, float hi) // 浮点限幅
{ // 函数体开始
    if(v < lo) return lo; // 低于下限夹紧
    if(v > hi) return hi; // 高于上限夹紧
    return v; // 在范围内则返回
} // 函数体结束

static inline float calc_i_delta(float err, int pwm_now, int pwm_limit, float ki)
{
    const float kIntegralDeadband = 15.0f;   // 积分死区（单位：每5ms编码器计数误差）：进入目标附近后停止继续积分
    const float kIntegralDeltaMax = 2.0f;    // 单拍积分最大增量（单位：PWM）：限制 I 项每 5ms 增长速度，避免几百毫秒内顶满

    // 模糊 PID 分支也恢复为正常增量式 I 项，避免以后切换分支时行为不一致。
    if(std::fabs(err) <= kIntegralDeadband)
    {
        return 0.0f; // 进入目标附近后不再继续积分，防止“平均速度看着到了，I 还在往上加”
    }

    if((pwm_now >= pwm_limit && err > 0.0f) || (pwm_now <= -pwm_limit && err < 0.0f))
    {
        return 0.0f;
    }

    float i_delta = ki * err; // 正常增量式 PID 的 I 项：仍然使用当前误差直接参与本周期增量
    if(i_delta > kIntegralDeltaMax)
    {
        i_delta = kIntegralDeltaMax;
    }
    else if(i_delta < -kIntegralDeltaMax)
    {
        i_delta = -kIntegralDeltaMax;
    }
    return i_delta;
}

static inline void fuzzy_membership_5(float x, float mu[5]) // 五隶属度函数
{ // 函数体开始
    // x in [-1,1], sets: NB, NS, ZO, PS, PB
    mu[0] = (x <= -1.0f) ? 1.0f : (x < -0.5f ? (-0.5f - x) / 0.5f : 0.0f); // NB
    mu[1] = (x >= -1.0f && x <= 0.0f) ? (1.0f - fabsf(x + 0.5f) / 0.5f) : 0.0f; // NS
    mu[2] = (fabsf(x) <= 0.5f) ? (1.0f - fabsf(x) / 0.5f) : 0.0f; // ZO
    mu[3] = (x >= 0.0f && x <= 1.0f) ? (1.0f - fabsf(x - 0.5f) / 0.5f) : 0.0f; // PS
    mu[4] = (x >= 1.0f) ? 1.0f : (x > 0.5f ? (x - 0.5f) / 0.5f : 0.0f); // PB
} // 函数体结束

static inline float fuzzy_infer(const float muE[5], const float muDE[5], const int table[5][5]) // 模糊推理
{ // 函数体开始
    float num = 0.0f; // 加权输出分子
    float den = 0.0f; // 权重分母
    for(int i=0;i<5;i++) // 遍历误差隶属度
    { // 外层循环开始
        for(int j=0;j<5;j++) // 遍历误差变化隶属度
        { // 内层循环开始
            float w = muE[i] * muDE[j]; // 当前规则权重
            num += w * table[i][j]; // 累加加权输出
            den += w; // 累加权重
        } // 内层循环结束
    } // 外层循环结束
    return (den > 1e-6f) ? (num / den) : 0.0f; // 归一化输出
} // 函数体结束

FuzzyPIDController fuzzy_pid; // 模糊PID实例

void FuzzyPIDController::Speed_Measure(float) // 采样编码器速度
{ // 函数体开始
    // 读取编码器增量并清零，用于当前控制周期的速度估计
    encoder_left = encoder_dir_1.get_count(); // 左轮计数
    encoder_right = encoder_dir_2.get_count(); // 右轮计数
    encoder_dir_1.clear_count(); // 清零左计数
    encoder_dir_2.clear_count(); // 清零右计数

    speed_act = (encoder_left + encoder_right) * 0.5f; // 速度估计=左右均值
} // 函数体结束

void FuzzyPIDController::madasudu() // 模糊串级PID主计算
{ // 函数体开始
    // 1) 纯跟踪误差
    // 2) 模糊调参得到方向环 kp/kd
    // 3) 方向环输出 steer，再换算左右轮目标速度
    // 4) 速度环恢复为正常增量式 PID：P 用误差差分，I 用当前误差，D 用二阶差分
    const float err_scale = 80.0f; // 误差归一化尺度
    const float derr_scale = 40.0f; // 误差变化归一化尺度
    const float kp_step = 0.25f; // kp 调整步进
    const float kd_step = 0.05f; // kd 调整步进
    const float kp_min = 0.5f; // kp 下限
    const float kp_max = 8.0f; // kp 上限
    const float kd_min = 0.0f; // kd 下限
    const float kd_max = 6.0f; // kd 上限

    if((Speed_Goal > -1e-3f) && (Speed_Goal < 1e-3f))
    {
        Speed_Goal = 0.0f;
        Speed_Goal_l = 0.0f;
        Speed_Goal_r = 0.0f;
        Det_True = 0.0f;

        pwml = 0;
        pwmr = 0;

        last_track_err = 0.0f;
        last_err_l = 0.0f;
        last_err2_l = 0.0f;
        last_err_r = 0.0f;
        last_err2_r = 0.0f;
        return;
    }

    g_pid.get_error(); // 调用纯跟踪误差计算
    float track_err = error; // 读取误差
    Det_True = track_err; // 保存误差用于显示/调试

    float d_err = track_err - last_track_err; // 误差一阶差分
    last_track_err = track_err; // 更新历史误差

    float e_n = clampf(track_err / err_scale, -1.0f, 1.0f); // 误差归一化
    float de_n = clampf(d_err / derr_scale, -1.0f, 1.0f); // 误差变化归一化

    float muE[5], muDE[5]; // 存放隶属度
    fuzzy_membership_5(e_n, muE); // 计算误差隶属度
    fuzzy_membership_5(de_n, muDE); // 计算误差变化隶属度

    static const int kp_table[5][5] = { // kp 规则表
        {  2,  2,  1,  0,  0}, // NB
        {  2,  1,  1,  0, -1}, // NS
        {  1,  1,  0, -1, -1}, // ZO
        {  2,  1,  1,  0, -1}, // PS
        {  2,  2,  1,  0,  0}  // PB
    }; // kp 规则表结束
    static const int kd_table[5][5] = { // kd 规则表
        {  2,  1,  0,  1,  2}, // NB
        {  2,  1,  0,  1,  2}, // NS
        {  2,  1,  0,  1,  2}, // ZO
        {  2,  1,  0,  1,  2}, // PS
        {  2,  1,  0,  1,  2}  // PB
    }; // kd 规则表结束

    float kp_adj = fuzzy_infer(muE, muDE, kp_table) * kp_step; // 模糊推理得到 kp 调整量
    float kd_adj = fuzzy_infer(muE, muDE, kd_table) * kd_step; // 模糊推理得到 kd 调整量

    float kp = clampf(P_fx + kp_adj, kp_min, kp_max); // 方向环 kp
    float kd = clampf(D_fx + kd_adj, kd_min, kd_max); // 方向环 kd

    float steer = -(kp * track_err + kd * d_err); // 方向环输出(符号与原逻辑一致)

    float diff = Speed_Diffen_xishu * steer; // 转向量换算成差速
    Speed_Goal_l = Speed_Goal - diff; // 左轮目标速度
    Speed_Goal_r = Speed_Goal + diff; // 右轮目标速度

    Speed_Goal_l = clampf(Speed_Goal_l, -speed_base, speed_base); // 左轮目标限幅
    Speed_Goal_r = clampf(Speed_Goal_r, -speed_base, speed_base); // 右轮目标限幅

    float err_l = Speed_Goal_l - encoder_left; // 左轮速度误差
    float err_r = Speed_Goal_r - encoder_right; // 右轮速度误差

    float delta_l = P_fx1 * (err_l - last_err_l)
                  + calc_i_delta(err_l, pwml, speed_base, I_fx1)
                  + D_fx1 * (err_l - 2.0f * last_err_l + last_err2_l); // 左轮 PWM 增量
    float delta_r = P_fx1 * (err_r - last_err_r)
                  + calc_i_delta(err_r, pwmr, speed_base, I_fx1)
                  + D_fx1 * (err_r - 2.0f * last_err_r + last_err2_r); // 右轮 PWM 增量

    pwml += (int)delta_l; // 左轮 PWM 按正常增量式 PID 累加
    pwmr += (int)delta_r; // 右轮 PWM 按正常增量式 PID 累加

    last_err2_l = last_err_l; // 更新左轮e(k-2)
    last_err_l = err_l; // 更新左轮e(k-1)
    last_err2_r = last_err_r; // 更新右轮e(k-2)
    last_err_r = err_r; // 更新右轮e(k-1)

    if(pwml > speed_base) pwml = speed_base; // 左PWM上限
    if(pwml < -speed_base) pwml = -speed_base; // 左PWM下限
    if(pwmr > speed_base) pwmr = speed_base; // 右PWM上限
    if(pwmr < -speed_base) pwmr = -speed_base; // 右PWM下限
} // 函数体结束
