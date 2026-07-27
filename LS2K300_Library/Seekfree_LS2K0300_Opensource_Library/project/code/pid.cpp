#include "pid.h" // 引入PID控制器声明与外部变量声明
#include <cmath> // 数学函数：fabsf

extern zf_driver_encoder encoder_dir_1; // 左轮编码器实例(来自全局定义)
extern zf_driver_encoder encoder_dir_2; // 右轮编码器实例(来自全局定义)
extern volatile float g_error_snapshot; // 纯跟踪误差快照：由图像线程每帧更新一次，控制线程只读取该稳定值
extern volatile float g_gyro_z_snapshot; // 当前 2ms 控制周期采样的 IMU Z 轴角速度原始值：由内环控制回调固定更新
extern volatile float g_yaw_rate_target_snapshot; // 当前 8ms 方向外环输出的目标角速度：供 2ms 角速度环直接读取
extern volatile float g_yaw_rate_target_raw_snapshot; // 当前 8ms 方向外环限幅后的原始目标角速度：供示波器判断目标链路
extern volatile uint8_t g_red_trigger_pid_brake_active; // 红块触发 PID 刹停锁定：1=目标速度为 0 时仍进入速度环主动压速，0=原停车清零语义
extern uint8_t g_assistant_disconnect_direction_outer; // 角速度环单独联调开关：1 时临时断开方向外环，改为手动目标角速度
extern float g_assistant_yaw_rate_target; // 上位机手动目标角速度：断开方向外环时直接作为角速度环设定值
extern uint8_t g_assistant_speed_loop_tune_enable; // 速度环单独联调开关：1 时断开图像速度决策和方向差速，只用手动目标速度调左右速度环
extern float g_assistant_speed_loop_target; // 上位机手动目标速度，单位：编码器计数/2ms 控制周期口径，仅在速度环单调模式下生效

extern float P_fx;               // 方向环P系数(误差→转向)
extern float P_fx2;              // 方向环二次项系数：用于 e*abs(e)*Kp2，大误差时额外增强转向力度
extern float D_fx;               // 方向环D系数：用于 (当前图像偏差-上一次图像偏差) 项
extern float P_fx_curve;         // 弯道方向环 P：普通巡线分段 PID blend=1 时使用
extern float D_fx_curve;         // 弯道方向环 D：普通巡线分段 PID blend=1 时使用
extern volatile float g_curve_pid_blend_snapshot; // 分段 PID 混合快照：0=普通巡线参数，1=弯道参数
extern volatile uint8_t g_curve_diff_active_snapshot; // 弯道差速滞回快照：1 时差速系数使用弯道档
extern float P_gyro;             // 角速度环P系数：目标角速度误差到 steer 的主增益
extern float I_gyro;             // 角速度环I系数：用于消除持续存在的转向角速度静差
extern float D_gyro;             // 角速度环D系数：抑制角速度环快速振荡
extern float gyro_target_scale;  // 外环转向量到目标角速度的缩放系数：用于把旧方向环量纲映射到 IMU Z 轴原始计数量纲
extern float P_gyro_curve;       // 弯道角速度环 P：普通巡线满弯滞回打开后替代 P_gyro
extern float I_gyro_curve;       // 弯道角速度环 I：普通巡线满弯滞回打开后替代 I_gyro
extern float D_gyro_curve;       // 弯道角速度环 D：普通巡线满弯滞回打开后替代 D_gyro
extern float gyro_target_scale_curve; // 弯道目标角速度缩放：普通巡线满弯滞回打开后替代 gyro_target_scale
extern float g_yaw_rate_target_limit_abs; // 目标角速度绝对值限幅：限制图像外环/手动目标进入 2ms 角速度环前的最大幅值
extern float g_direction_outer_d_err_limit_px; // 方向外环 D 项单拍误差变化限幅
extern float P_fx1;              // 速度环P系数(速度误差→PWM增量),左
extern float I_fx1;              // 速度环I系数(持续误差积分增益)
extern float D_fx1;              // 速度环D系数(速度误差差分)
extern float P_fx3;              // 速度环P系数(速度误差→PWM增量)，右
extern float I_fx3;              // 速度环I系数(持续误差积分增益)
extern float k_jia;
extern float k_jian;
extern float k_jia_curve;        // 弯道加速侧差速系数：普通巡线满弯滞回打开后替代 k_jia
extern float k_jian_curve;       // 弯道减速侧差速系数：普通巡线满弯滞回打开后替代 k_jian
extern float D_fx3;
extern float Speed_Diffen_xishu; // 转向输出到差速的缩放系数
extern float Speed_Diffen_xishu_curve; // 弯道差速系数：普通巡线满弯滞回打开后替代 Speed_Diffen_xishu
extern float Speed_Goal;         // 基准目标速度
extern float Speed_Goal_l;       // 左轮目标速度(含差速)
extern float Speed_Goal_r;       // 右轮目标速度(含差速)
extern int speed_base;           // PWM/速度输出上限
extern float Det_True;           // 当前误差(用于显示/调试)
extern float speed_act;          // 当前速度估计(左右均值)

static float g_last_track_err_8ms = 0.0f; // 8ms 方向外环上一拍误差：仅供方向环 D 项使用，不参与 2ms 内环
static constexpr float kDirectionErrorDeadbandPx = 0.0f; // 方向外环误差死区（单位：图像横向误差像素）：绝对值小于该值时不输出转向目标，用于抑制直道小误差抖动

static inline float clampf(float v, float lo, float hi) // 浮点限幅函数
{ // 函数体开始
    if(v < lo) return lo; // 小于下限则夹到下限
    if(v > hi) return hi; // 大于上限则夹到上限
    return v; // 在范围内则原样返回
} // 函数体结束

static inline float clamp_yaw_rate_target(float target)
{
    if(g_yaw_rate_target_limit_abs <= 0.0f)
    {
        return target; // 限幅参数小于等于 0 时关闭目标角速度限幅，便于临时回退验证
    }
    return clampf(target, -g_yaw_rate_target_limit_abs, g_yaw_rate_target_limit_abs); // 目标角速度上下限对称，保持左右转向力度一致
}

static inline float set_yaw_rate_target_8ms(float target)
{
    const float limited_target = clamp_yaw_rate_target(target); // 方向外环目标角速度统一限幅后写入快照
    g_yaw_rate_target_raw_snapshot = limited_target;
    g_yaw_rate_target_snapshot = limited_target;
    return limited_target;
}

static inline void reset_track_error_history_8ms(float track_err)
{
    g_last_track_err_8ms = track_err;
}

static inline float calc_i_delta(float err, int pwm_now, int pwm_limit, float ki)
{
    const float kIntegralDeadband = 0.0f;   // 积分死区（单位：每5ms编码器计数误差）：进入目标附近后停止继续积分
    const float kIntegralDeltaMax = 4500.0f;    // 15单拍积分最大增量（单位：PWM）：限制 I 项每 2ms 增长速度，避免几百毫秒内顶满

    // 正常增量式 PID 的 I 项仍按当前误差直接叠加到本周期增量里，
    // 这里只补充最小必要的死区/限幅/饱和保护，避免 I 项在目标附近还不断把 PWM 往上拱。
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

IncrementalPIDController incremental_pid; // 常规增量式PID实例

void update_direction_outer_loop_8ms() // 8ms 方向外环：纯跟踪误差 -> 目标角速度
{
    if(g_assistant_speed_loop_tune_enable)
    {
        Det_True = 0.0f; // 速度环单独联调模式下不显示图像误差：当前只验证手动目标速度到左右轮速度环这一段链路
        set_yaw_rate_target_8ms(0.0f); // 速度环单独联调必须断开方向/角速度差速，避免角速度环掩盖速度环响应
        reset_track_error_history_8ms((float)g_error_snapshot); // 联调期间同步误差历史：退出联调恢复方向外环时避免 D 项首拍突跳
        return;
    }
    if(g_assistant_disconnect_direction_outer)
    {
        Det_True = 0.0f; // 角速度环单独联调模式下不再显示图像误差：当前只关心手动目标角速度到电机输出这一段链路
        set_yaw_rate_target_8ms(g_assistant_yaw_rate_target); // 联调模式手动目标直接限幅写入，便于单调角速度环
        reset_track_error_history_8ms((float)g_error_snapshot); // 联调期间仅同步最新图像误差到历史缓存：退出联调恢复方向外环时避免 D 项首拍突跳
        return;
    }
    const float speed_goal_now = speed_act; // 当前基础速度指令，单位：编码器计数/原速度口径控制周期，仅用于判断是否处于停车状态
    if((speed_goal_now > -1e-3f) && (speed_goal_now < 1e-3f))
    {
        Det_True = 0.0f; // 停车时同步清零显示误差：避免上位机/终端残留旧偏差
        set_yaw_rate_target_8ms(0.0f); // 停车时目标角速度强制清零：保证 2ms 角速度环不会继续输出转向
        reset_track_error_history_8ms(0.0f); // 清零方向环历史误差：下次起跑时 D 项从 0 开始
        return;
    }
    const float track_err = (float)g_error_snapshot; // 读取最近一帧已经完成的纯跟踪误差：保持和原控制主流程一致
    Det_True = track_err; // 保存当前误差：供显示与联调用
    if(std::fabs(track_err) < kDirectionErrorDeadbandPx)
    {
        set_yaw_rate_target_8ms(0.0f); // 小误差死区内不输出目标角速度
        g_last_track_err_8ms = track_err; // 同步历史误差：退出死区时避免 D 项使用过旧误差造成首拍突跳
        return;
    }

    float d_err = track_err - g_last_track_err_8ms; // 8ms 方向环误差差分：用于保留原 D 项抑振效果
    g_last_track_err_8ms = track_err; // 更新历史误差：给下一拍方向环使用
    if(g_direction_outer_d_err_limit_px > 0.0f)
    {
        d_err = clampf(d_err, -g_direction_outer_d_err_limit_px, g_direction_outer_d_err_limit_px); // 防止单帧毛刺/预瞄点切换被大 D_fx 放大成目标角速度尖峰
    }

    const float kDirectionDScale = 5.0f / 8.0f; // 外环周期由 5ms 改到 8ms 后的 D 项时间缩放：尽量保持旧 D 参数手感不突变
    const float curve_pid_blend = clampf((float)g_curve_pid_blend_snapshot, 0.0f, 1.0f); // 分段 PID 混合系数限幅，防止线程读写或调试值异常
    const float P_direction_use = P_fx + (P_fx_curve - P_fx) * curve_pid_blend; // 当前有效方向 P：普通巡线直道用 P_fx，弯道平滑过渡到 P_fx_curve
    const float D_direction_use = D_fx + (D_fx_curve - D_fx) * curve_pid_blend; // 当前有效方向 D：普通巡线直道用 D_fx，弯道平滑过渡到 D_fx_curve
    const float steer_target = -(P_direction_use * track_err
                               + P_fx2 * track_err * std::fabs(track_err)
                               + D_direction_use * (d_err * kDirectionDScale)); // 外环输出保持原 steer 正负方向约定：正负号继续兼容现有左右轮差速分配

    const bool curve_full_active = (g_curve_diff_active_snapshot != 0); // 满弯滞回状态：差速和角速度环参数都按这个状态硬切，避免阈值附近频繁抖动
    const float gyro_target_scale_use = curve_full_active ? gyro_target_scale_curve : gyro_target_scale; // 目标角速度缩放：只有满弯滞回打开后才切到弯道档
    set_yaw_rate_target_8ms(steer_target * gyro_target_scale_use); // 外环只产出目标角速度并限幅：避免大误差/高缩放直接给中环过大目标
}

void IncrementalPIDController::Speed_Measure() // 采样编码器速度(形参保留未用)
{ // 函数体开始
    // 读取编码器增量并清零，用于当前控制周期的速度估计
    
    const int raw_encoder_left = encoder_dir_1.get_count(); // 读左轮 2ms 原始编码器计数：读取后将立即清零
    const int raw_encoder_right = -encoder_dir_2.get_count(); // 读右轮 2ms 原始编码器计数：保持现有正负方向定义不变
    
   //const int raw_encoder_left=0;
   //const int raw_encoder_right=0;
    encoder_dir_1.clear_count(); // 清零左编码器计数
    encoder_dir_2.clear_count(); // 清零右编码器计数
    encoder_left = raw_encoder_left; // 左轮速度估计：直接使用 2ms 原始编码器增量，和当前速度目标调参口径保持一致
    encoder_right = raw_encoder_right; // 右轮速度估计：保持原符号约定，直接使用 2ms 原始编码器增量
    encoder_all = (encoder_left + encoder_right) * 0.5f; // 速度估计=左右均值
} // 函数体结束

void IncrementalPIDController::madasudu(float temp) // 串级PID主计算(角速度环+速度环)
{ 
    const bool speed_tune_mode = (g_assistant_speed_loop_tune_enable != 0); // 速度环单独联调模式标志：置 1 时只看手动目标速度和编码器反馈
    const bool yaw_tune_mode = (!speed_tune_mode && (g_assistant_disconnect_direction_outer != 0)); // 角速度环单独联调模式标志：若速度环单调打开，则速度环优先，避免两个单调模式互相叠加
    static bool last_yaw_tune_mode = false; // 上一拍是否处于角速度环联调模式：用于模式切换首拍清状态，避免残留 PWM 和积分直接冲出去
    static bool last_speed_tune_mode = false; // 上一拍是否处于速度环联调模式：用于切入/退出时清掉速度环历史误差和旧 PWM
    auto reset_control_runtime_state = [this]() // 串级控制运行态复位：停车或模式切换时统一清掉残留状态
    {
        Speed_Goal = 0.0f;      // 基础目标速度清零：避免后续调试打印或逻辑判断沿用旧值
        Speed_Goal_l = 0.0f;    // 左轮目标速度清零：保证起转补偿不会读到旧目标
        Speed_Goal_r = 0.0f;    // 右轮目标速度清零：保证起转补偿不会读到旧目标
        this->Speed_Goal_l = 0.0f; // 同步类内左轮目标速度缓存：逐飞助手波形与起转补偿都读取这里
        this->Speed_Goal_r = 0.0f; // 同步类内右轮目标速度缓存：逐飞助手波形与起转补偿都读取这里
        Det_True = 0.0f;        // 显示误差清零：避免联调模式或停车后上位机残留旧误差
        pwml = 0;               // 左电机 PWM 清零：模式切换首拍不沿用旧控制量
        pwmr = 0;               // 右电机 PWM 清零：模式切换首拍不沿用旧控制量
        last_err_l = 0.0f;      // 左速度环 e(k-1) 清零：避免模式切换后第一拍增量式 PID 误差差分过大
        last_err2_l = 0.0f;     // 左速度环 e(k-2) 清零：与上面配套，完整复位增量式速度环历史项
        last_err_r = 0.0f;      // 右速度环 e(k-1) 清零：避免模式切换后第一拍增量式 PID 误差差分过大
        last_err2_r = 0.0f;     // 右速度环 e(k-2) 清零：与上面配套，完整复位增量式速度环历史项
        last_yaw_rate_err = 0.0f; // 角速度环上一拍误差清零：避免联调切入或退出时 D 项带入旧值
        yaw_rate_err_i = 0.0f;    // 角速度环积分清零：避免正常跑车残留 I 项带到零速联调里
        set_yaw_rate_target_8ms(0.0f); // 同步清目标角速度，避免模式恢复后沿用旧外环目标
    };

    if((yaw_tune_mode != last_yaw_tune_mode) || (speed_tune_mode != last_speed_tune_mode))
    {
        reset_control_runtime_state(); // 联调模式切入/退出首拍统一清掉控制残留：避免从正常跑车切到单调测试时第一拍乱冲
    }
    last_yaw_tune_mode = yaw_tune_mode;
    last_speed_tune_mode = speed_tune_mode;

    const bool red_pid_brake_mode = (g_red_trigger_pid_brake_active != 0); // 红块刹停调试：允许目标速度为 0 时继续走速度环，用编码器反馈主动压速
    Speed_Goal = red_pid_brake_mode ? 0.0f :
                 (speed_tune_mode ? g_assistant_speed_loop_target :
                 (yaw_tune_mode ? 0.0f : temp)); // 速度环单调用手动速度；角速度环单调强制零基础速度；正常模式用图像速度决策
    // 目标速度为 0 时直接进入停车模式，避免差速项把 PWM 拉成负数
    if(!yaw_tune_mode && !speed_tune_mode && !red_pid_brake_mode && (Speed_Goal > -1e-3f) && (Speed_Goal < 1e-3f))
    {
        reset_control_runtime_state(); // 正常模式下基础速度为 0 仍沿用原停车语义：整套控制状态全部回零
        reset_track_error_history_8ms(0.0f);
        return;
    }

    // 1) 图像线程每帧先完成循迹并产出稳定的误差快照
    // 2) 8ms 方向外环把误差转换为目标角速度
    // 3) 2ms 内环读取目标角速度和 IMU Z 轴角速度闭环，输出 steer
    // 4) 由 steer 生成左右轮目标速度
    // 5) 速度环继续使用原增量式 PID，只在周期变化处做最小必要等效换算
    if(red_pid_brake_mode || speed_tune_mode)
    {
        Det_True = 0.0f;                 // 红块刹停/速度环单调只看速度环，不继续显示/使用图像转向误差
        reset_track_error_history_8ms(0.0f); // 清方向外环历史误差：避免后续退出调试时 D 项带入刹停前误差
        set_yaw_rate_target_8ms(0.0f); // 目标角速度清零：刹停阶段左右轮同目标速度 0，不叠加差速
    }
    const bool yaw_loop_disabled = red_pid_brake_mode || speed_tune_mode; // 速度环单调和红块刹停都不允许角速度环输出差速，确保左右轮目标只来自速度环
    const float target_yaw_rate = yaw_loop_disabled ? 0.0f : clamp_yaw_rate_target(g_yaw_rate_target_snapshot); // 进入角速度环前再兜底限幅，防止其他路径写入过大目标
    const float gyro_z = g_gyro_z_snapshot; // 读取当前 2ms 控制周期的 IMU660 Z 轴角速度原始值：正负号保持逐飞库原始方向约定
    const float kGyroDeadband = 5.0f; // 陀螺仪死区（原始计数）：小角速度时屏蔽抖动，避免直道被微小零漂持续扰动
    const float effective_gyro_z = (std::fabs(gyro_z) >= kGyroDeadband) ? gyro_z : 0.0f; // 仅本周期局部生效的角速度：小于死区直接清零，避免无意义布尔比较告警
    const float yaw_rate_err = target_yaw_rate - effective_gyro_z; // 角速度误差=目标角速度-当前角速度：单独联调时可直接验证手动目标是否按正负方向正确生效
    const float kYawRateIntegralLimit = 2050.0f; // 角速度环积分累计上限：防止长时间大弯或 IMU 偏置导致 I 项越积越大
    const float kYawRateOutputLimit = 5500.0f; // 角速度环 steer 输出上限：避免异常 IMU 数据直接把差速打满

    if(yaw_loop_disabled)
    {
        yaw_rate_err_i = 0.0f;     // 角速度环禁用阶段不累计积分，避免退出速度单调/刹停时残留转向 I 项
        last_yaw_rate_err = 0.0f;  // 角速度环禁用阶段不使用 D 项历史，左右轮只按速度误差闭环
    }
    else
    {
        yaw_rate_err_i += yaw_rate_err; // 角速度环积分累计：仅在 2ms 内环内部维护
        yaw_rate_err_i = clampf(yaw_rate_err_i, -kYawRateIntegralLimit, kYawRateIntegralLimit); // 限制积分量：避免停车/大偏差后重新起跑时残留过大 I 项
    }

    const bool curve_diff_active = (g_curve_diff_active_snapshot != 0); // 满弯滞回状态：角速度环与差速系数共用同一硬切条件
    const float P_gyro_use = curve_diff_active ? P_gyro_curve : P_gyro; // 当前角速度环 P：满弯滞回打开后使用弯道档
    const float I_gyro_use = curve_diff_active ? I_gyro_curve : I_gyro; // 当前角速度环 I：满弯滞回打开后使用弯道档
    const float D_gyro_use = curve_diff_active ? D_gyro_curve : D_gyro; // 当前角速度环 D：满弯滞回打开后使用弯道档
    float steer = yaw_loop_disabled ? 0.0f :
                (P_gyro_use * yaw_rate_err
                + I_gyro_use * yaw_rate_err_i
                + D_gyro_use * (yaw_rate_err - last_yaw_rate_err)); // 角速度环禁用时不叠加转向差速，其余情况按直道/满弯档输出
    if(!yaw_loop_disabled)
    {
        last_yaw_rate_err = yaw_rate_err; // 保存角速度误差历史值：供下一拍 D 项使用
    }
    steer = clampf(steer, -kYawRateOutputLimit, kYawRateOutputLimit); // steer 限幅：防止 IMU 瞬时尖峰把左右轮目标速度拉爆

    const float speed_diff_xishu_use = curve_diff_active ? Speed_Diffen_xishu_curve : Speed_Diffen_xishu; // 当前差速系数：直道用普通档，满弯用弯道档
    const float k_jia_use = curve_diff_active ? k_jia_curve : k_jia; // 当前加速侧差速系数：只在普通巡线满弯滞回打开后替换
    const float k_jian_use = curve_diff_active ? k_jian_curve : k_jian; // 当前减速侧差速系数：只在普通巡线满弯滞回打开后替换
    float diff = speed_diff_xishu_use * steer; // 将转向量换算成差速
    if(yaw_tune_mode)
    {
    Speed_Goal_l = -diff; // 零速联调模式下左右轮目标速度直接按对称反向生成：便于原地手动打角测试角速度环方向和力度
    Speed_Goal_r =  diff; // 零速联调模式下左右轮目标速度直接按对称反向生成：不再沿用正常跑车时不对称差速分配
    }
    else if(speed_tune_mode || red_pid_brake_mode)
    {
    Speed_Goal_l = Speed_Goal_l; // 速度环单独联调/红块刹停时左右轮同目标，不叠加方向差速，便于直接观察速度环响应
    Speed_Goal_r = Speed_Goal_r; // 右轮同目标速度：用于对比左右编码器反馈和速度环参数是否一致
    }
    else if(diff>0)
    {
    //Speed_Goal_l = Speed_Goal - (diff * 1); // 左轮目标速度=基准-差速
    //Speed_Goal_r = Speed_Goal + (diff * 1); // 右轮目标速度=基准+差速

    Speed_Goal_l = Speed_Goal - (diff * k_jian_use); //左轮目标速度=基准-差速
    Speed_Goal_r = Speed_Goal + (diff * k_jia_use); // 右轮目标速度=基准+差速
    }
    else
    {
    //Speed_Goal_l = Speed_Goal - (diff * 1); // 左轮目标速度=基准-差速
    //Speed_Goal_r = Speed_Goal + (diff * 1); // 右轮目标速度=基准+差速
    
    Speed_Goal_l = Speed_Goal - (diff * k_jia_use); // 左轮目标速度=基准-差速
    Speed_Goal_r = Speed_Goal + (diff * k_jian_use); // 右轮目标速度=基准+差速
    }
    /*
     int licheng = (encoder_dir_1.get_count() + encoder_dir_2.get_count()) ;
     printf("licheng=%d\n",licheng);
    int jifen ;
    jifen += licheng ;
    if(jifen > 4000)
    {
        Speed_Goal_l=0;
        Speed_Goal_r=0;
    }
    else 
    {
        Speed_Goal_l=10;
        Speed_Goal_r=10;
    }
    printf("jifen=%d\n",jifen);
    */
    this->Speed_Goal_l = Speed_Goal_l; // 同步类内左轮目标速度：电机回调发送波形、起转死区补偿都依赖这个成员
    this->Speed_Goal_r = Speed_Goal_r; // 同步类内右轮目标速度：保证“控制实际值”和“显示/补偿读取值”一致

    //Speed_Goal_l = 250;
    //Speed_Goal_r = 150;

   // Speed_Goal_l = clampf(Speed_Goal_l, -speed_base, speed_base); // 目标左轮限幅
   // Speed_Goal_r = clampf(Speed_Goal_r, -speed_base, speed_base); // 目标右轮限幅

    // 速度环：误差=目标速度-编码器速度（本周期增量）
    float err_l = Speed_Goal_l - encoder_left; // 左轮速度误差
    float err_r = Speed_Goal_r - encoder_right; // 右轮速度误差

    const float kSpeedLoopDeltaScale = 2.0f / 5.0f; // 2ms 内环下保留的 PWM 增量缩放；若速度环参数完全按 2ms 重新调，可改为 1.0f 提高响应
    float delta_l = (P_fx1 * (err_l - last_err_l)
                  + calc_i_delta(err_l, pwml, speed_base, I_fx1)
                  + D_fx1 * (err_l - 2.0f * last_err_l + last_err2_l)) * kSpeedLoopDeltaScale; // 左轮 PWM 增量
    float delta_r = (P_fx3 * (err_r - last_err_r)
                  + calc_i_delta(err_r, pwmr, speed_base, I_fx3)
                  + D_fx3 * (err_r - 2.0f * last_err_r + last_err2_r)) * kSpeedLoopDeltaScale; // 右轮 PWM 增量

    pwml += (int)delta_l; // 左轮 PWM 按正常增量式 PID 累加
    pwmr += (int)delta_r; // 右轮 PWM 按正常增量式 PID 累加

    last_err2_l = last_err_l; // 保存左轮e(k-2)
    last_err_l = err_l; // 保存左轮e(k-1)
    last_err2_r = last_err_r; // 保存右轮e(k-2)
    last_err_r = err_r; // 保存右轮e(k-1)

    if(pwml > speed_base) pwml = speed_base; // 左PWM上限
    if(pwml < -speed_base) pwml = -speed_base; // 左PWM下限
    if(pwmr > speed_base) pwmr = speed_base; // 右PWM上限
    if(pwmr < -speed_base) pwmr = -speed_base; // 右PWM下限
} // 函数体结束

// ===== 使用示例（未被调用，仅供参考）=====
void pid_example_usage() // 使用示例函数
{ // 函数体开始
    // 1) 8ms 外环先把图像误差转换成目标角速度
    update_direction_outer_loop_8ms(); // 方向外环：只产生目标角速度，不直接下发差速

    // 2) 2ms 内环先读取编码器速度（内部会清零计数）
    incremental_pid.Speed_Measure(); // 读取速度并更新内部计数

    // 3) 计算角速度环+速度环，得到左右轮 PWM
    incremental_pid.madasudu(speed_act); // 运行角速度环+速度环
    int left_pwm = incremental_pid.pwml; // 取左轮PWM
    int right_pwm = incremental_pid.pwmr; // 取右轮PWM
    (void)left_pwm; // 示例函数不真正下发电机，占位变量显式标记为已使用，避免编译器告警
    (void)right_pwm; // 示例函数不真正下发电机，占位变量显式标记为已使用，避免编译器告警
   //  void stop();
    // 4) 将 PWM 输出到电机（在你的工程里用 motor_pwm_1/2 实际输出）
    // motor_pwm_1.set_duty(abs(left_pwm));  motor_dir_1.set_level(left_pwm >= 0);
    // motor_pwm_2.set_duty(abs(right_pwm)); motor_dir_2.set_level(right_pwm >= 0);
} // 函数体结束
