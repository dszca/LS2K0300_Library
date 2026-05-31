# 当前在跑的贝塞尔影子路径代码包

这个文件只做摘录，不参与编译。

用途：
- 单独查看当前工程里正在跑的贝塞尔影子路径实现
- 方便复制到别的工程做对照
- 保留当前参数值和生效条件

## 当前参数

```cpp
// 普通巡线三阶贝塞尔控制影子路径参数区：
// 只在普通巡线控制侧生效，不回写原始 Lout_MID/Rout_MID；调参时优先只改这一组变量。
uint8_t g_bezier_track_enable = 1; // 贝塞尔影子路径总开关：0=关闭并完全沿用原始中线预瞄，1=普通巡线时启用三阶贝塞尔平滑预瞄
int g_bezier_track_anchor_stride = 7; // 贝塞尔锚点间隔（单位：重采样中线点索引）：越大越顺但越容易抹平急弯，越小越贴近原始路径
float g_bezier_track_handle_scale = 0.8f; // 贝塞尔手柄缩放系数（单位：无量纲）：越大曲线越顺，过大可能让路径发飘或切弯
float g_bezier_track_blend = 0.6f; // 贝塞尔结果混合比例（单位：无量纲，0~1）：越大越接近平滑路径，越小越接近原始中线
float g_bezier_track_max_shift_px = 8.0f; // 单点最大横向修正量（单位：像素）：限制影子路径相对原始中线的最大 x 偏移，防止急弯被过度抹圆
int g_bezier_track_min_points = 8; // 启用贝塞尔影子路径所需最少中线点数（单位：点）：低于该值说明当前控制线不可靠，直接回退原始预瞄
```

## 依赖状态

```cpp
enum
{
    PREVIEW_SOURCE_MID = 0,
    PREVIEW_SOURCE_LEFT_EDGE = 1,
    PREVIEW_SOURCE_RIGHT_EDGE = 2,
};
int g_preview_source_mode = PREVIEW_SOURCE_MID; // 当前预瞄点来源模式：0=正常中线，1=左边线，2=右边线；仅在路障/分类绕行阶段切换

static float g_bezier_mid[50][2]; // 贝塞尔控制影子中线缓存（单位：像素坐标）：只供普通巡线控制预瞄读取，不回写原始中线数组
static int g_bezier_mid_count = 0; // 贝塞尔控制影子中线有效点数（单位：点）：每帧构建成功后与当前控制侧中线点数一致
static uint8_t g_bezier_mid_valid = 0; // 贝塞尔控制影子中线有效标志：1 表示当前帧普通巡线预瞄可优先读取该缓存
```

## 当前实现代码

```cpp
static void reset_bezier_track_shadow_path()
{
    g_bezier_mid_count = 0; // 清空影子中线点数：防止当前帧不满足生效条件时沿用上一帧路径
    g_bezier_mid_valid = 0; // 清空有效标志：只有本帧重新构建成功后才允许控制侧读取
}

static bool is_bezier_track_allowed_for_frame()
{
    if(!g_bezier_track_enable)
    {
        return false; // 总开关关闭时完全旁路贝塞尔影子路径，保证默认车感与原始中线一致
    }
    if(yuanhuan != 0 || luzhang != 0 || shizi != 0)
    {
        return false; // 圆环、路障、十字阶段继续使用原始预瞄，避免平滑路径影响元素状态机控制语义
    }
    if(g_task_mode != TASK_MODE_NONE)
    {
        return false; // 分类绕行阶段会切近预瞄或单边线，贝塞尔影子路径只服务普通巡线
    }
    if(g_preview_source_mode != PREVIEW_SOURCE_MID)
    {
        return false; // 单边线预瞄阶段不启用影子中线，防止把边线控制误当作中线平滑
    }
    return true;
}

static void build_bezier_track_shadow_path()
{
    reset_bezier_track_shadow_path(); // 每帧先清缓存：当前帧任何条件不满足时都必须回退原始路径
    if(!is_bezier_track_allowed_for_frame())
    {
        return;
    }

    float (*src_mid)[2] = nullptr; // 当前控制侧原始中线数组：只读输入，不在贝塞尔构建中回写
    int src_count = 0;             // 当前控制侧原始中线点数（单位：点）：最多使用 50 个重采样点
    if(xunxian_dir == -1)
    {
        src_mid = Lout_MID;
        src_count = Lmidnum2;
    }
    else if(xunxian_dir == 1)
    {
        src_mid = Rout_MID;
        src_count = Rmidnum2;
    }
    else
    {
        return; // 当前没有明确控制侧时不构建影子路径，保持原始安全回退
    }

    const int min_points = (g_bezier_track_min_points > 2) ? g_bezier_track_min_points : 3; // 最少点数下限：至少要有三个点才有平滑意义
    src_count = clip(src_count, 0, 50);
    if(src_count < min_points)
    {
        return; // 点数太少时说明当前中线不稳定，直接回退原始预瞄点
    }

    const int stride = (g_bezier_track_anchor_stride > 0) ? g_bezier_track_anchor_stride : 1; // 锚点间隔至少为 1，避免异常参数导致死循环
    float handle_scale = g_bezier_track_handle_scale;
    if(handle_scale < 0.0f)
    {
        handle_scale = 0.0f; // 负手柄没有实际意义，按 0 处理为线性贴近原始路径
    }
    float blend = g_bezier_track_blend;
    if(blend < 0.0f)
    {
        blend = 0.0f; // 混合比例下限：0 表示完全保留原始中线
    }
    else if(blend > 1.0f)
    {
        blend = 1.0f; // 混合比例上限：1 表示完全使用贝塞尔平滑结果
    }
    float max_shift_px = g_bezier_track_max_shift_px;
    if(max_shift_px < 0.0f)
    {
        max_shift_px = 0.0f; // 最大横向偏移为负时按 0 处理，等价于不允许影子路径偏离原始中线
    }

    for(int i = 0; i < src_count; ++i)
    {
        g_bezier_mid[i][0] = src_mid[i][0]; // 先完整复制原始 x：后续只在贝塞尔段内做有限横向修正
        g_bezier_mid[i][1] = src_mid[i][1]; // y 坐标保持原始重采样结果：避免重新生成纵向索引增加计算量和状态机风险
    }

    for(int start = 0; start < src_count - 1; start += stride)
    {
        const int end = clip(start + stride, start + 1, src_count - 1); // 当前贝塞尔段终点索引：最后一段自动缩短到数组尾
        const float segment_len = (float)(end - start);                // 当前段索引长度（单位：点）：用于把端点斜率换成三阶贝塞尔手柄长度
        const int start_prev = clip(start - stride, 0, src_count - 1);  // 起点切线左侧参考点：用锚点间隔估计局部趋势，计算量固定
        const int start_next = clip(start + stride, 0, src_count - 1);  // 起点切线右侧参考点：靠近当前段前方，减少直道噪声影响
        const int end_prev = clip(end - stride, 0, src_count - 1);      // 终点切线左侧参考点：用于估计段尾进入趋势
        const int end_next = clip(end + stride, 0, src_count - 1);      // 终点切线右侧参考点：最后一段会自动夹到末尾
        const float start_span = (float)((start_next > start_prev) ? (start_next - start_prev) : 1); // 起点切线参考跨度（单位：点）
        const float end_span = (float)((end_next > end_prev) ? (end_next - end_prev) : 1);           // 终点切线参考跨度（单位：点）
        const float tangent_start = (src_mid[start_next][0] - src_mid[start_prev][0]) / start_span;  // 起点 x 方向斜率（单位：像素/点）
        const float tangent_end = (src_mid[end_next][0] - src_mid[end_prev][0]) / end_span;          // 终点 x 方向斜率（单位：像素/点）
        const float p0 = src_mid[start][0];                                                          // 三阶贝塞尔 P0：当前段原始起点 x
        const float p3 = src_mid[end][0];                                                            // 三阶贝塞尔 P3：当前段原始终点 x
        const float p1 = p0 + tangent_start * segment_len * handle_scale * (1.0f / 3.0f);            // 三阶贝塞尔 P1：由起点切线换算，不用三角函数
        const float p2 = p3 - tangent_end * segment_len * handle_scale * (1.0f / 3.0f);              // 三阶贝塞尔 P2：由终点切线换算，不用三角函数

        for(int i = start; i <= end; ++i)
        {
            const float t = (float)(i - start) / segment_len; // 当前点在本段内的归一化位置（0~1）：按原索引采样，保持点数不变
            const float u = 1.0f - t;
            const float uu = u * u;
            const float tt = t * t;
            const float bezier_x = uu * u * p0 + 3.0f * uu * t * p1 + 3.0f * u * tt * p2 + tt * t * p3; // 三阶贝塞尔 x：只用乘加，避免 pow/sqrt
            const float raw_x = src_mid[i][0];
            float shift_x = (bezier_x - raw_x) * blend; // 相对原始中线的横向修正量（单位：像素）：用 blend 保留部分原始贴弯性
            if(shift_x > max_shift_px)
            {
                shift_x = max_shift_px; // 正向限幅：防止连续弯被平滑到过度向右偏
            }
            else if(shift_x < -max_shift_px)
            {
                shift_x = -max_shift_px; // 负向限幅：防止连续弯被平滑到过度向左偏
            }
            g_bezier_mid[i][0] = raw_x + shift_x;
        }
    }

    g_bezier_mid_count = src_count;
    g_bezier_mid_valid = 1; // 构建完成后才置有效：后续预瞄取点可在普通巡线时优先使用影子路径
}

static bool get_tracking_preview_point_xy_by_index(int preview_idx, int* preview_x, int* preview_y, bool apply_bias)
{
    if(preview_x == nullptr || preview_y == nullptr)
    {
        return false;
    }

    float src_x = 0.0f; // 原始预瞄点 x 坐标（像素）：来自当前控制侧的逆透视中线
    float src_y = 0.0f; // 原始预瞄点 y 坐标（像素）：与 src_x 对应的中线纵坐标
    if(g_preview_source_mode == PREVIEW_SOURCE_LEFT_EDGE && Lnum2 > 0)
    {
        const int idx = clip(preview_idx, 0, Lnum2 - 1); // 左边线预瞄索引：沿当前控制实际使用的左边线，在指定预瞄层取点
        src_x = L_out[idx][0];
        src_y = L_out[idx][1];
    }
    else if(g_preview_source_mode == PREVIEW_SOURCE_RIGHT_EDGE && Rnum2 > 0)
    {
        const int idx = clip(preview_idx, 0, Rnum2 - 1); // 右边线预瞄索引：沿当前控制实际使用的右边线，在指定预瞄层取点
        src_x = R_out[idx][0];
        src_y = R_out[idx][1];
    }
    else if(g_bezier_mid_valid && is_bezier_track_allowed_for_frame() && g_bezier_mid_count > 0)
    {
        const int idx = clip(preview_idx, 0, g_bezier_mid_count - 1); // 贝塞尔影子路径预瞄索引：只在普通巡线且本帧缓存有效时替代原始中线
        src_x = g_bezier_mid[idx][0];
        src_y = g_bezier_mid[idx][1];
    }
    else if(xunxian_dir == -1 && Lmidnum2 > 0)
    {
        const int idx = clip(preview_idx, 0, Lmidnum2 - 1); // 左侧控制时对应的预瞄点索引：按指定预瞄层在当前控制中线取点
        src_x = Lout_MID[idx][0];
        src_y = Lout_MID[idx][1];
    }
    else if(xunxian_dir == 1 && Rmidnum2 > 0)
    {
        const int idx = clip(preview_idx, 0, Rmidnum2 - 1); // 右侧控制时对应的预瞄点索引：按指定预瞄层在当前控制中线取点
        src_x = Rout_MID[idx][0];
        src_y = Rout_MID[idx][1];
    }
    else
    {
        return false;
    }

    const int bias_x = apply_bias ? g_preview_bias_x : 0;         // 任务逻辑附加的横向偏置（像素）：左绕/右绕时只平移控制目标点
    *preview_x = clip((int)(src_x + bias_x + 0.5f), 0, LCDW - 1); // 控制实际使用的预瞄点 x 坐标（像素）
    *preview_y = clip((int)(src_y + 0.5f), 0, LCDH - 1);          // 控制实际使用的预瞄点 y 坐标（像素）
    return true;
}
```

## 当前接入点

```cpp
xunxian_celue();
build_bezier_track_shadow_path(); // 普通巡线控制侧贝塞尔影子路径：只影响后续预瞄取点，原始中线和元素状态机不回写
pid.get_error();
```

## 当前行为总结

- 当前开关值是 `g_bezier_track_enable = 1`
- 只在普通巡线生效
- 圆环、路障、十字、分类绕行、单边线预瞄时自动旁路
- 只对当前控制侧中线做影子路径
- 不回写原始 `Lout_MID / Rout_MID`
- 只是替换后续预瞄点读取来源
