#include "ops.h"
#include "tim.h"
#include "Base_motor.h"
#include <math.h>


#define OPS_CNT_Q   25.60833f       // 前轮计数/mm：2026-10-09实推1800mm，TIM2增量-46095；46095/1800=25.60833
#define OPS_CNT_C   25.57306f       // 侧轮计数/mm：2026-10-09两次实推1800mm，TIM4计数45972/46091，取平均值
#define OPS_SIGN_Q  (-1.0f)         // 前轮方向：前进时TIM2计数为负，乘-1转正（2026-09-24直行实测）
#define OPS_SIGN_C  (-1.0f)         // 侧轮方向：右移时TIM4计数为负，乘-1转正（goto右移跑飞+±90°漂移反推，2026-09-24）

// 测量轮杠杆臂(轮心相对车旋转中心的安装偏距mm，车体系前正/右正)：
// 左90/右90不对称分解法重标(2026-09-27)：方向相关项反推——原-23/+7.5是反推法没分离蹭地项的粗值。
// 蹭地残余(换向不变号，≈5mm/90°)是被动轮脚轮效应，物理项标定治不掉，只能靠少自转。
// 车自转时轮心跟着转，前移轮多测 dθ×15.5、侧轮少测 dθ×9.4，解算时补回才是车体真实平移。
// 验证：左90右90各转3轮，ops坐标漂移应从~30mm降到~10mm;若漂移方向反转=补过头，往回收1~2mm。
#define OPS_ARM_Q   (-15.5f)        // 前移轮力臂：轮心在旋转中心左侧约15.5mm(原-23多补了)
#define OPS_ARM_C   (+11.5f)        // 侧轮力臂：轮心在旋转中心前方约11.5mm(-23→-15.5/+7.5→+9.4→+11.5，已逼近蹭地噪声底,别再调了)

#define OPS_PI 3.14159265358979323846f

/* 导航最大命令角速度为4rad/s，留到5rad/s；短周期保留原0.15rad容差。
   50次坏帧后的角度重同步不能恢复丢掉的位移。 */
#define OPS_YAW_MAX_RATE  5.0f
#define OPS_YAW_MARGIN    0.10f
#define OPS_YAW_MIN_STEP  0.15f
#define OPS_YAW_MAX_STEP  0.75f
#define OPS_GAP_MOTION_CNT 50U /* 约2mm原始轮活动；1ms绝对增量累计，来回移动不抵消 */

volatile float ops_x = 0.0f, ops_y = 0.0f, ops_jiao = OPS_PI / 2.0f;   // 场地系坐标mm+航向rad（init会覆盖）
static uint16_t shang_q, shang_c;                     // 上次采集的前/侧计数器值（算差值用）
static volatile int32_t zan_q, zan_c;                 // 中断攒下、等ops_yaw_update取走解算的计数

/* 标定辅助：自 ops_pos_init 起累计的原始计数（带符号，已处理16位回绕）。
   只用于上位机/屏幕标定，不参与解算。 */
static volatile int32_t cal_q = 0, cal_c = 0;
static float jiu_jiao;                                // 上次解算用的航向（算本次转角增量用）
static uint8_t yaw_bad = 0;                           // 连续陀螺仪跳变拍数(防基准真变被杀死)
static uint32_t yaw_last_ms;                         // 上次接受航向/重锚时刻，不随坏帧更新
static volatile uint32_t zan_activity;                // 本窗口累计活动，饱和到检测门限
static uint8_t ops_ready;
static uint32_t dropped_windows;

uint8_t ops_pose_fresh(void)
{
    return ops_ready && !yaw_bad && HAL_GetTick() - yaw_last_ms <= OPS_POSE_MAX_GAP_MS;
}

uint32_t ops_discontinuities(void)
{
    return dropped_windows;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              计算考虑 16 位回绕的编码器计数差
//                      两次采集间每轮实际变化必须小于32768计数（1ms内远达不到）
//  @return            有符号计数增量
//  @param             xian 当前编码器计数
//  @param             shang 上次编码器计数
//  @Sample usage:     cha_zhi(xian, shang);
//------------------------------------------------------------------------------------------------------------------
static int32_t cha_zhi(uint16_t xian, uint16_t shang)
{
    int32_t cha = (int32_t)xian - (int32_t)shang;     // 先直接相减（可能有±65536的假差）
    if (cha > 32767)
    {
        cha -= 65536;                    // 正向回绕：65535→0跳变，补回一圈
    }
    if (cha < -32768)
    {
        cha += 65536;                   // 反向回绕：0→65535跳变，补回一圈
    }
    return cha;                                       // 真实带符号增量
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              读取两路测量轮编码器并累计待解算增量
//                      只在TIM7中断内、或主循环已关中断时调用
//  @return            /
//  @param             /
//  @Sample usage:     du_cnt();
//------------------------------------------------------------------------------------------------------------------
static void du_cnt(void)
{
    uint16_t xian_q = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);      // 前轮计数器当前值（截低16位，PA15/PB3，实测前进轮接TIM2）
    uint16_t xian_c = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);      // 侧轮计数器当前值（截低16位，PD12/PD13）
    // 每次只累计两次读数之间的增量，计数器回绕由 cha_zhi() 处理。
    int32_t cha_q = cha_zhi(xian_q, shang_q);
    int32_t cha_c = cha_zhi(xian_c, shang_c);
    shang_q = xian_q;
    shang_c = xian_c;
    zan_q += cha_q;                                   // 攒进待解算队列（ops_yaw_update取走）
    zan_c += cha_c;
    cal_q += cha_q;                                   // 标定用累计，与解算队列无关
    cal_c += cha_c;
    // 单独累加移动量，来回移动时正负增量不会在这里抵消。
    if (zan_activity < OPS_GAP_MOTION_CNT)
    {
        uint32_t activity = (uint32_t)(cha_q < 0 ? -cha_q : cha_q)
                          + (uint32_t)(cha_c < 0 ? -cha_c : cha_c);
        zan_activity += activity;
        if (zan_activity > OPS_GAP_MOTION_CNT)
        {
            zan_activity = OPS_GAP_MOTION_CNT;
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              启动测量轮编码器和定时器并设置初始位置
//  @return            /
//  @param             x 场地 X 坐标（mm）
//  @param             y 场地 Y 坐标（mm）
//  @Sample usage:     ops_pos_init(x, y);
//------------------------------------------------------------------------------------------------------------------
void ops_pos_init(float x, float y)
{
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);   // 启动TIM4编码器（侧轮，PD12/PD13）
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);   // 启动TIM2编码器（前轮，PA15/PB3）
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();                                  // 关中断：基准/队列/坐标要成套改
    shang_q = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);   // 以前轮=TIM2计数器为差值起点（不清零防丢脉冲）
    shang_c = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    zan_q = zan_c = 0;                                // 待解算队列清空
    cal_q = cal_c = 0;                                // 标定计数同步清零
    zan_activity = 0;
    ops_x = x; ops_y = y;                             // 锚定起始坐标
    ops_jiao = get_head() * (OPS_PI / 180.0f);        // 初始航向=记账朝向(度→rad)，之后yaw_rel()刷新
    jiu_jiao = ops_jiao;                              // 增量解算的起点角同步
    yaw_bad = 0;
    yaw_last_ms = HAL_GetTick();
    ops_ready = 1;
    __set_PRIMASK(irq_state);                         // 恢复调用前的中断状态
    HAL_TIM_Base_Start_IT(&htim7);                    // 开TIM7的1ms采集中断
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              用已知场地坐标重设测量轮定位
//  @return            /
//  @param             x 场地 X 坐标（mm）
//  @param             y 场地 Y 坐标（mm）
//  @Sample usage:     ops_pos_reset(x, y);
//------------------------------------------------------------------------------------------------------------------
void ops_pos_reset(float x, float y)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();                                  // 关中断：成套改
    if (ops_ready)
    {
        du_cnt();              // 上电set_pos可能早于编码器初始化
    }
    zan_q = zan_c = 0;                                // 待解算队列清零（这段位移不要了）
    zan_activity = 0;
    ops_x = x; ops_y = y;                             // 写入已知站点坐标
    jiu_jiao = ops_jiao;                              // 增量角重同步当前航向
    yaw_bad = 0;
    yaw_last_ms = HAL_GetTick();
    __set_PRIMASK(irq_state);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              处理一次测量轮计数采样
//  @return            /
//  @param             /
//  @Sample usage:     ops_pos_tick();
//------------------------------------------------------------------------------------------------------------------
void ops_pos_tick(void)
{
    if (ops_ready == 0)
    {
        return;
    }
    du_cnt();                                         // 读两轮计数器，差值攒进zan
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              清除无法按时序解算的位移并同步新航向
//  @return            /
//  @param             xin_jiao 新采样的场地航向（rad）
//  @param             now 当前时刻（ms）
//  @Sample usage:     ops_drop_window(xin_jiao, now);
//------------------------------------------------------------------------------------------------------------------
static void ops_drop_window(float xin_jiao, uint32_t now)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    du_cnt();
    zan_q = zan_c = 0;
    zan_activity = 0;
    ++dropped_windows;
    jiu_jiao = ops_jiao = xin_jiao;
    __set_PRIMASK(irq_state);
    yaw_last_ms = now;
    yaw_bad = 0;
}

/* The control task updates the map frame between odometry samples.
   Preserve pending counts and the timestamp of the last real gyro sample. */
void ops_map_shift(float dx,float dy,float da)
{
    ops_x+=dx;
    ops_y+=dy;
    jiu_jiao=ops_jiao=remainderf(ops_jiao+da,2.f*OPS_PI);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按最新陀螺仪航向解算测量轮位移
//  @return            1=接受本帧航向，0=未接受
//  @param             xin_jiao 新采样的场地航向（rad）
//  @Sample usage:     ops_yaw_update(xin_jiao);
//------------------------------------------------------------------------------------------------------------------
uint8_t ops_yaw_update(float xin_jiao)
{
    int32_t qu_q, qu_c;                               // 取走的前/侧待解算增量
    float zhuanjiao, zhongjian, qian, ce, s, c, half, chord;
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = (uint32_t)(now - yaw_last_ms);
    uint32_t irq_state;
    uint8_t moving_gap;
    float yaw_limit = OPS_YAW_MAX_RATE * (elapsed * 0.001f) + OPS_YAW_MARGIN;
    if (ops_ready == 0)
    {
        return 0;
    }
    if (yaw_limit < OPS_YAW_MIN_STEP)
    {
        yaw_limit = OPS_YAW_MIN_STEP;
    }
    if (yaw_limit > OPS_YAW_MAX_STEP)
    {
        yaw_limit = OPS_YAW_MAX_STEP;
    }
    if (isfinite(xin_jiao) == 0)
    {
        return 0;                                    // 非有限值不能作为重同步基准
    }

    zhuanjiao = remainderf(xin_jiao - jiu_jiao, 2.0f * OPS_PI);   // 这段时间车转了多少（沿最短方向）
	if (fabsf(zhuanjiao) > yaw_limit)
	{
		++yaw_bad;
		if (yaw_bad >= 50)
		{
			ops_drop_window(xin_jiao, now);
		}
		return 0;      // 短坏帧保留计数；导航不使用本拍失效定位
	}

    irq_state = __get_PRIMASK();
    __disable_irq();                                  // 只有接受航向后才取走位移
    du_cnt();
    moving_gap = elapsed > OPS_POSE_MAX_GAP_MS && zan_activity >= OPS_GAP_MOTION_CNT;
    if (moving_gap)
    {
        __set_PRIMASK(irq_state);
        ops_drop_window(xin_jiao, now);
        return 0;
    }
    qu_q = zan_q; qu_c = zan_c;
    zan_q = zan_c = 0;
    zan_activity = 0;
    __set_PRIMASK(irq_state);

	yaw_bad = 0;
    yaw_last_ms = now;
	zhongjian = jiu_jiao + 0.5f * zhuanjiao;          // 用中点角积分，转弯更准（跨±180°不乱）
    jiu_jiao = ops_jiao = xin_jiao;                   // 存新航向，下次接着比
    qian = (float)qu_q * OPS_SIGN_Q / OPS_CNT_Q;      // 前向位移mm=计数×符号÷标定
    ce = (float)qu_c * OPS_SIGN_C / OPS_CNT_C;        // 侧向位移mm
    qian -= zhuanjiao * OPS_ARM_Q;                    // 杠杆补偿：前移轮偏中心右侧，自转多测dθ×臂长，减掉才是车体真平移
    ce   += zhuanjiao * OPS_ARM_C;                    // 杠杆补偿：侧轮偏中心前方，自转少测dθ×臂长，加回才是车体真平移
    half = 0.5f * zhuanjiao;
    if (fabsf(half) < 0.001f)
    {
        chord = 1.0f - half * half / 6.0f;            // sinc零附近展开，避免0/0和精度损失
    }
    else
    {
        chord = sinf(half) / half;
    }
    qian *= chord;
    ce *= chord;                                     // SE(2)：恒定体速度弧段的精确增量

    s = sinf(zhongjian); c = cosf(zhongjian);         // 中点角的三角函数
    ops_x += qian * c + ce * s;                       // 车体系位移旋转到场地系累加（同pos_snap_residual公式）
    ops_y += qian * s - ce * c;                       // x右y上，逆时针正
    return 1;
}

/* ===== 标定辅助接口 ===== */

/* 自 ops_pos_init 以来累计的前轮/侧轮原始计数（已处理16位回绕）。
   推车 1800mm 后读这两个值，即可算 OPS_CNT_Q / OPS_CNT_C。 */
/* OPS 是否已初始化（编码器已启动、TIM7 已在采样） */
uint8_t ops_is_ready(void)
{
    return ops_ready;
}

void ops_get_cal_counts(int32_t *q, int32_t *c)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (q) *q = cal_q;
    if (c) *c = cal_c;
    __set_PRIMASK(irq_state);
}

/* 清零标定计数（准备下一次推车标定） */
void ops_reset_cal_counts(void)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    cal_q = cal_c = 0;
    __set_PRIMASK(irq_state);
}

void ops_get_body_distance(float *forward_mm, float *left_mm)
{
    int32_t q, c;
    ops_get_cal_counts(&q, &c);
    *forward_mm = (float)q * OPS_SIGN_Q / OPS_CNT_Q;
    *left_mm = -(float)c * OPS_SIGN_C / OPS_CNT_C;
}
