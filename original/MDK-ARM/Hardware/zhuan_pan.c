#include "zhuan_pan.h"
#include "Base_motor.h"
#include "flash_params.h"
#include <math.h>

#define TA_ADDR_DIZUO  1   // 底座旋转电机(原总线舵机，现步进，串口三)
#define TA_ADDR_SHENG  2   // 升降电机
#define TA_ADDR_QIANHOU    3   // 爪子前后电机
#define TA_HOME_DIZUO_MODE   1U   // 底座：单圈单向回零，方向沿用驱动器O_Dir
#define TA_HOME_QIANHOU_MODE 2U   // 伸缩：无限位碰撞回零，检测参数沿用驱动器配置
//   acc=240：vel=1000时加速段0.8s
#define TA_VEL_SHENG     2600    // 升降电机默认速度RPM
#define TA_ACC_SHENG     242    // 升降加速度档位

#define TA_VEL_QIANHOU     420     // 前后电机固定速度RPM
#define TA_ACC_QIANHOU     200     // 前后加速度档位
#define TA_VEL_DIZUO     1100    // 底座速度RPM（一条命令直达，驱动器自己规划梯形：缓起-匀速-缓停，全程不断速）
#define TA_ACC_DIZUO     210    // 底座加速度档位：丝滑的灵魂，越小越柔越不震荡（也越慢）。原255急刹必震荡

// 粗加工区、暂存区（含码垛）放料：车盘取料→圆环放料→回程或预摆。
#define TA_PUT_VEL_SHENG     3000   // 放料升降速度RPM（多轴姿态、回程、预摆）
#define TA_PUT_ACC_SHENG      246   // 放料升降加速度档位
#define TA_PUT_VEL_SHENG_SINGLE 3200 // 放料单轴升降速度RPM（跨环抬升）
#define TA_PUT_ACC_SHENG_SINGLE  246 // 放料单轴升降加速度档位
#define TA_PUT_VEL_QIANHOU   360   // 放料前后电机速度RPM
#define TA_PUT_ACC_QIANHOU   212   // 放料前后加速度档位
#define TA_PUT_VEL_DIZUO    1200   // 放料底座速度RPM
#define TA_PUT_ACC_DIZUO     212   // 放料底座加速度档位，越小越柔和

// 粗加工区、暂存区抓料：圆环抓料→放回车盘→下一环预摆或收纳。
#define TA_CATCH_VEL_SHENG   3000   // 抓料升降速度RPM（回车盘、下一环预摆、收纳）
#define TA_CATCH_ACC_SHENG    250   // 抓料升降加速度档位
#define TA_CATCH_VEL_SHENG_SINGLE 2800 // 抓料单轴升降速度RPM（圆环下探）
#define TA_CATCH_ACC_SHENG_SINGLE  243 // 抓料单轴升降加速度档位
#define TA_CATCH_VEL_QIANHOU 440   // 抓料前后电机速度RPM
#define TA_CATCH_ACC_QIANHOU 230   // 抓料前后加速度档位
#define TA_CATCH_VEL_DIZUO  1200   // 抓料底座速度RPM
#define TA_CATCH_ACC_DIZUO   214   // 抓料底座加速度档位，越小越柔和

#define TA_DIZUO_FEN      2.0f   // 底座32细分=6400脉冲/圈，Angle封装按16细分3200换算，角度×2补偿
#define TA_DIZUO_CHILUN   2.5f   // 底座齿轮减速比：加了齿轮后电机角=底座角×2.5，发命令时乘上消除影响

static uint16_t ta_speed_pct = 100U;
static uint8_t ta_profile = TA_MOTION_DEFAULT;

//-------------------------------------------------------------------------------------------------------------------
//  @brief              切换塔吊默认、放料或抓料参数组
//  @return            切换前的参数组
//  @param             profile 塔吊动作参数组
//  @Sample usage:     tower_motion_profile_set(profile);
//------------------------------------------------------------------------------------------------------------------
uint8_t tower_motion_profile_set(uint8_t profile)
{
    uint8_t previous = ta_profile;
    if (profile <= TA_MOTION_CATCH)
    {
        ta_profile = profile;
    }
    return previous;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              设置塔吊普通姿态动作的速度百分比
//  @return            旧速度百分比
//  @param             percent 速度百分比，100为原速
//  @Sample usage:     tower_speed_set(percent);
//------------------------------------------------------------------------------------------------------------------
uint16_t tower_speed_set(uint16_t percent)
{
    uint16_t previous = ta_speed_pct;
    ta_speed_pct = percent ? percent : 100U;
    return previous;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按当前速度百分比转换电机转速
//  @return            换算并限幅后的转速（RPM）
//  @param             rpm 电机基础转速（RPM）
//  @Sample usage:     ta_speed(rpm);
//------------------------------------------------------------------------------------------------------------------
static uint16_t ta_speed(uint16_t rpm)
{
    uint32_t scaled = (uint32_t)rpm * ta_speed_pct / 100U;
    if (scaled > 5000U)
    {
        scaled = 5000U; // 驱动器位置模式速度上限。
    }
    if (scaled < 1U)
    {
        scaled = 1U;
    }
    return (uint16_t)scaled;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按当前动作参数组选取指定轴的转速
//  @return            动作转速（RPM）
//  @param             addr 电机地址
//  @param             rpm 电机基础转速（RPM）
//  @Sample usage:     ta_motion_speed(addr, rpm);
//------------------------------------------------------------------------------------------------------------------
static uint16_t ta_motion_speed(uint8_t addr, uint16_t rpm)
{
    if (ta_profile == TA_MOTION_PUT)
    {
        if (addr == TA_ADDR_QIANHOU)
        {
            rpm = TA_PUT_VEL_QIANHOU;
        }
        else if (addr == TA_ADDR_DIZUO)
        {
            rpm = TA_PUT_VEL_DIZUO;
        }
        else if (addr == TA_ADDR_SHENG)
        {
            rpm = TA_PUT_VEL_SHENG;
        }
    }
    else if (ta_profile == TA_MOTION_CATCH)
    {
        if (addr == TA_ADDR_QIANHOU)
        {
            rpm = TA_CATCH_VEL_QIANHOU;
        }
        else if (addr == TA_ADDR_DIZUO)
        {
            rpm = TA_CATCH_VEL_DIZUO;
        }
        else if (addr == TA_ADDR_SHENG)
        {
            rpm = TA_CATCH_VEL_SHENG;
        }
    }
    return ta_speed(rpm);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按当前动作参数组选取指定轴的加速度
//  @return            驱动器加速度档位
//  @param             addr 电机地址
//  @param             acc 驱动器加速度档位
//  @Sample usage:     ta_motion_acc(addr, acc);
//------------------------------------------------------------------------------------------------------------------
static uint8_t ta_motion_acc(uint8_t addr, uint8_t acc)
{
    if (ta_profile == TA_MOTION_PUT)
    {
        if (addr == TA_ADDR_QIANHOU)
        {
            acc = TA_PUT_ACC_QIANHOU;
        }
        else if (addr == TA_ADDR_DIZUO)
        {
            acc = TA_PUT_ACC_DIZUO;
        }
        else if (addr == TA_ADDR_SHENG)
        {
            acc = TA_PUT_ACC_SHENG;
        }
    }
    else if (ta_profile == TA_MOTION_CATCH)
    {
        if (addr == TA_ADDR_QIANHOU)
        {
            acc = TA_CATCH_ACC_QIANHOU;
        }
        else if (addr == TA_ADDR_DIZUO)
        {
            acc = TA_CATCH_ACC_DIZUO;
        }
        else if (addr == TA_ADDR_SHENG)
        {
            acc = TA_CATCH_ACC_SHENG;
        }
    }
    return acc;
}

// 丝滑放行：确认旧目标到位后建立编码器偏置，按新绝对目标减实际起点计算本段行程。
// (0x36是编码器刻度65536/圈，偏置相减自动抵消)。wait(silk=1)时每轮读实时位置算剩余步数，
// 剩余≤提前量就视同到位立即放行→调用方马上发下一段，驱动器运动中改目标无缝续走，速度不过零。
static const float yu_dizuo = 10.0f;  // 底座剩余不超过 10° 就可提前放行。
static const float yu_sheng = 180.0f;  // 升降提前放行角度。
static const float yu_qianhou = 20.0f;  // 前后提前放行角度。

static int32_t ta_qi_d = 0, ta_qi_s = 0, ta_qi_q = 0;   // 三个电机发命令前的0x36起点位置
static int32_t ta_yu_d = 0, ta_yu_s = 0, ta_yu_q = 0;   // 三个电机本段应走的0x36步数(带符号)
static float ta_mu_d = 0, ta_mu_s = 0, ta_mu_q = 0;     // 三个电机上一次的绝对目标角度(应走=新目标-旧目标)
static int32_t ta_enc_offset[4];
static uint8_t ta_offset_ok[4], ta_early_valid[4];

/* 驱动器使能、回零、停车和 PID 设置 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              使能塔吊各轴驱动器
//  @return            /
//  @param             /
//  @Sample usage:     ta_diao_init();
//------------------------------------------------------------------------------------------------------------------
void ta_diao_init(void)
{
		TTL_Emm_V5_En_Control(TA_ADDR_DIZUO, true, false);
		HAL_Delay(1000);
		TTL_Emm_V5_En_Control(TA_ADDR_SHENG, true, false);
		HAL_Delay(1000);
		TTL_Emm_V5_En_Control(TA_ADDR_QIANHOU, true, false);
		HAL_Delay(1000);
		TTL_Emm_V5_En_Control(0xFE, true, false);
		HAL_Delay(300);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              使能底座和伸缩轴并发送回零指令
//                      返回成功表示驱动器接受命令，回零动作仍可能在执行。
//  @return            1=两轴均回复接受，0=至少一轴未确认接受
//  @param             /
//  @Sample usage:     ta_diao_home();
//------------------------------------------------------------------------------------------------------------------
uint8_t ta_diao_home(void)
{
    const uint8_t addr[2] = {TA_ADDR_QIANHOU, TA_ADDR_DIZUO};
    const uint8_t mode[2] = {TA_HOME_QIANHOU_MODE, TA_HOME_DIZUO_MODE};
    uint8_t accepted = 1;


    /* 回零改变坐标基准，丢弃两轴旧目标及提前放行偏置。 */
    ta_mu_d = ta_mu_q = 0.0f;
    ta_offset_ok[TA_ADDR_DIZUO] = ta_offset_ok[TA_ADDR_QIANHOU] = 0;
    ta_early_valid[TA_ADDR_DIZUO] = ta_early_valid[TA_ADDR_QIANHOU] = 0;

    for (uint8_t i = 0; i < 2U; ++i)
        TTL_Emm_V5_En_Control(addr[i], true, false);
    for (uint8_t i = 0; i < 2U; ++i)
        if (TTL_Emm_V5_Origin_Trigger_Return(addr[i], mode[i], false) == 0)
        {
            accepted = 0;
        }
    return accepted;
}

/*------------------------------------------------------------------------------------------------------------------
//  @brief              上电后按 Flash 参数恢复塔吊两轴角度
//                      配合 ta_diao_home() 使用：先回零建立基准，再把底座/前后
//                      走到保存角度并等待到位。没有有效参数时不动作，保持原回零位。
//  @return            1=已按保存参数恢复；0=无有效参数（保持默认回零位）
//  @Sample usage:     ta_diao_home(); ta_diao_home_restore();
//------------------------------------------------------------------------------------------------------------------*/
uint8_t ta_diao_home_restore(void)
{
    tower_cal_param_t p;
    if (tower_param_load(&p) == 0)
    {
        return 0;   /* 无保存值：保持刚才回零的姿态，不额外运动。 */
    }

    /* ta_diao_home() 只触发回零、不等待完成。必须先等两轴真正到位，
       否则下面的位置命令会和仍在进行的回零动作冲突。 */
    {
        uint32_t t0 = HAL_GetTick();
        while (HAL_GetTick() - t0 < 5000)
        {
            if (TTL_read_arrived(TA_ADDR_DIZUO) == 1 &&
                TTL_read_arrived(TA_ADDR_QIANHOU) == 1)
            {
                break;
            }
            base_pose_delay(20);
        }
    }

    /* 回零到位后 ta_enc_offset 会被 ta_yu_set 重建，直接按命令角度走到保存姿态。
       升降轴保持0不动，只恢复底座+前后两轴。 */
    tower_dizuo_xian(p.dizuo_deg, 0.0f, p.qianhou_deg, 5000, 0);
    tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 5000, 0);
    diag_stage = 0xA004;  /* 恢复动作已完成 */
    return 1;
}

/*------------------------------------------------------------------------------------------------------------------
//  @brief              一键保存当前塔吊姿态到 Flash
//                      上电把塔吊摆到目标姿态后调用一次；读底座(1)与前后(3)
//                      两轴当前角度，写入 Flash Sector7，掉电不丢。
//  @return            1=保存成功；0=读角度失败或写 Flash 失败
//  @Sample usage:     tower_cal_save_current();
//------------------------------------------------------------------------------------------------------------------*/
uint8_t tower_cal_save_current(void)
{
    float dizuo = tower_axis_read_deg(TA_ADDR_DIZUO);
    float qianhou = tower_axis_read_deg(TA_ADDR_QIANHOU);

    if (isnan(dizuo) || isnan(qianhou))
    {
        return 0;   /* 编码器读失败，不写 Flash。 */
    }
    return tower_param_save(dizuo, qianhou);
}

void tower_cal_erase(void)
{
    tower_param_erase();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              立即停止塔吊电机
//  @return            /
//  @param             /
//  @Sample usage:     ta_diao_ting();
//------------------------------------------------------------------------------------------------------------------
void ta_diao_ting(void)
{
		TTL_Emm_V5_Stop_Now(TA_ADDR_DIZUO, false);
		base_pose_delay(5);
		TTL_Emm_V5_Stop_Now(TA_ADDR_SHENG, false);
		base_pose_delay(5);
		TTL_Emm_V5_Stop_Now(TA_ADDR_QIANHOU, false);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              临时设置并核对塔吊底座的驱动器 PID
//  @return            1=设置成功，0=失败
//  @param             kp 比例增益
//  @param             ki 积分增益
//  @param             kd 微分增益
//  @Sample usage:     tower_dizuo_set_pid(kp, ki, kd);
//------------------------------------------------------------------------------------------------------------------
uint8_t tower_dizuo_set_pid(uint32_t kp, uint32_t ki, uint32_t kd)
{
    uint32_t old[3], requested[3] = {kp, ki, kd};
    if (TTL_EmmV5_ReadPID(TA_ADDR_DIZUO, old) == 0)
    {
        return 0;
    }
    uint8_t ok = TTL_EmmV5_WritePID_RAM(TA_ADDR_DIZUO, requested);
    if (ok == 0)
    {
        TTL_EmmV5_WritePID_RAM(TA_ADDR_DIZUO, old);
    }
    return ok;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              保存并核对塔吊底座的驱动器 PID
//  @return            1=设置成功，0=失败
//  @param             kp 比例增益
//  @param             ki 积分增益
//  @param             kd 微分增益
//  @Sample usage:     tower_dizuo_save_pid(kp, ki, kd);
//------------------------------------------------------------------------------------------------------------------
uint8_t tower_dizuo_save_pid(uint32_t kp, uint32_t ki, uint32_t kd)
{
    uint32_t old[3], requested[3] = {kp, ki, kd};
    /* 写Flash前先确认能读取Emm V5三参数格式；不自动重试Flash写入。 */
    if (TTL_EmmV5_ReadPID(TA_ADDR_DIZUO, old) == 0)
    {
        return 0;
    }
    uint8_t ok = TTL_EmmV5_WritePID_Flash(TA_ADDR_DIZUO, requested);
    return ok;
}

/* 位置换算与到位判断 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将指定轴的角度换算成编码器反馈计数
//                      实测：三轴0x36都是编码器刻度65536/圈。
//                      底座带2.5齿轮=455.1步/度(方向反)；升降182.0步/度(方向反)；前后182.0步/度(方向正)。
//                      符号=命令角度方向与0x36读数方向的关系
//  @return            对应的有符号编码器计数
//  @param             addr 电机地址
//  @param             deg 角度（°）
//  @Sample usage:     tower_deg_to_read(addr, deg);
//------------------------------------------------------------------------------------------------------------------
int32_t tower_deg_to_read(uint8_t addr, float deg)
{
    switch (addr)
    {
        case TA_ADDR_DIZUO:  return (int32_t)lroundf(-deg * (65536.0f / 360.0f) * 2.5f);
        case TA_ADDR_SHENG:  return (int32_t)lroundf(-deg * (65536.0f / 360.0f));
        default:             return (int32_t)lroundf( deg * (65536.0f / 360.0f));   // 前后：方向与底座相反
    }
}

//------------------------------------------------------------------------------------------------------------------
//  @brief              由编码器读数反算轴的绝对角度（tower_deg_to_read 的逆）
//  @return            角度（°）；读位置失败返回 NaN
//  @param             addr 电机地址；deg_hint 该轴上次目标角度，用于扣除 ta_enc_offset
//  @Sample usage:     deg = tower_axis_read_deg(TA_ADDR_DIZUO);
//------------------------------------------------------------------------------------------------------------------
float tower_axis_read_deg(uint8_t addr)
{
    int32_t p = TTL_read_pos(addr);
    float deg;
    float steps_per_deg;

    if (p == -999999)
    {
        return NAN;
    }
    steps_per_deg = (addr == TA_ADDR_DIZUO) ?
                    -(65536.0f / 360.0f) * 2.5f :
                    (addr == TA_ADDR_SHENG) ?
                    -(65536.0f / 360.0f) :
                    (65536.0f / 360.0f);
    deg = (float)p / steps_per_deg;

    /* 扣除运行时记录的安装偏置，得到与命令角度同一坐标系的角度。 */
    if (addr <= 3 && ta_offset_ok[addr])
    {
        deg -= (float)ta_enc_offset[addr] / steps_per_deg;
    }
    return deg;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              记录指定轴的实际运动起点并更新绝对目标
//  @return            /
//  @param             addr 电机地址
//  @param             deg 角度（°）
//  @Sample usage:     ta_yu_set(addr, deg);
//------------------------------------------------------------------------------------------------------------------
static void ta_yu_set(uint8_t addr, float deg)
{
	int32_t p = TTL_read_pos(addr);
	float old_target;
	if (addr == TA_ADDR_DIZUO)
	{
		old_target = ta_mu_d;
	}
	else
	{
		old_target = (addr == TA_ADDR_SHENG) ? ta_mu_s : ta_mu_q;
	}
	/* 上一次目标确认到位后才重新计算编码器偏置。
	   运动中沿用已有偏置，根据实际位置计算剩余行程。 */
	if (p != -999999 && TTL_read_arrived(addr) == 1)
	{
		ta_enc_offset[addr] = p - tower_deg_to_read(addr, old_target);
		ta_offset_ok[addr] = 1;
	}
	ta_early_valid[addr] = (p != -999999 && ta_offset_ok[addr]);
	int32_t travel = ta_early_valid[addr] ?
	                tower_deg_to_read(addr, deg) + ta_enc_offset[addr] - p : 0;
	if (addr == TA_ADDR_DIZUO)
	{
		ta_qi_d = p;
		ta_yu_d = travel;
		ta_mu_d = deg;
	}
	else if (addr == TA_ADDR_SHENG)
	{
		ta_qi_s = p;
		ta_yu_s = travel;
		ta_mu_s = deg;
	}
	else
	{
		ta_qi_q = p;
		ta_yu_q = travel;
		ta_mu_q = deg;
	}
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              把指定轴的提前量换算成编码器计数幅值
//  @return            提前放行计数
//  @param             addr 电机地址
//  @param             deg 角度（°）
//  @Sample usage:     ta_yu_bu(addr, deg);
//------------------------------------------------------------------------------------------------------------------
static int32_t ta_yu_bu(uint8_t addr, float deg)
{
	int32_t v = tower_deg_to_read(addr, deg);
	return (v < 0) ? -v : v;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              等待指定塔吊轴到位或达到提前量
//                      mask 可组合 TA_WAIT_DIZUO、TA_WAIT_SHENG 和 TA_WAIT_QIANHOU。
//  @return            /
//  @param             mask 参与等待的塔吊轴掩码
//  @param             max_ms 最长等待时间（ms）
//  @param             silk 1为接近即放行，0为严格等待到位
//  @Sample usage:     tower_wait_mask(mask, max_ms, silk);
//------------------------------------------------------------------------------------------------------------------
void tower_wait_mask(uint8_t mask, uint16_t max_ms, uint8_t silk)
{
		if (max_ms == 0)
		{
			return;
		}         

		uint32_t t0 = HAL_GetTick();
		uint8_t stable = 0;                                      // 到位连续确认次数)
		uint8_t seen_moving = 0;                                 // 本周期内是否观测到电机真的动过
		uint8_t fail_cnt = 0;                                    // 连续"全无应答"轮数(防总线偶发抖动误兜底)
		uint8_t ti_qian = 0;                                     // 本轮有无电机"剩余≤提前量"视同到位
	int32_t pos, sheng_yu;                                   // 丝滑用：0x36实时位置 / 剩余步数(应走-已走)
		base_pose_delay((max_ms > 15) ? 15 : max_ms);                  // 等驱动清除上一条到位标志

	while (HAL_GetTick() - t0 < max_ms)
		{
			base_pose_poll(); // 机械臂等待期间持续定位；不在串口应答字节之间插入I2C
				uint8_t any_valid = 0;                            // 本轮至少一个电机有应答(总线正常)
				uint8_t all_arrived = 1;                          // 在等的电机全都(视同)到位
				uint8_t any_moving = 0;                           // 本轮有任一电机还在运动中
				int8_t st;                                        // 单个电机状态：1到位 0运动中 -1无应答
				ti_qian = 0;                                      // 每轮重置提前量命中标志

				if (mask & TA_WAIT_DIZUO)                         // 在等底座
				{
						st = TTL_read_arrived(TA_ADDR_DIZUO);     // 查底座到位状态

						if (silk && st != -1 && ta_early_valid[TA_ADDR_DIZUO])
						{
								pos = TTL_read_pos(TA_ADDR_DIZUO);       // 读底座实时位置
								if (pos != -999999)                     // 读到了有效位置
								{
										sheng_yu = ta_yu_d - (pos - ta_qi_d);    // 剩余步数=应走-已走
										if (sheng_yu < 0)
										{
											sheng_yu = -sheng_yu;
										}
										if (sheng_yu <= ta_yu_bu(TA_ADDR_DIZUO, yu_dizuo))
										{
											st = 1;
											ti_qian = 1;
										}   // 剩余≤提前量：视同到位放行
								}
						}
						if (st >= 0)
						{
							any_valid = 1;               // 有应答，总线正常
						}
						if (st == 0)
						{
							any_moving = 1;              // 运动中=真在走
						}
						if (st != 1)
						{
							all_arrived = 0;              // 底座没到位，整体不算到位
						}
				}

				if (mask & TA_WAIT_SHENG)                         // 在等升降(逻辑同底座)
					{
							st = TTL_read_arrived(TA_ADDR_SHENG);
							if (silk && st != -1 && ta_early_valid[TA_ADDR_SHENG])
							{
									pos = TTL_read_pos(TA_ADDR_SHENG);
									if (pos != -999999)
									{
										sheng_yu = ta_yu_s - (pos - ta_qi_s);    // 剩余步数=应走-已走
										if (sheng_yu < 0)
										{
											sheng_yu = -sheng_yu;
										}
										if (sheng_yu <= ta_yu_bu(TA_ADDR_SHENG, yu_sheng))
										{
											st = 1;
											ti_qian = 1;
										}   // 剩余≤提前量：视同到位放行
									}
							}
							if (st >= 0)
							{
								any_valid = 1;               // 有应答
							}
							if (st == 0)
							{
								any_moving = 1;              // 运动中
							}
							if (st != 1)
							{
								all_arrived = 0;              // 没到位
							}
					}

				if (mask & TA_WAIT_QIANHOU)                       // 在等前后(逻辑同底座)
					{
							st = TTL_read_arrived(TA_ADDR_QIANHOU);    // 查前后到位状态
							if (silk && st != -1 && ta_early_valid[TA_ADDR_QIANHOU])
							{
									pos = TTL_read_pos(TA_ADDR_QIANHOU);      // 读前后实时位置
									if (pos != -999999)                     // 读到了有效位置
									{
											sheng_yu = ta_yu_q - (pos - ta_qi_q);    // 剩余步数=应走-已走
											if (sheng_yu < 0)
											{
												sheng_yu = -sheng_yu;
											}
											if (sheng_yu <= ta_yu_bu(TA_ADDR_QIANHOU, yu_qianhou))
											{
												st = 1;
												ti_qian = 1;
											}   // 剩余≤提前量：视同到位放行
									}
							}
						if (st >= 0)
						{
							any_valid = 1;               // 有应答
						}
						if (st == 0)
						{
							any_moving = 1;              // 运动中
						}
						if (st != 1)
						{
							all_arrived = 0;              // 没到位
						}
				}

				if (any_valid == 0)                                   // 本轮一个应答都没有
				{
						++fail_cnt;
						if (fail_cnt >= 3)                       // 连续3轮全无应答
						{
								uint32_t used = HAL_GetTick() - t0;          // 已等的时间
								if (used < max_ms)
								{
									base_pose_delay(max_ms - used);  // 凑满max_ms
								}

								return;
						}
						base_pose_delay(4);
						continue;
				}
				fail_cnt = 0;                             // 有应答就清零失败计数

				//判断全部通过
				if (silk && all_arrived && ti_qian)   // 丝滑：在等的电机都(视同)到位且有提前放行命中
				{
						return;
				}

				if (any_moving)
				{
					seen_moving = 1;                   // 见过运动中，后面确认就不走零行程分支
				}

				if (all_arrived)                                   // 在等的全部到位
					{
							uint32_t el = HAL_GetTick() - t0;      // 已等待时长
							if (seen_moving && el >= 40)          // 动过的：最短40ms后才认到位(给驱动时间清旧标志+走出到位窗口)
							{
							++stable;
							if (stable >= 2)            // 连续2轮都到位才认(防标志抖动)
							{
									return;
							}
					}
					else if (seen_moving == 0 && el >= 60)   // 没动过的(零行程：目标=当前位)：60ms持续到位也认
					{
							++stable;
							if (stable >= 2)            // 同样连续2轮确认
							{
									return;
							}
					}
							else
							{
								stable = 0;                       // 时间窗口没到，确认计数清零
							}
				}
				else
				{
					stable = 0;                                   // 有电机没到位，确认计数清零
				}
				base_pose_delay(4);                                      // 轮询节奏4ms一轮
	}
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              等待塔吊三轴到位或达到提前量
//  @return            /
//  @param             max_ms 最长等待时间（ms）
//  @param             silk 1为接近即放行，0为严格等待到位
//  @Sample usage:     tower_wait_all(max_ms, silk);
//------------------------------------------------------------------------------------------------------------------
void tower_wait_all(uint16_t max_ms, uint8_t silk)
{
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_SHENG | TA_WAIT_QIANHOU, max_ms, silk);
}

/* 单轴和多轴运动指令 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              旋转塔吊底座到指定绝对角度
//                      底座驱动是32细分
//  @return            /
//  @param             angle 目标角度（°）
//  @Sample usage:     ta_diao_zhuan(angle);
//------------------------------------------------------------------------------------------------------------------
void ta_diao_zhuan(float angle)
{
	uint8_t dir = (angle >= 0) ? 1 : 0;   // 底座方向反了：正角发dir1，负角发dir0
	float   m   = ((angle >= 0) ? angle : -angle) * TA_DIZUO_FEN * TA_DIZUO_CHILUN;

	ta_yu_set(TA_ADDR_DIZUO, angle);                                        // 记丝滑基准(用底座角度换算，不是m)
	TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_DIZUO, dir, ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO), ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO), m, true, false);   // 一条命令直达，驱动器梯形加减速自带缓起缓停
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              更新动态追踪使用的前后轴绝对角度
//                      0=前伸到头(极限)，数增大=收缩；负值=想伸得比极限还远，禁发
//                      内部钳制>=0；钳后deg恒正，方向恒dir0(与tower_*里hou>=0一致)
//  @return            /
//  @param             deg 角度（°）
//  @Sample usage:     ta_qianhou_move(deg);
//------------------------------------------------------------------------------------------------------------------
void ta_qianhou_move(float deg)
{
	if (deg < 0.0f)
	{
		deg = 0.0f;                                     // 0=前伸极限，不能给负的
	}
	ta_yu_set(TA_ADDR_QIANHOU, deg);
	/* 用MMCL多机包发：实测单机0xFD直发这台电机不执行（正常流程全走MMCL所以一直没事），改成和tower_*同款 */
	ttl_mmcl_len = 0;
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, 0, TA_VEL_QIANHOU, TA_ACC_QIANHOU, deg, true, false);
	TTL_Emm_V5_Multi_Motor_Cmd(0);                                  // sync=0子命令收到即执行，无需同步帧
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              底座先转，等待后同步启动升降和伸缩
//  @return            /
//  @param             zhuan 塔吊底座目标角度（°）
//  @param             sheng 升降轴绝对目标角度（°）
//  @param             hou 伸缩轴绝对目标角度（°）
//  @param             ms 持续或等待时间（ms）
//  @param             silk 1为接近即放行，0为严格等待到位
//  @Sample usage:     tower_dizuo_xian(zhuan, sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------
void tower_dizuo_xian(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk)
{
			//底座先发车（绝对位置模式：zhuan=0是回零位，也要等！）
			ta_diao_zhuan(zhuan);

			tower_wait_mask(TA_WAIT_DIZUO, ms, silk);

			//升降+前后
			ttl_mmcl_len = 0;
			uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
			float mag_sheng = (sheng >= 0) ? sheng : -sheng;
			ta_yu_set(TA_ADDR_SHENG, sheng);
			TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng, ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG), ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG), mag_sheng, true, false);
			uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
			float mag_qianhou = (hou >= 0) ? hou : -hou;
			ta_yu_set(TA_ADDR_QIANHOU, hou);
			TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou, ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU), ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU), mag_qianhou, true, false);
			TTL_Emm_V5_Multi_Motor_Cmd(0);
			base_pose_delay(5);
			TTL_Emm_V5_Synchronous_motion(0);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              先同步启动升降和伸缩，等待后再转底座
//  @return            /
//  @param             zhuan 塔吊底座目标角度（°）
//  @param             sheng 升降轴绝对目标角度（°）
//  @param             hou 伸缩轴绝对目标角度（°）
//  @param             ms 持续或等待时间（ms）
//  @param             silk 1为接近即放行，0为严格等待到位
//  @Sample usage:     tower_dizuo_hou(zhuan, sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------
void tower_dizuo_hou(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk)
{
	//升降+前后
	ttl_mmcl_len = 0;
	uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
	float mag_sheng = (sheng >= 0) ? sheng : -sheng;
	ta_yu_set(TA_ADDR_SHENG, sheng);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng, ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG), ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG), mag_sheng, true, false);
	uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
	float mag_qianhou = (hou >= 0) ? hou : -hou;
	ta_yu_set(TA_ADDR_QIANHOU, hou);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou, ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU), ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU), mag_qianhou, true, false);
	TTL_Emm_V5_Multi_Motor_Cmd(0);
	base_pose_delay(5);
	TTL_Emm_V5_Synchronous_motion(0);

	tower_wait_mask(TA_WAIT_SHENG | TA_WAIT_QIANHOU, ms, silk);   /* 绝对模式：参数=0也是走到零位，必须等 */

		//底座再发车
		ta_diao_zhuan(zhuan);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              先动升降，等待后同步启动底座和伸缩
//  @return            /
//  @param             zhuan 塔吊底座目标角度（°）
//  @param             sheng 升降轴绝对目标角度（°）
//  @param             hou 伸缩轴绝对目标角度（°）
//  @param             ms 持续或等待时间（ms）
//  @param             silk 1为接近即放行，0为严格等待到位
//  @Sample usage:     tower_dizuo_sheng_zhuanyong(zhuan, sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------
void tower_dizuo_sheng_zhuanyong(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk)
{
	// ① 升降先发车（单机命令）
	uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
	float   mag_sheng = (sheng >= 0) ? sheng : -sheng;
	ta_yu_set(TA_ADDR_SHENG, sheng);
	TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng, ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG), ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG), mag_sheng, true, false);
	//base_pose_delay();

	tower_wait_mask(TA_WAIT_SHENG, ms, silk);   /* 绝对模式：sheng=0是升降回零位（大动作），必须等 */

	// ② 底座+前后 多机同步包
	ttl_mmcl_len = 0;
	uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
	float   mag_qianhou = (hou >= 0) ? hou : -hou;
	ta_yu_set(TA_ADDR_QIANHOU, hou);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou, ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU), ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU), mag_qianhou, true, false);
	uint8_t dir_dizuo = (zhuan >= 0) ? 1 : 0;   // 底座方向反了：正角发dir1，负角发dir0
		float mag_dizuo = ((zhuan >= 0) ? zhuan : -zhuan) * TA_DIZUO_FEN * TA_DIZUO_CHILUN;
		ta_yu_set(TA_ADDR_DIZUO, zhuan);
		TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_DIZUO, dir_dizuo, ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO), ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO), mag_dizuo, true, false);
		TTL_Emm_V5_Multi_Motor_Cmd(0);
		base_pose_delay(5);
		TTL_Emm_V5_Synchronous_motion(0);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              先动升降，等待后同步启动底座和伸缩
//  @return            /
//  @param             zhuan 塔吊底座目标角度（°）
//  @param             sheng 升降轴绝对目标角度（°）
//  @param             hou 伸缩轴绝对目标角度（°）
//  @param             ms 持续或等待时间（ms）
//  @param             silk 1为接近即放行，0为严格等待到位
//  @Sample usage:     tower_dizuo_sheng(zhuan, sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------
void tower_dizuo_sheng(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk)
{
	// ① 升降先发车（单机命令）
	uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
	float   mag_sheng = (sheng >= 0) ? sheng : -sheng;
	ta_yu_set(TA_ADDR_SHENG, sheng);
	TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng, ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG), ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG), mag_sheng, true, false);
	//base_pose_delay();

	tower_wait_mask(TA_WAIT_SHENG, ms, silk);   /* 绝对模式：sheng=0是升降回零位（大动作），必须等；silk=1时接近即放行(丝滑衔接) */

	// ② 底座+前后 多机同步包
	ttl_mmcl_len = 0;
	uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
	float   mag_qianhou = (hou >= 0) ? hou : -hou;
	ta_yu_set(TA_ADDR_QIANHOU, hou);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou, ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU), ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU), mag_qianhou, true, false);
	uint8_t dir_dizuo = (zhuan >= 0) ? 1 : 0;   // 底座方向反了：正角发dir1，负角发dir0
	float mag_dizuo = ((zhuan >= 0) ? zhuan : -zhuan) * TA_DIZUO_FEN * TA_DIZUO_CHILUN;
	ta_yu_set(TA_ADDR_DIZUO, zhuan);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_DIZUO, dir_dizuo, ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO), ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO), mag_dizuo, true, false);
	TTL_Emm_V5_Multi_Motor_Cmd(0);
	base_pose_delay(5);
	TTL_Emm_V5_Synchronous_motion(0);
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief              下发指定转速和加速度的升降指令
//  @return            /
//  @param             sheng 升降轴绝对目标角度（°）
//  @param             speed 升降轴转速（RPM）
//  @param             acc 驱动器加速度档位
//  @Sample usage:     tower_sheng_start(sheng, speed, acc);
//------------------------------------------------------------------------------------------------------------------
void tower_sheng_start(float sheng, uint16_t speed, uint8_t acc)
{
	uint8_t dir = (sheng >= 0.0f) ? 1 : 0;
	float mag = (sheng >= 0.0f) ? sheng : -sheng;
	ta_yu_set(TA_ADDR_SHENG, sheng);
	TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_SHENG, dir, speed, acc, mag, true, false);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              单独驱动升降轴并按参数等待
//  @return            /
//  @param             sheng 升降轴绝对目标角度（°）
//  @param             ms 持续或等待时间（ms）
//  @param             silk 1为接近即放行，0为严格等待到位
//  @Sample usage:     tower_sheng(sheng, ms, silk);
//------------------------------------------------------------------------------------------------------------------
void tower_sheng(float sheng, uint16_t ms, uint8_t silk)
{
	uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
	float   mag_sheng = (sheng >= 0) ? sheng : -sheng;
	uint16_t speed = 1500;
	uint8_t acc = 240;
	// 单轴下探/抬升沿用独立初值，抓放时可分别调整。
	if (ta_profile == TA_MOTION_PUT)
	{
		speed = TA_PUT_VEL_SHENG_SINGLE;
		acc = TA_PUT_ACC_SHENG_SINGLE;
	}
	else if (ta_profile == TA_MOTION_CATCH)
	{
		speed = TA_CATCH_VEL_SHENG_SINGLE;
		acc = TA_CATCH_ACC_SHENG_SINGLE;
	}
	ta_yu_set(TA_ADDR_SHENG, sheng);           // 预置到位判定目标
	TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng, ta_speed(speed), acc, mag_sheng, true, false);
	tower_wait_mask(TA_WAIT_SHENG, ms, silk);   // 只等升降
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief              先同步定位底座和伸缩，等待后再动升降
//  @return            /
//  @param             zhuan 塔吊底座目标角度（°）
//  @param             sheng 升降轴绝对目标角度（°）
//  @param             hou 伸缩轴绝对目标角度（°）
//  @param             ms 持续或等待时间（ms）
//  @param             silk 1为接近即放行，0为严格等待到位
//  @Sample usage:     tower_sheng_hou(zhuan, sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------
void tower_sheng_hou(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk)
{
	//① 底座+前后 先发车（多机同步包）
	ttl_mmcl_len = 0;
	uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
	float mag_qianhou = (hou >= 0) ? hou : -hou;
	ta_yu_set(TA_ADDR_QIANHOU, hou);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou, ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU), ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU), mag_qianhou, true, false);
	uint8_t dir_dizuo = (zhuan >= 0) ? 1 : 0;
	float mag_dizuo = ((zhuan >= 0) ? zhuan : -zhuan) * TA_DIZUO_FEN * TA_DIZUO_CHILUN;
	ta_yu_set(TA_ADDR_DIZUO, zhuan);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_DIZUO, dir_dizuo, ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO), ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO), mag_dizuo, true, false);
	TTL_Emm_V5_Multi_Motor_Cmd(0);
	base_pose_delay(5);
	TTL_Emm_V5_Synchronous_motion(0);

	tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, ms, silk);   /* 绝对模式：参数=0也是走到零位，必须等 */

	//② 升降 最后发车（单机命令）
	uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
	float mag_sheng = (sheng >= 0) ? sheng : -sheng;
	ta_yu_set(TA_ADDR_SHENG, sheng);
	TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng, ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG), ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG), mag_sheng, true, false);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              同步下发塔吊的底座、升降和伸缩目标
//                      函数发出同步启动命令后返回，最后阶段到位可用 tower_wait_all 等待。
//                      原理：三轴全部装进多机同步包，一条广播命令同一瞬间开动，
//                      函数立即返回，不等待到位（由调用方HAL_Delay保证）
//  @return            /
//  @param             zhuan 塔吊底座目标角度（°）
//  @param             sheng 升降轴绝对目标角度（°）
//  @param             hou 伸缩轴绝对目标角度（°）
//  @Sample usage:     tower_dizuo_tongshi(zhuan, sheng, hou);
//------------------------------------------------------------------------------------------------------------------
void tower_dizuo_tongshi(float zhuan, float sheng, float hou)
{
			// 1.三轴位置命令全部装进多机同步包（只装缓冲，还没动）
			ttl_mmcl_len = 0;
			uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
			float mag_sheng = (sheng >= 0) ? sheng : -sheng;
			ta_yu_set(TA_ADDR_SHENG, sheng);
			TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng, ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG), ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG), mag_sheng, true, false);
		uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
		float mag_qianhou = (hou >= 0) ? hou : -hou;
		ta_yu_set(TA_ADDR_QIANHOU, hou);
		TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou, ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU), ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU), mag_qianhou, true, false);
		// 底座：正=dir1，负=dir0（方向已反转）；32细分角度×2补偿
		uint8_t dir_dizuo = (zhuan >= 0) ? 1 : 0;   // 底座方向反了：正角发dir1，负角发dir0
		float   mag_dizuo = ((zhuan >= 0) ? zhuan : -zhuan) * TA_DIZUO_FEN * TA_DIZUO_CHILUN;
		ta_yu_set(TA_ADDR_DIZUO, zhuan);
		TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_DIZUO, dir_dizuo, ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO), ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO), mag_dizuo, true, false);

		// 2.发多机包+同步启动，三轴同一瞬间开动
		TTL_Emm_V5_Multi_Motor_Cmd(0);
		base_pose_delay(5);
		TTL_Emm_V5_Synchronous_motion(0);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              同步发送塔吊三轴目标，供行驶时并行执行
//                      发送新目标时清除之前的提前量基准。
//  @return            /
//  @param             zhuan 塔吊底座目标角度（°）
//  @param             sheng 升降轴绝对目标角度（°）
//  @param             hou 伸缩轴绝对目标角度（°）
//  @Sample usage:     tower_dizuo_tongshi_start(zhuan, sheng, hou);
//------------------------------------------------------------------------------------------------------------------
void tower_dizuo_tongshi_start(float zhuan, float sheng, float hou)
{
	ta_mu_d = zhuan;
	ta_mu_s = sheng;
	ta_mu_q = hou;
	ta_early_valid[TA_ADDR_DIZUO] = 0;
	ta_early_valid[TA_ADDR_SHENG] = 0;
	ta_early_valid[TA_ADDR_QIANHOU] = 0;

	ttl_mmcl_len = 0;
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, sheng >= 0 ? 1 : 0,
		ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG), ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG),
		sheng >= 0 ? sheng : -sheng, true, false);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, hou >= 0 ? 0 : 1,
		ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU), ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU),
		hou >= 0 ? hou : -hou, true, false);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_DIZUO, zhuan >= 0 ? 1 : 0,
		ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO), ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO),
		(zhuan >= 0 ? zhuan : -zhuan) * TA_DIZUO_FEN * TA_DIZUO_CHILUN, true, false);
	TTL_Emm_V5_Multi_Motor_Cmd(0);
	base_pose_delay(5); // 沿用原发送间隔，只等通信间隔，不等机械臂到位。
	TTL_Emm_V5_Synchronous_motion(0);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              同步启动升降和伸缩并等待两轴
//  @return            /
//  @param             sheng 升降轴绝对目标角度（°）
//  @param             hou 伸缩轴绝对目标角度（°）
//  @param             ms 持续或等待时间（ms）
//  @param             silk 1为接近即放行，0为严格等待到位
//  @Sample usage:     tower_sheng_shou(sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------
void tower_sheng_shou(float sheng, float hou, uint16_t ms, uint8_t silk)
{
	ttl_mmcl_len = 0;
	uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
	float mag_sheng = (sheng >= 0) ? sheng : -sheng;
	ta_yu_set(TA_ADDR_SHENG, sheng);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng, ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG), ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG), mag_sheng, true, false);
	uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
	float mag_qianhou = (hou >= 0) ? hou : -hou;
	ta_yu_set(TA_ADDR_QIANHOU, hou);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou, ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU), ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU), mag_qianhou, true, false);
	TTL_Emm_V5_Multi_Motor_Cmd(0);
	base_pose_delay(5);
	TTL_Emm_V5_Synchronous_motion(0);
	tower_wait_mask(TA_WAIT_SHENG | TA_WAIT_QIANHOU, ms, silk);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              先同步抬升和收臂，等待后再转底座
//                      用途：抓着料转场时先升高收回再转,转底座时爪已贴车身,甩弧扫不到东西；
//                      转底座不阻塞(最后一条单机命令直达),到位由调用方wait_all收,和底盘回位并行
//  @return            /
//  @param             zhuan 塔吊底座目标角度（°）
//  @param             sheng 升降轴绝对目标角度（°）
//  @param             hou 伸缩轴绝对目标角度（°）
//  @param             ms 持续或等待时间（ms）
//  @param             silk 1为接近即放行，0为严格等待到位
//  @Sample usage:     tower_sheng_shou_zhuan(zhuan, sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------
void tower_sheng_shou_zhuan(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk)
{
	// ① 升+缩 多机同步包(底座不进包,全程不动)
	ttl_mmcl_len = 0;
	uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
	float   mag_sheng = (sheng >= 0) ? sheng : -sheng;
	ta_yu_set(TA_ADDR_SHENG, sheng);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng, ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG), ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG), mag_sheng, true, false);
	uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
	float   mag_qianhou = (hou >= 0) ? hou : -hou;
	ta_yu_set(TA_ADDR_QIANHOU, hou);
	TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou, ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU), ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU), mag_qianhou, true, false);
	TTL_Emm_V5_Multi_Motor_Cmd(0);
	base_pose_delay(5);
	TTL_Emm_V5_Synchronous_motion(0);

	tower_wait_mask(TA_WAIT_SHENG | TA_WAIT_QIANHOU, ms, silk);   // 升缩都到位才转,底座全程不动

	// ② 转底座(升降/前后保持不动,不阻塞)
	uint8_t dir_dizuo = (zhuan >= 0) ? 1 : 0;   // 底座方向反了：正角发dir1，负角发dir0
	float mag_dizuo = ((zhuan >= 0) ? zhuan : -zhuan) * TA_DIZUO_FEN * TA_DIZUO_CHILUN;
	ta_yu_set(TA_ADDR_DIZUO, zhuan);
	TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_DIZUO, dir_dizuo, ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO), ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO), mag_dizuo, true, false);
}

