#include "start_area.h"
#include "Base_motor.h"
#include "visual.h"
#include "base_task.h"
#include "tower_task.h"
#include "global_var.h"
#include "X_V2_TLL.h"
#include "screen.h"
#include "ops.h"
#include "bus_servo.h"
#include "stdio.h"

#define RING_PITCH_MM  150.0f
#define RING_STEP_DIR  (-1.0f)

static uint8_t active_batch = 0;  // 当前抓取批次：0第一批，1第二批

/* 各条路线共用的抓料准备与回位 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              选择原料区当前抓取的任务批次
//  @return            /
//  @param             batch 批次编号，0为第一批，1为第二批
//  @Sample usage:     raw_select_batch(batch);
//------------------------------------------------------------------------------------------------------------------
void raw_select_batch(uint8_t batch)
{
	active_batch = batch ? 1 : 0;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              展开塔吊到动态抓取起始姿态
//                      动作只发命令，由后续追踪与机械臂展开并行。
//  @return            /
//  @param             lift_first 是否先抬升再展开抓取姿态
//  @Sample usage:     raw_track_ready(lift_first);
//------------------------------------------------------------------------------------------------------------------
void raw_track_ready(uint8_t lift_first)
{
	if (lift_first)
	{
		tower_sheng(0, 1500, 1); // 放料/失败后先升到0，按提前量放行后转回初始姿态。
	}
	tower_dizuo_tongshi(-139, 0, 200);      // 三轴同时回初始位置，升降保持0。
	claw_extend();                          // 到达夹取点才把前后轴伸到抓取位。
	claw_set_jiao();
	zhui_zong_init(200);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              接近原料区时预置抓取姿态并提前识别第一只物料
//  @return            /
//  @param             /
//  @Sample usage:     raw_approach_ready();
//------------------------------------------------------------------------------------------------------------------
void raw_approach_ready(void)
{
	raw_track_ready(0);
	raw_zone_watch(active_batch ? batch2_color[0] : batch1_color[0]);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              让底盘回接近位并把抓到的物料放到车盘
//                      启用动态运动确认时，底盘回到接近位才张爪。
//  @return            1=完成放料及回位流程，0=回位失败
//  @param             approach_x 原料区接近位的 X 坐标（mm）
//  @param             approach_y 原料区接近位的 Y 坐标（mm）
//  @param             last 1为本批最后一只物料
//  @Sample usage:     raw_finish_grab(approach_x, approach_y, last);
//------------------------------------------------------------------------------------------------------------------
uint8_t raw_finish_grab(float approach_x, float approach_y, uint8_t last)
{
	// 先让底盘回接近位，后续等机械臂时也会推进底盘动作。
	if (goto_xy_back_start(approach_x, approach_y, 180) == 0)
	{
		return 0;
	}

	tower_wait_all(2000, 1); // 恢复原提前量衔接，接近车盘姿态后发330目标。
	if (goto_xy_back_failed())
	{
		Motor_Stop();
		return 0;
	}
	tower_sheng(330, 0, 1); // 只发升降命令，随后等待250ms再松爪，不额外等到位。
	base_pose_delay(250);
	if (goto_xy_back_failed())
	{
		Motor_Stop();
		return 0;
	}
	if (zhui_motion_gate_enabled() && goto_xy_back_wait() == 0)
	{
		Motor_Stop();
		return 0; // 回位未完成或失败，保持夹紧，不能放料。
	}
	claw_set_jiao();
	base_pose_delay(100);
	if (goto_xy_back_failed())
	{
		Motor_Stop();
		return 0;
	}

	if (last)
	{
		identify_pos(close);
	}
	else
	{
		raw_track_ready(1);
		tower_wait_all(2000, 1); // 初始姿态按提前量放行，再等待底盘回位后抓下一只。
	}
	return goto_xy_back_wait();
}

/* 初赛：扫码、两批物料任务、回起点 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              前往初赛二维码位置并读取任务
//  @return            1=扫码成功，0=导航或扫码失败
//  @param             /
//  @Sample usage:     goto_QR();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_QR(void)
{
	identify_pos(close);
	if (goto_xy_ops(960, 0, 90, 0, 0, 0) == 0)
	{
		return 0; // 第5参：1=漂移，0=普通导航；第6参0关闭识别姿态触发。
	}
	HAL_Delay(200);
	if (qr_read_task() == 0)   // 读失败(内部已重试30秒)：用硬编码测试数据兜底，正式跑前删
	{
		batch1_color[0]=COL_RED; batch1_color[1]=COL_BLACK; batch1_color[2]=COL_LIGHTBLUE;
		batch1_ring[0]=1; batch1_ring[1]=2; batch1_ring[2]=3;
		batch2_color[0]=COL_BLACK; batch2_color[1]=COL_RED; batch2_color[2]=COL_LIGHTBLUE;
		batch2_ring[0]=2; batch2_ring[1]=3; batch2_ring[2]=1;
	}

	HAL_Delay(100);

	screen_send_task();
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按初赛第一批任务到原料区抓取物料
//  @return            1=任务完成，0=导航或抓取失败
//  @param             /
//  @Sample usage:     goto_raw();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_raw(void)
{
	raw_select_batch(0);
	uint8_t i;
	claw_set_jiao();

	if (goto_xy_ops(930, 925, 180, 400, 1, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}
	//goto_xy_ops(930, 925, 90, 0, 0, 0)
	//HAL_Delay(100);
	//turn_to_head(180);
	// 最后400mm才展开动态抓取姿态并启动首色识别，途中不发普通识别姿态。
	if (goto_xy_ops(124, 925, 180, 0, 0, 4000) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	} // 4000/10=提前400mm，动态抓取姿态。

	for (i = 0; i < 3; i++)
	{
		uint8_t want = batch1_color[i];
		uint8_t retry = 0;   // 同色重抓计数
		zhui_zong_wait_motion(i != 0); // 首只直接跟随；第2、3只等待确认运动，总开关在tower_task.c第一行。

		while (1)   // 失败重抓同色，连续3次失败停止，不跳过空槽。
		{
			car_zhuan_pan(batch1_ring[i]);

			// 动静确认放行后连续跟随；同一物料的失败重试保留已放行状态。
			if (zhui_zong_run_lian(want, 60000))
			{
				// 每次抓到料都回接近位，第三只也回；不再按旧围栏条件跳过。
				if (raw_finish_grab(124, 925, i == 2) == 0)
				{
					Motor_Stop();
					visual_idle();
					return 0;
				}
				break;   // 抓到了:进下一只
			}
			// 失败:先回接近位原点,再回识别姿态+张爪,原地重抓同一个色
			goto_xy_back(124, 925, 180);
			raw_track_ready(1);
			++retry;
			if (retry >= 3)
			{
				Motor_Stop();
				visual_idle();
				return 0; // 不带空槽进入下一颜色或加工流程。
			}
		}
	}
	visual_idle(); // 原料区任务结束后进入空闲模式。
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              初赛第一批物料到粗加工区校准、放料并抓回
//  @return            1=阶段完成，0=阶段失败
//  @param             /
//  @Sample usage:     goto_cujiagong();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_cujiagong(void)
{
	uint16_t i;
	const uint8_t *rings = active_batch ? batch2_ring : batch1_ring;
	// 第三只放料后已在raw_finish_grab收臂并等车回位，这里直接出发。
	claw_set_identify();
	goto_xy_ops(10, 880, 270, 0, 1, 0);
	goto_xy_ops(10, -790, 270, 0, 0, 0);
	car_zhuan_pan(rings[0]); // 到粗加工区后预转首槽，与打开识别姿态、自转并行；按当前批次选槽


	claw_set_identify();
	tower_dizuo_tongshi(-138.5, 0, 280);
	turn_to_head(0);
	HAL_Delay(600);
	
	if (ring_calibrate() == 0)
	{
		Motor_Stop();
		return 0; // 不放料、不进入下一站；把失败传给主流程。
	}
	get_yaw_rel(); // 先刷新定位，再按实测粗加工位置重设XY，保留当前朝向
	set_pos(-48.0f, -863.0f, get_head()); // 2026-10-09校准完成后的实测坐标
	for (i = 0; i < 3; i++)
	{
		claw_set_jiao();
		uint8_t ring = rings[i];
		uint8_t next = (i < 2) ? rings[i+1] : 0;   // 放料后接近最高点即提前转下一槽并回程；最后一次next=0不转

		if (i < 2)
		{
			put_yuan_huan(ring, next, 0);
		}
		else
		{
			put_yuan_huan_open(ring, rings[0], 0); // 最后一放直接预摆到第一抓的圆环
		}
	}

	for (i = 0; i < 3; i++)
	{
		uint8_t ring = rings[i];
		uint8_t w = (i < 2) ? rings[i+1] : 0;

		if (i < 2)
		{
			catch_yuan_huan(ring, ring, w, 0);
		}
		else
		{
			catch_yuan_huan_close(ring, ring, 0);
		}
	}
	
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将初赛第一批物料运到暂存区并放到地面圆环
//  @return            /
//  @param             /
//  @Sample usage:     goto_zancun();
//------------------------------------------------------------------------------------------------------------------
void goto_zancun(void)
{
	uint16_t i;

	goto_xy_ops(-868, -890, 270, 400, 1, 0);
	car_zhuan_pan(batch1_ring[0]); // 漂移结束后预转第一放料槽，与后续直行、识别和校准并行
	claw_set_identify();
	goto_xy_ops(-810, 48, 270, 0, 0, 400);   // 距目标300mm时提前张爪并启动识别姿态。
	
	HAL_Delay(500);
	// 爪子已在行驶中全开，到站后确认识别姿态。
	if (ring_calibrate()) // 校准成功后按暂存区锚点重设XY
	{
		get_yaw_rel();
		set_pos(-843.0f, 90.0f, get_head()); // 按粗加工实测坐标对称换算，保留当前朝向
	}


	for (i = 0; i < 3; i++)
	{
		uint8_t ring = batch1_ring[i];
		uint8_t next = (i < 2) ? batch1_ring[i+1] : 0;

		put_yuan_huan(ring, next, 1);
	}
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按初赛第二批任务到原料区抓取物料
//  @return            1=任务完成，0=导航或抓取失败
//  @param             /
//  @Sample usage:     goto_raw_two();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_raw_two(void)
{
	uint16_t i;
	raw_select_batch(1);
	claw_set_jiao();

	if (goto_xy_ops(-890, 940, 180, 400, 1, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	} // 第5参：1=开启漂移，0=普通导航；第6参：识别姿态触发距离，0=关闭
	// 第二批同样在最后400mm展开姿态，提前识别本批第一只颜色。
	if (goto_xy_ops(124, 925, 180, 0, 0, 4000) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	} // 4000/10=提前400mm，动态抓取姿态。
	for (i = 0; i < 3; i++)
	{
		uint8_t want = batch2_color[i];
		uint8_t retry = 0;   // 同色重抓计数
		zhui_zong_wait_motion(i != 0); // 首只直接跟随；第2、3只等待确认运动，总开关在tower_task.c第一行。

		while (1)   // 失败重抓同色，连续3次失败停止，不跳过空槽。
		{
			car_zhuan_pan(batch2_ring[i]);

			// 动静确认放行后连续跟随；同一物料的失败重试保留已放行状态。
			if (zhui_zong_run_lian(want, 60000))
			{
				// 每次抓到料都回接近位，第三只也回；不再按旧围栏条件跳过。
				if (raw_finish_grab(124, 925, i == 2) == 0)
				{
					Motor_Stop();
					visual_idle();
					return 0;
				}
				break;   // 抓到了:进下一只
			}
			// 失败:先回接近位原点,再回识别姿态+张爪,原地重抓同一个色
			goto_xy_back(124, 925, 180);
			raw_track_ready(1);
			++retry;
			if (retry >= 3)
			{
				Motor_Stop();
				visual_idle();
				return 0; // 不带空槽进入下一颜色或加工流程。
			}
		}
	}
	visual_idle(); // 原料区任务结束后进入空闲模式。
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              初赛第二批物料到粗加工区校准、放料并抓回
//  @return            1=阶段完成，0=阶段失败
//  @param             /
//  @Sample usage:     goto_cujiagong_two();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_cujiagong_two(void)
{
	uint16_t i;
	const uint8_t *rings = active_batch ? batch2_ring : batch1_ring;
	// 第三只放料后已在raw_finish_grab收臂并等车回位，这里直接出发。
	goto_xy_ops(0, 880, 270, 0, 1, 0);
	goto_xy_ops(0, -780, 270, 0, 0, 0);
	car_zhuan_pan(rings[0]); // 到粗加工区后预转首槽，与打开识别姿态、自转并行；按当前批次选槽
	
	claw_set_identify();
	tower_dizuo_tongshi(-138.5, 0, 280);
	turn_to_head(0);
	HAL_Delay(600);
	//identify_pos(open);
	if (ring_calibrate() == 0)
	{
		Motor_Stop();
		return 0; // 不放料、不进入下一站；把失败传给主流程。
	}
	get_yaw_rel(); // 先刷新定位，再按实测粗加工位置重设XY，保留当前朝向
	set_pos(-48.0f, -863.0f, get_head()); // 2026-10-09校准完成后的实测坐标
	for (i = 0; i < 3; i++)
	{
		claw_set_jiao();
		uint8_t ring = rings[i];
		uint8_t next = (i < 2) ? rings[i+1] : 0;   // 放料后接近最高点即提前转下一槽并回程；最后一次next=0不转

		if (i < 2)
		{
			put_yuan_huan(ring, next, 0);
		}
		else
		{
			put_yuan_huan_open(ring, rings[0], 0); // 最后一放直接预摆到第一抓的圆环
		}
	}

	for (i = 0; i < 3; i++)
	{
		uint8_t ring = rings[i];
		uint8_t w = (i < 2) ? rings[i+1] : 0;

		if (i < 2)
		{
			catch_yuan_huan(ring, ring, w, 0);
		}
		else
		{
			catch_yuan_huan_close(ring, ring, 0);
		}
	}
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将初赛第二批物料运到暂存区并码垛
//  @return            /
//  @param             /
//  @Sample usage:     goto_zancun_two();
//------------------------------------------------------------------------------------------------------------------
void goto_zancun_two(void)
{
	goto_xy_ops(-858, -890, 270, 400, 1, 0);
	car_zhuan_pan(batch2_ring[0]); // 第二批同样在漂移结束后预转首槽，槽号按第二批抓料顺序
	
	claw_set_identify();
	goto_xy_ops(-810, 48, 270, 0, 0, 400);   // 码垛同样提前300mm张爪并启动识别姿态。

	HAL_Delay(500);
	// 爪子已提前全开，到站后确认识别姿态。
	uint16_t i;
	uint8_t mid_color = 0;
	for (i = 0; i < 3; i++)
		if (batch1_ring[i] == 2)
		{
			mid_color = batch1_color[i];
		}

	if (stack_calibrate(mid_color))
	{
		base_pose_delay(20);
		get_yaw_rel();
		set_pos(-863.0f, 48.0f, get_head()); // 第二批堆叠校准成功后使用同一暂存区锚点

		base_pose_delay(20);
	}
	else
	{
		Motor_Stop();
		return; // XY或角度未对准，不进入码垛放料。
	}

		uint8_t k, j;
		uint8_t rings[3];
		for (k = 0; k < 3; k++)
		{
			rings[k] = 0;
			for (j = 0; j < 3; j++)
				if (batch1_color[j] == batch2_color[k])
				{
					rings[k] = batch1_ring[j];
				}
		}
		for (k = 0; k < 3; k++)
			stack_yuan_huan(rings[k], (k < 2) ? batch2_ring[k+1] : 0);
}

/* 决赛 AB：专用扫码、抓料与回起点；加工和暂存共用上面的流程 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛基础路线到二维码位置扫码
//  @return            /
//  @param             /
//  @Sample usage:     goto_QR_juesai();
//------------------------------------------------------------------------------------------------------------------
void goto_QR_juesai(void)
{
	identify_pos(close);
	goto_xy_ops(960, -160, 90, 0, 0, 0); // 第5参：1=开启漂移，0=普通导航；第6参：识别姿态触发距离，0=关闭

	if (qr_read_task() == 0)   // 读失败(内部已重试30秒)：用硬编码测试数据兜底，正式跑前删
	{
		batch1_color[0]=COL_RED; batch1_color[1]=COL_BLACK; batch1_color[2]=COL_LIGHTBLUE;
		batch1_ring[0]=1; batch1_ring[1]=2; batch1_ring[2]=3;
		batch2_color[0]=COL_BLACK; batch2_color[1]=COL_RED; batch2_color[2]=COL_LIGHTBLUE;
		batch2_ring[0]=2; batch2_ring[1]=3; batch2_ring[2]=1;
	}

	HAL_Delay(100);

	screen_send_task();
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛基础路线抓取第一批物料
//  @return            1=任务完成，0=导航或抓取失败
//  @param             /
//  @Sample usage:     goto_raw_juesai();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_raw_juesai(void)
{
	raw_select_batch(0);
	uint8_t i;
	claw_set_jiao();

	if (goto_xy_ops(930, 0, 180, 400, 1, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}

	if (goto_xy_ops(40, 0, 180, 0, 0, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}   // 806mm长段
	if (goto_xy_ops(40, 925, 180, 0, 0, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}
	//if (goto_xy_ops(-25 , 925, 180, 0, 0, 0) == 0) { Motor_Stop(); visual_idle(); return 0; }

	//准备动态抓取
	raw_track_ready(0);

	for (i = 0; i < 3; i++)
	{
		uint8_t want = batch1_color[i];
		uint8_t retry = 0;   // 同色重抓计数
		zhui_zong_wait_motion(i != 0); // 首只直接跟随；第2、3只等待确认运动，总开关在tower_task.c第一行。

		while (1)   // 失败重抓同色，连续3次失败停止，不跳过空槽。
		{
			car_zhuan_pan(batch1_ring[i]);

			// 动静确认放行后连续跟随；同一物料的失败重试保留已放行状态。
			if (zhui_zong_run_lian(want, 60000))
			{
				// 每次抓到料都回接近位，第三只也回；不再按旧围栏条件跳过。
				if (raw_finish_grab(-50, 925, i == 2) == 0)
				{
					Motor_Stop();
					visual_idle();
					return 0;
				}
				break;   // 抓到了:进下一只
			}
			// 失败:先回接近位原点,再回识别姿态+张爪,原地重抓同一个色
			goto_xy_back(-50, 925, 180);
			raw_track_ready(1);
			++retry;
			if (retry >= 3)
			{
				Motor_Stop();
				visual_idle();
				return 0; // 不带空槽进入下一颜色或加工流程。
			}
		}
	}
	visual_idle(); // 原料区任务结束后进入空闲模式。
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛基础路线抓取第二批物料
//  @return            1=任务完成，0=导航或抓取失败
//  @param             /
//  @Sample usage:     goto_raw_juesai_two();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_raw_juesai_two(void)
{
	raw_select_batch(1);
	uint8_t i;
	claw_set_jiao();

	if (goto_xy_ops(-930, 925, 180, 400, 1, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}

	if (goto_xy_ops(-50, 925, 180, 0, 0, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}   // 806mm长段

	//准备动态抓取
	raw_track_ready(0);

	for (i = 0; i < 3; i++)
	{
		uint8_t want = batch2_color[i];
		uint8_t retry = 0;   // 同色重抓计数
		zhui_zong_wait_motion(i != 0); // 首只直接跟随；第2、3只等待确认运动，总开关在tower_task.c第一行。

		while (1)   // 失败重抓同色，连续3次失败停止，不跳过空槽。
		{
			car_zhuan_pan(batch2_ring[i]);

			// 动静确认放行后连续跟随；同一物料的失败重试保留已放行状态。
			if (zhui_zong_run_lian(want, 60000))
			{
				// 每次抓到料都回接近位，第三只也回；不再按旧围栏条件跳过。
				if (raw_finish_grab(-50, 925, i == 2) == 0)
				{
					Motor_Stop();
					visual_idle();
					return 0;
				}
				break;   // 抓到了:进下一只
			}
			// 失败:先回接近位原点,再回识别姿态+张爪,原地重抓同一个色
			goto_xy_back(-50, 925, 180);
			raw_track_ready(1);
			++retry;
			if (retry >= 3)
			{
				Motor_Stop();
				visual_idle();
				return 0; // 不带空槽进入下一颜色或加工流程。
			}
		}
	}
	visual_idle(); // 原料区任务结束后进入空闲模式。
	return 1;
}
// ========================================================
// 决赛 A 独立路线：各段坐标和流程可在本组函数中单独调整。
// ========================================================

/* 决赛 A 路线 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 A 路线前往二维码位置扫码
//  @return            /
//  @param             /
//  @Sample usage:     goto_QR_juesai_A();
//------------------------------------------------------------------------------------------------------------------
void goto_QR_juesai_A(void)
{
	identify_pos(close);
	goto_xy_ops(960, -160, 90, 0, 0, 0); // 第5参：1=开启漂移，0=普通导航；第6参：识别姿态触发距离，0=关闭

	if (qr_read_task() == 0)   // 读失败(内部已重试30秒)：用硬编码测试数据兜底，正式跑前删
	{
		batch1_color[0]=COL_RED; batch1_color[1]=COL_BLACK; batch1_color[2]=COL_LIGHTBLUE;
		batch1_ring[0]=1; batch1_ring[1]=2; batch1_ring[2]=3;
		batch2_color[0]=COL_BLACK; batch2_color[1]=COL_RED; batch2_color[2]=COL_LIGHTBLUE;
		batch2_ring[0]=2; batch2_ring[1]=3; batch2_ring[2]=1;
	}

	HAL_Delay(100);

	screen_send_task();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 A 路线前往原料区并抓取第一批物料
//  @return            1=任务完成，0=导航或抓取失败
//  @param             /
//  @Sample usage:     goto_raw_juesai_A();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_raw_juesai_A(void)
{
	raw_select_batch(0);
	uint8_t i;
	claw_set_jiao();

	if (goto_xy_ops(930, 0, 180, 0, 1, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}

	if (goto_xy_ops(25, 0, 180, 0, 0, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}   // 806mm长段
	if (goto_xy_ops(25, 925, 180, 0, 0, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}
	//if (goto_xy_ops(-25 , 925, 180, 0, 0, 0) == 0) { Motor_Stop(); visual_idle(); return 0; }

	//准备动态抓取
	raw_track_ready(0);

	for (i = 0; i < 3; i++)
	{
		uint8_t want = batch1_color[i];
		uint8_t retry = 0;   // 同色重抓计数
		zhui_zong_wait_motion(i != 0); // 首只直接跟随；第2、3只等待确认运动，总开关在tower_task.c第一行。

		while (1)   // 失败重抓同色，连续3次失败停止，不跳过空槽。
		{
			car_zhuan_pan(batch1_ring[i]);

			// 动静确认放行后连续跟随；同一物料的失败重试保留已放行状态。
			if (zhui_zong_run_lian(want, 60000))
			{
				// 每次抓到料都回接近位，第三只也回；不再按旧围栏条件跳过。
				if (raw_finish_grab(35, 925, i == 2) == 0)
				{
					Motor_Stop();
					visual_idle();
					return 0;
				}
				break;   // 抓到了:进下一只
			}
			// 失败:先回接近位原点,再回识别姿态+张爪,原地重抓同一个色
			goto_xy_back(35, 925, 180);
			raw_track_ready(1);
			++retry;
			if (retry >= 3)
			{
				Motor_Stop();
				visual_idle();
				return 0; // 不带空槽进入下一颜色或加工流程。
			}
		}
	}
	visual_idle(); // 原料区任务结束后进入空闲模式。
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 A 路线将第一批物料运到粗加工区放料并抓回
//  @return            1=阶段完成，0=阶段失败
//  @param             /
//  @Sample usage:     goto_cujiagong_A();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_cujiagong_A(void)
{
	uint16_t i;
	const uint8_t *rings = active_batch ? batch2_ring : batch1_ring;
	// 第三只放料后已在raw_finish_grab收臂并等车回位，这里直接出发。
	claw_set_identify();
	goto_xy_ops(0, 880, 270, 0, 1, 0);
	goto_xy_ops(0, -790, 270, 0, 0, 0);
	car_zhuan_pan(rings[0]); // 到粗加工区后预转首槽，与打开识别姿态、自转并行；按当前批次选槽

	//identify_pos(open);
	claw_set_identify();
	tower_dizuo_tongshi(-138.5, 0, 280);
	turn_to_head(0); // 独立自转参数：只转到0度，不追XY残差
	//identify_pos(open);
	//HAL_Delay(10000);

	HAL_Delay(1000);
	if (ring_calibrate() == 0)
	{
		Motor_Stop();
		return 0; // 不放料、不进入下一站；把失败传给主流程。
	}
	get_yaw_rel(); // 先刷新定位，再按实测粗加工位置重设XY，保留当前朝向
	set_pos(-48.0f, -863.0f, get_head()); // 2026-10-09校准完成后的实测坐标
	for (i = 0; i < 3; i++)
	{
		claw_set_jiao();
		uint8_t ring = rings[i];
		uint8_t next = (i < 2) ? rings[i+1] : 0;   // 放料后接近最高点即提前转下一槽并回程；最后一次next=0不转

		if (i < 2)
		{
			put_yuan_huan(ring, next, 0);
		}
		else
		{
			put_yuan_huan_open(ring, rings[0], 0); // 最后一放直接预摆到第一抓的圆环
		}
	}

	for (i = 0; i < 3; i++)
	{
		uint8_t ring = rings[i];
		uint8_t w = (i < 2) ? rings[i+1] : 0;

		if (i < 2)
		{
			catch_yuan_huan(ring, ring, w, 0);
		}
		else
		{
			catch_yuan_huan_close(ring, ring, 0);
		}
	}
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 A 路线在暂存区把第一批物料放到圆环
//  @return            /
//  @param             /
//  @Sample usage:     goto_zancun_A();
//------------------------------------------------------------------------------------------------------------------
void goto_zancun_A(void)
{
	uint16_t i;

	goto_xy_ops(-868, -890, 270, 400, 1, 0);
	car_zhuan_pan(batch1_ring[0]); // 漂移结束后预转第一放料槽，与后续直行、识别和校准并行
	claw_set_identify();
	goto_xy_ops(-820, 50, 270, 0, 0, 400);   // 距目标300mm时提前张爪并启动识别姿态。
	
	HAL_Delay(500);
	// 爪子已在行驶中全开，到站后确认识别姿态。
	if (ring_calibrate()) // 校准成功后按暂存区锚点重设XY
	{
		get_yaw_rel();
		set_pos(-843.0f, 90.0f, get_head()); // 按粗加工实测坐标对称换算，保留当前朝向
	}


	for (i = 0; i < 3; i++)
	{
		uint8_t ring = batch1_ring[i];
		uint8_t next = (i < 2) ? batch1_ring[i+1] : 0;

		put_yuan_huan(ring, next, 1);
	}
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 A 路线前往原料区并抓取第二批物料
//  @return            1=任务完成，0=导航或抓取失败
//  @param             /
//  @Sample usage:     goto_raw_juesai_two_A();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_raw_juesai_two_A(void)
{
	raw_select_batch(1);
	uint8_t i;
	claw_set_jiao();

	if (goto_xy_ops(-930, 925, 180, 400, 1, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}

	if (goto_xy_ops(25, 925, 180, 0, 0, 4000) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}   // 806mm长段

	for (i = 0; i < 3; i++)
	{
		uint8_t want = batch2_color[i];
		uint8_t retry = 0;   // 同色重抓计数
		zhui_zong_wait_motion(i != 0); // 首只直接跟随；第2、3只等待确认运动，总开关在tower_task.c第一行。

		while (1)   // 失败重抓同色，连续3次失败停止，不跳过空槽。
		{
			car_zhuan_pan(batch2_ring[i]);

			// 动静确认放行后连续跟随；同一物料的失败重试保留已放行状态。
			if (zhui_zong_run_lian(want, 60000))
			{
				// 每次抓到料都回接近位，第三只也回；不再按旧围栏条件跳过。
				if (raw_finish_grab(35, 925, i == 2) == 0)
				{
					Motor_Stop();
					visual_idle();
					return 0;
				}
				break;   // 抓到了:进下一只
			}
			// 失败:先回接近位原点,再回识别姿态+张爪,原地重抓同一个色
			goto_xy_back(35, 925, 180);
			raw_track_ready(1);
			++retry;
			if (retry >= 3)
			{
				Motor_Stop();
				visual_idle();
				return 0; // 不带空槽进入下一颜色或加工流程。
			}
		}
	}
	visual_idle(); // 原料区任务结束后进入空闲模式。
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 A 路线将第二批物料运到粗加工区放料并抓回
//  @return            1=阶段完成，0=阶段失败
//  @param             /
//  @Sample usage:     goto_cujiagong_two_A();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_cujiagong_two_A(void)
{
	uint16_t i;
	const uint8_t *rings = active_batch ? batch2_ring : batch1_ring;
	// 第三只放料后已在raw_finish_grab收臂并等车回位，这里直接出发。
	goto_xy_ops(0, 880, 270, 0, 1, 0);
	goto_xy_ops(0, -780, 270, 0, 0, 0);
	car_zhuan_pan(rings[0]); // 到粗加工区后预转首槽，与打开识别姿态、自转并行；按当前批次选槽
	
	claw_set_identify();
	tower_dizuo_tongshi(-138.5, 0, 280);
	turn_to_head(0);
	HAL_Delay(1000);
	//identify_pos(open);
	if (ring_calibrate() == 0)
	{
		Motor_Stop();
		return 0; // 不放料、不进入下一站；把失败传给主流程。
	}
	get_yaw_rel(); // 先刷新定位，再按实测粗加工位置重设XY，保留当前朝向
	set_pos(-48.0f, -863.0f, get_head()); // 2026-10-09校准完成后的实测坐标
	for (i = 0; i < 3; i++)
	{
		claw_set_jiao();
		uint8_t ring = rings[i];
		uint8_t next = (i < 2) ? rings[i+1] : 0;   // 放料后接近最高点即提前转下一槽并回程；最后一次next=0不转

		if (i < 2)
		{
			put_yuan_huan(ring, next, 0);
		}
		else
		{
			put_yuan_huan_open(ring, rings[0], 0); // 最后一放直接预摆到第一抓的圆环
		}
	}

	for (i = 0; i < 3; i++)
	{
		uint8_t ring = rings[i];
		uint8_t w = (i < 2) ? rings[i+1] : 0;

		if (i < 2)
		{
			catch_yuan_huan(ring, ring, w, 0);
		}
		else
		{
			catch_yuan_huan_close(ring, ring, 0);
		}
	}
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 A 路线在暂存区对准中间物料并码垛
//  @return            /
//  @param             /
//  @Sample usage:     goto_zancun_two_A();
//------------------------------------------------------------------------------------------------------------------
void goto_zancun_two_A(void)
{
	goto_xy_ops(-858, -890, 270, 400, 1, 0);
	car_zhuan_pan(batch2_ring[0]); // 第二批同样在漂移结束后预转首槽，槽号按第二批抓料顺序
	
	claw_set_identify();
	goto_xy_ops(-820, 48, 270, 0, 0, 400);   // 码垛同样提前300mm张爪并启动识别姿态。

	HAL_Delay(500);
	// 爪子已提前全开，到站后确认识别姿态。
	uint16_t i;
	uint8_t mid_color = 0;
	for (i = 0; i < 3; i++)
		if (batch1_ring[i] == 2)
		{
			mid_color = batch1_color[i];
		}

	if (stack_calibrate(mid_color))
	{
		base_pose_delay(20);
		get_yaw_rel();
		set_pos(-863.0f, 48.0f, get_head()); // 第二批堆叠校准成功后使用同一暂存区锚点

		base_pose_delay(20);
	}
	else
	{
		Motor_Stop();
		return; // XY或角度未对准，不进入码垛放料。
	}

		uint8_t k, j;
		uint8_t rings[3];
		for (k = 0; k < 3; k++)
		{
			rings[k] = 0;
			for (j = 0; j < 3; j++)
				if (batch1_color[j] == batch2_color[k])
				{
					rings[k] = batch1_ring[j];
				}
		}
		for (k = 0; k < 3; k++)
			stack_yuan_huan(rings[k], (k < 2) ? batch2_ring[k+1] : 0);
}

// ========================================================
// 决赛 B 独立路线：各段坐标和流程可在本组函数中单独调整。
// ========================================================

/* 决赛 B 路线 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 B 路线前往二维码位置扫码
//  @return            /
//  @param             /
//  @Sample usage:     goto_QR_juesai_B();
//------------------------------------------------------------------------------------------------------------------
void goto_QR_juesai_B(void)
{
	identify_pos(close);
	goto_xy_ops(960, -160, 90, 0, 0, 0); // 第5参：1=开启漂移，0=普通导航；第6参：识别姿态触发距离，0=关闭

	if (qr_read_task() == 0)   // 读失败(内部已重试30秒)：用硬编码测试数据兜底，正式跑前删
	{
		batch1_color[0]=COL_RED; batch1_color[1]=COL_BLACK; batch1_color[2]=COL_LIGHTBLUE;
		batch1_ring[0]=1; batch1_ring[1]=2; batch1_ring[2]=3;
		batch2_color[0]=COL_BLACK; batch2_color[1]=COL_RED; batch2_color[2]=COL_LIGHTBLUE;
		batch2_ring[0]=2; batch2_ring[1]=3; batch2_ring[2]=1;
	}

	HAL_Delay(100);

	screen_send_task();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 B 路线前往原料区并抓取第一批物料
//  @return            1=任务完成，0=导航或抓取失败
//  @param             /
//  @Sample usage:     goto_raw_juesai_B();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_raw_juesai_B(void)
{
	raw_select_batch(0);
	uint8_t i;
	claw_set_jiao();

	if (goto_xy_ops(930, 925, 180, 400, 1, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}
	if (goto_xy_ops(-60, 925, 180, 0, 0, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}
	
	//if (goto_xy_ops(-25 , 925, 180, 0, 0, 0) == 0) { Motor_Stop(); visual_idle(); return 0; }

	//准备动态抓取
	raw_track_ready(0);

	for (i = 0; i < 3; i++)
	{
		uint8_t want = batch1_color[i];
		uint8_t retry = 0;   // 同色重抓计数
		zhui_zong_wait_motion(i != 0); // 首只直接跟随；第2、3只等待确认运动，总开关在tower_task.c第一行。

		while (1)   // 失败重抓同色，连续3次失败停止，不跳过空槽。
		{
			car_zhuan_pan(batch1_ring[i]);

			// 动静确认放行后连续跟随；同一物料的失败重试保留已放行状态。
			if (zhui_zong_run_lian(want, 60000))
			{
				// 每次抓到料都回接近位，第三只也回；不再按旧围栏条件跳过。
				if (raw_finish_grab(-50, 925, i == 2) == 0)
				{
					Motor_Stop();
					visual_idle();
					return 0;
				}
				break;   // 抓到了:进下一只
			}
			// 失败:先回接近位原点,再回识别姿态+张爪,原地重抓同一个色
			goto_xy_back(-50, 925, 180);
			raw_track_ready(1);
			++retry;
			if (retry >= 3)
			{
				Motor_Stop();
				visual_idle();
				return 0; // 不带空槽进入下一颜色或加工流程。
			}
		}
	}
	visual_idle(); // 原料区任务结束后进入空闲模式。
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 B 路线将第一批物料运到粗加工区放料并抓回
//  @return            1=阶段完成，0=阶段失败
//  @param             /
//  @Sample usage:     goto_cujiagong_B();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_cujiagong_B(void)
{
	uint16_t i;
	const uint8_t *rings = active_batch ? batch2_ring : batch1_ring;
	// 第三只放料后已在raw_finish_grab收臂并等车回位，这里直接出发。
	claw_set_identify();
	goto_xy_ops(15, 880, 270, 0, 1, 0);
	goto_xy_ops(15, -800, 270, 0, 0, 0);
	car_zhuan_pan(rings[0]); // 到粗加工区后预转首槽，与打开识别姿态、自转并行；按当前批次选槽

	//identify_pos(open);
	claw_set_identify();
	tower_dizuo_tongshi(-138.5, 0, 280);
	turn_to_head(0); // 独立自转参数：只转到0度，不追XY残差
	//identify_pos(open);
	//HAL_Delay(10000);

	HAL_Delay(1000);
	if (ring_calibrate() == 0)
	{
		Motor_Stop();
		return 0; // 不放料、不进入下一站；把失败传给主流程。
	}
	get_yaw_rel(); // 先刷新定位，再按实测粗加工位置重设XY，保留当前朝向
	set_pos(-48.0f, -863.0f, get_head()); // 2026-10-09校准完成后的实测坐标
	for (i = 0; i < 3; i++)
	{
		claw_set_jiao();
		uint8_t ring = rings[i];
		uint8_t next = (i < 2) ? rings[i+1] : 0;   // 放料后接近最高点即提前转下一槽并回程；最后一次next=0不转

		if (i < 2)
		{
			put_yuan_huan(ring, next, 0);
		}
		else
		{
			put_yuan_huan_open(ring, rings[0], 0); // 最后一放直接预摆到第一抓的圆环
		}
	}

	for (i = 0; i < 3; i++)
	{
		uint8_t ring = rings[i];
		uint8_t w = (i < 2) ? rings[i+1] : 0;

		if (i < 2)
		{
			catch_yuan_huan(ring, ring, w, 0);
		}
		else
		{
			catch_yuan_huan_close(ring, ring, 0);
		}
	}
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 B 路线在暂存区把第一批物料放到圆环
//  @return            /
//  @param             /
//  @Sample usage:     goto_zancun_B();
//------------------------------------------------------------------------------------------------------------------
void goto_zancun_B(void)
{
	uint16_t i;

	goto_xy_ops(-868, -890, 270, 400, 1, 0);
	car_zhuan_pan(batch1_ring[0]); // 漂移结束后预转第一放料槽，与后续直行、识别和校准并行
	claw_set_identify();
	goto_xy_ops(-820, 48, 270, 0, 0, 400);   // 距目标300mm时提前张爪并启动识别姿态。
	
	HAL_Delay(500);
	// 爪子已在行驶中全开，到站后确认识别姿态。
	if (ring_calibrate()) // 校准成功后按暂存区锚点重设XY
	{
		get_yaw_rel();
		set_pos(-843.0f, 90.0f, get_head()); // 按粗加工实测坐标对称换算，保留当前朝向
	}


	for (i = 0; i < 3; i++)
	{
		uint8_t ring = batch1_ring[i];
		uint8_t next = (i < 2) ? batch1_ring[i+1] : 0;

		put_yuan_huan(ring, next, 1);
	}
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 B 路线前往原料区并抓取第二批物料
//  @return            1=任务完成，0=导航或抓取失败
//  @param             /
//  @Sample usage:     goto_raw_juesai_two_B();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_raw_juesai_two_B(void)
{
	raw_select_batch(1);
	uint8_t i;
	claw_set_jiao();

	if (goto_xy_ops(-930, 925, 180, 400, 1, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}

	if (goto_xy_ops(-50, 925, 180, 0, 0, 0) == 0)
	{
		Motor_Stop();
		visual_idle();
		return 0;
	}   // 806mm长段

	//准备动态抓取
	raw_track_ready(0);

	for (i = 0; i < 3; i++)
	{
		uint8_t want = batch2_color[i];
		uint8_t retry = 0;   // 同色重抓计数
		zhui_zong_wait_motion(i != 0); // 首只直接跟随；第2、3只等待确认运动，总开关在tower_task.c第一行。

		while (1)   // 失败重抓同色，连续3次失败停止，不跳过空槽。
		{
			car_zhuan_pan(batch2_ring[i]);

			// 动静确认放行后连续跟随；同一物料的失败重试保留已放行状态。
			if (zhui_zong_run_lian(want, 60000))
			{
				// 每次抓到料都回接近位，第三只也回；不再按旧围栏条件跳过。
				if (raw_finish_grab(-50, 925, i == 2) == 0)
				{
					Motor_Stop();
					visual_idle();
					return 0;
				}
				break;   // 抓到了:进下一只
			}
			// 失败:先回接近位原点,再回识别姿态+张爪,原地重抓同一个色
			goto_xy_back(-50, 925, 180);
			raw_track_ready(1);
			++retry;
			if (retry >= 3)
			{
				Motor_Stop();
				visual_idle();
				return 0; // 不带空槽进入下一颜色或加工流程。
			}
		}
	}
	visual_idle(); // 原料区任务结束后进入空闲模式。
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 B 路线将第二批物料运到粗加工区放料并抓回
//  @return            1=阶段完成，0=阶段失败
//  @param             /
//  @Sample usage:     goto_cujiagong_two_B();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_cujiagong_two_B(void)
{
	uint16_t i;
	const uint8_t *rings = active_batch ? batch2_ring : batch1_ring;
	// 第三只放料后已在raw_finish_grab收臂并等车回位，这里直接出发。
	goto_xy_ops(0, 880, 270, 0, 1, 0);
	goto_xy_ops(0, -800, 270, 0, 0, 0);
	car_zhuan_pan(rings[0]); // 到粗加工区后预转首槽，与打开识别姿态、自转并行；按当前批次选槽
	
	claw_set_identify();
	tower_dizuo_tongshi(-138.5, 0, 280);
	turn_to_head(0);
	HAL_Delay(1000);
	//identify_pos(open);
	if (ring_calibrate() == 0)
	{
		Motor_Stop();
		return 0; // 不放料、不进入下一站；把失败传给主流程。
	}
	get_yaw_rel(); // 先刷新定位，再按实测粗加工位置重设XY，保留当前朝向
	set_pos(-48.0f, -863.0f, get_head()); // 2026-10-09校准完成后的实测坐标
	for (i = 0; i < 3; i++)
	{
		claw_set_jiao();
		uint8_t ring = rings[i];
		uint8_t next = (i < 2) ? rings[i+1] : 0;   // 放料后接近最高点即提前转下一槽并回程；最后一次next=0不转

		if (i < 2)
		{
			put_yuan_huan(ring, next, 0);
		}
		else
		{
			put_yuan_huan_open(ring, rings[0], 0); // 最后一放直接预摆到第一抓的圆环
		}
	}

	for (i = 0; i < 3; i++)
	{
		uint8_t ring = rings[i];
		uint8_t w = (i < 2) ? rings[i+1] : 0;

		if (i < 2)
		{
			catch_yuan_huan(ring, ring, w, 0);
		}
		else
		{
			catch_yuan_huan_close(ring, ring, 0);
		}
	}
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按决赛 B 路线在暂存区对准中间物料并码垛
//  @return            /
//  @param             /
//  @Sample usage:     goto_zancun_two_B();
//------------------------------------------------------------------------------------------------------------------
void goto_zancun_two_B(void)
{
	goto_xy_ops(-858, -890, 270, 400, 1, 0);
	car_zhuan_pan(batch2_ring[0]); // 第二批同样在漂移结束后预转首槽，槽号按第二批抓料顺序
	
	claw_set_identify();
	goto_xy_ops(-820, 48, 270, 0, 0, 400);   // 码垛同样提前300mm张爪并启动识别姿态。

	HAL_Delay(500);
	// 爪子已提前全开，到站后确认识别姿态。
	uint16_t i;
	uint8_t mid_color = 0;
	for (i = 0; i < 3; i++)
		if (batch1_ring[i] == 2)
		{
			mid_color = batch1_color[i];
		}

	if (stack_calibrate(mid_color))
	{
		base_pose_delay(20);
		get_yaw_rel();
		set_pos(-863.0f, 48.0f, get_head()); // 第二批堆叠校准成功后使用同一暂存区锚点

		base_pose_delay(20);
	}
	else
	{
		Motor_Stop();
		return; // XY或角度未对准，不进入码垛放料。
	}

		uint8_t k, j;
		uint8_t rings[3];
		for (k = 0; k < 3; k++)
		{
			rings[k] = 0;
			for (j = 0; j < 3; j++)
				if (batch1_color[j] == batch2_color[k])
				{
					rings[k] = batch1_ring[j];
				}
		}
		for (k = 0; k < 3; k++)
			stack_yuan_huan(rings[k], (k < 2) ? batch2_ring[k+1] : 0);
}

