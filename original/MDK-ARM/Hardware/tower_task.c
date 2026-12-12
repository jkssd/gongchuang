#define ZHUI_MOTION_GATE_ENABLED 0 // 1=第2、3次抓料确认运动，且放回车盘前等底盘到位再张爪；0=关闭这两项。
#include "tower_task.h"
#include "Base_motor.h"
#include "bus_servo.h"
#include "base_task.h"
#include "ops.h"
#include "screen.h"
#include <math.h>

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将指定车盘槽转到抓放位置
//  @return            /
//  @param             count 目标车盘槽号（1～3）
//  @Sample usage:     car_zhuan_pan(count);
//------------------------------------------------------------------------------------------------------------------
void car_zhuan_pan(uint16_t count)
{
	if (count == 1)
	{
		servo_zhuan_pan(5);
	}
	else if (count == 2)
	{
		servo_zhuan_pan(124);
	}
	else if (count == 3)
	{
		servo_zhuan_pan(239);
	}
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              控制爪子张开或闭合
//  @return            /
//  @param             state open 为张开，close 为合爪
//  @Sample usage:     claw_set(state);
//------------------------------------------------------------------------------------------------------------------
void claw_set(uint8_t state)
//-----------------------------------------------------------------------------------
{
    if (state == open)
    {
        bus_servo_move_angle(0x01,120,100);//bus_servo_move_angle(0x01,30,100);bus_servo_move_angle(0x01,70,100);
    }

		else if (state == close)
		{
			bus_servo_move_angle(0x01,138,100);
		}
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将爪子张到动态抓取的预备角度
//  @return            /
//  @param             /
//  @Sample usage:     claw_set_jiao();
//------------------------------------------------------------------------------------------------------------------
void claw_set_jiao(void)
{
		bus_servo_move_angle(0x01,95,100);
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief              以常规速度闭合动态抓取爪
//  @return            /
//  @param             /
//  @Sample usage:     claw_set_jiao_close();
//------------------------------------------------------------------------------------------------------------------
void claw_set_jiao_close(void)//保留原合爪接口
{
		bus_servo_move_angle(0x01,137,50);
}

#define DYNAMIC_CLAW_CLOSE_MS 0U // 动态合爪舵机指令的运动时间。

//-------------------------------------------------------------------------------------------------------------------
//  @brief              发送动态追踪使用的快速闭爪指令
//                      舵机命令的运动时间与闭爪后视觉继续跟随的时间独立。
//  @return            /
//  @param             /
//  @Sample usage:     claw_set_dynamic_close();
//------------------------------------------------------------------------------------------------------------------
void claw_set_dynamic_close(void)//动态抓取合爪：137度/0ms，仅动态追踪流程调用。
{
		bus_servo_move_angle(0x01,137,DYNAMIC_CLAW_CLOSE_MS);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将爪子转到摄像头识别姿态
//  @return            /
//  @param             /
//  @Sample usage:     claw_set_identify();
//------------------------------------------------------------------------------------------------------------------
void claw_set_identify(void)//让摄像头看远点
{
		bus_servo_move_angle(0x01,40,100);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              前后伸缩轴收回/伸出（只动前后轴，不动底座与升降）
//                      空闲转场时 claw_retract() 把爪子缩到最里面；
//                      接近夹取点才 claw_extend() 伸到识别/抓取位。
//  @return            /
//  @Sample usage:     claw_retract(); / claw_extend();
//------------------------------------------------------------------------------------------------------------------
void claw_retract(void)
{
		ta_qianhou_move(CLAW_QIANHOU_STOW_DEG);   /* 320=收缩到底 */
}

void claw_extend(void)
{
		ta_qianhou_move(CLAW_QIANHOU_READY_DEG);  /* 280=伸出识别/抓取位 */
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief              识别姿态是否开启
//  @return            /
//  @param					  open为爪子开，close为爪子关
//  @Sa mple usage:
//------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
//  @brief              只发送机械臂识别姿态指令，供行驶中预展开
//  @return            /
//  @param             /
//  @Sample usage:     identify_pos_start();
//------------------------------------------------------------------------------------------------------------------
void identify_pos_start(void)
{
	//claw_set_identify();
	tower_dizuo_hou(-138.5, 0, 280, 0, 0);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              开启机械臂识别姿态或收回机械臂
//  @return            /
//  @param             state open 为识别姿态，close 为收回
//  @Sample usage:     identify_pos(state);
//------------------------------------------------------------------------------------------------------------------
void identify_pos(uint8_t state)
{
    if (state == open)
		{
			//ta_diao_set(38, 0, 220, 50);   // 底座50° + 升到40° + 前到80°
			tower_dizuo_hou(-138.5, 0, 280,1000, 0);
			// 底座指令最后发出，再严格等待三轴到位；保留2秒超时保护。
			tower_wait_all(2000, 0);
		}
		else if (state == close)
		{
				/* 收回位：前后轴320=缩到最里面。silk改0严格等到位，
				   原silk=1"接近即放行"会导致没收回就跑下一段。 */
				tower_dizuo_sheng(-5, 0, CLAW_QIANHOU_STOW_DEG, 5000, 0);
		}
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              从原料区抓料放到车盘，再回识别姿态
//  @return            /
//  @param             /
//  @Sample usage:     put_zhuan_pan();
//------------------------------------------------------------------------------------------------------------------
void put_zhuan_pan(void)
{
	tower_dizuo_tongshi(-140, 760, 220);//下降到能抓物料的位置
	tower_wait_all(2500, 0);           // 抓料前严格等到位(闭爪前必须silk=0)

	claw_set(close);
	HAL_Delay(400);

	tower_dizuo_tongshi(20,220,345);
	tower_wait_all(1500, 0);           // 真正到位再张爪(必须silk=0:提前放行会在运动中就张爪)
	claw_set(open);                  // 张爪放料
	HAL_Delay(200);

	tower_dizuo_sheng(-146, 0, 220, 1500, 1);//识别姿态(升降顶到停点+转位收爪,严格)
	tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 1500, 1);
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief              从原料区抓料放到车盘，再收回机械臂
//  @return            /
//  @param             /
//  @Sample usage:     put_zhuan_pan_close();
//------------------------------------------------------------------------------------------------------------------
void put_zhuan_pan_close(void)
{	

	tower_dizuo_tongshi(-140, 760, 220);//下降到能抓物料的位置
	tower_wait_all(2500, 0);           // 抓料前严格等到位(闭爪前必须silk=0)

	claw_set(close);
	HAL_Delay(400);

	tower_dizuo_tongshi(20,220,345);
	tower_wait_all(1500, 0);           // 真正到位再张爪(必须silk=0:提前放行会在运动中就张爪)
	claw_set(open);                  // 张爪放料
	HAL_Delay(200);

	tower_dizuo_sheng(-1, 0, 150, 5000, 1);//到零点
	tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 1500, 1);
}

/* 圆环抓放。角度是电机的绝对目标，升降角度越大，爪子越低。
   等待参数 2000 表示最多等 2 秒，最后的 1 表示接近目标即可进入下一步。 */

typedef struct
{
	uint16_t speed;
	uint8_t profile;
} ta_sudu_t;

// 1 用放料原速，0 用抓料原速。返回切换前的设置，做完动作再恢复。
static ta_sudu_t ta_sudu(uint8_t fangliao)
{
	ta_sudu_t old;
	old.speed = tower_speed_set(100);
	if (fangliao == 1)
	{
		old.profile = tower_motion_profile_set(TA_MOTION_PUT);
	}
	else
	{
		old.profile = tower_motion_profile_set(TA_MOTION_CATCH);
	}
	return old;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              从车盘放料到地面圆环并转回下一车盘槽
//                      调用前应选好当前车盘槽。
//  @return            /
//  @param             count 目标圆环编号（1～3）
//  @param             next 下一车盘槽号，0不转车盘
//  @param             area 0 为粗加工区，1 为暂存区
//  @Sample usage:     put_yuan_huan(count, next, area);
//------------------------------------------------------------------------------------------------------------------
void put_yuan_huan(uint8_t count, uint8_t next, uint8_t area)
{
	if (count < 1 || count > 3 || next > 3)
	{
		return;
	}

	ta_sudu_t old = ta_sudu(1);

	if (count == 1)
	{
		// 从当前车盘槽取料。
		claw_set(open);
		tower_sheng_hou(18, 440, 304, 2000, 1);
		tower_wait_all(2000, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		claw_set(close);
		HAL_Delay(200);

		// 抬升转向目标环，再下探到放料位置。
		if (area == 1)
		{
			tower_dizuo_sheng(-94.85f, 100, 280, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
			tower_dizuo_xian(-94.85f, 1505.0f, 101.8f, 2000, 1);
		}
		else
		{
			tower_dizuo_sheng(-94.8f, 100, 280, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
			tower_dizuo_xian(-94.8f, 1500.0f, 100.0f, 2000, 1);
		}

		// 接近放料位后再等 150 毫秒才张爪。
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(100);
		screen_record_place();

		// 放完先同步抬升和收臂，再转底座回车盘。
		tower_sheng_shou_zhuan(18, 100, 304, 2000, 1);
		car_zhuan_pan(next); // 底座转回时选下一槽；next=0不转盘
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
	}
	else if (count == 2)
	{
		// 从当前车盘槽取料。
		claw_set(open);
		tower_sheng_hou(18, 440, 304, 2000, 1);
		tower_wait_all(2000, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		claw_set(close);
		HAL_Delay(200);

		// 抬升转向目标环，再下探到放料位置。
		if (area == 1)
		{
			tower_dizuo_sheng(-132.65f, 100, 280, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
			tower_dizuo_xian(-132.65f, 1510.0f, 289.6f, 2000, 1);
		}
		else
		{
			tower_dizuo_sheng(-132.7f, 100, 280, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
			tower_dizuo_xian(-132.7f, 1510.0f, 289.6f, 2000, 1);
		}

		// 接近放料位后再等 150 毫秒才张爪。
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(100);
		screen_record_place();

		// 放完先同步抬升和收臂，再转底座回车盘。
		tower_sheng_shou_zhuan(18, 100, 304, 2000, 1);
		car_zhuan_pan(next); // 底座转回时选下一槽；next=0不转盘
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
	}
	else if (count == 3)
	{
		// 从当前车盘槽取料。
		claw_set(open);
		tower_sheng_hou(18, 440, 304, 2000, 1);
		tower_wait_all(2000, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		claw_set(close);
		HAL_Delay(200);

		// 抬升转向目标环，再下探到放料位置。
		if (area == 1)
		{
			tower_dizuo_sheng(-180.05f, 100, 280, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
			tower_dizuo_xian(-180.05f, 1510.0f, 234.3f, 2000, 1);
		}
		else
		{
			tower_dizuo_sheng(-180.3f, 100, 280, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
			tower_dizuo_xian(-180.3f, 1510.0f, 232.9f, 2000, 1);
		}

		// 接近放料位后再等 150 毫秒才张爪。
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(100);
		screen_record_place();

		// 放完先同步抬升和收臂，再转底座回车盘。
		tower_sheng_shou_zhuan(18, 100, 304, 2000, 1);
		car_zhuan_pan(next); // 底座转回时选下一槽；next=0不转盘
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
	}

	// 恢复调用方原来的速度和动作设置，避免影响后续任务。
	tower_motion_profile_set(old.profile);
	tower_speed_set(old.speed);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              放料后预摆到下一抓取环位
//  @return            /
//  @param             count 目标圆环编号（1～3）
//  @param             w 下一预摆环号，0不预摆
//  @param             area 0 为粗加工区，1 为暂存区
//  @Sample usage:     put_yuan_huan_open(count, w, area);
//------------------------------------------------------------------------------------------------------------------
void put_yuan_huan_open(uint8_t count, uint16_t w, uint8_t area)
{
	if (count < 1 || count > 3 || w > 3)
	{
		return;
	}

	ta_sudu_t old = ta_sudu(1);
	float reach = 0.0f;

	if (count == 1)
	{
		// 从当前车盘槽取料。
		claw_set(open);
		tower_sheng_hou(18, 440, 304, 2000, 1);
		tower_wait_all(2000, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		claw_set(close);
		HAL_Delay(200);

		// 抬升转向目标环，再下探到放料位置。
		if (area == 1)
		{
			reach = 101.8f;
			tower_dizuo_sheng(-94.85f, 100, 280, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
			tower_dizuo_xian(-94.85f, 1505.0f, reach, 2000, 1);
		}
		else
		{
			reach = 100.0f;
			tower_dizuo_sheng(-94.8f, 100, 280, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
			tower_dizuo_xian(-94.8f, 1500.0f, reach, 2000, 1);
		}

		// 接近放料位后再等 150 毫秒才张爪。
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(100);
		screen_record_place();
	}
	else if (count == 2)
	{
		// 从当前车盘槽取料。
		claw_set(open);
		tower_sheng_hou(18, 440, 304, 2000, 1);
		tower_wait_all(2000, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		claw_set(close);
		HAL_Delay(200);

		// 抬升转向目标环，再下探到放料位置。
		if (area == 1)
		{
			reach = 289.6f;
			tower_dizuo_sheng(-132.65f, 100, 280, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
			tower_dizuo_xian(-132.65f, 1510.0f, reach, 2000, 1);
		}
		else
		{
			reach = 289.6f;
			tower_dizuo_sheng(-132.7f, 100, 280, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
			tower_dizuo_xian(-132.7f, 1510.0f, reach, 2000, 1);
		}

		// 接近放料位后再等 150 毫秒才张爪。
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(100);
		screen_record_place();
	}
	else if (count == 3)
	{
		// 从当前车盘槽取料。
		claw_set(open);
		tower_sheng_hou(18, 440, 304, 2000, 1);
		tower_wait_all(2000, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		claw_set(close);
		HAL_Delay(200);

		// 抬升转向目标环，再下探到放料位置。
		if (area == 1)
		{
			reach = 234.3f;
			tower_dizuo_sheng(-180.05f, 100, 280, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
			tower_dizuo_xian(-180.05f, 1510.0f, reach, 2000, 1);
		}
		else
		{
			reach = 232.9f;
			tower_dizuo_sheng(-180.3f, 100, 280, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
			tower_dizuo_xian(-180.3f, 1510.0f, reach, 2000, 1);
		}

		// 接近放料位后再等 150 毫秒才张爪。
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(100);
		screen_record_place();
	}

	// 有下一个环位，且与当前环不同，才提前移过去。
	if (w > 0 && w != count)
	{
		float next_base;
		float next_reach;
		if (w == 1)
		{
			next_base = -94.8f;
			next_reach = 100.0f;
			if (area == 1)
			{
				next_base = -94.85f;
				next_reach = 101.8f;
			}
		}
		else if (w == 2)
		{
			next_base = -132.7f;
			next_reach = 289.6f;
			if (area == 1)
			{
				next_base = -132.65f;
			}
		}
		else
		{
			next_base = -180.3f;
			next_reach = 232.9f;
			if (area == 1)
			{
				next_base = -180.05f;
				next_reach = 234.3f;
			}
		}

		if (w == 1)
		{
			// 1号环先抬升，再转底座，最后升降和伸缩同步。
			tower_sheng(800, 2000, 1);
			tower_dizuo_xian(next_base, 800, next_reach, 2000, 1);
			tower_wait_mask(TA_WAIT_SHENG | TA_WAIT_QIANHOU, 2000, 1);
		}
		else
		{
			// 前后轴需要收回时，先抬爪离开刚放下的物料。
			if (next_reach < reach)
			{
				tower_sheng(800, 2000, 1);
			}
			// 先升到预摆高度，然后同步转底座和伸缩。
			tower_dizuo_sheng(next_base, 800, next_reach, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		}
	}

	// 恢复调用方原来的速度和动作设置，避免影响后续任务。
	tower_motion_profile_set(old.profile);
	tower_speed_set(old.speed);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              从圆环抓回指定车盘槽并预摆下一环
//                      调用前机械臂应已预摆到指定环位上方。
//  @return            /
//  @param             count 抓取圆环编号（1～3）
//  @param             slot 车盘槽号（1～3）
//  @param             w 下一预摆环号，0不预摆
//  @param             area 0 为粗加工区，1 为暂存区
//  @Sample usage:     catch_yuan_huan(count, slot, w, area);
//------------------------------------------------------------------------------------------------------------------
void catch_yuan_huan(uint8_t count, uint8_t slot, uint8_t w, uint8_t area)
{
	if (count < 1 || count > 3 || slot < 1 || slot > 3 || w > 3)
	{
		return;
	}
	ta_sudu_t old = ta_sudu(0);

	if (count == 1)
	{
		// 选好回收槽，从已经预摆好的环位下探抓料。
		car_zhuan_pan(slot);
		if (area == 1)
		{
			tower_sheng(1505.0f, 2000, 1);
		}
		else
		{
			tower_sheng(1500.0f, 2000, 1);
		}
		claw_set(close);
		HAL_Delay(200);
		tower_sheng_shou_zhuan(18, 350, 304, 2000, 1);
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(50);
		screen_record_catch();
	}
	else if (count == 2)
	{
		// 选好回收槽，从已经预摆好的环位下探抓料。
		car_zhuan_pan(slot);
		tower_sheng(1510.0f, 2000, 1);
		claw_set(close);
		HAL_Delay(200);
		tower_sheng_shou_zhuan(18, 350, 304, 2000, 1);
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(50);
		screen_record_catch();
	}
	else if (count == 3)
	{
		// 选好回收槽，从已经预摆好的环位下探抓料。
		car_zhuan_pan(slot);
		tower_sheng(1510.0f, 2000, 1);
		claw_set(close);
		HAL_Delay(200);
		tower_sheng_shou_zhuan(18, 350, 304, 2000, 1);
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(50);
		screen_record_catch();
	}

	// 有下一个环位，且与当前环不同，才提前移过去。
	if (w > 0 && w != count)
	{
		float next_base;
		float next_reach;
		if (w == 1)
		{
			next_base = -94.8f;
			next_reach = 100.0f;
			if (area == 1)
			{
				next_base = -94.85f;
				next_reach = 101.8f;
			}
		}
		else if (w == 2)
		{
			next_base = -132.7f;
			next_reach = 289.6f;
			if (area == 1)
			{
				next_base = -132.65f;
			}
		}
		else
		{
			next_base = -180.3f;
			next_reach = 232.9f;
			if (area == 1)
			{
				next_base = -180.05f;
				next_reach = 234.3f;
			}
		}

		if (w == 1)
		{
			// 1号环先抬升，再转底座，最后升降和伸缩同步。
			tower_sheng(0, 2000, 1);
			tower_dizuo_xian(next_base, 0, next_reach, 2000, 1);
			tower_wait_mask(TA_WAIT_SHENG | TA_WAIT_QIANHOU, 2000, 1);
		}
		else
		{
			// 先升到预摆高度，然后同步转底座和伸缩。
			tower_dizuo_sheng(next_base, 0, next_reach, 2000, 1);
			tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		}
	}

	tower_motion_profile_set(old.profile);
	tower_speed_set(old.speed);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              从圆环抓回车盘并将机械臂收纳
//                      调用前机械臂应已预摆到指定环位上方。
//  @return            /
//  @param             count 抓取圆环编号（1～3）
//  @param             slot 车盘槽号（1～3）
//  @param             area 0 为粗加工区，1 为暂存区
//  @Sample usage:     catch_yuan_huan_close(count, slot, area);
//------------------------------------------------------------------------------------------------------------------
void catch_yuan_huan_close(uint8_t count, uint8_t slot, uint8_t area)
{
	if (count < 1 || count > 3 || slot < 1 || slot > 3)
	{
		return;
	}
	ta_sudu_t old = ta_sudu(0);

	if (count == 1)
	{
		// 选好回收槽，从已经预摆好的环位下探抓料。
		car_zhuan_pan(slot);
		if (area == 1)
		{
			tower_sheng(1505.0f, 2000, 1);
		}
		else
		{
			tower_sheng(1500.0f, 2000, 1);
		}
		claw_set(close);
		HAL_Delay(200);
		tower_sheng_shou_zhuan(18, 350, 304, 2000, 1);
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(50);
		screen_record_catch();
	}
	else if (count == 2)
	{
		// 选好回收槽，从已经预摆好的环位下探抓料。
		car_zhuan_pan(slot);
		tower_sheng(1510.0f, 2000, 1);
		claw_set(close);
		HAL_Delay(200);
		tower_sheng_shou_zhuan(18, 350, 304, 2000, 1);
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(50);
		screen_record_catch();
	}
	else if (count == 3)
	{
		// 选好回收槽，从已经预摆好的环位下探抓料。
		car_zhuan_pan(slot);
		tower_sheng(1510.0f, 2000, 1);
		claw_set(close);
		HAL_Delay(200);
		tower_sheng_shou_zhuan(18, 350, 304, 2000, 1);
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(50);
		screen_record_catch();
	}

	// 最后一抓放回车盘后，收回机械臂。
	tower_dizuo_sheng(-1, 0, 200, 2000, 1);

	tower_motion_profile_set(old.profile);
	tower_speed_set(old.speed);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将当前车盘物料码垛到指定环位
//                      调用前应选好当前车盘槽。
//  @return            /
//  @param             count 码垛圆环编号（1～3）
//  @param             next 下一车盘槽号，0不转车盘
//  @Sample usage:     stack_yuan_huan(count, next);
//------------------------------------------------------------------------------------------------------------------
void stack_yuan_huan(uint8_t count, uint8_t next)
{
	if (count < 1 || count > 3 || next > 3)
	{
		return;
	}

	ta_sudu_t old = ta_sudu(1);

	if (count == 1)
	{
		// 码垛①：从当前车盘槽抓料。
		claw_set(open);
		tower_sheng_hou(18, 440, 304, 2000, 1);
		tower_wait_all(2000, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		claw_set(close);
		HAL_Delay(200);

		// 码垛②：先抬升，再转底座和收臂。
		tower_dizuo_sheng(-91.8f, 100, 200.0f, 2000, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		// 底座先确认环位，再同步下降和伸缩到第二层。
		tower_dizuo_xian(-91.8f, 950.0f, 81.8f, 2000, 1);
		// 接近放料位后再等 150 毫秒才张爪。
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(100);
		screen_record_place();

		// 码垛③：抬升收回后转向车盘，准备下一槽。
		tower_sheng_shou_zhuan(18, 100, 304, 2000, 1);
		car_zhuan_pan(next);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
	}
	else if (count == 2)
	{
		// 码垛①：从当前车盘槽抓料。
		claw_set(open);
		tower_sheng_hou(18, 440, 304, 2000, 1);
		tower_wait_all(2000, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		claw_set(close);
		HAL_Delay(200);

		// 码垛②：先抬升，再转底座和收臂。
		tower_dizuo_sheng(-128.2f, 100, 280.0f, 2000, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		// 底座先确认环位，再同步下降和伸缩到第二层。
		tower_dizuo_xian(-128.2f, 950.0f, 286.8f, 2000, 1);
		// 接近放料位后再等 150 毫秒才张爪。
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(100);
		screen_record_place();

		// 码垛③：抬升收回后转向车盘，准备下一槽。
		tower_sheng_shou_zhuan(18, 100, 304, 2000, 1);
		car_zhuan_pan(next);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
	}
	else if (count == 3)
	{
		// 码垛①：从当前车盘槽抓料。
		claw_set(open);
		tower_sheng_hou(18, 440, 304, 2000, 1);
		tower_wait_all(2000, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		claw_set(close);
		HAL_Delay(200);

		// 码垛②：先抬升，再转底座和收臂。
		tower_dizuo_sheng(-176.4f, 100, 280.0f, 2000, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
		// 底座先确认环位，再同步下降和伸缩到第二层。
		tower_dizuo_xian(-176.4f, 950.0f, 254.4f, 2000, 1);
		// 接近放料位后再等 150 毫秒才张爪。
		tower_wait_all(2000, 1);
		HAL_Delay(150);
		claw_set(open);
		HAL_Delay(100);
		screen_record_place();

		// 码垛③：抬升收回后转向车盘，准备下一槽。
		tower_sheng_shou_zhuan(18, 100, 304, 2000, 1);
		car_zhuan_pan(next);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
	}

	tower_motion_profile_set(old.profile);
	tower_speed_set(old.speed);
}

static float zhui_qianhou = 0.0f;  // 前后轴当前绝对目标(度)
static float zhui_dxf = 0.0f, zhui_dyf = 0.0f;  // 新视觉帧的偏差低通值，减少质心抖动。
static float zhui_rel0    = 0.0f;  // 锁头基准：进入追踪时的yaw_rel(度)，追踪全程车头锁它
static float zhui_x0     = 0.0f;   // 本次追踪起点的OPS坐标，只用于位移围栏和丢料回位。
static float zhui_y0     = 0.0f;
static float zhui_vf     = 0.0f;   // 当前前向速度mm/s(斜坡后的实际命令)：底盘追踪用
static float zhui_vl     = 0.0f;   // 当前横移速度mm/s
static uint8_t zhui_wait_move = 0; // 当前物料等待确认运动；放行后本次追踪不再判断动静。
static uint8_t move_ref_ok;
static int16_t move_dx0, move_dy0;
#define ZHUI_MOTION_MIN_PX 12 // 与视觉MOVE_TOL一致，用原始坐标变化排除刚开相机的未知状态。
#define ZHUI_MOTION_SETTLE_MS 200U // 动静判断前等待机械臂减小晃动，随后清旧帧并重新取基准。

//-------------------------------------------------------------------------------------------------------------------
//  @brief              读取动态抓料运动确认总开关
//  @return            1=启用，0=关闭
//  @param             /
//  @Sample usage:     zhui_motion_gate_enabled();
//------------------------------------------------------------------------------------------------------------------
uint8_t zhui_motion_gate_enabled(void)
{
	return ZHUI_MOTION_GATE_ENABLED ? 1U : 0U;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              配置本次动态抓取是否先确认目标在运动
//  @return            /
//  @param             enable 是否启用
//  @Sample usage:     zhui_zong_wait_motion(enable);
//------------------------------------------------------------------------------------------------------------------
void zhui_zong_wait_motion(uint8_t enable)
{
	zhui_wait_move = (ZHUI_MOTION_GATE_ENABLED && enable) ? 1U : 0U;
	move_ref_ok = 0;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              初始化动态追踪的机械臂伸缩目标
//  @return            /
//  @param             qianhou_start 动态追踪起始伸缩绝对角度（°）
//  @Sample usage:     zhui_zong_init(qianhou_start);
//------------------------------------------------------------------------------------------------------------------
void zhui_zong_init(float qianhou_start)
{
	if (qianhou_start < 0.0f)
	{
		qianhou_start = 0.0f;
	}
	zhui_qianhou = qianhou_start;
}

// 恢复视觉速度模式：当前像素偏差乘Kp直接得到底盘速度，不再累计底盘位置目标。
// 小偏差按比例降速，取消原30mm/s最低爬行速度；速度斜坡、限速和锁头仍在后面统一处理。
// 方向沿用本车：图像dx右正 -> 车后退；图像dy下正 -> 车左移，同时机械臂收缩。
#define ZHUI_KP_F         2.5f // 前向视觉速度增益，单位：mm/s/像素，恢复原值。
#define ZHUI_KP_L         1.4f // 左向视觉速度增益，单位：mm/s/像素，恢复原值。
#define ZHUI_KI_T         18.5f // 伸缩积分增益，单位：度/协议像素/秒，不依赖视觉帧率。
#define ZHUI_CONTROL_MS 20U     // 标称跟随周期，单位毫秒，包含本周期处理耗时。
#define ZHUI_CONTROL_DT_MAX_MS 40U // 积分时间步长上限，单位毫秒，避免长时间阻塞后一次补偿过多。
#define ZHUI_ARM_RATE_MAX 220.0f // 伸缩目标角度最大变化速率，单位：度/秒。
#define ZHUI_ARM_STEP_MAX 10.0f  // 单个控制周期内伸缩目标角度的最大变化量，单位：度。

#define ZHUI_FILTER_ALPHA 0.7f    // 新视觉帧滤波系数，降低30帧/秒时的滤波滞后。

#define ZHUI_QIANHOU_MAX   300.0f  // 前后轴最大收缩角度(度)，按机械限位定(0=前伸到头)
#define ZHUI_L_CAR_VMAX  250.0f  // 底盘最大速度mm/s
#define ZHUI_CAR_WEI    300.0f   // OPS位移围栏
#define ZHUI_L_CAR_DV    10.0f // Maximum velocity change per tracking tick, mm/s.
#define ZHUI_KP_W        4.0f    // 锁头增益：度误差×它×π/180=rad/s(≈0.07rad/s/°，比goto的9软，防边追边拧抖图像)
#define ZHUI_W_DEAD      1.0f    // 锁头死区(度)：车头漂过它才纠(防±1°抖动来回拧)
#define ZHUI_W_MAX       0.8f    // 锁头角速度上限rad/s
#define ZHUI_KP_BACK      1.5f    // 丢目标回起点增益mm/s/mm(×300mm围栏=450→被VMAX压住)
#define ZHUI_BACK_VMAX  100.0f    // 丢目标回起点速度上限mm/s(慢点,别回冲过头)
#define ZHUI_XIAN_Y     955.0f   // 原料区Y限位线mm：车身Y不许超过它(防撞转盘，安全兜底)。只消速度的+Y分量
#define ZHUI_OK_PX         4      // 两轴收敛窗口
#define ZHUI_STABLE        5       // 连续4个新帧在±5px内就下爪，避免原8帧等待错过短暂对准；闭爪前再确认居中。
#define ZHUI_FRAME_TIMEOUT_MS 300U  /* Stop if no vision frame for 300ms. */
#define ZHUI_LOST_HOLD_MS 200U      // 短暂丢料：速度目标归零，先减速停留；超过200ms才向起点回退。
#define ZHUI_VISION_RETRY_MS 200U   // 没有模式2回包时重发请求，避免原1200ms空等。
static uint32_t zhui_frame_ms;
static uint32_t zhui_found_ms; // 最近一次新帧看到料的时间，用于短暂丢料判断。
static uint8_t zhui_stale;
static uint32_t zhui_tick_ms;
static uint8_t zhui_arm_on; // No integration of idle/lost-target time on acquisition.
static uint8_t zhui_outside; // 新帧原始偏差越界，避免低通把逃料暂时压回窗口。
static int16_t zhui_latest_dx, zhui_latest_dy; // 最新消费/检查的新帧原始偏差，不随滤波改写。
//-------------------------------------------------------------------------------------------------------------------
//  @brief              处理一拍视觉追踪并更新底盘和机械臂指令
//  @return            0=无新帧，1=新帧见到物料，2=新帧未见物料
//  @param             return_on_loss 丢失目标时是否提前返回
//  @Sample usage:     zhui_servo_tick(return_on_loss);
//------------------------------------------------------------------------------------------------------------------
static uint8_t zhui_servo_tick(uint8_t return_on_loss)
{
	uint8_t ret = 0;
	uint32_t control_now = HAL_GetTick();
	uint32_t dt_ms = control_now - zhui_tick_ms;
	zhui_tick_ms = control_now;
	if (dt_ms > ZHUI_CONTROL_DT_MAX_MS)
	{
		dt_ms = ZHUI_CONTROL_DT_MAX_MS;
	}

	float df = 0.0f, dl = 0.0f;                      //判断围栏
	float vf_cmd = 0.0f, vl_cmd = 0.0f;              // 本拍想要的速度

	if (vision_rx_flag)
	{
		vision_parse();
	}

	if (raw_new)                                     // 来新帧(视觉25~50ms一帧
	{
		raw_new = 0;
		ret = raw_found ? 1 : 2;
		if (raw_found)
		{
			zhui_found_ms = control_now;
		}
		zhui_latest_dx = raw_dx;
		zhui_latest_dy = raw_dy;
		zhui_outside = raw_found &&
		    (raw_dx > 35 || raw_dx < -35 || raw_dy > 35 || raw_dy < -35);

		zhui_frame_ms = HAL_GetTick();
		zhui_stale = 0;
	}

	/* Preserve frame holds between normal camera updates, but never drive
	   indefinitely with a held error after the vision link stalls. */
	if (HAL_GetTick() - zhui_frame_ms >= ZHUI_FRAME_TIMEOUT_MS)
	{
		if (zhui_stale == 0)
		{
			Motor_Stop();

		}
		zhui_stale = 1;
		zhui_arm_on = 0;
		zhui_vf = zhui_vl = 0.0f;
		raw_found = raw_motion = raw_aligned = 0;
		raw_dx = raw_dy = 0;
		zhui_dxf = zhui_dyf = 0.0f;
		if (zhui_wait_move)
		{
			move_ref_ok = 0;
		}

		get_yaw_rel();

		return 0;
	}

	// 本次物料的运动判断：只用新帧放行，静止/未识别/尚无新帧时保持等待。
	// raw_motion=1表示静止，0表示运动；放行后不再检查，下降和闭爪也不加动静门限。
	if (zhui_wait_move)
	{
		uint8_t moving = 0;
		if (ret == 1)
		{
			if (move_ref_ok && raw_motion == 0)
			{
				int32_t dx = (int32_t)raw_dx - move_dx0;
				int32_t dy = (int32_t)raw_dy - move_dy0;
				if (dx < 0)
				{
					dx = -dx;
				}
				if (dy < 0)
				{
					dy = -dy;
				}
				moving = dx + dy >= ZHUI_MOTION_MIN_PX;
			}
			if (move_ref_ok == 0 || raw_motion)
			{
				move_dx0 = raw_dx;
				move_dy0 = raw_dy;
				move_ref_ok = 1;
			}
		}
		else if (ret == 2)
		{
			move_ref_ok = 0;
		}
		if (moving)
		{
			zhui_wait_move = 0;
		}
		else
		{
			zhui_vf = zhui_vl = 0.0f;
			zhui_arm_on = 0;
			get_yaw_rel(); // 等待期间仍更新定位，不发送底盘追踪和前后轴追踪指令。
			return ret;
		}
	}

	if (ret == 1) // Apply the lighter filter only to a fresh material frame.
	{
		zhui_dxf += ZHUI_FILTER_ALPHA * ((float)raw_dx - zhui_dxf);
		zhui_dyf += ZHUI_FILTER_ALPHA * ((float)raw_dy - zhui_dyf);
		raw_dx = (int16_t)zhui_dxf;                  // 控制/对准用滤波值；逃料另检查原始偏差。
		raw_dy = (int16_t)zhui_dyf;                  // 控制使用滤波值；闭爪居中和逃料另保留原始偏差。
	}

	// 1. 底盘直接追当前视觉偏差；两帧之间沿用最近一次有效偏差，丢料时速度目标归零。
	if (raw_found)
	{
		vf_cmd = -ZHUI_KP_F * (float)raw_dx; // 右侧图像偏差为正，车后退来对准。
		vl_cmd =  ZHUI_KP_L * (float)raw_dy; // 下侧图像偏差为正，车左移来对准。

		// 机械臂继续按dy累计角度；新找到料时不补算前面的等待时间。
		if (zhui_arm_on == 0)
		{
			dt_ms = 0;
		}
		zhui_arm_on = 1;
		float arm_rate = ZHUI_KI_T * (float)raw_dy;
		if (arm_rate > ZHUI_ARM_RATE_MAX)
		{
			arm_rate = ZHUI_ARM_RATE_MAX;
		}
		if (arm_rate < -ZHUI_ARM_RATE_MAX)
		{
			arm_rate = -ZHUI_ARM_RATE_MAX;
		}
		float arm_step = arm_rate * (float)dt_ms * 0.001f;
		if (arm_step > ZHUI_ARM_STEP_MAX)
		{
			arm_step = ZHUI_ARM_STEP_MAX;
		}
		if (arm_step < -ZHUI_ARM_STEP_MAX)
		{
			arm_step = -ZHUI_ARM_STEP_MAX;
		}
		float old_target = zhui_qianhou;
		zhui_qianhou += arm_step;
		if (zhui_qianhou < 0.0f)
		{
			zhui_qianhou = 0.0f;
		}
		if (zhui_qianhou > ZHUI_QIANHOU_MAX)
		{
			zhui_qianhou = ZHUI_QIANHOU_MAX;
		}
		if (ret == 1 || zhui_qianhou != old_target)
		{
			ta_qianhou_move(zhui_qianhou);
		}
	}
	else
	{
		zhui_arm_on = 0;
	}

	// 2. OPS只参与围栏和丢料回位；追料速度沿用斜坡、限速和锁头。
	{
		float rel = get_yaw_rel();                      // 读陀螺仪 顺带喂OPS实时解算，也是锁头反馈
		float h   = ops_jiao;                           // 当前场地航向rad
		float dxf = get_x() - zhui_x0;                  // 起点以来的场地位移mm。
		float dyf = get_y() - zhui_y0;
		df  =  dxf * cosf(h) + dyf * sinf(h);           // 车体前向已走mm
		dl  = -dxf * sinf(h) + dyf * cosf(h);           // 车体左向已走mm

		// 短暂漏检先停留；持续丢料才回起点。合爪遮挡时不向起点退。
		if (raw_found == 0 && return_on_loss &&
		    HAL_GetTick() - zhui_found_ms >= ZHUI_LOST_HOLD_MS)
		{                                               // 开回追踪起点附近
			vf_cmd = -ZHUI_KP_BACK * df;
			vl_cmd = -ZHUI_KP_BACK * dl;
			if (vf_cmd >  ZHUI_BACK_VMAX)
			{
				vf_cmd =  ZHUI_BACK_VMAX;
			}
			if (vf_cmd < -ZHUI_BACK_VMAX)
			{
				vf_cmd = -ZHUI_BACK_VMAX;
			}
			if (vl_cmd >  ZHUI_BACK_VMAX)
			{
				vl_cmd =  ZHUI_BACK_VMAX;
			}
			if (vl_cmd < -ZHUI_BACK_VMAX)
			{
				vl_cmd = -ZHUI_BACK_VMAX;
			}
		}

		// OPS位移围栏
		if (df >  ZHUI_CAR_WEI && vf_cmd > 0.0f)
		{
			vf_cmd = 0.0f;
		}
		if (df < -ZHUI_CAR_WEI && vf_cmd < 0.0f)
		{
			vf_cmd = 0.0f;
		}
		if (dl >  ZHUI_CAR_WEI && vl_cmd > 0.0f)
		{
			vl_cmd = 0.0f;
		}
		if (dl < -ZHUI_CAR_WEI && vl_cmd < 0.0f)
		{
			vl_cmd = 0.0f;
		}

		// Y限位线
		float y_at_limit = get_y();
		if (y_at_limit >= ZHUI_XIAN_Y)
		{
			float vy = vf_cmd * sinf(h) + vl_cmd * cosf(h);
			if (vy > 0.0f)
			{
				vf_cmd -= vy * sinf(h);
				vl_cmd -= vy * cosf(h);
			}
		}

		// 速度斜坡
		if      (zhui_vf < vf_cmd - ZHUI_L_CAR_DV)
		{
			zhui_vf += ZHUI_L_CAR_DV;
		}
		else if (zhui_vf > vf_cmd + ZHUI_L_CAR_DV)
		{
			zhui_vf -= ZHUI_L_CAR_DV;
		}
		else
		{
			zhui_vf  = vf_cmd;
		}
		if      (zhui_vl < vl_cmd - ZHUI_L_CAR_DV)
		{
			zhui_vl += ZHUI_L_CAR_DV;
		}
		else if (zhui_vl > vl_cmd + ZHUI_L_CAR_DV)
		{
			zhui_vl -= ZHUI_L_CAR_DV;
		}
		else
		{
			zhui_vl  = vl_cmd;
		}

		if (zhui_vf >  ZHUI_L_CAR_VMAX)
		{
			zhui_vf =  ZHUI_L_CAR_VMAX;
		}
		if (zhui_vf < -ZHUI_L_CAR_VMAX)
		{
			zhui_vf = -ZHUI_L_CAR_VMAX;
		}
		if (zhui_vl >  ZHUI_L_CAR_VMAX)
		{
			zhui_vl =  ZHUI_L_CAR_VMAX;
		}
		if (zhui_vl < -ZHUI_L_CAR_VMAX)
		{
			zhui_vl = -ZHUI_L_CAR_VMAX;
		}

		// 锁头：车头漂出死区才纠(werr=基准-当前，头偏左werr为负→负w右转拉回，car_vel正w=左转)
		float werr = zhui_rel0 - rel;
		while (werr >  180.0f) werr -= 360.0f;
		while (werr < -180.0f) werr += 360.0f;
		float w = 0.0f;
		if (werr > ZHUI_W_DEAD || werr < -ZHUI_W_DEAD)
		{
			w = ZHUI_KP_W * werr * 0.01745329252f;    // 度误差→rad/s
			if (w >  ZHUI_W_MAX)
			{
				w =  ZHUI_W_MAX;
			}
			if (w < -ZHUI_W_MAX)
			{
				w = -ZHUI_W_MAX;
			}
		}
		float outward_y = zhui_vf * sinf(h) + zhui_vl * cosf(h);
		if (y_at_limit >= ZHUI_XIAN_Y && outward_y > 0.0f)
		{
			// 下发前再次限位：斜坡残留的+Y速度也必须截掉。
			zhui_vf -= outward_y * sinf(h);
			zhui_vl -= outward_y * cosf(h);
			// 投影可能放大单轴分量；同比缩放保留沿限位线的方向。
			float peak = fabsf(zhui_vf);
			if (fabsf(zhui_vl) > peak)
			{
				peak = fabsf(zhui_vl);
			}
			if (peak > ZHUI_L_CAR_VMAX)
			{
				float scale = ZHUI_L_CAR_VMAX / peak;
				zhui_vf *= scale;
				zhui_vl *= scale;
			}
		}
		base_control(zhui_vf, zhui_vl, w);            // 视觉速度追料，同时锁车头。

	}

	return ret;                                      // 陀螺仪已在围栏块开头读过(get_yaw_rel顺带喂OPS解算)
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              持续追踪并尝试抓取指定颜色的物料
//                      20ms一拍：视觉偏差乘Kp得到底盘速度；下降和闭爪期间继续追踪。
//  @return            1=抓取成功，0=超时或抓取失败
//  @param             color 物料颜色编号
//  @param             timeout_ms 超时时间（ms）
//  @Sample usage:     zhui_zong_run_lian(color, timeout_ms);
//------------------------------------------------------------------------------------------------------------------
uint8_t zhui_zong_run_lian(uint8_t color, uint32_t timeout_ms)
{
	uint8_t  stable = 0;                         // 放行后连续在窗帧数，不再按动静拦截下爪
	uint8_t  claw_lowered = 0;              // 本次首次跟随时下降到300，只发一次命令
	uint8_t  nframe = 0;                         // 本拍伺服结果：0没新帧 1新帧看到料 2新帧没看到料
	uint32_t t0   = HAL_GetTick();
	uint32_t active_t0 = t0;                    // 等待确认运动不占用跟随超时预算
	uint32_t lost = HAL_GetTick();
	uint32_t last_m2 = t0;                       // 最近一次收到模式2帧的时刻(看门狗用)

	if (zhui_wait_move)
	{
		Motor_Stop();
		base_pose_delay(ZHUI_MOTION_SETTLE_MS);
	}

	//追踪颜色
	raw_zone_watch(color);
	vision_parse();                          // 冲刷旧帧
	raw_new = 0;
	raw_found = 0;                           // 清上一抓视觉残留
	raw_motion = raw_aligned = 0;
	raw_dx = 0;
	raw_dy = 0;
	zhui_dxf = 0.0f;                         // 偏差低通状态一并清零
	zhui_dyf = 0.0f;
	zhui_rel0 = get_yaw_rel();               // 锁头基准：追踪全程车头锁进入时的朝向(进入前goto_xy_ops已锁180)
	zhui_x0 = get_x();                           // 记追踪起点坐标：位移投影/围栏的原点
	zhui_y0 = get_y();
	zhui_vf = 0.0f;                              // 速度从0起坡
	zhui_vl = 0.0f;
	zhui_frame_ms = HAL_GetTick();
	zhui_found_ms = zhui_frame_ms;
	zhui_tick_ms = zhui_frame_ms;
	zhui_arm_on = 0;
	zhui_stale = 0;
	zhui_outside = 0;
	zhui_latest_dx = zhui_latest_dy = 0;
	move_ref_ok = 0; // 未放行的失败重试重新取坐标基准，已放行不再等运动。

	while (zhui_wait_move || HAL_GetTick() - active_t0 < timeout_ms)
	{

		uint32_t tick_start = HAL_GetTick();
		if (zhui_wait_move)
		{
			active_t0 = HAL_GetTick();
		}
		nframe = zhui_servo_tick(1);                 // 追一拍：解视觉帧+底盘速度比例+塔吊斜坡
		if (zhui_stale || zhui_wait_move)
		{
			stable = 0;
		}

		if (nframe == 1)                             // 来新帧且看到物料
		{
			lost = HAL_GetTick();
			if (claw_lowered == 0 && zhui_wait_move == 0)
			{
				tower_sheng_start(330.0f, 2500, 243); // 非阻塞下降，底盘/前后轴继续跟随。
				claw_lowered = 1;

			}
			float aex = (raw_dx < 0) ? -raw_dx : raw_dx;   // 两轴偏差绝对值(像素)
			float aey = (raw_dy < 0) ? -raw_dy : raw_dy;

			if (zhui_wait_move == 0 && aex <= ZHUI_OK_PX && aey <= ZHUI_OK_PX) // 已放行且两轴都进窗
			{
				// 动静判断仅用于开始跟随前；放行后按连续对准帧数抓取。
				++stable;
				if (stable >= ZHUI_STABLE)
					{

						if (zhuazhua() == 0)                    // 下降或闭爪阶段失败，交给调用方重抓同色。
						{
							Motor_Stop();

							return 0;
						}

						Motor_Stop();
						screen_record_catch(); // 动态抓取成功才累加，失败/重试不计。

						return 1;
					}
			}
			else
			{
				stable = 0;                          // 出窗或仍在等待运动：清零重新数
			}
		}
		else if (nframe == 2)
		{
			stable = 0;             // 没看到物料：清零重新数
		}

		// 模式2看门狗：未收到回包时尽早重发；正常连续回传时不重复请求。
		if (nframe != 0)
		{
			last_m2 = HAL_GetTick();
		}
		else if (HAL_GetTick() - last_m2 >= ZHUI_VISION_RETRY_MS)
		{
			last_m2 = HAL_GetTick();

				raw_zone_watch(color);
			}

		if (HAL_GetTick() - lost > 20000)            // 丢目标20秒：停车放弃(视觉帧抖动/短暂遮挡时不急着退出)
		{
			base_control(0, 0, 0);
			Motor_Stop();
			return 0;
		}

		uint32_t tick_elapsed = HAL_GetTick() - tick_start;
		if (tick_elapsed < ZHUI_CONTROL_MS)
		{
			base_pose_delay(ZHUI_CONTROL_MS - tick_elapsed);
		}
	}

	base_control(0, 0, 0);
	Motor_Stop();
	return 0;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              抓物料(抄XAUT)：前后轴用全局zhui_qianhou(追踪收敛在哪度就在哪度抓，下降中还在积分更新)
//  @return             1=未检测到抓取失败并转向车盘  0=未居中/目标丢失/视觉超时/检测到逃料
//  @note               下降全程继续追料：底盘和伸缩保持连续跟随，OPS围栏/Y限位照常生效；
//                      闭爪全过程继续追料，闭合结束后停车抬升；料中途跑了走逃爪门不夹；
//                      摆动放料不在此函数：抬起到位就返回(爪子夹着料)，由调用方和底盘回位并行做
//-------------------------------------------------------------------------------------------------------------------

//-------------------------------------------------------------------------------------------------------------------
//  @brief              判断最新视觉状态是否允许继续闭爪跟随
//  @return            1=目标无效，0=可继续确认或跟随
//  @param             require_found 是否要求当前帧仍能看到目标
//  @Sample usage:     zhui_grab_target_invalid(require_found);
//------------------------------------------------------------------------------------------------------------------
static uint8_t zhui_grab_target_invalid(uint8_t require_found)
{
	if (vision_rx_flag)
	{
		vision_parse();
	}
	if (raw_new)
	{
		zhui_latest_dx = raw_dx;
		zhui_latest_dy = raw_dy;
		zhui_outside = raw_found &&
		    (raw_dx > 35 || raw_dx < -35 || raw_dy > 35 || raw_dy < -35);
	}
	return (require_found && raw_found == 0) || zhui_stale ||
	       (raw_new == 0 && HAL_GetTick() - zhui_frame_ms >= ZHUI_FRAME_TIMEOUT_MS) ||
	       zhui_outside ||
	       (raw_found && (raw_dx > 35 || raw_dx < -35 || raw_dy > 35 || raw_dy < -35));
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              闭爪前确认画面偏差在 ±5 像素内，缓存帧最多保留 80 毫秒
//  @return            1=新帧已居中，0=条件未满足
//  @param             /
//  @Sample usage:     zhui_close_centered();
//------------------------------------------------------------------------------------------------------------------
static uint8_t zhui_close_centered(void)
{
    return raw_found && zhui_stale == 0 &&
           (raw_new || HAL_GetTick() - zhui_frame_ms <= 80U) &&
           zhui_latest_dx >= -5 && zhui_latest_dx <= 5 &&
           zhui_latest_dy >= -5 && zhui_latest_dy <= 5;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              在动态跟随中下探闭爪，成功后抬升并转向车盘
//  @return            1=抓取成功，0=未对准或目标无效
//  @param             /
//  @Sample usage:     zhuazhua();
//------------------------------------------------------------------------------------------------------------------
uint8_t zhuazhua(void)
{
	// 只发下降命令，下降期间继续追料。
	tower_sheng_start(775, 2500, 250);

	claw_set_jiao();

	// 下降时，若连续两帧的任一轴偏差超过 20 像素，提前退出这段跟随，转入闭爪前的居中检查。
		uint32_t t0 = HAL_GetTick();
		uint8_t pao = 0;                                    // 连续"料跑了"帧数
		while (HAL_GetTick() - t0 < 120)
		{
			uint32_t tick_start = HAL_GetTick();
			if (zhui_servo_tick(1) == 1)
			{
				if (raw_dx > 20 || raw_dx < -20 || raw_dy > 20|| raw_dy < -20)
				{
					++pao;
					if (pao >= 2)
					{
						break;
					}
				}
				else
				{
					pao = 0;
				}
			}
			uint32_t tick_elapsed = HAL_GetTick() - tick_start;
			if (tick_elapsed < ZHUI_CONTROL_MS)
			{
				base_pose_delay(ZHUI_CONTROL_MS - tick_elapsed);
			}
		}

	// 闭爪前再确认一次居中，最多继续跟随 100 毫秒。
	uint32_t align_t0 = HAL_GetTick();
	uint8_t close_invalid = 0, close_centered = 0;
	while (1)
	{
		close_invalid = zhui_grab_target_invalid(1);
		close_centered = close_invalid == 0 && zhui_close_centered();
		if (close_invalid || close_centered || HAL_GetTick() - align_t0 >= 100U)
		{
			break;
		}
		uint32_t tick_start = HAL_GetTick();
		zhui_servo_tick(1);
		uint32_t elapsed = HAL_GetTick() - align_t0;
		uint32_t tick_elapsed = HAL_GetTick() - tick_start;
		if (elapsed < 100U && tick_elapsed < ZHUI_CONTROL_MS)
		{
			uint32_t remaining = 100U - elapsed;
			uint32_t tick_left = ZHUI_CONTROL_MS - tick_elapsed;
			base_pose_delay(remaining < tick_left ? remaining : tick_left);
		}
	}
	if (close_centered == 0)
	{
		zhui_vf = zhui_vl = 0.0f;
		Motor_Stop();
		tower_dizuo_sheng(-140, 0, 220, 1500, 1);   // 抬爪回识别姿态(严格等停稳)
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 1500, 1);
		return 0;
	}

	// 合爪后继续追踪 150 毫秒，这段时间独立于舵机指令。

	claw_set_dynamic_close();
	uint32_t close_t0 = HAL_GetTick();
	uint8_t grab_failed = 0;

	while (HAL_GetTick() - close_t0 < 150U)
	{
		uint32_t tick_start = HAL_GetTick();
		// 夹爪可能遮挡目标；丢目标后停止跟随，避免向追踪起点退回。
		if (zhui_grab_target_invalid(0))
		{
			grab_failed = 1;
			break;
		}
		if (raw_found == 0)
		{
			break; // 单纯遮挡不能证明空爪，停止跟随即可。
		}
		zhui_servo_tick(0);
		if (zhui_grab_target_invalid(0))
		{
			grab_failed = 1;
			break;
		}
		if (raw_found == 0)
		{
			break;
		}
		uint32_t close_used = HAL_GetTick() - close_t0;
		if (close_used >= 150U)
		{
			break;
		}
		uint32_t close_left = 150U - close_used;
		uint32_t tick_elapsed = HAL_GetTick() - tick_start;
		if (tick_elapsed < ZHUI_CONTROL_MS)
		{
			uint32_t tick_left = ZHUI_CONTROL_MS - tick_elapsed;
			base_pose_delay(close_left < tick_left ? close_left : tick_left);
		}
	}
	Motor_Stop();
	zhui_vf = zhui_vl = 0.0f;

	// 目标丢失或偏差过大时提前停跟随，但仍等跟随时间窗结束后再抬升。
	uint32_t close_elapsed = HAL_GetTick() - close_t0;
	if (close_elapsed < 150U)
	{
		base_pose_delay(150U - close_elapsed);
	}
	// 最后一拍等待期间也可能收到逃料帧；确认后才能进入车盘/计数成功路径。
	if (grab_failed || zhui_grab_target_invalid(0))
	{
		tower_dizuo_sheng(-140, 0, 220, 1500, 1);
		tower_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 1500, 1);
		return 0;
	}

	// 升降回0并收臂，接近后直接转车盘；省去-140中间回位及其三轴等待。
	tower_sheng_shou(0, zhui_qianhou+30, 2000, 1);

	tower_dizuo_tongshi(-10, 0, 304);
	HAL_Delay(300);
	tower_dizuo_tongshi(18, 370, 304);

	// 车盘动作与车辆回位并行；张爪时机由raw_finish_grab按总开关控制。

	return 1;
}
