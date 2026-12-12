#include "test.h"
#include "start_area.h"
#include "Base_motor.h"
#include "visual.h"
#include "base_task.h"
#include "tower_task.h"
#include "global_var.h"
#include "screen.h"
#include "bus_servo.h"

/* 只改这一项选择测试；TEST_MODE_NONE执行当前正式流程。 */
#ifndef TEST_MODE
#define TEST_MODE TEST_MODE_NONE
#endif

#define MAP_WAIT_MS 1000U // 跑图每段导航、自转、识别姿态和校准后停留1秒

//-------------------------------------------------------------------------------------------------------------------
//  @brief              执行粗加工区入场直行测试
//  @return            /
//  @param             /
//  @Sample usage:     straight_test();
//------------------------------------------------------------------------------------------------------------------
void straight_test(void)
{
    Motor_Stop();
    qi_dian(124, 925, 180);
    identify_pos(close);
    tower_wait_all(2000, 0);
    base_pose_delay(200);
    goto_xy_ops(0, 880, 270, 0, 1, 0);
    base_pose_delay(200);
    goto_xy_ops(0, -800, 270, 0, 0, 0);
    Motor_Stop();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              执行原料区扫码和动态抓取测试
//  @return            /
//  @param             /
//  @Sample usage:     raw_test();
//------------------------------------------------------------------------------------------------------------------
void raw_test(void)
{
	Motor_Stop();
	raw_select_batch(0);
	uint8_t i;

	qi_dian(124, 955, 180);   // 重新锚定到原料区接近位(车头180°)

	//扫二维码:摆扫码姿态(同goto_QR),车不动没导航挡时间,等塔吊到位再扫
	claw_set_jiao();

	tower_dizuo_xian(-45, 0, 60, 500, 0);
	tower_wait_all(3000, 0);

	if (qr_read_task() == 0)   // 30秒没扫到有效任务，不抓料
	{
		Motor_Stop();

		return;
	}

	HAL_Delay(100);
	screen_send_task();

	// 同时回动态抓取初始姿态：底座-139，升降0，前后140；跟随开始后才下降到300。

	raw_track_ready(0);

	for (i = 0; i < 3; i++)   // 使用第一批扫码任务；每只最多尝试3次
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

				get_yaw_rel();

				// 每次抓到料都回测试接近位，第三只也回。

				if (raw_finish_grab(124, 955, i == 2) == 0)
				{
					Motor_Stop();
					visual_idle();
					return;
				}
				break;   // 抓到了:进下一只
			}
			// 失败:先回接近位原点,再回识别姿态+张爪

			goto_xy_back(124, 955, 180);

			raw_track_ready(1);

			++retry;
			if (retry >= 3)
			{
				Motor_Stop();
				visual_idle();
				return;
			}
		}
	}
	Motor_Stop();
	visual_idle();

}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              让底盘停车并等待一段时间，同时更新定位
//  @return            /
//  @param             /
//  @Sample usage:     map_wait();
//------------------------------------------------------------------------------------------------------------------
static void map_wait(void)
{
    Motor_Stop();
    get_yaw_rel();
    base_pose_delay(MAP_WAIT_MS);
    get_yaw_rel();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              在跑图测试中校准圆环并在成功后收臂
//  @return            1=校准成功，0=失败
//  @param             /
//  @Sample usage:     map_calibrate();
//------------------------------------------------------------------------------------------------------------------
static uint8_t map_calibrate(void)
{
    identify_pos(open);
    claw_set_identify();
    map_wait();
    get_yaw_rel();
    uint8_t ok = ring_calibrate();
    get_yaw_rel();
    map_wait();
    if (ok == 0)
    {
        return 0;
    }
    identify_pos(close);
    map_wait();
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              沿任务路线测试导航和校准
//  @return            /
//  @param             /
//  @Sample usage:     map_test();
//------------------------------------------------------------------------------------------------------------------
void map_test(void)
{
	Motor_Stop();
	visual_idle();

	// 1. 只到二维码位置，不扫码、不发送任务到屏幕。
	identify_pos(close);
	goto_xy_ops(930, 100, 90, 0, 0, 0);
	map_wait();

	for (uint8_t round = 0; round < 2; round++)
	{

		// 2. 原料区：第一轮从二维码出发，第二轮从暂存区出发。
		// 到接近位只停留，不调用动态抓取，也不执行抓完回位。
		if (round == 0)
		{
			goto_xy_ops(930, 925, 180, 400, 1, 0);
		}
		else
		{
			goto_xy_ops(-840, 925, 180, 400, 1, 0);
		}
		map_wait();
		goto_xy_ops(124, 925, 180, 0, 0, 0);
		map_wait();

		// 3. 当前主流程只在第一批去粗加工区；第二批从原料区直接去暂存区。
		if (round == 0)
		{
			identify_pos(close);
			map_wait();
			goto_xy_ops(0, 880, 270, 0, 1, 0);
			map_wait();
			goto_xy_ops(0, -800, 270, 0, 0, 0);
			map_wait();

			// 4. 与goto_cujiagong一致：漂移到(4.5,-858)并转到0度，然后校准。
			identify_pos(open);
			map_wait();
			goto_xy_ops(4.5, -858, 0, 0, 1, 0);
			map_wait();
			if (map_calibrate() == 0)
			{
				return;
			}
		}
		// 5. 两次暂存区分别沿goto_zancun/goto_zancun_two的路线前进。
		goto_xy_ops(-858, -855, 270, 400, 1, 0);
		map_wait();
		if (round == 0)
		{
			goto_xy_ops(-830, -35.5, 270, 0, 0, 300);
		}
		else
		{
			goto_xy_ops(-858, -4.5, 270, 0, 0, 300);
		}
		map_wait();
		if (map_calibrate() == 0)
		{
			return;
		}
	
	}

	// 6. 两批结束后，按当前hui_jia的三个导航段回起点。
	goto_xy_ops(-830, 925, 0, 400, 1, 0);
	map_wait();
	goto_xy_ops(1100, 925, 0, 0, 0, 0);
	map_wait();
	goto_xy_ops(1065, 1057.5, 0, 0, 0, 0);
	map_wait();
	visual_idle();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              校准并按 1、2、3 号环测试放料，可预摆准备抓回
//  @return            1=放料完成，0=校准失败
//  @param             catch_back 是否为放料后抓回作预摆
//  @Sample usage:     ring_put_123_run(catch_back);
//------------------------------------------------------------------------------------------------------------------
static uint8_t ring_put_123_run(uint8_t catch_back)
{
	Motor_Stop();
	identify_pos(open);
	claw_set_identify();                      // 校准前张爪
	// 识别姿态等待与视觉刷新统一在ring_calibrate中，与主流程一致。

	if (ring_calibrate() == 0)
	{
		Motor_Stop();
		return 0;
	}

	car_zhuan_pan(1);                      // 爪子仍在识别位，先选第1槽
	for (uint8_t ring = 1; ring <= 3; ring++)
	{
		uint8_t next = (ring < 3) ? ring + 1 : 0;
		claw_set(open);
		if (catch_back && ring == 3)
		{
			put_yuan_huan_open(ring, 1, 0);  // 最后一放直接预摆到第1环上空
		}
		else
		{
			put_yuan_huan(ring, next, 0);    // 放料后接近最高点，转下一槽并回程
		}
	}
	tower_wait_all(2000, 1);
	Motor_Stop();
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              校准后测试三个车盘槽依次放料
//  @return            1=放料完成，0=校准失败
//  @param             /
//  @Sample usage:     ring_put_123_test();
//------------------------------------------------------------------------------------------------------------------
uint8_t ring_put_123_test(void)
{
	return ring_put_123_run(0);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              测试依次放料、抓回及塔吊收纳
//  @return            1=抓放完成，0=校准失败
//  @param             /
//  @Sample usage:     ring_put_catch_123_test();
//------------------------------------------------------------------------------------------------------------------
uint8_t ring_put_catch_123_test(void)
	

{
	if (ring_put_123_run(1) == 0)
	{
		return 0;
	}

	for (uint8_t ring = 1; ring <= 3; ring++)
	{
		uint8_t next = (ring < 3) ? ring + 1 : 0;
		if (ring < 3)
		{
			catch_yuan_huan(ring, ring, next, 0); // 抓回当前槽后预摆到下一环
		}
		else
		{
			catch_yuan_huan_close(ring, ring, 0); // 第3只放回车盘后收臂
		}
	}
	tower_wait_all(2000, 1);
	Motor_Stop();
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              对准中间物料后测试三个环位的码垛
//  @return            1=码垛完成，0=校准失败
//  @param             /
//  @Sample usage:     stack_put_123_test();
//------------------------------------------------------------------------------------------------------------------
uint8_t stack_put_123_test(void)
{
	Motor_Stop();
	identify_pos(open);
	claw_set_identify();
	if (stack_calibrate(COL_RED) == 0)
	{
		Motor_Stop();
		return 0;
	}

	car_zhuan_pan(1);
	for (uint8_t ring = 1; ring <= 3; ring++)
	{
		uint8_t next = (ring < 3) ? ring + 1 : 0;
		stack_yuan_huan(ring, next);
	}
	tower_wait_all(2000, 1);
	Motor_Stop();
	return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              逐轮测试底盘电机正反转
//  @return            /
//  @param             /
//  @Sample usage:     danlun_test();
//------------------------------------------------------------------------------------------------------------------
void danlun_test(void)
{
    for (int r = 0; r < 1; r++)                                            // 跑3轮，看不清复位再跑
    {
        for (int i = 0; i < 4; i++)                                        // 1→2→3→4号地址逐个点动
        {
            mmcl_len = 0;
            Emm_V5_MMCL_Vel_Control(motor_addr[i], 1, 30, drive_acc, 0);   // 单轮d=1正转30RPM
            Emm_V5_Multi_Motor_Cmd(0);                                     // 同步帧：命令真正下发执行
            base_pose_delay(1500);
            Emm_V5_MMCL_Vel_Control(motor_addr[i], 1, 0,  drive_acc, 0);   // 停
            Emm_V5_Multi_Motor_Cmd(0);
            base_pose_delay(800);

            Emm_V5_MMCL_Vel_Control(motor_addr[i], 0, 30, drive_acc, 0);   // 单轮d=0反转30RPM（再确认一次）
            Emm_V5_Multi_Motor_Cmd(0);
            base_pose_delay(1500);
            Emm_V5_MMCL_Vel_Control(motor_addr[i], 0, 0,  drive_acc, 0);   // 停
            Emm_V5_Multi_Motor_Cmd(0);
            base_pose_delay(1500);                                               // 轮间停久一点好记录
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              提供手动调试的动作示例入口
//  @return            /
//  @param             /
//  @Sample usage:     test_manual();
//------------------------------------------------------------------------------------------------------------------
static void test_manual(void)
{
//bus_servo_move_angle(0x01,40,100);
	//raw_test(); // 原料区测试：扫码后按第一批颜色/槽位抓3只，底盘参与追踪和回位
	//while (1) { HAL_Delay(500); } // 启用上一行测试时一并启用，结束后停在这里观察，避免继续全流程
	//car_zhuan_pan(1);
	//tower_sheng_hou(18, 275, 338, 20000, 1);
	//claw_set_identify();
	//identify_pos(open);
	//tower_dizuo_hou(-139, 300, 140,1000, 0);
	//tower_sheng_start(590.0f, 2500, 248);
//	uint8_t ok = ring_calibrate();   // 粗校=速度模式连续伺服(应平滑滑向环,不再是挪一步停半秒),精校=位置小步
//}
	//identify_pos(close);
//	 stack_calibrate(3);
	//car_zhuan_pan(1);
	//tower_sheng(0,2000,1);
	/* 伸缩轴(USART3地址3)PID：保存到驱动器Flash并读回核对。
	   执行一次后注释此段或改回WritePID_RAM，避免每次启动重复写Flash。
	   verified=1只表示当前参数一致，掉电保存结果需驱动器断电重启后读取确认。 */
//	uint32_t qianhou_pid[3] = {25000, 10, 1024000};
//	uint8_t qianhou_verified = TTL_EmmV5_WritePID_Flash(3, qianhou_pid);
	/* 底座旋转轴(USART3地址1)PID：保存到驱动器Flash并读回核对。
	   执行一次后注释此段或改回WritePID_RAM，避免每次启动重复写Flash。
	   verified=1只表示当前参数一致，掉电保存结果需驱动器断电重启后读取确认。 */
	//uint32_t dizuo_pid[3] = {40000, 1, 1024000};
	//uint8_t dizuo_verified = TTL_EmmV5_WritePID_Flash(1, dizuo_pid);
//car_zhuan_pan(1);
	//tower_dizuo_tongshi(17, 265, 348);
	//tower_dizuo_xian(-45, 0, 300, 500, 0);

// 直行调参：两段都保持90度车头，关闭漂移；分别观察倒退和前进的偏头。
//goto_xy_ops(1065, -400, 90, 0, 0, 0);       // 倒退到终点，沿线剩2mm急停
//HAL_Delay(200);                          // 两段之间停200ms，便于观察停车姿态
//goto_xy_ops(1065, 1057.5, 90, 0, 0, 0);  // 保持同一车头方向，前进回起点
//goto_xy_ops(1065, 100, 0, 500, 1, 0);    // 漂移测试：第5参数1，使用独立DRIFT参数

	//map_test(); // 全跑图测试：每段停1秒，二维码只到位置，不抓放物料
//ring_calibrate();
//goto_xy_ops(930, 100, 90, 0, 0, 0);
//HAL_Delay(10000);
//goto_xy_ops(930, 925, 180, 400, 1, 0);
//HAL_Delay(10000);
//goto_xy_ops(124, 925, 180, 0, 0, 0);
//ring_put_123_test();
//stack_calibrate(4);
//ring_calibrate();
//tower_dizuo_sheng(18, 150, 336, 20000, 1);
//claw_set(open);
//tower_sheng_hou(18.5, 275, 328, 2000, 1);
//goto_xy_ops(930, 100, 90, 0, 0, 0);
//goto_xy_ops(930, 925, 180, 400, 1, 0);
//goto_xy_ops(124, 925, 180, 0, 0, 0);
//tower_dizuo_hou(-139, 0, 140,1000, 0);

//zhui_zong_run_lian(4,60000);
//tower_dizuo_xian(-45, 0, 300, 500, 0);
//tower_dizuo_hou(-146, 0, 180,1000, 0);//打开姿态
	
//	zhui_zong_init(180);//准备动态抓取
	
	//zhui_zong_run_lian(4, 60000);
    //raw_zone_watch(4);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按配置运行对应测试模式
//  @return            0=未选择测试，1=测试模式已处理
//  @param             /
//  @Sample usage:     test_run();
//------------------------------------------------------------------------------------------------------------------
uint8_t test_run(void)
{
    test_mode_t mode = TEST_MODE;
    if (mode == TEST_MODE_NONE)
    {
        return 0;
    }

    switch (mode)
    {
        case TEST_MODE_RAW:          raw_test(); break;
        case TEST_MODE_MAP:          map_test(); break;
        case TEST_MODE_RING_PUT_123: ring_put_123_test(); break;
        case TEST_MODE_RING_PUT_CATCH_123: ring_put_catch_123_test(); break;
        case TEST_MODE_STACK_PUT_123: stack_put_123_test(); break;
        case TEST_MODE_SINGLE_WHEEL: danlun_test(); break;
        case TEST_MODE_MANUAL:       test_manual(); break;
        case TEST_MODE_STRAIGHT:     straight_test(); break;
        default:
            Motor_Stop();
            return 1;
    }
    return 1;
}
