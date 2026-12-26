#include "Base_motor.h"
#include "main.h"
#include "math.h"
#include "bsp_imu.h"
#include "ops.h"
#include "v7_nav.h"
#include "v7_config.h"
#include "v7_lidar.h"
#include "usart.h"
#include "cmsis_os.h"
#include <string.h>

uint8_t v6_slow_route, v61_transit;
volatile float v7_corner_radius;
volatile uint32_t v7_bend_count, v7_bend_interrupted;
volatile int v7_bend_last_zone=-1;
volatile unsigned v7_drive_axis;
float v7_track_offset;
volatile uint8_t v613_nav_reason;
static void back_motion_poll(void);
static void back_motion_cancel(void);

static const float    pi               = 3.1415926f;
static const float    wheel_perim      = V7_WHEEL_MM;  // 轮子周长
static const float    wheel_base       = 176.7f;       // 麦轮旋转混控系数mm=(轴距+轮距)/2=(238.4+115)/2
const uint8_t         motor_addr[4]    = { 2,1,3,4 };  // 电机地址(实测)：左前2 右前1 左后3 右后4 = 槽位FL FR RL RR

#define CAR_VEL_RAMP 20.0f            // 加速：每拍最大增速20mm/s
#define CAR_VEL_DEC  10.0f            // 减速：每拍最大降速10mm/s
static float car_vel_last[4] = {0};   // 上一拍四轮速度mm/s：斜坡记账（Motor_Stop/SoftStop里清零防伪起步）

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按共同缩放比例限制四轮本拍速度变化
//  @return            /
//  @param             wheel 本拍四轮目标速度（mm/s），原地更新
//  @param             last 上一拍四轮速度（mm/s）
//  @Sample usage:     ramp_wheels(wheel, last);
//------------------------------------------------------------------------------------------------------------------
static void ramp_wheels(float wheel[4], const float last[4])
{
    float max_ratio = 1.0f;
    for (int i = 0; i < 4; i++)
    {
        float delta = fabsf(wheel[i] - last[i]);
        float step = CAR_VEL_RAMP;
        // 同向降速、停车及反向过零前用减速幅度；从0起步和同向增速用加速幅度。
        if (last[i] != 0.0f &&
            (wheel[i] * last[i] <= 0.0f || fabsf(wheel[i]) < fabsf(last[i])))
        {
            step = CAR_VEL_DEC;
        }
        float ratio = delta / step;
        if (ratio > max_ratio)
        {
            max_ratio = ratio;
        }
    }
    float scale = 1.0f / max_ratio; // 四轮仍共用比例，保留混控增量的方向
    for (int i = 0; i < 4; i++)
    {
        wheel[i] = last[i] + scale * (wheel[i] - last[i]);
    }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将前后、横移和自转速度合成为四轮驱动指令
//  @return            /
//  @param             vx 车体前向速度（mm/s）
//  @param             vy 车体左向速度（mm/s）
//  @param             wr 车体自转角速度（rad/s）
//  @param             ramp 是否启用底盘软件斜坡
//  @param             acc 驱动器加速度档位
//  @Sample usage:     car_vel_out(vx, vy, wr, ramp, acc);
//------------------------------------------------------------------------------------------------------------------
static void car_vel_out(float vx, float vy, float wr, uint8_t ramp, uint8_t acc)
{
#if V7_OPS_CALIBRATION
    return;
#endif
    /* Only a commanded bay diagonal may use the left/right rollers.
       Fore/aft motion and pivot turns mix as left/right pairs. */
    if (v61_transit && v7_drive_axis!=V7_LAUNCH) vy=0.f;
    float r = wr * wheel_base;
    float wheel[4] = {vx - vy - r, vx + vy + r, vx + vy - r, vx - vy + r};
    if (ramp)
    {
        ramp_wheels(wheel, car_vel_last); // 已规划梯形的平移段不再叠加软件斜坡
    }
    memcpy(car_vel_last, wheel, sizeof(wheel));

    mmcl_len = 0;
    for (uint8_t i = 0; i < 4; i++)
    {
        // 左轮正向位为0，右轮为1；数组按左前、右前、左后、右后排列。
        uint8_t forward = i & 1U;
        float speed = wheel[i];
        uint8_t direction = speed >= 0.0f ? forward : (forward ^ 1U);
        uint16_t rpm = (uint16_t)(fabsf(speed) / wheel_perim * 60.0f + 0.5f);
        Emm_V5_MMCL_Vel_Control(motor_addr[i], direction, rpm, acc, 0);
    }
    Emm_V5_Multi_Motor_Cmd(0);
}

static float head_deg = 90.0f;
static float head0 = 90.0f;                   // 上电记账朝向（yaw_rel()以此时为0），记账锁定用

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按已知场地坐标和朝向重设底盘定位
//                      场地中心为原点。车头朝向 0°向右、90°向上、180°向左、270°向下。
//  @return            /
//  @param             x 场地 X 坐标（mm）
//  @param             y 场地 Y 坐标（mm）
//  @param             hdeg 场地朝向（°）
//  @Sample usage:     set_pos(x, y, hdeg);
//------------------------------------------------------------------------------------------------------------------
void set_pos(float x, float y, float hdeg)
{
    static uint8_t first = 1;
    head_deg = hdeg;                              // 记下摆放朝向
    ops_pos_reset(x, y);                          // 测量轮账同步结算：get_x/get_y读ops_x/ops_y，不结残差的话每段到位误差留在账上按里程累计漂移
    if (first) 
		{ 
				head0 = hdeg; 
				first = 0; 
		}       // 只记上电那次（之后yaw_rel()都以它为0基准）
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              获取底盘场地 X 坐标
//  @return            X 坐标（mm）
//  @param             /
//  @Sample usage:     get_x();
//------------------------------------------------------------------------------------------------------------------
float get_x(void)
{
		return ops_x;
}                // 读当前x（OPS测量轮实测坐标）
//-------------------------------------------------------------------------------------------------------------------
//  @brief              获取底盘场地 Y 坐标
//  @return            Y 坐标（mm）
//  @param             /
//  @Sample usage:     get_y();
//------------------------------------------------------------------------------------------------------------------
float get_y(void)
{
		return ops_y;
}                // 读当前y（OPS测量轮实测坐标）
//-------------------------------------------------------------------------------------------------------------------
//  @brief              获取底盘记账朝向
//  @return            车头场地朝向（°）
//  @param             /
//  @Sample usage:     get_head();
//------------------------------------------------------------------------------------------------------------------
float get_head(void)
{
		return head_deg;
}          // 读当前记账朝向：0右/90上/180左/270下

//-------------------------------------------------------------------------------------------------------------------
//  @brief              更新记账朝向
//  @return            /
//  @param             hdeg 场地朝向（°）
//  @Sample usage:     base_record_head(hdeg);
//------------------------------------------------------------------------------------------------------------------
void base_record_head(float hdeg)
{
    if (isfinite(hdeg))
    {
        head_deg = hdeg;
    }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              初始化比赛起点位置和测量轮定位
//  @return            /
//  @param             x 场地 X 坐标（mm）
//  @param             y 场地 Y 坐标（mm）
//  @param             tou 起点车头朝向（°）
//  @Sample usage:     qi_dian(x, y, tou);
//------------------------------------------------------------------------------------------------------------------
void qi_dian(float x, float y, float tou)
{
    /* Explicit re-anchoring must update the map heading even after set_pos's
       first call. Keep the gyro baseline and account for its current offset. */
    float rel = get_yaw_rel();
    set_pos(x, y, tou);     // 记账锚点：head0只记上电这一次
    head0 = tou - rel;
    ops_pos_init(x, y);     // 测量轮锚点：坐标同值，朝向内部自动取get_head()
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              急停四个底盘电机并清除速度斜坡
//  @return            /
//  @param             /
//  @Sample usage:     Motor_Stop();
//------------------------------------------------------------------------------------------------------------------
void Motor_Stop(void)
{
    back_motion_cancel(); // 急停取消回位，等待服务不能重新发出运动命令。
    extern UART_HandleTypeDef huart5;
    if (!MotorUart_Lock(&huart5)) return;

    car_vel_last[0] = car_vel_last[1] = car_vel_last[2] = car_vel_last[3] = 0;   // 斜坡记账清零：车已停，下一段从0起坡

    /* The last velocity packet is sent by DMA. A blocking send while DMA TX
       is busy returns HAL_BUSY; previously that silently skipped wheel stops. */
    uint32_t wait_start = HAL_GetTick();
    while (huart5.gState != HAL_UART_STATE_READY && HAL_GetTick() - wait_start < 30U) {}
    if (huart5.gState != HAL_UART_STATE_READY)
    {
        HAL_UART_AbortTransmit(&huart5);
    }
    for (int i = 0; i < 4; i++)
    {
        uint8_t pkt[5] = { motor_addr[i], 0xFE, 0x98, 0, 0x6B };
        __HAL_UART_CLEAR_OREFLAG(&huart5);
        __HAL_UART_CLEAR_FEFLAG(&huart5);
        HAL_StatusTypeDef stop_status = HAL_UART_Transmit(&huart5, pkt, 5, 10);
        if (stop_status != HAL_OK)
        {
            HAL_UART_AbortTransmit(&huart5);
            HAL_UART_Transmit(&huart5, pkt, 5, 10);
        }
        HAL_Delay(1);
    }
    MotorUart_Unlock(&huart5);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              清除旧运动命令并逐台使能四个底盘电机
//  @return            1=全部使能命令发送成功，0=发送失败
//  @param             /
//  @Sample usage:     Motor_Enable();
//------------------------------------------------------------------------------------------------------------------
uint8_t Motor_Enable(void)
{
#if V7_OPS_CALIBRATION
    return 0U;
#endif
    Motor_Stop(); // 清旧运动命令，并等待/终止UART5之前的DMA发送
    if (!MotorUart_Lock(&huart5)) return 0U;
    mmcl_len = 0;
    uint8_t ok = 1;
    for (uint8_t i = 0; i < 4; i++)
    {
        // 与Emm_V5_En_Control(addr,true,false)相同；不使用同步触发，不写驱动器Flash。
        uint8_t pkt[6] = { motor_addr[i], 0xF3, 0xAB, 1, 0, 0x6B };
        HAL_StatusTypeDef status = HAL_ERROR;
        for (uint8_t retry = 0; retry < 3; retry++)
        {
            __HAL_UART_CLEAR_OREFLAG(&huart5);
            status = HAL_UART_Transmit(&huart5, pkt, sizeof(pkt), 20);
            if (status == HAL_OK)
            {
                break;
            }
            HAL_UART_AbortTransmit(&huart5);
            HAL_Delay(10);
        }
        if (status != HAL_OK)
        {
            ok = 0;
        }
        HAL_Delay(5U);
    }

    MotorUart_Unlock(&huart5);
    if (ok == 0)
    {
        Motor_Stop();
    }
    return ok;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              释放四个底盘电机（失能），让电机轴自由转动
//  @return            1=全部失能命令发送成功，0=发送失败
//  @note               与 Motor_Enable 相反：0xF3 0xAB 后第4字节置0表示失能。
//                      标定 OPS 时必须保持电机自由，否则测量轮会被抱死打滑。
//  @param             /
//  @Sample usage:     Motor_Release();
//------------------------------------------------------------------------------------------------------------------
uint8_t Motor_Release(void)
{
    if (!MotorUart_Lock(&huart5)) return 0U;
    if (huart5.gState != HAL_UART_STATE_READY)
        (void)HAL_UART_AbortTransmit(&huart5);
    mmcl_len = 0;
    uint8_t ok = 1;
    for (uint8_t i = 0; i < 4; i++)
    {
        /* 与 Emm_V5_En_Control(addr, false, false) 相同 */
        uint8_t pkt[6] = { motor_addr[i], 0xF3, 0xAB, 0, 0, 0x6B };
        HAL_StatusTypeDef status = HAL_ERROR;
        for (uint8_t retry = 0; retry < 3; retry++)
        {
            __HAL_UART_CLEAR_OREFLAG(&huart5);
            status = HAL_UART_Transmit(&huart5, pkt, sizeof(pkt), 20);
            if (status == HAL_OK)
            {
                break;
            }
            HAL_UART_AbortTransmit(&huart5);
            HAL_Delay(10);
        }
        if (status != HAL_OK)
        {
            ok = 0;
        }
        HAL_Delay(5U);
    }
    MotorUart_Unlock(&huart5);
    return ok;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              下发四轮零速度指令并清除速度斜坡
//  @return            /
//  @param             /
//  @Sample usage:     Motor_SoftStop();
//------------------------------------------------------------------------------------------------------------------
void Motor_SoftStop(void)
{
#if V7_OPS_CALIBRATION
    return;
#endif
    car_vel_last[0] = car_vel_last[1] = car_vel_last[2] = car_vel_last[3] = 0;   // 斜坡记账清零：滑停后下一段从0起坡
    mmcl_len = 0;
    for (int i = 0; i < 4; i++)
        Emm_V5_MMCL_Vel_Control(motor_addr[i], 0, 0, soft_stop_acc, 0);
    Emm_V5_Multi_Motor_Cmd(0);
    base_pose_delay(100);                    // 软停滑行期间持续结算测量轮。
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将航向角限制在一周内的等效范围
//  @return            归一化角度（°）
//  @param             e 待归一化的角度（°）
//  @Sample usage:     ang_norm(e);
//------------------------------------------------------------------------------------------------------------------
static float ang_norm(float e)
{
    while (e >  180.0f) e -= 360.0f;
    while (e < -180.0f) e += 360.0f;
    return e;
}

/* 陀螺仪基准及最新反馈。 */
static float fused_heading,last_heading_offset;
static float yaw_base = 0.0f;
static float yaww;  // 最新相对角，启动扫转结束后与基准一同更新
#if V7_LIVE_RADAR
void base_scan_reference(void)
{
    yaw_base = ang_norm(yaw_base - V7_BOOT_OFFSET_DEG);
    yaww = V7_BOOT_OFFSET_DEG;
}
#endif
static float gyro_bias_dps = 0.0f;                // 上电静止采样得到的Z轴角速度零偏
static float gyro_z = 0.0f;                      // 滤波后的Z轴角速度，rad/s
static uint32_t gyro_time = 0;                   // 上次成功读取时间
static uint8_t gyro_valid = 0;                    // 是否已有成功读取的角速度
static uint8_t yaw_ready = 0;                     // 上电基准采样成功才允许导航启动

//-------------------------------------------------------------------------------------------------------------------
//  @brief              读取有效且未过期的 Z 轴角速度缓存
//  @return            1=有效，0=不可用
//  @param             rate_rad_s Z 轴角速度输出（rad/s）
//  @Sample usage:     yaw_rate_cached(rate_rad_s);
//------------------------------------------------------------------------------------------------------------------
static uint8_t yaw_rate_cached(float *rate_rad_s)
{
    if (rate_rad_s == NULL)
    {
        return 0;
    }
    *rate_rad_s = 0.0f;
    if (gyro_valid == 0 || HAL_GetTick() - gyro_time > YAW_RATE_STALE_MS)
    {
        return 0;
    }
    *rate_rad_s = gyro_z;
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              在底盘静止时建立陀螺仪偏航和角速度基准
//  @return            /
//  @param             /
//  @Sample usage:     yaw_init();
//------------------------------------------------------------------------------------------------------------------
void yaw_init(void)
{
    float ss = 0.0f, cc = 0.0f;                     // 20次读数的sin和/cos和（圆周平均用）
    float gyro_sum = 0.0f;
    int n = 0;                                      // 有效读数次数
    /* 圆周平均：+179与-179度的平均应在180附近，不能算成0度。 */
    for (int i = 0; i < 20; i++)
    {
        float y, rate_dps;
        if (BSP_IMU_ReadYawGyro(&y, &rate_dps) && y >= -180.0f && y <= 180.0f)
        {
            ss += sinf(y * 0.01745329252f);         // 把每次读数当单位向量累加
            cc += cosf(y * 0.01745329252f);
            gyro_sum += rate_dps;
            n++;
        }
        HAL_Delay(10);                              // 间隔10ms共约200ms，把噪声平均掉
    }
    yaw_ready = n > 0 && ss * ss + cc * cc > 0.01f;
    if (yaw_ready)                                // 没读到基准时不能拿默认0当有效航向
    {
        yaw_base = atan2f(ss, cc) * 57.29577951f;   // 合成向量的指向=平均角，存为上电基准
    }
    gyro_bias_dps = n ? gyro_sum / (float)n : 0.0f;
    gyro_valid = 0;                                // 下一帧重新建立滤波值
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              Query whether the yaw baseline has been established
//  @return            1=baseline ready, 0=not sampled yet
//  @Sample usage:     is_yaw_ready();
//------------------------------------------------------------------------------------------------------------------
uint8_t is_yaw_ready(void)
{
    return yaw_ready;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              更新陀螺仪及测量轮解算并读取相对航向
//  @return            最近一次有效相对航向（°）
//  @param             /
//  @Sample usage:     yaw_rel();
//------------------------------------------------------------------------------------------------------------------
static float yaw_rel(void)
{
    static uint32_t last_poll = 0;                  // 上次真正读陀螺仪的时刻
    static uint8_t polled = 0;                      // 是否已读过至少一次（首次调用不限频）
    uint32_t now = HAL_GetTick();
    float y, rate_dps;
    /* 共用5ms读取限频；200Hz配置经启动读回确认，但不能把每次读取都当成新采样；禁止在中断调用。 */
    if (polled && now - last_poll < 5U)
    {
        return yaww;   // 5ms内返回缓存，角度/角速度不重复读I2C
    }
    polled = 1;
    last_poll = now;
    if (BSP_IMU_ReadYawGyro(&y, &rate_dps) && y >= -180.0f && y <= 180.0f)
    {
        yaww = ang_norm(y - yaw_base);
        float new_rate = YAW_RATE_SIGN * (rate_dps - gyro_bias_dps) * 0.01745329252f;
        uint32_t read_time = HAL_GetTick();
        uint32_t elapsed = read_time - gyro_time; // 两次成功读取间隔，ms；无符号差兼容计时回绕
        if (isfinite(new_rate) == 0)
        {
            gyro_valid = 0;
        }
        else
        {
            if (gyro_valid == 0 || elapsed > YAW_RATE_STALE_MS)
            {
                gyro_z = new_rate;
            }
            else if (elapsed > 0) // 简单低通：间隔/(30ms+间隔)，只滤角速度，不滤角度
            {
                gyro_z += (new_rate - gyro_z) * (float)elapsed
                        / ((float)YAW_RATE_FILTER_MS + (float)elapsed);
            }
            float heading = (head0 + yaww) * 0.01745329252f;
            if (!gyro_valid || elapsed > YAW_RATE_STALE_MS || last_heading_offset != head0)
                fused_heading = heading;
            else
            {
                float dt = elapsed * 0.001f;
                float predicted = fused_heading + new_rate * dt;
                float innovation = atan2f(sinf(heading - predicted), cosf(heading - predicted));
                float correction_time = 0.035f;
                fused_heading = predicted + dt / (dt + correction_time) * innovation;
                fused_heading = atan2f(sinf(fused_heading), cosf(fused_heading));
            }
            last_heading_offset = head0;
            gyro_time = read_time;
            gyro_valid = 1;
            ops_yaw_update(fused_heading);
        }
    }
    else
    {
        gyro_valid = 0; // 两次I2C重试仍失败，本拍反馈无效。
    }
    return yaww; // 失败保留上次值
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              获取相对启动基准的偏航角
//  @return            相对航向（°）
//  @param             /
//  @Sample usage:     get_yaw_rel();
//------------------------------------------------------------------------------------------------------------------
float get_yaw_rel(void)                           // 给外部读当前相对角度（左转正）
{
    return yaw_rel();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              更新陀螺仪反馈并读取 Z 轴角速度
//  @return            1=有效，0=不可用
//  @param             rate_rad_s Z 轴角速度输出（rad/s）
//  @Sample usage:     get_yaw_rate(rate_rad_s);
//------------------------------------------------------------------------------------------------------------------
uint8_t get_yaw_rate(float *rate_rad_s)
{
    if (rate_rad_s == NULL)
    {
        return 0;
    }
    yaw_rel();                                   // 共用5ms限频读取，禁止中断调用
    return yaw_rate_cached(rate_rad_s);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              服务视觉接收、底盘定位和异步回位
//  @return            /
//  @param             /
//  @Sample usage:     base_pose_poll();
//------------------------------------------------------------------------------------------------------------------
void base_pose_poll(void)
{
    /* 视觉模块未移植，此处不再调用 vision_service()。
       只保留底盘定位必需的航向读取和异步回位推进。 */
    // I2C只在主循环执行；不改变head_deg记账语义，也不重设OPS坐标。
    if (yaw_ready)
    {
        yaw_rel();
    }
    back_motion_poll(); // 等待和延时期间协作推进底盘回位。
}

static uint8_t base_motion_ready(void);

//-------------------------------------------------------------------------------------------------------------------
//  @brief              在延时期间轮询定位和回位
//  @return            /
//  @param             ms 持续或等待时间（ms）
//  @Sample usage:     base_pose_delay(ms);
//------------------------------------------------------------------------------------------------------------------
void base_pose_delay(uint32_t ms)
{
    if (yaw_ready == 0)
    {
        HAL_Delay(ms); // 基准采集和启动前不能递归进入传感器读取。
        return;
    }
    uint32_t start = HAL_GetTick();
    uint8_t stopped = 0;
    do
    {
        base_pose_poll();
        // 等待期间保留陀螺仪失效停车；OPS状态不参与放行。
        if (stopped == 0 && base_motion_ready() == 0)
        {
            stopped = 1;
        }
        if (HAL_GetTick() - start >= ms)
        {
            break;
        }
        /* Give the lower-priority USB worker this existing idle interval.
           The deadline above still uses elapsed milliseconds. */
        if (osKernelGetState()==osKernelRunning) osDelay(1U);
        else HAL_Delay(1);
    } while (HAL_GetTick() - start < ms);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              检查陀螺仪反馈，失效时停车
//  @return            1=可运动，0=反馈无效
//  @param             /
//  @Sample usage:     base_motion_ready();
//------------------------------------------------------------------------------------------------------------------
static uint8_t base_motion_ready(void)
{
    float rate;
    if (yaw_ready == 0 || yaw_rate_cached(&rate) == 0)
    {
        Motor_Stop();

        return 0;
    }
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              发送车体坐标系下的前后、横移和自转速度
//  @return            /
//  @param             vx 车体前向速度（mm/s）
//  @param             vy 车体左向速度（mm/s）
//  @param             w 车体自转角速度（rad/s）
//  @Sample usage:     base_control(vx, vy, w);
//------------------------------------------------------------------------------------------------------------------
/* ===== 调试埋点：底盘速度下发链路（ST-LINK 直读）=====
   base_dbg_calls    base_control 被调用次数
   base_dbg_blocked  因 yaw/陀螺仪未就绪被拦下次数（速度没下发）
   base_dbg_out      真正下发速度次数
   base_dbg_yaw      yaw_ready 当前值
   base_dbg_rate_ok  yaw_rate_cached 是否成功（1=成功） */
/* 台架跟随测试专用：1 = 跳过陀螺仪就绪检查，仍下发底盘速度。
   跟随测试不需要航向闭环；若 IMU 读数异常导致底盘完全不动，可置 1 验证。
   正式跑车前务必改回 0（航向保护会失效）。 */
#define BASE_ALLOW_NO_GYRO   0

volatile uint32_t base_dbg_calls   = 0;
volatile uint32_t base_dbg_blocked = 0;
volatile uint32_t base_dbg_out     = 0;
volatile uint32_t base_dbg_yaw     = 0;
volatile uint32_t base_dbg_rate_ok = 0;
volatile int32_t  base_dbg_vx      = 0;
volatile int32_t  base_dbg_vy      = 0;
volatile int32_t  base_dbg_w       = 0;

static void base_velocity(float vx, float vy, float w, uint8_t ramp)
{
    static uint8_t blocked = 0;
    base_dbg_calls++;
#if BASE_ALLOW_NO_GYRO
    base_dbg_out++;
    base_dbg_vx = (int32_t)vx;
    base_dbg_vy = (int32_t)vy;
    base_dbg_w  = (int32_t)(w * 1000.0f);
    car_vel_out(vx, vy, w, ramp, drive_acc);
    return;                 /* 跳过 yaw/陀螺仪就绪检查 */
#endif
    base_pose_poll();
    if (blocked)
    {
        float rate;
        if (yaw_ready == 0 || yaw_rate_cached(&rate) == 0)
        {
            return; // 陀螺仪失效时保持停车。
        }
        blocked = 0;
    }
    base_dbg_yaw = (uint32_t)yaw_ready;
    { float rr; base_dbg_rate_ok = (uint32_t)(yaw_rate_cached(&rr) ? 1 : 0); }
    if (base_motion_ready() == 0)
    {
        base_dbg_blocked++;
        blocked = 1;
        return;
    }
    base_dbg_out++;
    base_dbg_vx = (int32_t)vx;
    base_dbg_vy = (int32_t)vy;
    base_dbg_w  = (int32_t)(w * 1000.0f);
    car_vel_out(vx, vy, w, ramp, drive_acc);
}

void base_control(float vx, float vy, float w)
{
    base_velocity(vx, vy, w, 1U);
}

void base_track_control(float vx, float vy)
{
    /* RawTrack limits both axes by elapsed time, including deceleration. */
    base_velocity(vx, vy, 0.0f, 0U);
}

// ==================== 原地自转：与直行、漂移参数分开 ====================
#define TURN_KP        7.0f    // 角度P：角差转为弧度后乘它，得到转速rad/s
#define TURN_KD        0.40f   // 收转阻尼：减去KD×实测角速度；设0就是纯P
#define TURN_WMAX      V7_TURN_RAD_S   // 最大转速rad/s，与直行、漂移参数独立
#define TURN_DEG       2.0f    // 角差不超过2度就急停返回
#define TURN_TIMEOUT_MS 6000U // 最多转6秒；反馈失效或超时也会急停

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将底盘转至指定场地朝向
//  @return            1=到位，0=未到位或反馈失败
//  @param             target 目标场地朝向（°）
//  @Sample usage:     turn_to_head(target);
//------------------------------------------------------------------------------------------------------------------
static uint8_t turn_limited(float target, float spin_limit)
{
    // 1. 清掉上一段运动。target是场地绝对朝向，单位度。
    Motor_Stop();
    v613_nav_reason = NAV_OK;
    if (isfinite(target) == 0)
    {
        v613_nav_reason = NAV_INVALID;
        return 0;
    }
    target = ang_norm(target);
    uint32_t t0 = HAL_GetTick();
    uint8_t ok = 0;
    float head = head_deg, err = 0.0f, gyro = 0.0f;
    /* Measure rotation relative to the actual start, including wrap at
       +/-180. A drift correction applied on the last leg is common to both. */
    float start=v61_transit ? head0+yaw_rel() : 0.f;
    float request=ang_norm(target-start);
    const int corner=v7_zone(ops_x,ops_y);
    int rolling=0;
    const int trim=v61_transit && fabsf(request)<=5.f;

    // 2. 反复读航向、算角差；每拍等待期间也会更新陀螺仪和定位。
    while (HAL_GetTick() - t0 < TURN_TIMEOUT_MS)
    {
        base_pose_delay(5);
        head = head0 + yaw_rel();
        if (yaw_ready == 0 || yaw_rate_cached(&gyro) == 0 || !isfinite(head) || !isfinite(gyro))
        {
            v613_nav_reason = NAV_GYRO;
            break;
        }
        if (v61_transit && (v7_changed() || !ops_pose_fresh())) {
            v613_nav_reason=v7_changed()?NAV_INVALID:NAV_STALE;
            break;
        }
        float turned=ang_norm(head-start);
        err=v61_transit ? ang_norm(request-turned) : ang_norm(target-head);
        if (fabsf(err)<=(v61_transit ? (trim?.20f:.50f) : TURN_DEG))
        {
            ok=1;
            break;
        }

        /* The mixer converts angular velocity to opposite wheel speeds.
           The route task checks the settled IMU angle before requesting
           any low-rate trim. Station turns retain their original profile. */
        float w=TURN_KP*err*pi/180.f-TURN_KD*gyro;
        float limit=trim?fminf(.55f,spin_limit):spin_limit;
        w=fmaxf(-limit,fminf(limit,w));

        /* Roll only through a validated outer elbow. Loss of coverage
           finishes this turn in place; no side velocity and no re-arming. */
        if (v7_corner_radius!=0.f) {
            if (!v61_transit || v7_zone(ops_x,ops_y)!=corner ||
                !v7_lidar_corner_clear(v7_corner_radius,0,HAL_GetTick())) {
                v7_corner_radius=0.f;
                if (rolling) ++v7_bend_interrupted;
                if (v7_changed()) {v613_nav_reason=NAV_INVALID;break;}
            } else if (!rolling && w!=0.f) {
                rolling=1;
                v7_bend_last_zone=corner;
                ++v7_bend_count;
            }
        }
        car_vel_out(v7_corner_radius*fabsf(w),0.f,w,0,drive_acc);
    }

    // 6. 到角度、超时、反馈失效都从这里急停；记账保留最后实测角度。
    Motor_Stop();
    head_deg = head;
    if (head_deg < 0.0f)
    {
        head_deg += 360.0f;
    }
    if (head_deg >= 360.0f)
    {
        head_deg -= 360.0f;
    }

    if (!ok && !v613_nav_reason) v613_nav_reason = NAV_TIMEOUT;
    return ok;
}

uint8_t turn_to_head(float target)
{
    return turn_limited(target, v6_slow_route ? V7_SLOW_RAD_S : TURN_WMAX);
}

#if V7_LIVE_RADAR
uint8_t base_scan_turn(float target)
{
    v7_corner_radius=0.f;
    for (unsigned i=0; i<2; ++i) {
        if (!turn_limited(target,V7_BOOT_SCAN_RAD_S)) return 0U;
        base_pose_delay(100U);
        const float rel=yaw_rel();
        float rate;
        if (!yaw_rate_cached(&rate) || !ops_pose_fresh()) return 0U;
        if (fabsf(rate)<=.08f && fabsf(ang_norm(head0+rel-target))<=V6_SPIN_TRIM_DEG) {
            /* 仅在实测到角并停稳后归零。保留开机静止采样的角速度零偏。 */
            yaw_base=ang_norm(yaw_base+rel);
            yaww=0.f;
            head_deg=head0=target;
            fused_heading=target*0.01745329252f;
            return 1U;
        }
    }
    return 0U;
}
#endif

#define GOTO_KPXY       0.65f // 横向位置P，RPM/mm；小段对位时同时纠正XY
#define GOTO_KPW        8.0f  // 角度P：角差rad转换为旋转命令rad/s
#define GOTO_KDW        0.20f // 小幅实测角速度阻尼；设0即纯P，角差5~30度时逐渐减弱
#define GOTO_VMAX       320   // 沿线速度上限RPM
#define GOTO_ACC        V7_RAMP_RPM_S   // 软件加速度RPM/s
#define GOTO_DEC        V7_RAMP_RPM_S   // 距离减速模型参数RPM/s，必须大于0
#define GOTO_WMAX       6.0f  // 旋转命令上限rad/s
#define GOTO_END_V      30    // 到终点线前的沿线末速RPM
#define GOTO_STOP_MM    2.0f  // 沿行驶方向剩余不超过此距离mm就急停
#define GOTO_LAG_S      0.08f // 刹车距离的响应时间预留s，试验值
#define GOTO_FINAL_MM   30.0f // 普通导航末段柔和减速距离mm，设0关闭分段
#define GOTO_FINAL_DEC  120.0f // 普通导航末段减速度RPM/s，不大于GOTO_DEC

// ==================== 漂移：沿线平移时同步改变车头朝向 ====================
// drift_on=1且初始距离大于15mm时使用；这些宏独立填写，不引用GOTO参数。
// RPM与mm/s的换算仍由轮周长完成；驱动器档位仍为0，直接执行软件规划。
#define DRIFT_KPXY      0.65f // 漂移横向位置P，RPM/mm
#define DRIFT_KPW       6.0f  // 漂移角度P：跟随本拍参考角度
#define DRIFT_KDW       0.30f // 漂移转速反馈D：乘以期望转速-实测转速，保持固定增益
#define DRIFT_VMAX      310   // 漂移平移速度上限RPM；转向期间还受参考转速预算限制
#define DRIFT_ACC       380   // 漂移软件加速度RPM/s
#define DRIFT_DEC       300   // 漂移梯形减速度RPM/s，必须大于0
#define DRIFT_WMAX      5.0f  // 漂移旋转命令上限rad/s
#define DRIFT_END_V     30    // 漂移到终点线前的沿线末速RPM
#define DRIFT_STOP_MM   2.0f  // 漂移沿行驶方向的急停距离mm，允许横向残差
#define DRIFT_LAG_S     0.08f // 漂移刹车距离的响应时间预留s

//不用管
// 提前起转和提前完成参考转向；短段按参考转速预算降低平移速度。
#define DRIFT_LEAD_MM      120.0f // 比请求的转向距离额外提前起转mm，最多覆盖全段
#define DRIFT_FINISH_MM    60.0f  // 参考角度提前完成的距离mm
#define DRIFT_FINISH_RATIO 0.25f  // 短段收尾预留最多占全程的比例
#define DRIFT_REF_RATE     4.0f   // 参考转速预算rad/s，给P/D纠偏留输出余量

// 到线先急停；容差内保持停车，超出容差才补角，连续10拍确认角度和转速。
#define DRIFT_END_DEG      3.0f   // 到线后的角度容差，度
#define DRIFT_END_RATE     0.10f  // 到线后稳定转速阈值rad/s，约5.7度/s
#define DRIFT_END_WMAX     1.5f   // 到线补角的旋转命令上限rad/s
#define DRIFT_END_MS       1200U  // 到线最多等待/补角的时间ms

// ==================== 故障检查和回位转向斜坡 ====================
#define GOTO_TIMEOUT_MS    15000U // 单段最长运行时间ms
#define GOTO_WACC           1.5f  // 仅回位函数使用：转向加速度rad/s²
#define GOTO_WDEC           2.0f  // 仅回位函数使用：收转/反向减速度rad/s²

//-------------------------------------------------------------------------------------------------------------------
//  @brief              根据本拍时间限制转速向目标值变化
//  @return            本拍转速指令
//  @param             speed 当前转速
//  @param             target 目标转速
//  @param             dt 控制周期（s）
//  @Sample usage:     turn_speed_step(speed, target, dt);
//------------------------------------------------------------------------------------------------------------------
static float turn_speed_step(float speed, float target, float dt)
{
    if (dt > 0.02f)
    {
        dt = 0.02f;  // 一拍最多按20ms计算，避免阻塞后跳变
    }
    float accel = GOTO_WACC;
    if (speed * target < 0.0f || fabsf(target) < fabsf(speed))
    {
        accel = GOTO_WDEC;
    }
    float step = accel * dt;
    if (speed * target < 0.0f && step >= fabsf(speed))
    {
        return 0.0f;
    }
    float change = target - speed;
    if (change > step)
    {
        change = step;
    }
    if (change < -step)
    {
        change = -step;
    }
    return speed + change;
}

/* The wheel centre follows a fixed map line. u is the signed direction
   of travel (possibly reverse), n=(-uy,ux). Only the along-line profile
   decides completion. PI and yaw feedback do not insert extra waypoints. */
typedef struct {float lateral,bias,yaw,rate,sent_x,sent_y;} TrackControl;
volatile float v7_cross_mm,v7_yaw_deg,v7_correction_mm_s,v7_correction_rad_s;
static float bound_sym(float v,float limit)
{
    return fmaxf(-limit,fminf(limit,v));
}
#include "v7_feedback.inc"
static float soft_zero(float v,float d)
{
    return v-bound_sym(v,d);
}
static void track_output(TrackControl *r,float ux,float uy,float cross,float v,
                         float target,float heading,float gyro,float dt,
                         float speed_limit,float wheel_limit,uint8_t acc,float rem)
{
    dt=fminf(.020f,fmaxf(.001f,dt));
    if (v7_drive_axis!=V7_LAUNCH) {
        /* The cross product already carries the sign of travel, including
           reverse. Steer differentially without commanding the rollers. */
        float yaw=remainderf(target-heading,2.f*pi);
        float preview=fminf(rem,75.f+.20f*v);
        float dir=ux+uy;
        float along=(v7_drive_axis==1?ops_x:ops_y)+dir*preview;
        float line=v7_lane_reference(v7_track_offset,along);
        cross+=(ux-uy)*(line-v7_track_offset);
        float aim=bound_sym(atan2f(soft_zero(cross,.4f),38.f+.23f*v),.16f);
        aim*=fminf(1.f,rem/115.f);
        /* Anticipate the yaw swept while ramping the turn rate back to zero. */
        float coast=r->rate*fabsf(r->rate)/6.f;
        float demand=11.f*soft_zero(yaw+aim-coast,.0013f)-V7_YAW_KD*gyro;
        float turn=bound_sym(demand,fminf(V7_YAW_MAX,.8f*v/wheel_base));
        r->rate+=bound_sym(turn-r->rate,3.f*dt);
        float f=copysignf(fminf(v,speed_limit),ux*cosf(target)+uy*sinf(target));
        float peak=fabsf(f)+wheel_base*fabsf(r->rate);
        float scale=fminf(1.f,wheel_limit/fmaxf(1.f,peak));
        v7_cross_mm=cross;v7_yaw_deg=yaw*57.2957795f;
        v7_correction_mm_s=0.f;v7_correction_rad_s=r->rate*scale;
        car_vel_out(f*scale,0.f,r->rate*scale,0,acc);
        return;
    }
    /* Keep the wrapped OPS heading, not the sign of the wheel speed,
       as the reference for forward and reverse driving alike. */
    float yaw=remainderf(target-heading,2.f*pi);
    r->yaw+=dt/(.028f+dt)*remainderf(yaw-r->yaw,2.f*pi);
    float e=soft_zero(cross,.8f);
    float angle=soft_zero(r->yaw,.0026f);
    if (fabsf(e)<25.f && v>80.f)
        r->bias=bound_sym(r->bias+V7_TRACK_KI*e*dt,32.f);
    float limit=fminf(V7_TRACK_MAX,.22f*v);
    float lateral=bound_sym(V7_TRACK_KP*e+r->bias,limit);
    r->lateral+=bound_sym(lateral-r->lateral,800.f*dt);
    r->lateral=bound_sym(r->lateral,limit);
    float turn=bound_sym(V7_YAW_KP*angle-V7_YAW_KD*soft_zero(gyro,.008f),
                         fminf(V7_YAW_MAX,v*.8f/wheel_base));
    r->rate+=bound_sym(turn-r->rate,3.f*dt);
    /* Gradually reserve traction for correction rather than braking
       to re-aim. Do not use integral action in the yaw loop. */
    float severity=fmaxf(fabsf(e)/18.f,fabsf(angle)/.06f);
    float along=v/fminf(2.5f,fmaxf(1.f,severity));
    float vx=along*ux-r->lateral*uy,vy=along*uy+r->lateral*ux;
    float a=target-r->yaw,c=cosf(a),s=sinf(a);
    float f=c*vx+s*vy,l=-s*vx+c*vy;
    float peak=fabsf(f)+fabsf(l)+wheel_base*fabsf(r->rate);
    float scale=fminf(1.f,fminf(wheel_limit/fmaxf(1.f,peak),
                               speed_limit/fmaxf(1.f,hypotf(f,l))));
    v7_cross_mm=cross;v7_yaw_deg=yaw*57.2957795f;
    v7_correction_mm_s=r->lateral*scale;v7_correction_rad_s=r->rate*scale;
    r->sent_x=vx*scale;
    r->sent_y=vy*scale;
    car_vel_out(f*scale,l*scale,r->rate*scale,0,acc);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              使用测量轮定位导航，按参数执行转向和抓取预备
//                      zhuan_r 为转向作用距离，identify_mm 为预备姿态距离，两者均可用 0 关闭对应行为。
//  @return            1=到达，0=导航失败
//  @param             tx 目标场地 X 坐标（mm）
//  @param             ty 目标场地 Y 坐标（mm）
//  @param             thdeg 目标场地朝向（°）
//  @param             zhuan_r 转向作用距离（mm）
//  @param             drift_on 是否启用漂移转向
//  @param             identify_mm 到点前触发抓取预备的距离（mm）
//  @Sample usage:     goto_xy_ops(tx, ty, thdeg, zhuan_r, drift_on, identify_mm);
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_xy_ops(float tx, float ty, float thdeg, float zhuan_r, uint8_t drift_on, float identify_mm)
{
    // 最后一个参数兼顾姿态类型和距离：400是普通识别，4000是动态抓取，均提前400mm。
    uint8_t raw_pose = isfinite(identify_mm) && identify_mm > 1000.0f;
    if (raw_pose)
    {
        identify_mm /= 10.0f;
    }

    // ==================== 0. 启动前检查陀螺仪 ====================
    // yaw_rel()负责刷新角度、角速度缓存和OPS航向，共用5ms读取限频。
    // yaw_rate_cached()只检查/取出缓存，不再次访问I2C。
    // start_rate只用于确认角速度有效，本段启动检查不使用它计算运动输出。
    float start_rate;
    v613_nav_reason = NAV_OK;
    yaw_rel();
    if (yaw_ready == 0 || yaw_rate_cached(&start_rate) == 0)
    {
        v613_nav_reason = NAV_GYRO;
        Motor_Stop();

        return 0;
    }
    // ==================== 1. 本段参数和状态 ====================
    // 速度宏以RPM填写；OPS距离是mm，规划时统一换回mm/s，避免刹车距离单位混用。
    const float mm_rpm = wheel_perim / 60.0f; // 1RPM对应的轮缘速度mm/s
    float v = 0.0f;                      // 沿线规划/输出速度mm/s，从0起步；不是编码器实测速度
    uint8_t slow = 0;                    // 已进入减速；普通导航速度仍每拍按剩余距离重算
    uint8_t dao = 0;                    // 连续到位计数：小段20拍，漂移到线后10拍
    uint8_t at_line = 0;                // 漂移到线后锁住平移；即使坐标回到线前也不再走
    uint8_t stop_w = 0;                 // 漂移补角阶段：1=已经急停并保持，0=正在发补角指令
    uint32_t line_time = 0;             // 到线后的起始时刻ms，用于限制补角时间
    float best_rem = 0.f;

    // 先保存起点和出发朝向；本段的沿线方向固定，不因每拍横向偏差而重新选线。
    if (thdeg > 360.0f)
    {
        thdeg = head0 + yaw_rel(); // 保持当前实际朝向，不是设置为360度
    }
    float qi_tou = head0 + yaw_rel();    // 漂移进入转向距离前锁出发朝向
    /* A pose refresh between issuing and starting a leg can change
       the idle axis. Keep that axis at the latest sample, within 3 mm.
       Larger jumps and mixed-axis commands are rejected before motion. */
    const int launch=v61_transit && v7_drive_axis==V7_LAUNCH;
    const int card=(v61_transit && isfinite(thdeg))?((int)lroundf(remainderf(thdeg,360.f)/90.f)+4)%4:0;
    TrackControl control={0};
    VelocityLoop speed_loop={ops_x,ops_y,0,0,0,HAL_GetTick()};
    if (launch && (v7_escaping || drift_on ||
        !v7_launch_clear(card,ops_x,ops_y,tx,ty))) {
        v7_leg_detail=2;
        v613_nav_reason=NAV_INVALID;
        Motor_Stop();
        return 0;
    }
    if (v61_transit && !launch && !v7_escaping && v7_drive_axis) {
        if (v7_drive_axis==2 && fabsf(tx-ops_x)<=3.f) tx=ops_x;
        if (v7_drive_axis==1 && fabsf(ty-ops_y)<=3.f) ty=ops_y;
        if (v7_drive_axis!=1U+(unsigned)(card&1) || (v7_drive_axis==2 ? tx!=ops_x : ty!=ops_y)) {
            v7_leg_detail=5;
            v613_nav_reason=NAV_INVALID;
            Motor_Stop();
            return 0;
        }
    }
    if (launch) {
        v7_trace_begin(ops_x,ops_y,tx,ty,card);
    }
    float ux = tx - ops_x, uy = ty - ops_y;
    const int leaving_bay=launch && tx==V7_SCAN_X;
    float left_x=-ux,left_y=-uy;
    if (v61_transit && (drift_on || (!launch && !v7_escaping && ((card&1)?ux!=0.f:uy!=0.f)))) {
        v7_leg_detail=5;
        v613_nav_reason=NAV_INVALID;
        Motor_Stop();
        return 0;
    }
    float len = sqrtf(ux * ux + uy * uy);
    const int endpoint=v61_transit && !drift_on && !v7_escaping &&
                       (v7_drive_axis==1 || v7_drive_axis==2 || launch);
    if (endpoint) reset_wheels();
    uint8_t move = len > 15.0f || (endpoint && len>0.f);         // 小段对位/原地转向不套用终点线，避免提前退出
    uint8_t drift = move && drift_on;
    // 根据实际模式选一组参数；小段和原地转向继续使用GOTO组。
    // kp、a、b、vmax、end转换为mm制供计算。
    const float kp = (drift ? DRIFT_KPXY : GOTO_KPXY) * mm_rpm;
    const float kw = drift ? DRIFT_KPW : GOTO_KPW;
    const float kd = drift ? DRIFT_KDW : GOTO_KDW;
    float vmax = (drift ? DRIFT_VMAX : GOTO_VMAX) * mm_rpm;
    if (v61_transit) vmax=fminf(vmax,V7_TRANSIT_RPM*mm_rpm);
    if (v6_slow_route) vmax=fminf(vmax,V7_SLOW_RPM*mm_rpm);
    if (v61_transit && v7_escaping) vmax=fminf(vmax,140.f);
    const float cruise=vmax;
    if (launch) vmax=fminf(cruise,V7_LAUNCH_SPEED);
    const float wmax = v6_slow_route ? 2.0f : (drift ? DRIFT_WMAX : GOTO_WMAX);
    const int fast=endpoint && !launch && !v6_slow_route;
    const float a = (drift ? DRIFT_ACC : fast ? GOTO_ACC : V7_LOCAL_RAMP) * mm_rpm;
    const float b = (drift ? DRIFT_DEC : fast ? GOTO_DEC : V7_LOCAL_RAMP) * mm_rpm;
    float end = (drift ? DRIFT_END_V : GOTO_END_V) * mm_rpm;
    if (v61_transit && (v7_escaping || launch)) end=fminf(end,35.f);
    const float stop_mm = drift ? DRIFT_STOP_MM : GOTO_STOP_MM;
    const float lag = drift ? DRIFT_LAG_S : GOTO_LAG_S;

    // motor_acc是驱动器自身的斜坡档位，与软件a/b的物理单位和数值不同。
    // 普通长段、小段和原地转向统一使用Base_motor.h中的drive_acc。
    // 漂移用0直接执行已规划好的速度，避免再叠加驱动器斜坡。
    const uint8_t motor_acc = drift ? 0U : drive_acc;
    float turn_distance = zhuan_r;
    if (drift && (isfinite(turn_distance) == 0 || turn_distance <= stop_mm || turn_distance > len))
    {
        turn_distance = len;             // 开启漂移但距离为0、太短或超过全程时，改为全段转向
    }
    float turn_angle = ang_norm(thdeg - qi_tou); // 总转角，度；左转正，选择最短方向
    float turn_finish = stop_mm;
    float turn_vmax = vmax;             // 转向段沿线速度预算mm/s；直线仍可使用vmax
    uint8_t turn_slow = 0;              // 起转前减速只触发一次，转完后释放预算上限
    if (drift)
    {
        turn_distance = fminf(len, turn_distance + DRIFT_LEAD_MM);
        // 最多拿转向行程的1/3预留收尾，避免参考转向被挤在很短一段里。
        turn_finish = fminf(fminf(DRIFT_FINISH_MM, len * DRIFT_FINISH_RATIO),
                           turn_distance / 3.0f);
    }
    float turn_span = turn_distance - turn_finish;
    if (drift && fabsf(turn_angle) > DRIFT_END_DEG)
    {
        // smoothstep最大斜率为1.5：参考转速峰值=1.5×总转角rad×沿线速度/转向行程。
        // 用现有REF_RATE留出角差纠偏余量；这里只规划预算，不直接跳变当前速度v。
        float rate = fminf(DRIFT_REF_RATE, wmax);
        turn_vmax = fminf(vmax, rate * turn_span / (1.5f * fabsf(turn_angle) * pi / 180.0f));
        end = fminf(end, turn_vmax);    // 极短转向段不能在收尾时突然加回原末速
    }
    uint8_t turn_limited = drift && turn_vmax < vmax;
    // ux、uy由起点到终点的位移变成单位方向向量（无单位），长度为1。
    // 沿线方向=(ux,uy)，它左侧的横向方向=(-uy,ux)，终点线与沿线方向垂直。
    if (move)
    {
        ux /= len;
        uy /= len;
    }
    else
    {
        ux = 0.0f;
        uy = 0.0f;
    }
    uint32_t t0 = HAL_GetTick();
    uint32_t t_last = t0;
    uint8_t failed = 0;
    uint32_t last_progress=t0;
    best_rem=len;
    const uint32_t initial_epoch=ops_discontinuities();

    /* MapTask supplies a signed approach distance only for a real elbow.
       Select the tangent in the final part of the corner cell, never at
       the beginning of a merged multi-cell straight. */
    float cut=0.f;
    int consider=endpoint && !launch && fabsf(zhuan_r)==V7_BEND_MM;
    float sign_radius=copysignf(V7_BEND_MM,ux*cosf(thdeg*pi/180.f)+uy*sinf(thdeg*pi/180.f));
    int side=zhuan_r>0.f?1:-1;

    // ==================== 2. 每拍梯形速度、横向P和角度PD ====================
    while (1)
    {
        uint32_t now = HAL_GetTick();
        uint32_t dt = now - t_last; // 实际循环间隔ms，包含读传感器、发指令和末尾延时
        t_last = now;
        // head是场地车头角度（度），由起始朝向head0加陀螺仪相对角度得到。
        // yaw_rel()同时更新OPS使用的航向；随后读坐标和gyro，避免用旧方向做变换。
        float head = head0 + yaw_rel();
        float gyro; // 车头实测Z轴角速度rad/s，已去零偏；filter_ms=0时不叠加软件滤波，左转为正
        if (yaw_rate_cached(&gyro) == 0)
        {
            v613_nav_reason = NAV_GYRO;
            failed = 1;
            break;
        }
        if (now - t0 >= (v61_transit?10000U:GOTO_TIMEOUT_MS))
        {
            v613_nav_reason = NAV_TIMEOUT;
            failed = 1;
            break;
        }
#if V7_LIVE_RADAR
        if (endpoint && move && v>0.f && ops_pose_fresh())
            head+=fuse_live_posts(&speed_loop,now,t0);
#endif
        float dx = tx - ops_x; // 场地X方向剩余误差mm
        float dy = ty - ops_y; // 场地Y方向剩余误差mm
        float h = ops_jiao;    // OPS当前场地航向rad，供sin/cos把场地分量转成车体分量
        float dist = sqrtf(dx * dx + dy * dy); // 到目标点的直线距离mm，供小段到位和识别姿态触发使用
        // rem是误差沿固定行驶方向的投影（mm）；在线前为正，越线后为负。
        // 长段只用rem判到线：即使还剩横向误差，也不会为追到坐标点继续往前走。
        float rem = dx * ux + dy * uy;

        /* Long segments must make measured progress even when the IMU is healthy. */
        if (initial_epoch != ops_discontinuities()) v613_nav_reason = NAV_GAP;
        else if (!isfinite(rem) || !isfinite(dist) || !isfinite(h) ||
                 !isfinite(head) || !isfinite(gyro)) v613_nav_reason = NAV_INVALID;
        else if (!ops_pose_fresh()) v613_nav_reason = NAV_STALE;
        if (v613_nav_reason != NAV_OK) { failed=1U; break; }
        if (v61_transit && !drift) {
            /* Use the signed world segment (including reverse), so yaw
               correction cannot project an adjacent aisle into this one. */
            if (move && !at_line) v7_lidar_front(ux,uy,rem,now);
            int changed=v7_changed();
            int safe=!changed;
            if (safe && v7_point_mode && endpoint) {
                /* Continue the speed loop through normal tracking errors.
                   Only a new hazard or invalid pose interrupts this leg. */
                safe=v7_transit_point_ok(ops_x,ops_y,h) && (!launch || v7_zone(ops_x,ops_y)==4);
            } else if (safe) {
                float heading_error=remainderf(h*57.2957795f-(v7_escaping?thdeg:90.f*card),360.f);
                safe=fabsf(heading_error)<=1.5f &&
                     (v7_escaping ? v7_escape_clear(ops_x,ops_y,tx,ty,card,heading_error)
                                  : v7_lane_clear(ops_x,ops_y,tx,ty,card,heading_error));
                if (!safe && fabsf(heading_error)>1.5f) v7_leg_detail=1U;
            }
            if (!safe) {
                if (!v7_leg_detail) v7_leg_detail=changed?0U:2U;
                v613_nav_reason=NAV_INVALID; failed=1U; break;
            }
        }
        if (leaving_bay) {
            /* 仅开局朝 -X、-Y 斜退。任一轴到线就结束斜移，不能用另一轴
               的欠量继续横移。按上一拍限幅后的指令和实际拍长限制累计行程，
               只用于提前减速和收尾，不回写 OPS，下一段仍按实测位置直行。 */
            left_x-=fabsf(control.sent_x)*(.001f*dt);
            left_y-=fabsf(control.sent_y)*(.001f*dt);
            if (ux<0.f && uy<0.f) {
                rem=fminf(rem,fminf(-dx,left_x)/(-ux));
                rem=fminf(rem,fminf(-dy,left_y)/(-uy));
            } else rem=0.f;
        }
        /* A scan can finish between control ticks. Re-evaluate throughout
           the approach window. Never start cutting late or after a veto. */
        if (cut) {
            if (!v7_lidar_corner_clear(sign_radius,side,now)) cut=0.f;
        } else if (consider && rem<=110.f && rem>60.f &&
                   v7_zone(ops_x,ops_y)==v7_zone(tx,ty) &&
                   v7_lidar_corner_clear(sign_radius,side,now)) {
            consider=0;
            cut=V7_BEND_MM;
        }
        rem-=cut;
        if (move && !at_line && rem>stop_mm) {
            if (rem < best_rem-3.f) { best_rem=rem; last_progress=now; }
            else if (now-last_progress>=650U) { v613_nav_reason=NAV_NO_PROGRESS; failed=1U; break; }
        }

        /* 机械臂/识别姿态联动的预摆逻辑随 start_area/tower_task 模块一并移除。
           跑图阶段 identify_mm 恒为 0，本分支不会被触发，保留空判断以维持原结构。 */

        // 普通导航仍到线就停；漂移到线先停平移，实际角度稳定后才完成本段。
        if (move && at_line == 0 && rem <= stop_mm)
        {
            if (drift == 0)
            {
                break; // 普通长段不等车头角度达标，退出循环后立即Motor_Stop()
            }
            Motor_Stop();              // 先急停，不能带着末速等待角度
            at_line = 1;
            stop_w = 1;                // 刚发过急停，角度合格时直接保持，不重复发停指令
            line_time = HAL_GetTick();
            v = 0.0f;       // 清掉旧平移指令，不触发位置卡死判断
            dao = 0;

            base_pose_delay(5);               // 下一拍重新读取陀螺仪，再开始角度确认/补角
            continue;
        }
        if (at_line && HAL_GetTick() - line_time >= DRIFT_END_MS)
        {
            failed = 1;
            break;
        } // 补角超时按故障返回

        // ---------- 2.1 沿线速度规划，横向独立纠偏 ----------
        float mu = thdeg;              // 本拍目标车头角度（度）；普通导航一直使用最终目标角度
        // XY统一按实际车头变换，车头偏转时横向指令也补偿；mu只用于角度环。
        // 场地位置误差转到当前车体系：ex正=目标在车前，ey正=目标在车左。
        float ex = dx * cosf(h) + dy * sinf(h); // 前后误差mm
        float ey = -dx * sinf(h) + dy * cosf(h); // 左右误差mm
        // 小段直接用XY位置P；长段会在下面用“沿线梯形速度+横向P”覆盖这两个输出。
        float vx = kp * ex; // 车体前向速度mm/s，正前进、负倒退
        float vy = kp * ey; // 车体左向速度mm/s，正左移、负右移
        float s = 0.0f;                // 本拍预计的减速距离mm，用于减速判断
        if (move && at_line == 0)
        {
            float t = (float)dt * 0.001f; // 使用实际拍长，传感器和串口耗时计入下一拍
            if (t > 0.02f)
            {
                t = 0.02f;    // 长时间阻塞后不让速度突然跳变
            }

            if (drift == 0)
            {
                // 普通导航按剩余距离重算目标速度。
                // v、end为mm/s；b、bf为mm/s²；r、f为mm。末段两条曲线按能量相加，边界连续。
                float f = fmaxf(0.0f, (float)GOTO_FINAL_MM);
                float bf = fminf(b, (float)GOTO_FINAL_DEC * mm_rpm);
                if (bf <= 0.0f)
                {
                    bf = b; // 末段参数为0时沿用正常减速度
                }
                float wait = fmaxf(0.0f, lag) + t;
                float r = fmaxf(0.0f, rem - stop_mm - v * wait);
                float goal = sqrtf(end * end + 2.0f *
                    (bf * fminf(r, f) + b * fmaxf(0.0f, r - f)));
                if (goal > vmax)
                {
                    goal = vmax;
                }

                if (slow == 0 && goal < v)
                {
                    slow = 1;
                }

                // 起步按a*t增速；降速每拍最多b*t，a/b仍用原来的GOTO_ACC/GOTO_DEC。
                // goal保留距离反馈和末段柔和曲线；它只是目标速度，不是实测速度。
                // OPS坐标一次变化较大时，不直接跳到更低的goal，避免沿线指令突然降速。
                // 开始刹车后只保持或降速；这只限制沿线v，角度PD仍直接纠偏。
                if (slow == 0 && goal > v)
                {
                    v = fminf(goal, v + a * t);
                }
                else
                {
                    float low = fmaxf(0.0f, v - b * t); // 本拍允许降到的最低沿线速度mm/s
                    v = fmaxf(low, fminf(v, goal));
                }
            }
            else
            {
                // 先准备转向：按下一拍速度估算降到预算所需的距离，再加原响应预留。
                // turn_slow与终点slow分开：降到转弯巡航速度不等于一路刹到末速。
                float next = fminf(vmax, v + a * t);
                if (turn_limited && turn_slow == 0 && rem > turn_finish && next >= turn_vmax)
                {
                    float need = fmaxf(0.0f, (next * next - turn_vmax * turn_vmax) / (2.0f * b));
                    need += next * (lag + t);
                    if (rem <= turn_distance + need)
                    {
                        turn_slow = 1;
                    }
                }
                // 转向前及转向中使用预算，参考转完后恢复原上限；终点slow仍具有优先权。
                float top = (turn_slow && rem > turn_finish) ? turn_vmax : vmax;

                // 梯形匀减速：从当前速度v降到末速end所需距离为(v²-end²)/(2*b)。
                // 另加响应时间和下一拍行程预留；到线仍按GOTO_STOP_MM直接急停。
                if (v > end)
                {
                    s = (v * v - end * end) / (2.0f * b);
                }
                s += v * (lag + t);
                if (slow == 0 && rem <= s + stop_mm)
                {
                    slow = 1;
                }

                // 加速→恒速→匀减速→末速；开始刹车后不再加回最高速度。
                if (slow == 0)
                {
                    if (v > top)
                    {
                        v = fmaxf(top, v - b * t); // 提前匀减速到转向预算，不硬切轮速
                    }
                    else
                    {
                        v = fminf(top, v + a * t); // 起步/转向巡航/转完恢复速度都受a约束
                    }
                }
                else if (v > end)
                {
                    v -= b * t; // 每拍按固定减速度×实际秒数降速
                    if (v < end)
                    {
                        v = end; // 降到末速后保持，直到终点线急停
                    }
                }
                else
                {
                    // 短段或车体分量限幅后，平缓恢复到末速，不突然跳变。
                    v += a * t;
                    if (v > end)
                    {
                        v = end;
                    }
                }
            }

            if (endpoint) {
                float cross=ux*dy-uy*dx;
                if (v7_drive_axis==1) cross=ux*(v7_track_offset-ops_y);
                if (v7_drive_axis==2) cross=-uy*(v7_track_offset-ops_x);
                float speed=speed_control(&speed_loop,v,ux,uy,rem,now);
                track_output(&control,ux,uy,cross,speed,thdeg*.01745329252f,h,gyro,
                             t,vmax,cruise,motor_acc,rem);
                wheel_service();
                continue;
            }

            // -dx*uy+dy*ux：剩余误差在“固定行驶方向左侧”的投影mm。
            // c是该方向的纠偏速度mm/s：正值表示目标在线的左侧，需要向左纠偏。
            // 长段kp仅决定横向纠偏，沿线速度由v、a、b、vmax、end决定，不用距离乘kp减速。
            float cross = -dx * uy + dy * ux;
            /* Transit joins are explicit orthogonal legs. Never mix in a
               perpendicular velocity during a straight translation. */
            float c = v61_transit ? 0.f : kp * cross;
            float mx = v * ux - c * uy;         // 合成场地系速度
            float my = v * uy + c * ux;
            vx = mx * cosf(h) + my * sinf(h);   // 再转到车体系，补偿实际偏头
            vy = -mx * sinf(h) + my * cosf(h);
        }

        // ---------- 2.2 漂移按剩余距离改变目标朝向；普通导航直接用thdeg ----------
        // 漂移仍按行程同步，转角用3p²-2p³：起点、终点斜率都为0。
        // 进入转向段时参考转速从0开始增加，避免旧曲线起点斜率为1造成突然起转。
        // 前馈使用对应斜率6p(1-p)；这只平滑转向，沿线平移仍采用上面的梯形速度。
        float progress = 0.0f; // 转向段进度0~1，不是整段行驶耗时的比例
        float turn_rate = 0.0f; // 曲线规划的前馈角速度rad/s；普通导航为0
        if (at_line)
        {
            vx = vy = 0.0f;             // 到线后只补角，横向P和平移规划都不再参与
        }
        else if (drift)
        {
            // 在终点前turn_finish处完成参考转向，余下行程保持终点朝向并收转。
            // 进入转向段前进度被夹到0，mu仍为出发朝向；结束时进度为1，mu为终点朝向。
            progress = (turn_distance - rem) / turn_span;
            if (progress < 0.0f)
            {
                progress = 0.0f;
            }
            if (progress > 1.0f)
            {
                progress = 1.0f;
            }
            float turn_part = progress * progress * (3.0f - 2.0f * progress);
            mu = qi_tou + turn_angle * turn_part;
            // 曲线斜率×沿线速度/转向距离，得到目标朝向随行程变化的角速度。
            // 仍用规划速度v近似行程变化率，不是编码器实测速度；两端参考转速为0。
            // 同速时新曲线中段斜率峰值为1.5，是否跟得上仍要看实测gyro和角差。
            if (rem <= turn_distance && progress < 1.0f)
            {
                turn_rate = turn_angle * pi / 180.0f * v / turn_span
                          * 6.0f * progress * (1.0f - progress);
            }
        }
        else // 普通导航保留原车体分量限幅；漂移沿线速度已由vmax限制。
        {
            if (vx >  vmax)
            {
                vx =  vmax;
            }
            if (vx < -vmax)
            {
                vx = -vmax;
            }
            if (vy >  vmax)
            {
                vy =  vmax;
            }
            if (vy < -vmax)
            {
                vy = -vmax;
            }
        }
        // ---------- 2.3 角度P和实测角速度反馈 ----------
        float werr = ang_norm(mu - head); // 本拍目标角-实际角，归一到[-180,180]度；正值要左转
        float angle = fabsf(werr);        // 到位、最大角差和KD调度始终使用原始误差

        // P直接使用目标角与实际角的差值，不再按末端距离减弱纠偏。
        float wp = kw * werr * pi / 180.0f; // 角差先从度转rad，P输出rad/s
        if (at_line)
        {
            // 漂移到线后的确认：连续10拍同时满足角度误差和实测转速阈值。
            // 有效缓存可能在相邻循环复用，因此这里计的是循环拍数，不保证10份不同传感器帧。
            // 任一条件不满足就清零，避免车头快速经过目标角度时直接宣告完成。
            if (angle <= DRIFT_END_DEG && fabsf(gyro) <= DRIFT_END_RATE)
            {
                dao++;
            }
            else
            {
                dao = 0;
            }
            if (dao >= 10)
            {
                break;
            }
        }
        float kd_use = kd;
        // 0~5°用完整KD；5~30°线性减弱；30°以上纯P，给大角度转向保留响应。
        // 沿用本来的角差调度，不额外按末端距离缩小KD。
        if (drift == 0)
        {
            if (angle > 5.0f)
            {
                kd_use *= (30.0f - angle) / 25.0f;
            }
            if (kd_use < 0.0f)
            {
                kd_use = 0.0f;
            }
        }
        // 普通导航turn_rate=0：wd=-kd_use*gyro，左转越快，D越要求向右抑制，反之亦然。
        // 漂移用“期望转速-实测转速”：转慢了补转，转快了抑制，不把正常转向一律刹住。
        // 这里使用传感器实测角速度，不是相邻两拍角度误差的差分。
        float wd = kd_use * (turn_rate - gyro);
        float wr = turn_rate + wp + wd; // 前馈转速+角度P纠偏+转速反馈，最终仍以rad/s混控

        // 漂移到线且角度已在容差内：保持急停，让剩余转动自然稳定。
        // 即使角速度暂未达标，也不再用小幅PD指令反复正反转；上面的连续10拍仍须通过。
        // 若等待时车头再次超出角度容差，下一拍自动恢复原PD补角。
        if (at_line && angle <= DRIFT_END_DEG)
        {
            wr = 0.0f;
        }

        // ---------- 2.4 原角速度限幅 ----------
        // 普通导航PD直接送混控，只限制总角速度；漂移到线补角沿用较小上限。
        // 不再叠加基础轮速一半的差速限制、末端滤波或纠偏变化斜坡。
        float turn_limit = at_line ? fminf(wmax, DRIFT_END_WMAX) : wmax;
        if (wr >  turn_limit)
        {
            wr =  turn_limit;
        }
        if (wr < -turn_limit)
        {
            wr = -turn_limit;
        }

        // ---------- 2.5 输出混控并保存本拍指令 ----------
        if (move && drift == 0)
        {
            // 将限幅后的车体vx/vy投影回固定沿线方向，更新下拍规划速度v。
            // 这样分量限幅后不会还按未限幅的旧速度估算刹车距离。
            // 这是本函数发出的命令投影，不代表驱动器或轮子已经达到该速度。
            v = vx * (ux * cosf(h) + uy * sinf(h))
              + vy * (-ux * sinf(h) + uy * cosf(h));
            if (v < 0.0f)
            {
                v = 0.0f;
            }
            if (v > vmax)
            {
                v = vmax;
            }
        }
        // car_vel_out按车体前向、左向、旋转三个分量混成FL/FR/RL/RR轮速后发送。
        // move == 0 时启用通用四轮软件斜坡：长段为0，避免与沿线梯形规划叠加；小段为1。
        // motor_acc另传给驱动器。
        if (at_line && angle <= DRIFT_END_DEG)
        {
            // 从补角切回等待时发一次原急停；已经停住就不再发送轮速指令。
            if (stop_w == 0)
            {
                Motor_Stop();
                stop_w = 1;
            }
        }
        else
        {
            /* Short joins and checked escape moves use only forward/reverse. */
            if (v61_transit) {vy=0.f;wr=0.f;}
            car_vel_out(vx, vy, wr, move == 0, motor_acc);
            stop_w = 0;
        }


        // ---------- 2.6 小段/原地转向到位判断 ----------
        // 转场小段只控制平移，不能等待已禁用的角度环。工位对中保留原条件。
        // 此条件没有检查角速度阈值，只有漂移到线后的确认才同时检查实测转速。
        if (move == 0)
        {
            if (dist < 10.0f && (v61_transit || fabsf(werr) < 3.0f))
            {
                dao++;
            }
            else
            {
                dao = 0;
            }
            if (dao >= 20)
            {
                break;
            }
        }
        // 仅延时5ms，不等于整个控制周期固定为5ms；I2C和串口耗时也计入dt。
        base_pose_delay(5);
    }

    // 停车后短暂等待，记录实际朝向。
    Motor_Stop();                       // 发出急停

    if (failed)
    {
        return 0;
    }
    get_yaw_rel(); // 停止后刷新实际角度和OPS；不会把实测坐标强行改成目标坐标

    /* After a normal straight, finish the stop as soon as both measured
       position and yaw are quiet. Keep the full observation on slow,
       docking and recovery moves. Do not delay map changes. */
    if (fast)
    {
        const uint32_t stopped = HAL_GetTick();
        uint32_t quiet = stopped;
        float x0 = ops_x, y0 = ops_y, h0 = ops_jiao;
        while (HAL_GetTick() - stopped < 200U)
        {
            float gyro;
            base_pose_delay(10U);
            if (v7_changed()) v613_nav_reason=NAV_INVALID;
            else if (ops_discontinuities()!=initial_epoch) v613_nav_reason=NAV_GAP;
            else if (!ops_pose_fresh() || !isfinite(ops_x) || !isfinite(ops_y)) v613_nav_reason=NAV_STALE;
            else if (!yaw_rate_cached(&gyro) || !isfinite(gyro) || !isfinite(ops_jiao)) v613_nav_reason=NAV_GYRO;
            if (v613_nav_reason!=NAV_OK) return 0U;
            const uint32_t now = HAL_GetTick();
            if (hypotf(ops_x-x0,ops_y-y0) > .5f || fabsf(gyro) > .04f ||
                fabsf(remainderf(ops_jiao-h0,6.283185307f)) > .00175f)
            {
                x0=ops_x; y0=ops_y; h0=ops_jiao;
                quiet=now;
            }
            else if (now-quiet >= V7_SETTLE_MS) break;
        }
    }
    else base_pose_delay(drift ? 50U : 200U);
    get_yaw_rel();

    // 只更新外部记账朝向head_deg到[0,360)；OPS坐标仍保留传感器的实际结果。
    head_deg = head0 + yaw_rel();
    if (head_deg >= 360.0f)
    {
        head_deg -= 360.0f;
    }
    if (head_deg <    0.0f)
    {
        head_deg += 360.0f;
    }
    return 1;
}

// 动态抓取回位由定位轮询推进。
#define BACK_MOVING     1U
#define BACK_SETTLING   2U
#define BACK_DONE       3U
#define BACK_FAILED     4U
#define BACK_POLL_MS    5U
#define BACK_WMAX       0.65f
#define BACK_YAW_TOL    2.0f
#define BACK_RATE_TOL   0.08f
#define BACK_XY_TOL     12.0f
#define BACK_SETTLED_YAW_TOL 2.5f
#define BACK_SETTLED_XY_TOL  15.0f
#define BACK_SETTLE_MS  250U
#define BACK_TIMEOUT_MS 22000U

typedef struct
{
    uint8_t state, move, slow, dao;
    float tx, ty, thdeg, ux, uy, v, wr_cmd;
    uint32_t t0, t_last, settle_ms, poll_ms, arrive_since;
} back_move_t;

static back_move_t back_move;
static uint8_t back_poll_busy;
/* 1 start feedback, 2 motion feedback, 3 timeout,
   5 stopped feedback, 6 externally cancelled, 7 wheel enable send failed. */
volatile uint8_t base_dbg_back_reason;

//-------------------------------------------------------------------------------------------------------------------
//  @brief              取消正在执行的异步回位
//  @return            /
//  @param             /
//  @Sample usage:     back_motion_cancel();
//------------------------------------------------------------------------------------------------------------------
static void back_motion_cancel(void)
{
    if (back_move.state == BACK_MOVING || back_move.state == BACK_SETTLING)
    {
        back_move.state = BACK_FAILED;
        if (!base_dbg_back_reason) base_dbg_back_reason = 6U;
    }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              停车并结束当前异步回位
//  @return            /
//  @param             arrived 回位结果，1为到达
//  @Sample usage:     back_motion_finish(arrived);
//------------------------------------------------------------------------------------------------------------------
static void back_motion_finish(uint8_t arrived)
{
    /* Internal stop must not be interpreted as an external cancellation. */
    back_move.state = BACK_DONE;
    Motor_Stop();
    if (arrived)
    {
        back_move.state = BACK_SETTLING;
        get_yaw_rel();
        back_move.settle_ms = HAL_GetTick();
    }
    else
    {
        back_move.state = BACK_FAILED;
    }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按当前定位反馈推进一拍异步回位
//  @return            /
//  @param             /
//  @Sample usage:     back_motion_step();
//------------------------------------------------------------------------------------------------------------------
static void back_motion_step(void)
{
    // Keep the wheels stopped and verify actual heading and angular rate
    // before handing the chassis over to the raised tower.
    if (back_move.state == BACK_SETTLING)
    {
        float gyro;
        const float head = head0 + yaw_rel();
        const uint32_t now = HAL_GetTick();
        if (!yaw_rate_cached(&gyro))
        {
            base_dbg_back_reason = 5U;
            back_motion_finish(0);
            return;
        }
        if (now - back_move.t0 >= BACK_TIMEOUT_MS)
        {
            base_dbg_back_reason = 3U;
            back_motion_finish(0);
            return;
        }
        /* Hysteresis prevents wheel quantization and small settling drift
           from repeatedly re-entering the low-speed position loop. */
        if (fabsf(ang_norm(back_move.thdeg - head)) > BACK_SETTLED_YAW_TOL ||
            hypotf(back_move.tx - ops_x, back_move.ty - ops_y) > BACK_SETTLED_XY_TOL)
        {
            back_move.state = BACK_MOVING;
            back_move.move = 0U;
            back_move.wr_cmd = 0.0f;
            back_move.arrive_since = 0U;
            back_move.t_last = now;
            return;
        }
        if (fabsf(gyro) > BACK_RATE_TOL)
            back_move.settle_ms = now;
        if (now - back_move.settle_ms < BACK_SETTLE_MS) return;
        head_deg = head;
        if (head_deg >= 360.0f) head_deg -= 360.0f;
        if (head_deg < 0.0f) head_deg += 360.0f;
        base_dbg_back_reason = 0U;
        back_move.state = BACK_DONE;
        return;
    }
    const float mm_rpm = wheel_perim / 60.0f;
    const float kp = GOTO_KPXY * mm_rpm;
    const float kw = 3.0f;
    const float kd = 0.75f;
    const float vmax = V7_TRANSFER_BACK_RPM * mm_rpm;
    const float wmax = BACK_WMAX;
    const float accel = V7_TRANSFER_BACK_RPM_S * mm_rpm;
    const float end = 8.0f * mm_rpm;

    uint32_t now = HAL_GetTick();
    uint32_t dt = now - back_move.t_last;
    back_move.t_last = now;
    float head = head0 + yaw_rel(); // 先刷新航向和OPS，再读本拍坐标
    float gyro;
    if (yaw_rate_cached(&gyro) == 0)
    {
        base_dbg_back_reason = 2U;
        back_motion_finish(0);
        return;
    }
    if (HAL_GetTick() - back_move.t0 >= BACK_TIMEOUT_MS)
    {
        base_dbg_back_reason = 3U;
        back_motion_finish(0);
        return;
    }
    float dx = back_move.tx - ops_x;
    float dy = back_move.ty - ops_y;
    float h = ops_jiao;
    float dist = sqrtf(dx * dx + dy * dy);
    float rem = dx * back_move.ux + dy * back_move.uy;  // 沿固定行驶方向的剩余距离；横向误差不参与判停

    // Finish with closed-loop close-range positioning and heading correction.
    if (back_move.move && rem <= 18.0f)
        back_move.move = 0U;

    // ---------- 2.1 梯形沿线速度，横向独立纠偏 ----------
    float ex = dx * cosf(h) + dy * sinf(h);
    float ey = -dx * sinf(h) + dy * cosf(h);
    float vx = kp * ex;
    float vy = kp * ey;
    if (back_move.move)
    {
        float s = 0.0f; // 预估减速距离（mm）
        float t = (float)dt * 0.001f; // 使用实际拍长
        if (t > 0.02f)
        {
            t = 0.02f;    // 长时间阻塞后不让速度突然跳变
        }

        // 从当前速度降到末速的距离，加上驱动响应和一拍的行程预留。
        if (back_move.v > end)
        {
            s = (back_move.v * back_move.v - end * end) / (2.0f * accel);
        }
        s += back_move.v * (GOTO_LAG_S + t);
        if (rem <= s + GOTO_STOP_MM)
        {
            back_move.slow = 1;
        }

        // 加速→恒速→减速→末速；开始刹车后不再加回最高速度。
        if (back_move.slow == 0)
        {
            back_move.v += accel * t;
            if (back_move.v > vmax)
            {
                back_move.v = vmax;
            }
        }
        else if (back_move.v > end)
        {
            back_move.v -= accel * t;
            if (back_move.v < end)
            {
                back_move.v = end;
            }
        }
        else
        {
            // 短段或头优先限幅后，平缓恢复到末速，不突然跳变。
            back_move.v += accel * t;
            if (back_move.v > end)
            {
                back_move.v = end;
            }
        }

        float c = kp * (-dx * back_move.uy + dy * back_move.ux); // 横向P速度，正=行驶方向左侧
        float mx = back_move.v * back_move.ux - c * back_move.uy;         // 合成场地系速度
        float my = back_move.v * back_move.uy + c * back_move.ux;
        vx = mx * cosf(h) + my * sinf(h);   // 再转到车体系，补偿实际偏头
        vy = -mx * sinf(h) + my * cosf(h);
    }

    // ---------- 2.2 按角度误差调整KD，接近目标时抑制回摆 ----------
    float werr = ang_norm(back_move.thdeg - head);
    float wp = kw * werr * pi / 180.0f;
    float angle = fabsf(werr);
    float kd_use = kd;
    // 角差超过5°后逐渐减弱阻尼，30°以上只用P。
    if (angle > 5.0f)
    {
        kd_use *= (30.0f - angle) / 25.0f;
    }
    if (kd_use < 0.0f)
    {
        kd_use = 0.0f;
    }
    float wd = -kd_use * gyro;     // 实测左转为正，D反向阻尼；目标切换不产生差分突刺
    float wr = wp + wd;

    // 限制车体速度和转速。
    if (vx >  vmax)
    {
        vx =  vmax;
    }
    if (vx < -vmax)
    {
        vx = -vmax;
    }
    if (vy >  vmax)
    {
        vy =  vmax;
    }
    if (vy < -vmax)
    {
        vy = -vmax;
    }
    if (wr >  wmax)
    {
        wr =  wmax;
    }
    if (wr < -wmax)
    {
        wr = -wmax;
    }
    if (!back_move.move)
    {
        vx = fmaxf(-45.0f, fminf(45.0f, vx));
        vy = fmaxf(-45.0f, fminf(45.0f, vy));
        if (dist <= BACK_XY_TOL) vx = vy = 0.0f;
    }
    if (angle <= BACK_YAW_TOL)
        wr = fabsf(gyro) <= BACK_RATE_TOL ? 0.0f : -0.75f * gyro;
    else if (fabsf(gyro) < BACK_RATE_TOL && fabsf(wr) < 0.12f && wr * werr > 0.0f)
        wr = copysignf(0.12f, werr);
    wr = fmaxf(-BACK_WMAX, fminf(BACK_WMAX, wr));
    back_move.wr_cmd = turn_speed_step(back_move.wr_cmd, wr, (float)dt * 0.001f);
    wr = back_move.wr_cmd;

    // ---------- 2.4 原库函数发送；正常平移只有一层软件速度规划 ----------
    if (back_move.move)
    {
        // 下拍沿线速度从本拍实际发出的指令继续规划。
        back_move.v = vx * (back_move.ux * cosf(h) + back_move.uy * sinf(h))
          + vy * (-back_move.ux * sinf(h) + back_move.uy * cosf(h));
        if (back_move.v < 0.0f)
        {
            back_move.v = 0.0f;
        }
        if (back_move.v > vmax)
        {
            back_move.v = vmax;
        }
    }
    /* Use the same drive mode as stage-three tracking. The software ramps
       already shape both translation and yaw. */
    if (!ops_pose_fresh() || !v7_guard(ops_x,ops_y,h,vx,vy,wr,.18f)) {
        base_dbg_back_reason=7U;
        back_motion_finish(0);
        return;
    }
    car_vel_out(vx, vy, wr, 1U, drive_acc);

    // ---------- 2.5 小段/原地转向判断；正常平移已在本拍开头判断终点线 ----------
    if (!back_move.move && dist <= BACK_XY_TOL && fabsf(werr) <= BACK_YAW_TOL &&
        fabsf(gyro) <= BACK_RATE_TOL && fabsf(wr) <= 0.03f)
    {
        if (!back_move.arrive_since) back_move.arrive_since = now;
        if (now - back_move.arrive_since >= 180U)
        {
            back_motion_finish(1);
            return;
        }
    }
    else
        back_move.arrive_since = 0U;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按回位状态处理继续运动或停车确认
//  @return            /
//  @param             /
//  @Sample usage:     back_motion_poll();
//------------------------------------------------------------------------------------------------------------------
static void back_motion_poll(void)
{
    if (back_poll_busy || (back_move.state != BACK_MOVING && back_move.state != BACK_SETTLING))
    {
        return;
    }
    if (HAL_GetTick() - back_move.poll_ms < BACK_POLL_MS)
    {
        return;
    }
    // 更新过程也可能调用等待函数，用标志避免重复进入回位控制。
    back_poll_busy = 1;
    back_motion_step();
    back_move.poll_ms = HAL_GetTick();
    back_poll_busy = 0;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              启动底盘异步回位
//  @return            1=已启动，0=无法启动
//  @param             tx 目标场地 X 坐标（mm）
//  @param             ty 目标场地 Y 坐标（mm）
//  @param             thdeg 目标场地朝向（°）
//  @Sample usage:     goto_xy_back_start(tx, ty, thdeg);
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_xy_back_start(float tx, float ty, float thdeg)
{
    if (back_move.state == BACK_MOVING || back_move.state == BACK_SETTLING)
    {
        Motor_Stop();
        return 0;
    }
    memset(&back_move, 0, sizeof(back_move));
    base_dbg_back_reason = 0U;
    float start_rate;
    yaw_rel();
    if (yaw_ready == 0 || yaw_rate_cached(&start_rate) == 0)
    {
        base_dbg_back_reason = 1U;
        Motor_Stop();
        return 0;
    }
    /* Pickup ends with four immediate stops. Restore the wheel enables
       before handing the drives their first return velocity packet. */
    if (!Motor_Enable())
    {
        base_dbg_back_reason = 7U;
        back_move.state = BACK_FAILED;
        return 0U;
    }
    if (thdeg > 360.0f)
    {
        thdeg = head0 + yaw_rel();
    }
    back_move.tx = tx;
    back_move.ty = ty;
    back_move.thdeg = thdeg;
    yaw_rel(); // 读取起点坐标前刷新定位。
    back_move.ux = tx - ops_x;
    back_move.uy = ty - ops_y;
    float len = sqrtf(back_move.ux * back_move.ux + back_move.uy * back_move.uy);
    back_move.move = len > 15.0f;
    if (back_move.move)
    {
        back_move.ux /= len;
        back_move.uy /= len;
    }
    else
    {
        back_move.ux = 0.0f;
        back_move.uy = 0.0f;
    }
    back_move.t0 = HAL_GetTick();
    back_move.t_last = back_move.t0;
    back_move.poll_ms = back_move.t0 - BACK_POLL_MS;
    back_move.state = BACK_MOVING;
    back_motion_poll();
    return back_move.state != BACK_FAILED;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              检查最近一次异步回位是否失败
//  @return            1=失败，0=未失败
//  @param             /
//  @Sample usage:     goto_xy_back_failed();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_xy_back_failed(void)
{
    return back_move.state == BACK_FAILED;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              等待异步回位到位或失败
//  @return            1=到位，0=失败
//  @param             /
//  @Sample usage:     goto_xy_back_wait();
//------------------------------------------------------------------------------------------------------------------
uint8_t goto_xy_back_wait(void)
{
    while (back_move.state == BACK_MOVING || back_move.state == BACK_SETTLING)
        base_pose_delay(1);
    return back_move.state == BACK_DONE;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              启动底盘回位并等待结束
//  @return            /
//  @param             tx 目标场地 X 坐标（mm）
//  @param             ty 目标场地 Y 坐标（mm）
//  @param             thdeg 目标场地朝向（°）
//  @Sample usage:     goto_xy_back(tx, ty, thdeg);
//------------------------------------------------------------------------------------------------------------------
void goto_xy_back(float tx, float ty, float thdeg)
{
    if (goto_xy_back_start(tx, ty, thdeg))
    {
        goto_xy_back_wait();
    }
}

