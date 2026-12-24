#include "map_contol.h"

/* ========== 场地坐标对外 ========== */
float car_x = 960.0f;     /* 场地系x坐标(mm) 原点在左下角 */
float car_y = -960.0f;    /* 场地系y坐标(mm) */
float car_rad = 0.0f;     /* 场地系航向角(rad)：0=朝右 +pi/2=朝上 */

/* ========== 常量 ========== */
static const float pi              = 3.1415926f;
static const float yaw_offset_deg  = 90.0f;    /* 上电摆放：车头朝上=+90° */

static const float block_size      = 480.0f;   /* A*网格边长 mm */
static const float go_limit        = 280.0f;   /* 到达判定阈值 mm */
static const float go_speed        = 350.0f;   /* 前进速度 mm/s */
static const float turn_kp         = 0.5f;     /* 转向比例 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              刷新雷达导航使用的底盘位置和朝向
//  @return            /
//  @param             /
//  @Sample usage:     upd_pos_yaw();
//------------------------------------------------------------------------------------------------------------------
void upd_pos_yaw(void)
{
    float yaw_deg = BSP_IMU_ReadYaw();
    if (yaw_deg >= -180.0f && yaw_deg <= 180.0f && yaw_deg != 0.0f)
    {
        car_rad = (yaw_deg + yaw_offset_deg) * pi / 180.0f;
    }
}

/* ========== A* 网格路径导航（备选，保持接口） ========== */
static int path_blocks[25][2];
static int path_len = 0;
static int tgt_idx = 1;

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将网格列号换算为场地 X 坐标
//  @return            场地 X 坐标（mm）
//  @param             bx 栅格列号
//  @Sample usage:     block_to_world_x(bx);
//------------------------------------------------------------------------------------------------------------------
static inline float block_to_world_x(int bx) { return bx * block_size + block_size*0.5f - 1200.0f; }
//-------------------------------------------------------------------------------------------------------------------
//  @brief              将网格行号换算为场地 Y 坐标
//  @return            场地 Y 坐标（mm）
//  @param             by 栅格行号
//  @Sample usage:     block_to_world_y(by);
//------------------------------------------------------------------------------------------------------------------
static inline float block_to_world_y(int by) { return by * block_size + block_size*0.5f - 1200.0f; }

//-------------------------------------------------------------------------------------------------------------------
//  @brief              判断底盘是否已到达当前路径格
//  @return            1=到达，0=未到达
//  @param             /
//  @Sample usage:     is_arrived_at_current_block();
//------------------------------------------------------------------------------------------------------------------
uint8_t is_arrived_at_current_block(void)
{
    float dx = block_to_world_x(path_blocks[tgt_idx][0]) - car_x;
    float dy = block_to_world_y(path_blocks[tgt_idx][1]) - car_y;
    return (sqrtf(dx*dx + dy*dy) < go_limit) ? 1 : 0;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              根据当前位置推进一拍路径导航
//  @return            /
//  @param             /
//  @Sample usage:     tick_navigation_control();
//------------------------------------------------------------------------------------------------------------------
void tick_navigation_control(void)
{
    if (path_len <= 0)
    {
        Motor_Stop();
        return;
    }
    if (is_arrived_at_current_block())
    {
        ++tgt_idx;
        if (tgt_idx >= path_len)
        {
            tgt_idx = path_len - 1;
            Motor_Stop();
            return;
        }
    }
    float dx = block_to_world_x(path_blocks[tgt_idx][0]) - car_x;
    float dy = block_to_world_y(path_blocks[tgt_idx][1]) - car_y;
    // 角差折回 ±π，底盘按较短的方向转向目标。
    float ang_err = atan2f(dy, dx) - car_rad;
    while (ang_err > pi)
    {
        ang_err -= 2 * pi;
    }
    while (ang_err < -pi)
    {
        ang_err += 2 * pi;
    }

    float vy = go_speed;
    if (fabsf(ang_err) > 1.0f)
    {
        vy *= 0.6f;   /* 大偏差降速防甩 */
    }
    base_control(0.0f, vy, ang_err * turn_kp);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              保存雷达规划路径并重设当前路径索引
//  @return            /
//  @param             new_path 新路径的栅格坐标数组
//  @param             new_len 新路径节点数
//  @Sample usage:     update_navigation_path(new_path, new_len);
//------------------------------------------------------------------------------------------------------------------
void update_navigation_path(int new_path[][2], int new_len)
{
    for (int i = 0; i < new_len; i++) {
        path_blocks[i][0] = new_path[i][0];
        path_blocks[i][1] = new_path[i][1];
    }
    path_len = new_len;
    tgt_idx = 1;
}
