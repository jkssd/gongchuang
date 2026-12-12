#include "radar_plan.h"
#include "radar_uart_port.h"
#include "stm32f4xx_hal.h"
#include "map_contol.h"
#include <string.h>
#include <stdio.h>

/* ============================================================
   创源启明雷达开局扫全图+规划路径接口（阻塞）
   ============================================================
   方格编号 0~24 蛇形布局：
   20 21 22 23 24
   19 18 17 16 15
   10 11 12 13 14
    9  8  7  6  5
    0  1  2  3  4
   编号→(bx,by)：by=id/5, bx=(by%2==0)?(id%5):(4-id%5)
   (bx,by)→通讯赛系mm：bx*480+240-1200（与 map_contol.c 的 block_to_world_x/y 一致）
   ============================================================ */

static bool s_grid_done;
static bool s_path_done;
static radar_client_path_result_t s_path_result;
static uint8_t s_start_grid, s_goal_grid;

//-------------------------------------------------------------------------------------------------------------------
//  @brief              登记雷达返回的障碍栅格
//  @return            /
//  @param             data 雷达栅格扫描结果
//  @Sample usage:     on_grid(data);
//------------------------------------------------------------------------------------------------------------------
static void on_grid(const radar_client_grid_result_t *data)
{
    /* 方格扫描完成（14圈），雷达已把结果存到自身Flash */
    (void)data;
    s_grid_done = true;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              登记雷达返回的规划路径
//  @return            /
//  @param             data 雷达路径结果
//  @Sample usage:     on_path(data);
//------------------------------------------------------------------------------------------------------------------
static void on_path(const radar_client_path_result_t *data)
{
    /* 路径规划完成，拷贝结果（data指针回调后失效） */
    if (data->status == 0)
    {
        s_path_result = *data;
    }
    else
    {
        memset(&s_path_result, 0, sizeof(s_path_result));
        s_path_result.status = data->status;
    }
    s_path_done = true;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              填充启动规划用的雷达回调表
//  @return            /
//  @param             callbacks 回调函数表
//  @Sample usage:     Radar_Plan_InitCallbacks(callbacks);
//------------------------------------------------------------------------------------------------------------------
void Radar_Plan_InitCallbacks(radar_client_callbacks_t *callbacks)
{
    if (callbacks == NULL)
    {
        return;
    }
    memset(callbacks, 0, sizeof(*callbacks));
    callbacks->grid      = on_grid;
    callbacks->path      = on_path;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              启动雷达识别障碍并获取起止网格间的路径
//  @return            路径节点数加 1，失败返回 0
//  @param             start 起始网格编号
//  @param             goal 目标网格编号
//  @Sample usage:     Radar_Startup_Plan(start, goal);
//------------------------------------------------------------------------------------------------------------------
int Radar_Startup_Plan(uint8_t start, uint8_t goal)
{
    radar_client_state_t link;
    uint32_t t0;

    s_start_grid = start;
    s_goal_grid  = goal;
    s_grid_done  = false;
    s_path_done  = false;
    memset(&s_path_result, 0, sizeof(s_path_result));

    /* 等待协议层就绪（HELLO+选区+保存状态确认） */
    t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < 5000) {
        RadarClient_Poll();
        RadarClient_GetState(&link);
        if (link.ready)
        {
            break;
        }
    }
    if (link.ready == 0)
    {
        return 0;
    }

    /* 步骤1: 提交方格扫描（14圈，约5~8秒） */
    s_grid_done = false;
    if (RadarClient_RequestGridScan() != RADAR_CLIENT_REQUEST_ACCEPTED)
    {
        return 0;
    }
    t0 = HAL_GetTick();
    while (s_grid_done == 0 && HAL_GetTick() - t0 < 15000) {
        RadarClient_Poll();
    }
    if (s_grid_done == 0)
    {
        return 0;
    }

    /* 步骤2: 路径规划 */
    s_path_done = false;
    if (RadarClient_RequestPlanPath(s_start_grid, s_goal_grid) != RADAR_CLIENT_REQUEST_ACCEPTED)
    {
        return 0;
    }
    t0 = HAL_GetTick();
    while (s_path_done == 0 && HAL_GetTick() - t0 < 5000) {
        RadarClient_Poll();
    }
    if (s_path_done == 0)
    {
        return 0;
    }
    if (s_path_result.status != 0)
    {
        return 0;
    }

    /* 步骤3: 方格号0~24 → (bx,by) → update_navigation_path()
       雷达返回不含起点，含终点。本地 path_blocks 需要补起点作为第0项 */
    int path_blocks[25][2];
    int len = (int)s_path_result.waypoint_count;
    if (len > 24)
    {
        len = 24;  /* 协议上限24 */
    }

    /* 补起点 */
    {
        int by = s_start_grid / 5;
        int bx = (by % 2 == 0) ? (s_start_grid % 5) : (4 - s_start_grid % 5);
        path_blocks[0][0] = bx;
        path_blocks[0][1] = by;
    }
    /* 转换每个拐点 */
    for (int i = 0; i < len; i++) {
        uint8_t id = s_path_result.waypoints[i];
        int by = id / 5;
        int bx = (by % 2 == 0) ? (id % 5) : (4 - id % 5);
        path_blocks[i + 1][0] = bx;
        path_blocks[i + 1][1] = by;
    }

    update_navigation_path(path_blocks, len + 1);

    return len + 1;
}
