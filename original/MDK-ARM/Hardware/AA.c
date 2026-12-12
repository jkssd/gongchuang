#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>


// 障碍网格参数：2400x2400mm 场地分 5x5 格
// 每格边长480mm
#define block_num   5
#define block_size  480.0f

// 0=空   1=障碍
uint8_t block_grid[block_num][block_num];   // 5×5 网格地图(480mm/格，对应场地 2400×2400mm)

/* 投票制滤噪：一格在3秒扫描内命中≥N个点才标障碍(真实障碍几十~几百点，瞬态噪声只有几个点) */
#define BLOCK_MIN_HITS  20
static uint8_t block_hit_cnt[block_num][block_num];   // 每格命中点数

/* 迟滞清除：障碍格要连续N轮没扫到才从地图上清掉
   解决弱回波物块票数在阈值边缘抖动(17~27票)导致障碍格反复出现/消失 */
#define BLOCK_CLEAR_ROUNDS  2
static uint8_t block_confirm[block_num][block_num];   // 剩余存活轮数(>0=地图上仍是障碍)

/* 背景忽略格[bx][by]：固定背景永远不标障碍
   (4,0)=雷达自身所在角，支架/外壳固定反射，永久忽略
   其余格子全部正常检测(含(0,4)远角，真实障碍/墙都要报出来)
   如实测发现其他固定背景格，再往这张表里加 */
static const uint8_t bg_ignore[5][5] = {
    {0,0,0,0,0},   /* bx=0: (0,4)不忽略，真实障碍要检测 */
    {0,0,0,0,0},   /* bx=1 */
    {0,0,0,0,0},   /* bx=2 */
    {0,0,0,0,0},   /* bx=3 */
    {1,0,0,0,0},   /* bx=4: (4,0)雷达自身角=1 */
};

//-------------------------------------------------------------------------------------------------------------------
//  @brief              清除障碍栅格、命中累计和确认状态
//  @return            /
//  @param             /
//  @Sample usage:     block_grid_clear();
//------------------------------------------------------------------------------------------------------------------
void block_grid_clear(void)
{
    memset(block_grid, 0, sizeof(block_grid));       // 全清零：所有格子当成空
    memset(block_hit_cnt, 0, sizeof(block_hit_cnt)); // 命中计数也清零
    memset(block_confirm, 0, sizeof(block_confirm)); // 迟滞记忆也清零(上电/彻底重置用)
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              开始新一轮障碍扫描并清除本轮票数
//  @return            /
//  @param             /
//  @Sample usage:     block_grid_new_round();
//------------------------------------------------------------------------------------------------------------------
void block_grid_new_round(void)
{
    memset(block_hit_cnt, 0, sizeof(block_hit_cnt)); // 只清票数，block_confirm跨轮保留
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按本轮票数和迟滞规则更新障碍栅格
//  @return            /
//  @param             /
//  @Sample usage:     block_grid_end_round();
//------------------------------------------------------------------------------------------------------------------
void block_grid_end_round(void)
{
    for (int i = 0; i < block_num; i++)
        for (int j = 0; j < block_num; j++)
        {
            if (block_hit_cnt[i][j] >= BLOCK_MIN_HITS)
            {
                block_confirm[i][j] = BLOCK_CLEAR_ROUNDS;        // 够票：确认+重置存活轮数
            }
            else if (block_hit_cnt[i][j] <= 4 && block_confirm[i][j] > 0)
            {
                block_confirm[i][j]--;                            // 几乎没票：存活轮数-1
            }
            /* 票数5~19的中间区间：可能是弱回波抖动，保持原状态不动 */

            block_grid[i][j] = (block_confirm[i][j] > 0) ? 1 : 0; // 还有存活轮数=地图上仍是障碍
        }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将雷达净化点的命中数累加到对应网格
//  @return            /
//  @param             gx_mm 场地 X 坐标（mm）
//  @param             gy_mm 场地 Y 坐标（mm）
//  @param             hits 该点携带的命中数
//  @Sample usage:     update_dynamic_block_from_radar(gx_mm, gy_mm, hits);
//------------------------------------------------------------------------------------------------------------------
void update_dynamic_block_from_radar(float gx_mm, float gy_mm, uint16_t hits)
{
    // 坐标原点在场地中心(0,0)→左下角(-1200,-1200)=网格(0,0)
    // 每格480mm，水平/垂直索引范围 0~4
    int bx = (int)((gx_mm + 1200.0f) / block_size);
    int by = (int)((gy_mm + 1200.0f) / block_size);

    if(bx >= 0 && bx < block_num && by >= 0 && by < block_num)
    {
        if (bg_ignore[bx][by])
        {
            return;   /* 固定背景格：直接忽略 */
        }
        uint32_t c = (uint32_t)block_hit_cnt[bx][by] + hits;
        block_hit_cnt[bx][by] = (c > 255) ? 255 : (uint16_t)c;   // 票数累加，封顶255
    }
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief              计算两个栅格之间的曼哈顿距离
//  @return            栅格距离
//  @param             x1 第一个栅格的 X 索引
//  @param             y1 第一个栅格的 Y 索引
//  @param             x2 第二个栅格的 X 索引
//  @param             y2 第二个栅格的 Y 索引
//  @Sample usage:     heuristic_manhattan(x1, y1, x2, y2);
//------------------------------------------------------------------------------------------------------------------
float heuristic_manhattan(int x1, int y1, int x2, int y2)
{
    return (float)(abs(x1 - x2) + abs(y1 - y2));
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief     A*节点结构体
//-------------------------------------------------------------------------------------------------------------------
typedef struct {
    int x, y;                 // 当前节点格子坐标
    int parent_x, parent_y;   // 记录上一步从哪个格子来，回溯还原路径用
    float g;                  // 起点到当前格的实际代价（每走一格+1）
    float h;                  // 当前格到终点的估计距离（曼哈顿距离）
    float f;                  // f = g + h，总代价
    uint8_t open;             // 该节点是否在开放列表（待处理）
    uint8_t closed;           // 该节点是否已经处理完
} Node;

// nodes 数组大小 5x5=25。STM32 内存小，用 static 静态分配，避免频繁 malloc 产生内存碎片
static Node nodes[block_num][block_num];

//-------------------------------------------------------------------------------------------------------------------
//  @brief              在 5×5 障碍栅格上搜索从起点到终点的路径
//  @return            路径节点数，失败返回 -1
//  @param             start_x 起点栅格 X 索引
//  @param             start_y 起点栅格 Y 索引
//  @param             goal_x 终点栅格 X 索引
//  @param             goal_y 终点栅格 Y 索引
//  @param             path_blocks 输出的路径栅格坐标数组
//  @param             max_path_len 可保存的最大路径节点数
//  @Sample usage:     astar_find_path_5x5(start_x, start_y, goal_x, goal_y, path_blocks, max_path_len);
//------------------------------------------------------------------------------------------------------------------
int astar_find_path_5x5(int start_x, int start_y, int goal_x, int goal_y, int path_blocks[][2], int max_path_len)
{
    // 先把 25 个节点全部清零复位，防止上一次寻路的数据残留干扰这一次
    for (int i = 0; i < block_num; i++)
    {
        for (int j = 0; j < block_num; j++)
        {
            nodes[i][j].x = i; nodes[i][j].y = j;
            nodes[i][j].g = 0.0f; nodes[i][j].h = 0.0f; nodes[i][j].f = 0.0f;
            nodes[i][j].open = 0; nodes[i][j].closed = 0;
            nodes[i][j].parent_x = -1; nodes[i][j].parent_y = -1;
        }
    }

    // 检查"起点"和"目的地"是不是已经被标成障碍(1)。如果是，直接返回-1，表示"没路走"
    if (block_grid[start_x][start_y] == 1 || block_grid[goal_x][goal_y] == 1)
    {
        return -1;
    }

    // 起点加入开放列表
    nodes[start_x][start_y].g = 0.0f;
    nodes[start_x][start_y].h = heuristic_manhattan(start_x, start_y, goal_x, goal_y);
    nodes[start_x][start_y].f = nodes[start_x][start_y].g + nodes[start_x][start_y].h;
    nodes[start_x][start_y].open = 1; // 标记为"等待处理"

    // 主循环：不断扩展节点，直到找到终点，或者开放列表为空（无路可走）
    while (1)
    {
        // 在25个节点里，挑一个 f 值（总代价）最小的节点作为当前扩展点
        int current_x = -1, current_y = -1;
        float min_f = 99999.0f;
        for (int i = 0; i < block_num; i++)
        {
            for (int j = 0; j < block_num; j++)
            {
                if (nodes[i][j].open && nodes[i][j].f < min_f)
                {
                    min_f = nodes[i][j].f;
                    current_x = i;
                    current_y = j;
                }
            }
        }

        // 开放列表为空，说明终点被"障碍格"堵死了，无解，返回-1
        if (current_x == -1)
        {
            return -1;
        }

        // 检查当前节点是不是终点。如果是，开始回溯还原路径
        if (current_x == goal_x && current_y == goal_y)
        {
            int path_len = 0;
            int cx = current_x, cy = current_y;
            // 从终点开始，沿着 parent 一路回溯到起点
            while (cx != start_x || cy != start_y)
            {
                if (path_len >= max_path_len)
                {
                    return -1;
                }
                path_blocks[path_len][0] = cx; // 记录路径格子
                path_blocks[path_len][1] = cy;
                path_len++;
                int px = nodes[cx][cy].parent_x;
                int py = nodes[cx][cy].parent_y;
                cx = px; cy = py;
            }
            // 补上起点格子
            if (path_len < max_path_len)
            {
                path_blocks[path_len][0] = start_x;
                path_blocks[path_len][1] = start_y;
                path_len++;
            }

            // 回溯出来的路径是终点→起点，需要反转成起点→终点
            for (int i = 0; i < path_len / 2; i++) {
                int tmp_x = path_blocks[i][0];
                int tmp_y = path_blocks[i][1];
                path_blocks[i][0] = path_blocks[path_len - 1 - i][0];
                path_blocks[i][1] = path_blocks[path_len - 1 - i][1];
                path_blocks[path_len - 1 - i][0] = tmp_x;
                path_blocks[path_len - 1 - i][1] = tmp_y;
            }
            return path_len;
        }

        // 当前节点处理完：移出开放列表，放入已处理列表
        nodes[current_x][current_y].open = 0;
        nodes[current_x][current_y].closed = 1;

        // 遍历上下左右 4 个邻居（5x5 网格只走四方向，不走斜角）
        int dx[4] = {-1, 1, 0, 0};
        int dy[4] = {0, 0, -1, 1};

        for (int i = 0; i < 4; i++)
        {
            int nx = current_x + dx[i];
            int ny = current_y + dy[i];

            // 邻居越界检查：不能超出 0-4 的地图边界
            if (nx < 0 || nx >= block_num || ny < 0 || ny >= block_num)
            {
                continue;
            }

            // 邻居是否是障碍格（墙、已标障碍的动态障碍），不能走
            if (block_grid[nx][ny] == 1)
            {
                continue;
            }

            // 邻居是否已经在已处理列表里了
            if (nodes[nx][ny].closed)
            {
                continue;
            }

            // 计算走过去的代价
            float move_cost = 1.0f; // 每走一格代价+1
            float new_g = nodes[current_x][current_y].g + move_cost;

            // 邻居没处理过、或发现了更短的路径，就更新它
            if (nodes[nx][ny].open == 0 || new_g < nodes[nx][ny].g)
            {
                nodes[nx][ny].g = new_g;
                nodes[nx][ny].h = heuristic_manhattan(nx, ny, goal_x, goal_y);
                nodes[nx][ny].f = nodes[nx][ny].g + nodes[nx][ny].h;
                nodes[nx][ny].parent_x = current_x; // 把当前节点当 parent
                nodes[nx][ny].parent_y = current_y;
                if (nodes[nx][ny].open == 0)
                {
                    nodes[nx][ny].open = 1; // 加入开放列表
                }
            }
        }
   }
}
