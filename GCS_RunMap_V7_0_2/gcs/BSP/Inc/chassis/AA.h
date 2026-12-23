#ifndef __AA_H
#define __AA_H

#include <stdint.h>

/* 5x5 栅格地图接口（对应场地 2400x2400mm，每格 480mm） */
void    block_grid_clear(void);                  /* 全图清零含迟滞记忆（上电用） */
void    block_grid_new_round(void);              /* 新一轮扫描：只清票数，保留迟滞记忆 */
void    block_grid_end_round(void);              /* 轮末判定：迟滞更新障碍地图 */
void    update_dynamic_block_from_radar(float gx_mm, float gy_mm, uint16_t hits); /* 净化点→网格投票 */

float heuristic_manhattan(int x1, int y1, int x2, int y2);

/* A* 算法寻路（5x5） */
int astar_find_path_5x5(int start_x, int start_y, int goal_x, int goal_y, int path_blocks[][2], int max_path_len);

#endif
