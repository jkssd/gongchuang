#ifndef __JUESAI_H
#define __JUESAI_H

// 初赛、决赛总流程；结束或中途失败后停车并显示计数。
void chusai_run(void);
void juesai_run_A(void); // 独立 _A 路线，当前启用扫码和第一批抓料。
void juesai_run_B(void); // 独立 _B 路线，完整两批流程。
void juesai_run_AB(void); // 原有共用路线，完整两批流程。

#endif
