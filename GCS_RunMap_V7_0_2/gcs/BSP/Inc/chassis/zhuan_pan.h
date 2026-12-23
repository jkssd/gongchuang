#ifndef __ZHUAN_PAN_H
#define __ZHUAN_PAN_H

#include <stdint.h>
#include "X_V2_TLL.h"

#define TA_WAIT_DIZUO   0x01
#define TA_WAIT_SHENG   0x02
#define TA_WAIT_QIANHOU 0x04

//塔吊控制：串口三3个步进电机 1=底座旋转 2=升降 3=前后
// tower_*顺序动作按ms内部等待前一阶段，再发下一阶段；tower_dizuo_tongshi只发三轴同步命令。
// silk(丝滑)参数：0=内部等待实际到位；1=接近目标即提前放行。
// 所有动作共用 zhuan_pan.c 中的 yu_dizuo、yu_sheng 和 yu_qianhou 提前量。
// 等待均有ms超时兜底；需要等待最后一阶段时，调用tower_wait_all。
void ta_diao_init(void);          // 塔吊初始化(使能三个电机)
// 开局回零：addr3碰撞、addr1单向；确认触发回复，不等回零完成。
// 返回1=两轴均回复接受；0=拒绝/发送失败/无回复（Response=None也可能已执行），不表示到位。
// 两个驱动器先将O_POT_En设为Disable；方向/速度/碰撞检测参数沿用驱动器配置。
uint8_t ta_diao_home(void);
// 直接设置串口三addr1的驱动器PID；临时写入并读回核对，1成功、0失败。
uint8_t tower_dizuo_set_pid(uint32_t kp, uint32_t ki, uint32_t kd);
// 请求掉电保存并核对当前PID；只在定参后调用一次，掉电保持需重启验证。
uint8_t tower_dizuo_save_pid(uint32_t kp, uint32_t ki, uint32_t kd);
void ta_diao_zhuan(float angle);  // 底座转到角度(电机轴角度，上电零位起算，带符号：正=正向 负=反向 不限幅)，非阻塞；一条命令直达，驱动器梯形加减速自带缓起缓停(丝滑，柔度调TA_ACC_DIZUO)
void ta_diao_ting(void);          // 塔吊急停
// 三轴普通姿态动作的速度百分比；100=原速，0按100处理。返回旧值，供抓放结束后恢复。
// 动态追踪专用ta_qianhou_move/tower_sheng_start保留其原速度。
uint16_t tower_speed_set(uint16_t percent);
// 粗加工/暂存抓放流程的升降、前后轴、底座参数组；宏在zhuan_pan.c配置。
// 升降常规动作调TA_PUT/CATCH_*_SHENG，tower_sheng单轴动作调*_SHENG_SINGLE。
// 返回旧组，抓放（含回程、预摆）结束后恢复；其它动作使用默认组。
#define TA_MOTION_DEFAULT 0U
#define TA_MOTION_PUT     1U
#define TA_MOTION_CATCH   2U
uint8_t tower_motion_profile_set(uint8_t profile);
void tower_dizuo_xian(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk); // 底座先动版：发底座→延时ms→发升降前后
void tower_dizuo_hou(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk); // 升降前后先动版：发升降前后→延时ms→发底座
void tower_dizuo_sheng(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk); // 先升降版：发升降→延时ms→发底座+前后同时
void tower_sheng_hou(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk); // 升降最后动版：发底座+前后→延时ms→发升降
void tower_dizuo_tongshi(float zhuan, float sheng, float hou); // 同时动版：三轴装一个多机包同一瞬间发车
void tower_dizuo_tongshi_start(float zhuan, float sheng, float hou); // 只发三轴同步命令，不读位置、不查到位、不等待动作完成
void tower_sheng_shou(float sheng, float hou, uint16_t ms, uint8_t silk); // 升缩同步并等待两轴，底座保持不动。
void tower_sheng_shou_zhuan(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk); // 升缩同步+到位转版：升+前后一个多机包同时动,都到位再转底座(转不阻塞)
void tower_sheng(float sheng, uint16_t ms, uint8_t silk);     // 只动升降：底座/前后不碰保持原位(正=升,0=零位)
void tower_wait_all(uint16_t max_ms, uint8_t silk);  // 三轴到位即返回；无反馈时按max_ms原等待兜底
void ta_qianhou_move(float deg);                     // 前后轴绝对位置移动(追踪用)：0=前伸到头，数增大=收缩，内部钳制>=0，非阻塞

void tower_dizuo_sheng_zhuanyong(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk);
void tower_wait_mask(uint8_t mask, uint16_t max_ms, uint8_t silk);
void tower_sheng_start(float sheng, uint16_t speed, uint8_t acc); // 非阻塞升降，速度和加速度由任务指定

int32_t tower_deg_to_read(uint8_t addr, float deg);  // 角度→0x36坐标系步数(带符号倍率；符号实测对不上就改函数内的表)

/* ===== 塔吊校准角度掉电保持（STM32 Flash Sector7） =====
   上电流程：ta_diao_home_restore() 先读 Flash；有有效参数就把底座/前后
   走到保存角度并等待到位，不再停留在默认回零位；无参数则按原样回零。
   一键保存：把塔吊摆到目标姿态后调 tower_cal_save_current()，
   读两个轴当前角度并存 Flash，掉电不丢。 */
uint8_t ta_diao_home_restore(void);        // 1=按保存参数恢复，0=无参数(仍已回零)
uint8_t tower_cal_save_current(void);      // 1=当前姿态已保存，0=读取或写Flash失败
float   tower_axis_read_deg(uint8_t addr); // 由0x36编码器值反算角度(°,失败返回NaN)
void    tower_cal_erase(void);             // 擦除参数，恢复默认回零

#endif
