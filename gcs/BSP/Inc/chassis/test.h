#ifndef TEST_H
#define TEST_H

#include <stdint.h>

typedef enum
{
    TEST_MODE_NONE = 0,     // 默认：执行main.c正式流程
    TEST_MODE_RAW,          // 原料区扫码抓3只
    TEST_MODE_MAP,          // 跑图，不抓放物料
    TEST_MODE_RING_PUT_123, // 车盘1/2/3依次放到地面圆环
    TEST_MODE_SINGLE_WHEEL, // 单轮逐个正反转
    TEST_MODE_MANUAL = 6,       // 使用test.c中的手动调参示例
    TEST_MODE_STRAIGHT,     // 原料区到粗加工区的直行测试
    TEST_MODE_RING_PUT_CATCH_123, // 车盘1/2/3放到圆环，再抓回对应槽位并收臂
    TEST_MODE_STACK_PUT_123 = 10 // 识别中间红色物料对中后，车盘1/2/3依次码垛到对应圆环
} test_mode_t;

/* 0=没有选择测试，继续正式流程；1=测试已运行，主循环保持停车。 */
uint8_t test_run(void);

void raw_test(void); // 车摆(124,955)朝180度，按第一批颜色/槽位抓3只，第三只放料后收臂
void map_test(void); // 只导航和校准，每段停1秒，不重设坐标、不抓放物料
uint8_t ring_put_123_test(void); // 校准成功后车盘1/2/3槽依次放到地面圆环
uint8_t ring_put_catch_123_test(void); // 校准后依次放1/2/3，再抓回车盘1/2/3槽；0=校准失败
uint8_t stack_put_123_test(void); // 固定识别中间红色物料；对中后依次码垛到1/2/3号环，失败不放料
void danlun_test(void); // 按实际轮序逐个点动，排查电机地址
void straight_test(void); // 手摆原料区回位点(124,925)，朝180度；复现转弯+1680mm直行

#endif
