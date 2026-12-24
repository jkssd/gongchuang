#include "app_tower_measure.h"
#include "tower_axis.h"
#include "X_V2_TLL.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include <string.h>

#if APP_TOWER_MANUAL_MEASURE
#define TOWER_DISABLE_GAP_MS 50U

/* Keep the existing ST-LINK probe layout: magic, D, S, Q, sample count. */
volatile uint32_t tower_pose_probe[6] = {0xA5C3E1F3U};
static int32_t motor_position[3];

void APP_TowerMeasure_Run(void)
{
    TTL_Emm_V5_En_Control(TOWER_AXIS_ADDR_DIZUO, false, false);
    osDelay(TOWER_DISABLE_GAP_MS);
    TTL_Emm_V5_En_Control(TOWER_AXIS_ADDR_QIANHOU, false, false);
    osDelay(TOWER_DISABLE_GAP_MS);
    TTL_Emm_V5_En_Control(TOWER_AXIS_ADDR_SHENG, false, false);
    osDelay(TOWER_DISABLE_GAP_MS);

    for (;;)
    {
        const int32_t position[3] = {TTL_read_pos(TOWER_AXIS_ADDR_DIZUO),
                                     TTL_read_pos(TOWER_AXIS_ADDR_SHENG),
                                     TTL_read_pos(TOWER_AXIS_ADDR_QIANHOU)};
        const float angle[3] = {tower_axis_position_to_deg(TOWER_AXIS_ADDR_DIZUO, position[0]),
                                tower_axis_position_to_deg(TOWER_AXIS_ADDR_SHENG, position[1]),
                                tower_axis_position_to_deg(TOWER_AXIS_ADDR_QIANHOU, position[2])};
        uint32_t bits[3];
        memcpy(bits, angle, sizeof(bits));
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        memcpy(motor_position, position, sizeof(motor_position));
        tower_pose_probe[1] = bits[0];
        tower_pose_probe[2] = bits[1];
        tower_pose_probe[3] = bits[2];
        tower_pose_probe[4]++;
        __set_PRIMASK(primask);
        osDelay(200U);
    }
}

static void format_count(char *out, size_t len, char tag, int32_t position)
{
    if (position == -999999)
    {
        snprintf(out, len, "%c:---", tag);
        return;
    }
    snprintf(out, len, "%c:%ld", tag, (long)position);
}

void APP_TowerMeasure_FormatScreen(char *line0, size_t len0, char *line1, size_t len1)
{
    int32_t position[3];
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t samples = tower_pose_probe[4];
    memcpy(position, motor_position, sizeof(position));
    __set_PRIMASK(primask);
    if (samples == 0U)
    {
        snprintf(line0, len0, "page0.t0.txt=\"CAL...\"");
        snprintf(line1, len1, "page0.t1.txt=\"\"");
        return;
    }

    char d[16], s[16], q[16];
    format_count(d, sizeof(d), 'D', position[0]);
    format_count(s, sizeof(s), 'S', position[1]);
    format_count(q, sizeof(q), 'Q', position[2]);
    snprintf(line0, len0, "page0.t0.txt=\"%s %s\"", d, s);
    snprintf(line1, len1, "page0.t1.txt=\"%s\"", q);
}
#endif
