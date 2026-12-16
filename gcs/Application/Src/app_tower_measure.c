#include "app_tower_measure.h"
#include "tower_axis.h"
#include "X_V2_TLL.h"
#include "cmsis_os2.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#if APP_TOWER_MANUAL_MEASURE
#define TOWER_DISABLE_GAP_MS 50U

/* Keep the existing ST-LINK probe layout: magic, D, S, Q, sample count. */
volatile uint32_t tower_pose_probe[6] = {0xA5C3E1F3U};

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
        const float angle[3] = {tower_axis_read_deg(TOWER_AXIS_ADDR_DIZUO),
                                tower_axis_read_deg(TOWER_AXIS_ADDR_SHENG),
                                tower_axis_read_deg(TOWER_AXIS_ADDR_QIANHOU)};
        uint32_t bits[3];
        memcpy(bits, angle, sizeof(bits));
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        tower_pose_probe[1] = bits[0];
        tower_pose_probe[2] = bits[1];
        tower_pose_probe[3] = bits[2];
        tower_pose_probe[4]++;
        __set_PRIMASK(primask);
        osDelay(200U);
    }
}

static void format_angle(char *out, size_t len, char tag, float deg)
{
    if (!isfinite(deg))
    {
        snprintf(out, len, "%c:---", tag);
        return;
    }
    long tenth = lroundf(deg * 10.0f);
    unsigned long magnitude = (unsigned long)(tenth < 0L ? -tenth : tenth);
    snprintf(out, len, "%c:%s%lu.%lu", tag, tenth < 0L ? "-" : "",
             magnitude / 10UL, magnitude % 10UL);
}

void APP_TowerMeasure_FormatScreen(char *line0, size_t len0, char *line1, size_t len1)
{
    uint32_t bits[3];
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t samples = tower_pose_probe[4];
    bits[0] = tower_pose_probe[1];
    bits[1] = tower_pose_probe[2];
    bits[2] = tower_pose_probe[3];
    __set_PRIMASK(primask);
    if (samples == 0U)
    {
        snprintf(line0, len0, "page0.t0.txt=\"CAL...\"");
        snprintf(line1, len1, "page0.t1.txt=\"\"");
        return;
    }

    float angle[3];
    char d[16], s[16], q[16];
    memcpy(angle, bits, sizeof(angle));
    format_angle(d, sizeof(d), 'D', angle[0]);
    format_angle(s, sizeof(s), 'S', angle[1]);
    format_angle(q, sizeof(q), 'Q', angle[2]);
    snprintf(line0, len0, "page0.t0.txt=\"%s %s\"", d, s);
    snprintf(line1, len1, "page0.t1.txt=\"%s\"", q);
}
#endif
