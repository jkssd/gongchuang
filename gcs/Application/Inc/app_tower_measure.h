#ifndef APP_TOWER_MEASURE_H
#define APP_TOWER_MEASURE_H

#include <stddef.h>

/* Enable encoder display after a successful calibration. */
#define APP_TOWER_MANUAL_MEASURE 0

/* Call from the task that owns the tower UART after calibration. */
void APP_TowerMeasure_Run(void);
void APP_TowerMeasure_FormatScreen(char *line0, size_t len0, char *line1, size_t len1);

#endif
