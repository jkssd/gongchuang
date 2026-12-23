#ifndef V6_ROUTE_H
#define V6_ROUTE_H
/* Preliminary map, bay 1. Coordinates in mm from centre, +X right, +Y up. */
#ifndef V6_ROUTE_ONLY
#define V6_ROUTE_ONLY 0
#endif
#define START_X_MM 1035.0f
#define START_Y_MM 1042.5f
#define START_HEAD_DEG 90.0f
#define V6_SPIN_TRIM_DEG 1.0f
#define V614_RAW_TRIM_DEG 0.6f

/* Preliminary field, Fig. 1 and Table 2. R2 is midway along the 580 mm
   strip and half its 150 mm depth from the outer edge. NOT chassis poses. */
#define V614_R2_EDGE_MM (2400.f / 2.f - 150.f / 2.f)
#define V614_PROC_R2_X_MM   0.f
#define V614_PROC_R2_Y_MM (-V614_R2_EDGE_MM)
#define V614_STORE_R2_X_MM (-V614_R2_EDGE_MM)
#define V614_STORE_R2_Y_MM  0.f
#define V6_HOME_TOL_MM 10.0f
#define V6_HOME_TOL_DEG 2.0f

typedef struct {
    float x, y, th, zhuan_r;
    unsigned char drift, spin, dwell, phase, axis; /* 1 X, 2 Y, 3 bay-only lateral X, 4 continuous station entry (zhuan_r = final lead mm), 0 spin */
} wp_t;

#endif
