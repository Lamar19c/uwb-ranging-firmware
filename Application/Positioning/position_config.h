/**
 * position_config.h — UWB positioning and NMEA output configuration
 *
 * Adapted from the stm32_uwb project. All tunable parameters in one place.
 */
#ifndef POSITION_CONFIG_H
#define POSITION_CONFIG_H

#include <stdint.h>

/* ========================================================================
 * 1. Anchors — S1=[0], S2=[1], S3=[2], S4=[3]
 * ======================================================================== */

#define ANCHOR_COUNT 4

static const float ANCHOR_POSITIONS[ANCHOR_COUNT][3] = {
    {0.0f, 0.0f, 1.0f},   /* S1 —场地原点 */
    {5.0f, 0.0f, 1.5f},   /* S2 — X轴方向 */
    {0.0f, 5.0f, 1.5f},   /* S3 — Y轴方向 */
    {5.0f, 5.0f, 1.0f},   /* S4 — 对角 */
};

/* ========================================================================
 * 2. EKF parameters
 * ======================================================================== */

#define DEFAULT_HEIGHT    1.6f
#define POS_CLAMP_MIN    -10.0f
#define POS_CLAMP_MAX     10.0f
#define RESIDUAL_MAX_3D   2.5f
#define RESIDUAL_MAX_2D   2.0f

#define DIST_TIMEOUT_MS   800
#define MEAS_TIMEOUT_MS   800
#define FIX_TIMEOUT_MS    1000

#define EKF_Q_ACC_XY      0.5f    /* m^2/s^3 */
#define EKF_Q_ACC_Z       0.1f
#define EKF_R_RANGE       0.25f   /* m^2, sigma~0.5m */
#define EKF_GATE_SQ       9.0f    /* 3-sigma chi-square for 1 DoF */
#define EKF_HDOP_REF      1.0f    /* reference sigma for HDOP scaling */

#define MAX_ANCHOR_ONLINE_AGE_MS  2000
#define MIN_ONLINE_ANCHORS_FOR_FIX 3
#define MAX_POSITION_SIGMA_M      5.0f

/* ========================================================================
 * 3. NMEA / GPS origin
 * ======================================================================== */

#define GPS_ORIGIN_LAT    321148408   /* 32.1148408° E7 */
#define GPS_ORIGIN_LON    1189590664  /* 118.9590664° E7 */
#define GPS_ORIGIN_ALT    1200        /* 12.0m cm */
#define FC_NMEA_BAUD      57600
#define NMEA_RATE_HZ      5.0f
#define NMEA_HDOP         1.5f
#define NMEA_SATELLITES   10
#define HEADING_OFFSET_DEG 12.0f
#define VEL_ALPHA          0.3f

/* ========================================================================
 * 4. Math
 * ======================================================================== */

#ifndef RAD_TO_DEG
#define RAD_TO_DEG  57.29577951308232f
#endif
#ifndef DEG_TO_RAD
#define DEG_TO_RAD  0.017453292519943295f
#endif

#endif /* POSITION_CONFIG_H */
