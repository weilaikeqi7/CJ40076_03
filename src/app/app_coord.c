/**
 * @file app_coord.c
 * @brief 目标坐标/高程解算实现
 */
#include "app_coord.h"

#include "app_config.h"
#include "dev_gnss.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>

/* -------------------- WGS84 椭球参数（度 ↔ 米换算） --------------------
 * 每度纬度对应的米数并非常量：它等于子午圈曲率半径 M(φ)·π/180，
 * 随纬度由赤道的约 110574m 变化到极点的约 111694m。
 * 每度经度还须再乘 cos(φ)，并用卯酉圈曲率半径 N(φ)（而非 M(φ)）。
 *
 * 早期实现统一使用固定的 111320 m/deg（赤道附近的值），在低纬度会高估约
 * 0.5%，3km 测程下纬度方向产生十几米量级的系统性偏差。此处改用标准椭球公式。 */
#define WGS84_A  6378137.0                    /* 长半轴 (m) */
#define WGS84_F  (1.0 / 298.257223563)        /* 扁率 */
#define WGS84_E2 (WGS84_F * (2.0 - WGS84_F))  /* 第一偏心率平方 */
#define DEG2RAD  (M_PI / 180.0)

static float c01_to_deg(int32_t c01)
{
    return (float)c01 / 100.0f;
}

void coord_compute_target(const app_geo_point_t* self, float dist_m, int32_t heading_c01,
                          int32_t pitch_c01, app_geo_point_t* out)
{
    float  heading = c01_to_deg(heading_c01) * (float)M_PI / 180.0f;
    float  pitch   = c01_to_deg(pitch_c01) * (float)M_PI / 180.0f;
    float  horiz   = dist_m * cosf(pitch);
    double d_north = (double)(horiz * cosf(heading));
    double d_east  = (double)(horiz * sinf(heading));

    double lat_rad = self->latitude * DEG2RAD;
    double sin_lat = sin(lat_rad);
    double cos_lat = cos(lat_rad);
    double w       = 1.0 - WGS84_E2 * sin_lat * sin_lat; /* 1 - e²sin²φ */

    /* M(φ) 子午圈曲率半径、N(φ) 卯酉圈曲率半径 */
    double m_rad = WGS84_A * (1.0 - WGS84_E2) / (w * sqrt(w));
    double n_rad = WGS84_A / sqrt(w);

    double m_per_deg_lat = m_rad * DEG2RAD;           /* 每度纬度对应米数 */
    double m_per_deg_lon = n_rad * cos_lat * DEG2RAD; /* 每度经度对应米数 */

    out->valid = false;
    if (cos_lat < 1e-6 && cos_lat > -1e-6)
    {
        return; /* 极点附近退化（本设备工作范围不会遇到） */
    }

    out->latitude   = self->latitude + d_north / m_per_deg_lat;
    out->longitude  = self->longitude + d_east / m_per_deg_lon;
    out->altitude_m = self->altitude_m + dist_m * sinf(pitch);
    out->valid      = true;
}

bool coord_get_self(app_geo_point_t* out)
{
    gnss_fix_snapshot_t g;

    gnss_get_fix_snapshot(&g);

    /* 仅校验通过且 fix_quality>0 的 GGA 作为有效定位 */
    if (g.tick_gga == 0U || g.fix_quality == GNSS_FIX_INVALID)
    {
        out->valid = false;
        return false;
    }
    if ((xTaskGetTickCount() - g.tick_gga) >= pdMS_TO_TICKS(APP_GNSS_TIMEOUT_MS))
    {
        out->valid = false;
        return false;
    }

    out->latitude   = g.latitude;
    out->longitude  = g.longitude;
    out->altitude_m = g.altitude_m;
    out->valid      = true;
    return true;
}
