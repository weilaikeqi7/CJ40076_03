/**
 * @file test_coord.c
 * @brief 目标坐标/高程解算的主机端回归测试
 *
 * 校验要点：
 *   1. 度/米换算随纬度变化（WGS84 椭球），与独立的级数展开式对拍；
 *      早期固定的 111320 m/deg 在 20°N 会产生约 -5.5m / 1km 的系统偏差，
 *      本测试的 0.2m 容差可直接捕获该回归。
 *   2. 斜距按俯仰分解为水平距离与高差；正负俯仰、90° 极端角。
 *   3. 航向按 0.01° 量化，四象限与 359.99° 环绕正确。
 *   4. 正解 + 反解往返闭合。
 *   5. 极点附近 cos(φ)→0 时返回 valid=false，不产生除零。
 *   6. coord_get_self 的定位有效性与超时判据。
 *
 * 参考公式（Wikipedia: Length of a degree of latitude/longitude 级数展开，
 * 与上表 WGS84 精确式相比误差 < 0.07m，足够作为 0.2m 容差的基准）：
 *   m/deg(lat) = 111132.92 - 559.82·cos2φ + 1.175·cos4φ - 0.0023·cos6φ
 *   m/deg(lon) = 111412.84·cosφ - 93.5·cos3φ + 0.118·cos5φ
 */
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "app_coord.h"
#include "dev_gnss.h"

#define D2R (M_PI / 180.0)

/* 换算容差：级数参考式本身误差 < 0.07m，取 0.2m 既留裕量又能捕获系统性错误 */
#define TOL_M 0.2

/* ------------------------------ 主机桩 ------------------------------ */

static unsigned critical_depth;
static unsigned critical_enters;
static unsigned critical_exits;
static uint32_t tick = 1000U;
static gnss_fix_snapshot_t stub_fix;
static unsigned snapshot_calls;

void host_enter_critical(void)
{
    assert(critical_depth == 0U);
    critical_depth = 1U;
    ++critical_enters;
}

void host_exit_critical(void)
{
    assert(critical_depth == 1U);
    critical_depth = 0U;
    ++critical_exits;
}

uint32_t xTaskGetTickCount(void)
{
    return tick;
}

void vTaskDelay(uint32_t ticks)
{
    tick += ticks;
}

void gnss_get_fix_snapshot(gnss_fix_snapshot_t* out)
{
    ++snapshot_calls;
    *out = stub_fix;
}

/* ------------------------------ 参考换算 ------------------------------ */

static double ref_m_per_deg_lat(double lat_deg)
{
    double p = lat_deg * D2R;
    return 111132.92 - 559.82 * cos(2.0 * p) + 1.175 * cos(4.0 * p) - 0.0023 * cos(6.0 * p);
}

static double ref_m_per_deg_lon(double lat_deg)
{
    double p = lat_deg * D2R;
    return 111412.84 * cos(p) - 93.5 * cos(3.0 * p) + 0.118 * cos(5.0 * p);
}

static app_geo_point_t mk_self(double lat, double lon, float alt)
{
    app_geo_point_t p;
    p.latitude = lat;
    p.longitude = lon;
    p.altitude_m = alt;
    p.valid = true;
    return p;
}

/* 目标相对本机的北向/东向偏移（米），用参考换算还原 */
static void offset_m(const app_geo_point_t* self, const app_geo_point_t* out, double* north,
                     double* east)
{
    *north = (out->latitude - self->latitude) * ref_m_per_deg_lat(self->latitude);
    *east = (out->longitude - self->longitude) * ref_m_per_deg_lon(self->latitude);
}

/* ------------------------------ 用例 ------------------------------ */

/* 航向正北：每度纬度对应的米数应随纬度变化 */
static void test_north_step(void)
{
    static const double lats[] = { 0.0, 20.0, 30.0, 39.9, 45.0, 60.0 };
    size_t i;

    for (i = 0U; i < sizeof(lats) / sizeof(lats[0]); ++i)
    {
        app_geo_point_t self = mk_self(lats[i], 116.4, 50.0f);
        app_geo_point_t out;
        double          north;
        double          east;

        memset(&out, 0, sizeof(out));
        coord_compute_target(&self, 1000.0f, 0, 0, &out);
        assert(out.valid);

        offset_m(&self, &out, &north, &east);
        assert(fabs(north - 1000.0) < TOL_M);
        /* 航向 0.00°，sinf(0) 精确为 0：经度不得有任何变化 */
        assert(fabs(east) < 1e-9);
        assert(fabsf(out.altitude_m - self.altitude_m) < 1e-4f);
    }
}

/* 航向正东：每度经度对应的米数 = N(φ)·cos(φ)·π/180 */
static void test_east_step(void)
{
    static const double lats[] = { 0.0, 20.0, 30.0, 39.9, 45.0, 60.0 };
    size_t i;

    for (i = 0U; i < sizeof(lats) / sizeof(lats[0]); ++i)
    {
        app_geo_point_t self = mk_self(lats[i], 116.4, 50.0f);
        app_geo_point_t out;
        double          north;
        double          east;

        memset(&out, 0, sizeof(out));
        coord_compute_target(&self, 1000.0f, 9000, 0, &out); /* 90.00° */
        assert(out.valid);

        offset_m(&self, &out, &north, &east);
        assert(fabs(east - 1000.0) < TOL_M);
        /* 正交方向：float 的 sinf/cosf 在 90° 处残差 ~4e-8，折合毫米级以下。
         * 若 sin/cos 用反，此处会是 ~1000m，1e-3 的界足以区分。 */
        assert(fabs(north) < 1e-3);
    }
}

/* 斜距按俯仰分解：水平距离 = d·cos(p)，高差 = d·sin(p) */
static void test_pitch_split(void)
{
    const app_geo_point_t self = mk_self(30.0, 116.4, 100.0f);
    app_geo_point_t       out;
    double                north;
    double                east;

    /* +30°：高差 +500m，水平 866.025m */
    memset(&out, 0, sizeof(out));
    coord_compute_target(&self, 1000.0f, 0, 3000, &out);
    offset_m(&self, &out, &north, &east);
    assert(fabs(north - 866.0254) < TOL_M);
    assert(fabsf(out.altitude_m - 600.0f) < 0.02f);

    /* -30°：高差 -500m，水平分量不变 */
    memset(&out, 0, sizeof(out));
    coord_compute_target(&self, 1000.0f, 0, -3000, &out);
    offset_m(&self, &out, &north, &east);
    assert(fabs(north - 866.0254) < TOL_M);
    assert(fabsf(out.altitude_m - (-400.0f)) < 0.02f);

    /* +90°：全部转为高差，水平分量归零 */
    memset(&out, 0, sizeof(out));
    coord_compute_target(&self, 1000.0f, 0, 9000, &out);
    offset_m(&self, &out, &north, &east);
    assert(fabs(north) < 1e-3);
    assert(fabsf(out.altitude_m - 1100.0f) < 0.01f);

    /* -90°：垂直向下 */
    memset(&out, 0, sizeof(out));
    coord_compute_target(&self, 1000.0f, 0, -9000, &out);
    assert(fabsf(out.altitude_m - (-900.0f)) < 0.01f);

    /* 零斜距：目标即本机 */
    memset(&out, 0, sizeof(out));
    coord_compute_target(&self, 0.0f, 12345, -4321, &out);
    assert(out.valid);
    assert(out.latitude == self.latitude);
    assert(out.longitude == self.longitude);
    assert(out.altitude_m == self.altitude_m);
}

/* 航向四象限与环绕 */
static void test_heading_quadrants(void)
{
    const app_geo_point_t self = mk_self(45.0, 116.4, 0.0f);
    app_geo_point_t       out;
    double                north;
    double                east;
    double                s;

    /* 90.00° 已在 test_east_step 覆盖；此处查 180° / 270° 与 359.99° */
    memset(&out, 0, sizeof(out));
    coord_compute_target(&self, 1000.0f, 18000, 0, &out);
    offset_m(&self, &out, &north, &east);
    assert(fabs(north + 1000.0) < TOL_M);
    assert(fabs(east) < 1e-3);

    memset(&out, 0, sizeof(out));
    coord_compute_target(&self, 1000.0f, 27000, 0, &out);
    offset_m(&self, &out, &north, &east);
    assert(fabs(east + 1000.0) < TOL_M);
    assert(fabs(north) < 1e-3);

    /* 359.99°：几乎正北，东向为 -d·sin(0.01°) = -0.1745m（不环绕到 180°） */
    s = 1000.0 * sin(0.01 * D2R);
    memset(&out, 0, sizeof(out));
    coord_compute_target(&self, 1000.0f, 35999, 0, &out);
    offset_m(&self, &out, &north, &east);
    assert(fabs(north - 1000.0) < 0.05);
    assert(fabs(east + s) < 0.05);
}

/* 正解后反解应闭合回原位置。
 *
 * 残差并非零：解算采用局部切平面近似，去程按起点纬度的度/米因子换算、回程按中点
 * 纬度的因子换算，而 m/deg(lon) 随纬度变化约 114m/deg（51.5°N 附近），二者相减
 * 留下与步长、纬度、航向都相关的二阶残差。实测 3000m 步长下最坏 0.89m（51.5°N
 * 对角航向）；这是本方法的固有精度边界，不是实现缺陷。
 *
 * 容差 1.5m 仅用于捕获量级错误：sin/cos 互换、象限取反、航向未环绕都会给出
 * 3000m 以上的偏差。 */
#define RT_TOL_M 1.5

static void test_round_trip(void)
{
    static const double  lats[] = { -33.87, 0.0, 23.13, 51.5 };
    static const int32_t hdgs[] = { 0, 4500, 9000, 13500, 18000, 27000, 35900 };
    size_t               i;
    size_t               j;

    for (i = 0U; i < sizeof(lats) / sizeof(lats[0]); ++i)
    {
        for (j = 0U; j < sizeof(hdgs) / sizeof(hdgs[0]); ++j)
        {
            app_geo_point_t self = mk_self(lats[i], 116.4, 100.0f);
            app_geo_point_t mid;
            app_geo_point_t out;
            int32_t         back = (hdgs[j] + 18000) % 36000;
            double          north;
            double          east;

            memset(&mid, 0, sizeof(mid));
            memset(&out, 0, sizeof(out));
            coord_compute_target(&self, 3000.0f, hdgs[j], 0, &mid);
            assert(mid.valid);
            coord_compute_target(&mid, 3000.0f, back, 0, &out);
            assert(out.valid);
            offset_m(&self, &out, &north, &east);
            assert(fabs(north) < RT_TOL_M);
            assert(fabs(east) < RT_TOL_M);
            assert(fabsf(out.altitude_m - self.altitude_m) < 1e-3f);
        }
    }
}

/* 极点附近 cos(φ)→0 必须拒绝解算（否则除零/无穷经度） */
static void test_pole_guard(void)
{
    const double poles[] = { 90.0, -90.0 };
    size_t       i;

    for (i = 0U; i < 2U; ++i)
    {
        app_geo_point_t self = mk_self(poles[i], 0.0, 0.0f);
        app_geo_point_t out;

        memset(&out, 0, sizeof(out));
        out.valid = true; /* 预置为真，确认失败路径会清除 */
        out.latitude = 12345.0;
        coord_compute_target(&self, 1000.0f, 9000, 0, &out);
        assert(!out.valid);
        assert(out.latitude == 12345.0); /* 失败时不写输出 */
    }
}

/* coord_get_self：定位有效性与 2.5s 超时判据 */
static void test_get_self(void)
{
    app_geo_point_t p;
    uint32_t        base;

    /* 未收到 GGA（tick_gga == 0） */
    memset(&stub_fix, 0, sizeof(stub_fix));
    stub_fix.fix_quality = GNSS_FIX_GNSS;
    memset(&p, 0, sizeof(p));
    p.valid = true;
    assert(!coord_get_self(&p));
    assert(!p.valid);

    /* 收到 GGA 但定位无效 */
    stub_fix.tick_gga = tick;
    stub_fix.fix_quality = GNSS_FIX_INVALID;
    p.valid = true;
    assert(!coord_get_self(&p));
    assert(!p.valid);

    /* 有效定位 */
    stub_fix.latitude = 48.1173;
    stub_fix.longitude = 11.5167;
    stub_fix.altitude_m = 545.4f;
    stub_fix.fix_quality = GNSS_FIX_GNSS;
    stub_fix.tick_gga = tick;
    assert(coord_get_self(&p));
    assert(p.valid);
    assert(p.latitude == 48.1173);
    assert(p.longitude == 11.5167);
    assert(p.altitude_m == 545.4f);

    /* 超时边界：2499ms 仍有效，2500ms（APP_GNSS_TIMEOUT_MS）判为过期 */
    base = tick;
    stub_fix.tick_gga = base;
    tick = base + 2499U;
    assert(coord_get_self(&p));
    tick = base + 2500U;
    assert(!coord_get_self(&p));
    assert(!p.valid);

    /* 时钟回绕：tick_gga 接近 UINT32_MAX 时差值仍按无符号回绕计算 */
    tick = 10U;
    stub_fix.tick_gga = UINT32_MAX - 100U; /* 距今 111 tick */
    assert(coord_get_self(&p));

    assert(snapshot_calls == 6U);
}

int main(void)
{
    test_north_step();
    test_east_step();
    test_pitch_split();
    test_heading_quadrants();
    test_round_trip();
    test_pole_guard();
    test_get_self();

    assert(critical_depth == 0U);
    assert(critical_enters == critical_exits);

    puts("app_coord WGS84 target solve: PASS");
    return 0;
}
