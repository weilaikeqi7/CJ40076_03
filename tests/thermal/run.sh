#!/usr/bin/env bash
# 低温验证加热排程测试：以 -DENABLE_HEATER_SCHEDULE=1 编译被测模块
#
# 包含顺序说明：inc/bsp 必须排在 tests/app/stubs 之前，
# 否则 app_thermal.c 会取到 app 测试用的极简 bsp_adc.h 桩
# （其中没有 bsp_ntc_temperature_c10 / BSP_TEMP_INVALID）。
# tests/app/stubs 放最后，仅用于提供 rtt_log.h 桩。
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
build="$(mktemp -d)"
trap 'rm -rf -- "$build"' EXIT

# 排程测试只关心窗口闸门，固定开排程；自热测试与排程无关，两种设置都跑一遍，
# 确认自热状态机在量产配置（排程关）与验证配置（排程开）下行为一致。
for opt in 0 2; do
    for spec in "test_thermal_schedule:1" "test_thermal_prewarm:0" "test_thermal_prewarm:1"; do
        name="${spec%%:*}"
        sched="${spec##*:}"
        "${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -O"$opt" \
            -DENABLE_HEATER_SCHEDULE="$sched" \
            -I"$root/tests/adc/stubs" -I"$root/inc/app" -I"$root/inc/bsp" \
            -I"$root/inc/device" -I"$root/tests/app/stubs" \
            "$root/tests/thermal/$name.c" \
            "$root/src/app/app_thermal.c" \
            -o "$build/${name}_sched${sched}_O${opt}.exe"
        "$build/${name}_sched${sched}_O${opt}.exe"
    done
done
