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

for opt in 0 2; do
    "${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -O"$opt" \
        -DENABLE_HEATER_SCHEDULE=1 \
        -I"$root/tests/adc/stubs" -I"$root/inc/app" -I"$root/inc/bsp" \
        -I"$root/inc/device" -I"$root/tests/app/stubs" \
        "$root/tests/thermal/test_thermal_schedule.c" \
        "$root/src/app/app_thermal.c" \
        -o "$build/thermal$opt.exe"
    "$build/thermal$opt.exe"
done
