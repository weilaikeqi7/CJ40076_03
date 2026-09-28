#!/usr/bin/env bash
# 电池分档 / 回差 / 欠压关机回归测试
#
# 全部桩取自 tests/app/stubs（含 FreeRTOS.h / task.h / bsp_adc.h / rtt_log.h）。
# 不再单设 tests/battery/stubs，避免同一份桩在多个套件里重复维护而漂移。
#
# 包含顺序说明：tests/app/stubs 必须排在 inc/bsp 之前。
# app_power.c 会 include "bsp_adc.h"，生产版本需要厂商 SDK 的 n32g4fr.h，
# 主机端无法提供；app 测试桩提供了极简 bsp_adc.h（只声明 bsp_battery_mv），
# 正是本测试需要的最小接口，故让桩优先命中。其余 bsp_*.h（gpio/iwdg 等）
# 从 inc/bsp 正常取用。
# __NOP() 由 tests/app/stubs/FreeRTOS.h 提供（app_power.c 关机死循环里用到）。
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
build="$(mktemp -d)"
trap 'rm -rf -- "$build"' EXIT

for opt in 0 2; do
    "${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -O"$opt" \
        -I"$root/tests/app/stubs" \
        -I"$root/inc/common" -I"$root/inc/app" -I"$root/inc/device" -I"$root/inc/bsp" \
        "$root/tests/battery/test_battery.c" \
        "$root/src/app/app_power.c" \
        -o "$build/battery_O$opt.exe"
    "$build/battery_O$opt.exe"
done
