# CJ40076 激光测距仪固件

基于国民技术 **N32G4FRHEQ7**（Cortex-M4F，512K Flash / 144K RAM）的激光测距仪固件，
运行 **FreeRTOS** 实时操作系统。

## 功能概述

- **四种测量模式**：单次、连续、多功能（含目标坐标解算）、测试
- **电子罗盘姿态**：航向与俯仰角，0.01° 分辨率，支持三型号罗盘
- **GNSS 定位**：NMEA 解析，本机坐标显示与目标坐标/高程投影
- **极低温自适应加热**：-40℃ 环境下屏幕加热闭环，带电池电压保护
- **段码屏显示**：P1237 段码 LCD，F/E 目标交替、经纬度交替
- **参数持久化**：测量计数与补偿值掉电保存（Flash + CRC16 校验）
- **电池管理**：电压分档、欠压自动关机、低电闪烁报警

## 硬件配置

| 项目 | 配置 |
|---|---|
| MCU | N32G4FRHEQ7（Cortex-M4F，512K Flash / 144K RAM） |
| 显示 | P1237 段码屏（四线串行移位 + TIM3 FR 交流方波） |
| 测距 | TFC-03D 小型激光测距机（UART6 重映射 PB0/PB1，115200，PB3 按需供电） |
| 罗盘 | JY901B / MCP406 / MCG505 三选一（USART2，编译期选择；JY901B 9600，其余 115200） |
| GNSS | BV-220 模块（USART1，115200，仅解析 GGA @10Hz） |
| 加热 | 3.5Ω 加热丝（TIM4_CH1 PWM，10kHz） |
| 采样 | 电池分压 PA0、NTC 热敏 PA1（ADC1 软件触发） |
| 按键 | 电源键 PA5、模式键 PA4（上拉输入，低有效） |

## 系统架构

### 应用层 `src/app`

| 文件 | 职责 |
|---|---|
| `app.c` | 核心调度器：4 大任务、模式切换、供电策略、看门狗协同 |
| `app_measure.c` | 测距轮次状态机（非阻塞、可取消） |
| `app_attitude.c` | 罗盘姿态 + 主控安装补偿叠加 |
| `app_coord.c` | 目标经纬度/高程投影解算 |
| `app_display.c` | LCD 业务渲染（段码映射、F/E 与经纬度交替） |
| `app_key.c` | 按键消抖、单击/长按/多击/双键组合状态机 |
| `app_calib.c` | 三型号硬件校准与 PIt/HIt/HEr 补偿页 |
| `app_power.c` | 电池监测、欠压保护、软关机流程 |
| `app_thermal.c` | 极低温加热闭环（温度分档 + 电压滞环） |
| `app_store.c` | Flash 参数区（magic + CRC16） |

### 设备层 `src/device`

| 文件 | 职责 |
|---|---|
| `dev_ranger.c` | TFC-03D 协议帧收发与校验和（兼容 DYC-15A 协议 2） |
| `dev_compass.c` | 三型号罗盘协议解析、校准命令序列 |
| `dev_gnss.c` | NMEA0183 行解析与异或校验 |
| `dev_display.c` | P1237 段码屏移位驱动 |
| `dev_display_map.c` | 段码真值表（数码管位/符号 → Y 引脚） |
| `dev_storage.c` | 片上 Flash 存储设备 |
| `dev_key.c` | 按键 GPIO 初始化与瞬时电平采样 |
| `dev_heater.c` | 加热丝执行器（PWM 封装） |

### BSP 层 `src/bsp`

`bsp_adc.c`（采样+滤波）、`bsp_uart.c`（三路串口，RX 中断环形缓冲）、
`bsp_flash.c`、`bsp_gpio.c`、`bsp_power.c`（外设独立供电）、
`bsp_pwm.c`、`bsp_timer.c`、`bsp_iwdg.c`

### 公共层 `src/common`

`rtt_log.c` / `rtt_log.h` —— SEGGER RTT 上行通道 + 模块化调试日志（详见下节）

## 任务模型

4 个业务任务由 `T_BOOT` 创建后自删除，看门狗采用**协同打卡**机制。

| 任务 | 优先级 | 周期 | 职责 |
|---|---|---|---|
| `T_KEY` | 4 | 10ms | 按键扫描与事件分发、供电策略、罗盘/校准推进 |
| `T_SENS` | 3 | 10ms | 测距轮询、姿态更新、GNSS 解析、结果发布 |
| `T_DISP` | 2 | 100ms | 屏幕渲染；内部 1s 步进热管理 |
| `T_PWR` | 1 | 500ms | 4 任务健康打卡判定后喂狗、电池检查 |

**看门狗**：独立看门狗 2500ms 超时。仅当 4 个任务都在周期内打卡，`T_PWR` 才喂狗；
任一任务卡死后停止喂狗，硬件 2.5s 后强制复位。

**关机**：长按电源键 3s 触发。先挂起其他任务并锁存关机标志，保存计数、
关闭外设供电，最后释放电源保持引脚。

## 测量模式

| 模式 | 触发 | 行为 |
|---|---|---|
| 单次 SINGLE | 电源键短按 | 单次测距，重按重新发起 |
| 连续 CONT | 电源键短按（在连续模式） | 立即测一轮，之后每 8s 一轮，电源键停止 |
| 多功能 MULTI | 单击模式键切换 | 单次测距 + 罗盘 + GNSS 目标坐标解算 |
| 测试 TEST | 单击模式键切换 | 每 12s 一轮，用于产线/测试核验 |

一轮结束判据：末帧后静默 200ms；3s 无回包判超时（发布无目标）。

## 按键操作

| 操作 | 功能 |
|---|---|
| 电源键短按 | 触发测量 / 停止（连续、测试模式） |
| 电源键长按 3s | 关机 |
| 模式键单击 | 切换测量模式 |
| 模式键三击 | 计数清零并立即写 Flash |
| 模式键 4/5/7 击 | 进入 HEr / 磁场校准 / PIt 补偿页 |
| 模式键 6 击 | 结束磁场校准 |
| 模式键 8/9 击 | 加速度校准 / 角度参考（**仅 JY901B**，其余型号忽略） |
| 模式键 10 击 | 恢复出厂并恢复主机默认补偿 |
| 校准页双键长按 1s | PIt → HIt 切页 / 保存退出 |
| 校准页短按 | 电源键 +0.1°、模式键 -0.1°；按住 800ms 后每 100ms 连发 |

## 极低温加热策略

针对 -40℃ + ICR18650 电池特性设计：

- **温度分档**（带 ±0.5℃ 滞环）：>15.5℃ 关闭 / 0~15℃ 保温 15% /
  -5~0℃ 快速升温 35% / <-5.5℃ 极寒 20~40%（按电压自适应）
- **电压滞环**：带载电压 <3150mV 切断加热，回升到 ≥3300mV 才恢复，
  防止低温下加热打嗝
- **冷启动自热**：<-5℃ 且电压偏低（<3500mV）时先 10% 小电流自热 10s，
  再升档。该状态每次重新进入都会重新计时（电压回升后再跌落、被电压保护
  切断后恢复、温度降回极寒区），不是每次上电只触发一次
- **测距避让**：测距轮次中加热强制降至 10%，避免激光与加热丝同时拉载
  导致电池电压崩塌（温度已高于关闭门限时维持关闭，不凭空点亮加热丝）

## 电池管理

| 档位 | 门限 | 显示 |
|---|---|---|
| 4 | ≥3950mV | 满格（框 + 3 格条） |
| 3 | ≥3750mV | 2 格条 |
| 2 | ≥3550mV | 1 格条 |
| 1 | <3550mV | 仅外框，1Hz 闪烁报警 |

低于 **3000mV** 自动关机，防止单节锂电池过放。分档判定带 30mV 回差，
避免临界点抖动跳格。

## 调试日志（RTT）

调试日志经 SEGGER RTT 通道 0 输出，用 J-Link RTT Viewer 查看，无需额外串口。

### 总开关自动判定

| 构建类型 | `ENABLE_DEBUG_LOG` | 效果 |
|---|---|---|
| Debug | 1 | 全部日志输出，Flash 约 +13KB |
| Release | 0 | **全部编译剔除**，零 Flash/RAM/时间开销 |

由 `CMakeLists.txt` 按构建类型经生成器表达式注入；脱离 CMake 编译时按
`NDEBUG` 兜底推断。

### 输出格式

```
[模块][级别] 消息
[MEAS][I] round 3 done: silence frames=5 n=12.345m f=-- t=1420ms
[RANG][D] rx: EE 16 06 03 02 04 B2 01 ...
```

### 模块化过滤

`LOG_MOD_ENABLED` 位掩码控制输出类别，默认全开。分两组：

**模块位**（按文件归属的生命周期与状态日志）
`LOG_MOD_APP` / `MEAS` / `RANGER` / `ATT` / `GNSS` / `PWR` / `THERM` / `STORE` / `CALIB` / `BSP`

**设备数据位**（三路通讯设备的原始收发与解析数据）
`LOG_MOD_CMPS_RAW` / `CMPS_PARSED` / `RANGER_RAW` / `RANGER_PARSED` / `GNSS_RAW` / `GNSS_PARSED`

设备数据位是模块位之下的细分，两者同时置位才输出。配置示例：

```c
/* 只看测距与罗盘模块 */
#define LOG_MOD_ENABLED (LOG_MOD_MEAS | LOG_MOD_RANGER | LOG_MOD_ATT)

/* 只看 GNSS 原始 NMEA 语句 */
#define LOG_MOD_ENABLED (LOG_MOD_GNSS | LOG_MOD_GNSS_RAW)

/* 关掉罗盘原始字节，其余全开 */
#define LOG_MOD_ENABLED (LOG_MOD_ALL & ~LOG_MOD_CMPS_RAW)
```

另有级别阈值 `LOG_LEVEL`（DEBUG < INFO < WARN < ERROR）。原始数据走 DEBUG 级、
解析数据走 INFO 级，抬高阈值可快速屏蔽高频噪声。

各 `.c` 文件在包含头文件前定义本文件的标签与模块位：

```c
#define LOG_TAG    "MEAS"
#define LOG_MOD_ID LOG_MOD_MEAS
#include "rtt_log.h"
```

> **注意**：日志格式化（`vsnprintf`）耗时较长，禁止在临界区内调用。
> 罗盘解析全程位于临界区，故采用"临界区内暂存、退出后打印"的方式。

## 编译

### 环境要求

- `arm-none-eabi-gcc` 工具链
- CMake ≥ 3.20
- Ninja

### 构建命令

```bash
# Debug（日志全开）
cmake -S . -B build_Debug -G Ninja \
      -DCMAKE_BUILD_TYPE=Debug \
      -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake
cmake --build build_Debug --parallel

# Release（日志剔除，用于发布）
cmake -S . -B build_Release -G Ninja \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake
cmake --build build_Release --parallel
```

产物：`CJ40076.elf` / `.hex` / `.bin`，并输出 Flash/RAM 占用。

### 编译期配置项

| 选项 | 默认 | 说明 |
|---|---|---|
| `COMPASS_MODEL` | `MCG505` | 罗盘型号：`JY901B` / `MCP406` / `MCG505` |
| `ENABLE_PRINTF_FLOAT` | ON | 启用 `%f` 浮点格式化（链接 `_printf_float`） |
| `N32_USE_FPU` | ON | Cortex-M4F 单精度 FPU |
| `N32_FLOAT_ABI` | `hard` | 浮点 ABI |

```bash
# 切换罗盘型号
cmake -S . -B build_Debug -G Ninja -DCMAKE_BUILD_TYPE=Debug \
      -DCOMPASS_MODEL=JY901B \
      -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake
```

### VS Code 任务

`.vscode/tasks.json` 提供：Debug/Release 配置与构建、J-Link 烧录、
J-Link RTT Viewer 启动。

### 烧录与调试

```bash
JLink.exe -NoGui 1 -CommandFile .vscode/jlink_flash_debug.jlink
```

## 测试

主机端单元测试，共 11 个套件，无需硬件，覆盖三个罗盘型号与多个 tick 频率。

```bash
# 全部套件
tests/run_all.sh

# 单个套件
tests/adc/run.sh          # ADC 滤波/换算/温控
tests/app/run.sh          # 校准状态机、存储、关机
tests/battery/run.sh      # 电池分档、回差、欠压关机
tests/compass/run.sh      # 罗盘协议（3 型号 × 2 tick 频率）
tests/coord/run.sh        # 目标坐标/高程解算（WGS84）
tests/display/run.sh      # 显示范围回归
tests/gnss/run.sh         # NMEA 解析与定位快照
tests/key/run.sh          # 按键事件状态机
tests/measurement/run.sh  # 测距轮次状态机
tests/runtime/run.sh      # 启动顺序与任务心跳
tests/thermal/run.sh      # 加热分档、预热、排程
```

需要指定编译器时：`CC=/path/to/gcc tests/run_all.sh`

## 项目结构

```
├── CMakeLists.txt
├── cmake/
│   └── arm-none-eabi-gcc.cmake     # 工具链定义
├── linker/
│   └── n32g4fr_flash.ld.in         # 链接脚本模板
├── inc/
│   ├── app/                        # 应用层头文件
│   ├── bsp/
│   ├── common/                     # rtt_log.h
│   ├── config/                     # FreeRTOSConfig.h
│   ├── device/
│   ├── system/
│   └── main.h
├── src/
│   ├── app/
│   ├── bsp/
│   ├── common/                     # rtt_log.c
│   ├── device/
│   ├── system/                     # 中断向量、syscalls
│   └── main.c
├── tests/                          # 主机端测试（11 套件）
├── docs/                           # 软件工程文档（V1.0.0 文档集）
├── hardware/                       # 硬件原理图、引脚与外设手册
├── .vscode/                        # 构建/烧录/RTT 任务
└── vendor/
    ├── FreeRTOS-Kernel/            # V11.3.0
    └── Nations.N32G4FR_Library.2.6.0/
```

## 许可证

本项目使用 [Apache-2.0](LICENSE) 许可证。
