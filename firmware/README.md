# 固件说明（STM32F103C8T6）

本目录提供开源整理的 **`stm32_v2cn/`** Keil uVision5 闭环控制工程（15 个 C 模块，基于 Cortex-M3 `STM32F103C8T6`），包含双路编码器里程计、感为 V3.6 八路灰度驱动、三路 VL53L1X 分时重编址 I²C 驱动、AT8236 电机 PWM 驱动、级联速度/航向闭环、终点横线急刹以及 UART 遥测模块。

> **版本说明**：答辩 PPT 中提到的竞赛部署版（V8）与 `stm32_v2cn` 基线在驱动板接线（D157B 集成稳压 vs 分立 MP1584EN）及部分引脚映射上存在差异；仓库内保留的完整工程为经过 GCC 链接与 MuJoCo 1000 Hz SIL 验证的 `stm32_v2cn` 基线源码，实车接线请同步核对 [hardware/README.md](../hardware/README.md) 与 [`docs/data/hardware.json`](../docs/data/hardware.json)。

## 目录结构（`stm32_v2cn/`）

- `Project.uvprojx` — Keil MDK5 工程文件（启用 MicroLIB）
- `User/` — `main.c`、`Cascade_Control_CN.c/.h`、中断与外设配置
- `Hardware/` — 外设驱动层
  - `Board_Config_CN.h` — 板级参数与引脚定义
  - `Ganwei_Gray8.c/.h` — 感为八路灰度 I²C 读取与归一化重心计算
  - `VL53L1X_TriBus_CN.c/.h` — 三颗 VL53L1X XSHUT 动态改址（`0x30 / 0x31 / 0x32`）与测距采样
  - `Encoder_Odometry_CN.c/.h` — 双轮霍尔编码器测速与差速里程计
  - `Motor_AT8236.c/.h` — 20 kHz 慢衰减 PWM 输出与电压限幅保护
  - `I2C_DualBus.c/.h`、`OLED_SSD1306.c/.h`、`Power_ADC.c/.h`、`Telemetry_UART_CN.c/.h`
  - `US100_Sonar.c/.h`、`Servo_ES08MD.c/.h`（可选预留模块）
- `System/` — `SysTick_Task.c/.h`、`Delay.c/.h`
- `Library/`、`Start/` — STM32F10x 标准外设库与 CMSIS 启动文件

## 关键控制与保护参数

| 参数 | 实车/仿真对齐值（D157B 版） | V2-CN 工程基线 |
| --- | --- | --- |
| 主控芯片 | STM32F103C8T6 (72 MHz, Cortex-M3) | STM32F103C8T6 (72 MHz, Cortex-M3) |
| 车轮直径 / 轮距 | `Ø48 mm` / `142 mm`（模型假设） | `Ø48 mm` / `142 mm` |
| 导航 / 速度环周期 | `5 ms` 导航 / `1 ms` 编码器闭环 | SysTick 定时任务调度 |
| 测距采样周期 | `20 ms`（三颗 VL53L1X，`±60°`） | 三路 I²C 轮询，动态改址 |
| PWM 上限保护 | `2520 / 3600`（`70%`） | `≤ 68.1%`（保护 MG310 电机） |
| 堵转与终点保护 | `600 ms` 软堵转 / 终点跨线制动 | `600 ms` 软堵转 / `STOP_ON_CROSSBAR_FINISH` |

## 实车引脚对照（D157B v1.34 接线）

| 外设 | 信号 | STM32F103C8T6 引脚 | 说明 |
| --- | --- | --- | --- |
| 感为 V3.6 灰度 | SCL / SDA | `PB12` / `PB13` | I²C 地址 `0x4C`，5V 供电 |
| VL53L1X ×3 | SCL / SDA | `PA6` / `PA7` | 3.3V 总线，地址 `0x30 / 0x32 / 0x34` |
| VL53L1X ×3 | XSHUT (L/C/R) | `PA0` / `PA1` / `PA4` | 三根独立开漏控制脚 |
| D157B 电机驱动 | PWM (AIN1/2, BIN1/2) | `PB6 / PB7 / PB8 / PB9` | 电机 A = 左，B = 右 |
| 双轮编码器 | E1A/E1B, E2A/E2B | `PA15 / PB3 / PB4 / PB5` | 供电由 6P 电机口提供 |
| 电池电压采样 | ADC | `PA2` | D157B 板载 `100kΩ/10kΩ` 分压（1/11） |
| US-100（预留） | TX / RX | `PB11` / `PB10` | UART 9600，当前演示未接线 |

## 编译与烧录提示

1. 使用 **Keil uVision5** 打开 `stm32_v2cn/Project.uvprojx`，确认目标芯片为 `STM32F103C8` 并勾选 `Use MicroLIB`。
2. 也可在本地配合 `simulation/scripts/verify_firmware_full_link.py` 使用 GCC 进行跨平台语法与符号链接校验。
3. 首次烧录或改接线后务必**架空驱动轮**，先用万用表确认 `12V / 5V / 3.3V` 单源正常，再核对左右轮转向与编码器极性。
