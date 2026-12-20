# 硬件、机械图纸与接线说明

本目录收录了实车终版与 V2-CN 窄体工程版的激光切割 DXF、3D 打印 STL / 3MF、整车 GLB 模型、BOM 采购清单和完整接线规范。

- **在线交互查看**：打开 [3D 交互拆装与技术手册](https://yellowsubmariner.github.io/SCUT-ChineseCarCanFly/) 可旋转缩放整车、拖动爆炸分解滑块并查看各部件参数。
- **尺寸对照**：比赛硬性上限为 `250 × 200 × 200 mm`。终版模型外包络为 `226.8 × 171.0 mm`；V2-CN Rev6 工程基线实测外包络 `218.4 × 161.0 × 93.9 mm`。

| 实车前视（粉色三向测距支架） | 整车 3D 装配渲染 |
| :---: | :---: |
| ![实车前视照片](../docs/images/car-front.jpg) | ![整车 3D 渲染图](../docs/images/render-assembled.jpg) |

## 目录索引

- **`dxf/`** — 激光切割板材图纸
  - `Rev6.1_bottom_216x124_acrylic3mm.dxf` / `Rev6.1_upper_134x124_acrylic3mm.dxf`（终版 3 mm 亚克力双层板）
  - `V2CN_Bottom_Plate_2p0mm_FR4.dxf` / `V2CN_Upper_Deck_1p6mm_FR4.dxf`（FR4 工程基线板）
- **`print/`** — 3D 打印结构件
  - `Rev6_1_Print_Parts.3mf`、`Ganwei_V36_Adapter_Rev1.3mf` / `.stl`
  - `tof_60deg_mount.stl`（±60° 三向测距支架）、`gray_bridge_left.stl` / `gray_bridge_right.stl`
  - `Battery_Cradle_3S_CN.stl`、`Motor_Dual_Cradle_6p0mm.stl`、`ToF_Triple_Mount_3p5deg_CN.stl`、`US100_MG90S_Pan_Bracket.stl`
- **`cad/`** — 装配体与工程蓝图
  - `car_assembly.glb`（455 KB，可用于 Blender / Three.js / 在线查看器）
  - `assembly.json`、`V2_CN_Assembly.scad`、`V2_CN_Engineering_Blueprint_1to1.png`
- **文档与清单**
  - [`bom.csv`](bom.csv) — 终版外购件估算清单（¥241）
  - [`bom_v2cn_full.csv`](bom_v2cn_full.csv) — V2-CN 全套含紧固件/备件清单（¥298）
  - [`pinout_v2cn.md`](pinout_v2cn.md) — V2-CN 电源轨与上电检查清单

![V2-CN 1:1 激光切割工程蓝图](cad/V2_CN_Engineering_Blueprint_1to1.png)

## 实车完整接线图（D157B v1.34）

终版实车采用 **轮趣 D157B 双路 AT8236 驱动板**（自带 `5V / 3.3V` 稳压与 `100 kΩ / 10 kΩ` 电池分压采样接入蓝板 `PA2`），并通过分线母头实现单源供电与星型共地。

![实车完整接线图（D157B + 蓝板 + 感为灰度 + 3×VL53L1X + US-100）](../docs/images/wiring.jpg)

![感为 V3.6 八路灰度传感器正面实拍](../docs/images/ganwei-v36-front.jpg)

### 感为 V3.6 跳线与上电核对

- **I²C 地址**：`SCL` / `SDA` 跳线帽插上（5V 上拉）；`AD0` / `AD1` / `PULL` 不插，默认地址 `0x4C`。
- **电源隔离**：`5V` 与 `3.3V` 只允许单源供电（D157B 输出 5V 给蓝板与灰度，蓝板 3.3V 给三路 ToF），严禁并联反灌。
- **三路 VL53L1X 地址分配**：共享 `PA6`（SCL）/ `PA7`（SDA），通过独立 `XSHUT`（`PA0` / `PA1` / `PA4`）上电逐颗重编址为 `0x30 / 0x32 / 0x34`。
- **超声模块说明**：图纸中预留了 `US-100` 接口（`PB10 / PB11`），比赛与仿真演示版本未接入超声波输入。

## 外购件清单（¥241 估算）

来自 [`bom.csv`](bom.csv)（未计入沿用的 STM32F103C8T6 核心板与学院激光切割/3D 打印耗材）：

| 用途 | 型号 | 数量 | 单价 / 元 | 小计 / 元 |
| --- | --- | ---: | ---: | ---: |
| 循迹 | 感为 V3.6 八路灰度传感器 | 1 | 35 | 35 |
| 测距 | VL53L1X-V2 激光测距模块 | 3 | 13 | 39 |
| 驱动 | 轮趣 D157B（双 AT8236，带稳压） | 1 | 35 | 35 |
| 电机 | 轮趣 MG310（1:20，GMR 编码器） | 2 | 18 | 36 |
| 车轮 | 轮趣 48 mm 橡胶轮 | 2 | 2.5 | 5 |
| 支撑 | CY-12A 牛眼万向球 | 2 | 3.5 | 7 |
| 供电 | 轮趣 E326S 12 V 锂电池组（含充电器） | 1 | 59 | 59 |
| 辅料 | M3 铜柱螺丝、KCD1 开关、线束 | 1 套 | 25 | 25 |
| **合计** | **外购件估算** | — | — | **241** |

电池与传感器合计 `133 元`，占外购总成本的 **55.2%**。
