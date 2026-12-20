![SCUT-ChineseCarCanFly · 25大数据专业冠军 · 15.13 秒完赛](docs/images/hero.webp)

**SCUT-ChineseCarCanFly** 是我们在华南理工大学工程创新训练《重走古丝路》中制作的自动循迹避障小车（**25 大数据专业冠军 · 15.13 秒完赛**），组员为史启帆、刘淏铭、叶喆林、陈康、茆舒凯。双层亚克力车架、电池托架、电机座和粉色三向测距支架均由我们自行设计与加工，并配套 [在线 3D 交互拆装手册](https://yellowsubmariner.github.io/SCUT-ChineseCarCanFly/)。

[![左侧是装好的实车照片，右侧是赛道实跑录像](docs/images/run.webp)](docs/demo.mp4)

<sub>右侧是实车在丝路赛道上的试跑录像，点画面可看原声视频 · <a href="https://yellowsubmariner.github.io/SCUT-ChineseCarCanFly/">打开在线 3D 交互拆装手册</a></sub>

## 系统与控制流程

![感为八路灰度、三路 VL53L1X 激光测距与 156 路点车载地图输入 STM32F103C8T6，执行 EKF 地图判线、DWA 双圆绕障与 1 ms 双轮编码器速度闭环](docs/images/system.svg)

1. **赛道建图**　从 `3100 × 1000` 像素赛道扫描图（每像素 `2 mm`）沿黑线每隔约 `5 cm` 提取 **156 个路点**，保存坐标、航向和曲率写入主控。
2. **EKF 地图判线**　扩展卡尔曼滤波融合双轮编码器里程与八路灰度读数，将黑点投射到车载地图核对位置与朝向，排除“敦煌”等地名笔画误触发。
3. **DWA 双圆绕障**　三路 VL53L1X（正前 `0°` + 左右 `±60°`）以 `20 ms` 周期感知前方及侧向障碍；`5 ms` 导航周期推演 **21 条候选轨迹**并做双圆碰撞检测，偏置单障仿真通过率从 `76.8%` 提升至 **91.9%**。
4. **航向校验回线与停稳**　绕过障碍后核对车头航向与横向偏差并多帧确认，防止短暂横滑误判回线；接近终点后由电子手刹跨线停稳。

![MuJoCo D13R4 四障闭环回放，实时显示八路灰度、三路测距与左右目标轮速](docs/images/trace.webp)

[D13R4 整圈仿真记录](docs/data/result.json)（样本 `#72451519`）过线用时 **21.04 秒**（含起停 `22.72 s`），赛段 `40`、避障 `40`、停车 `20` 三项任务满分且四次绕障零接触；76 组场景主机与主控控制输出最大差值为 `0`。[控制对照与回线分析](docs/README.md#控制对照与仿真验证)

## 图纸、固件与资料

- **车架与接线**　[在线 3D 交互拆装](https://yellowsubmariner.github.io/SCUT-ChineseCarCanFly/) · [整车 GLB](hardware/cad/car_assembly.glb) · [亚克力 DXF](hardware/dxf) · [3D 打印件](hardware/print) · [完整接线与 BOM](hardware/README.md)
- **固件**　[STM32F103 固件说明](firmware/README.md) · [V2-CN 闭环工程](firmware/stm32_v2cn) · [主控入口](firmware/stm32_v2cn/User/main.c) · [级联控制](firmware/stm32_v2cn/User/Cascade_Control_CN.c)
- **仿真与验证**　[仿真与审计总览](simulation/README.md) · [MuJoCo SIL 脚本](simulation/scripts/run_authoritative_sim.py) · [3D 干涉校验](simulation/scripts/audit_3d_assembly_clash.py) · [L7 时序统计](docs/data/L7_timing_stats.csv)
- **答辩与展示**　[项目总结](docs/README.md) · [答辩 PPT（轻量版）](docs/presentation-lite.pptx) · [静态 PDF 备份](docs/report-backup.pdf) · [实车视频](docs/demo.mp4)

## 特别鸣谢

<table>
  <tr>
    <td width="60%" valign="middle">
      <p>特别感谢 <strong>袁苡瑞</strong> 同学以及人工智能专业第一名团队的开源项目 <a href="https://github.com/xinxiangchen/FlyingCar">xinxiangchen/FlyingCar</a>。</p>
      <p>本项目的 GitHub 主页界面与展示结构参考自 <a href="https://github.com/xinxiangchen/FlyingCar">FlyingCar</a>；更衷心感谢 <strong>袁苡瑞</strong> 同学在<strong>比赛前 12 个小时</strong>提供的那一块 <strong>IMU</strong>——如果没有那块 IMU，我们组将无法获得冠军。</p>
    </td>
    <td width="40%" align="center" valign="middle">
      <img src="docs/images/thanks-yuanyirui.jpg" alt="特别鸣谢袁苡瑞同学" width="320" />
    </td>
  </tr>
</table>

开源范围、第三方依赖与素材许可请见 [来源与许可](NOTICE.md)。
