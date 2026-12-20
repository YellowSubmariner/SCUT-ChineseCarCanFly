# 仿真验证与结构审计

本目录收录了 V2-CN 工程的 3D 装配干涉审计脚本、固件链接校验脚本、MuJoCo 闭环软件在环（SIL）测试脚本以及两份完整报告。

## 核心验证结果

| 验证项 | 内容 | 结果 |
| --- | --- | --- |
| **3D 装配零干涉 + 赛规包络** | 52 实体与光路 / 1,326 对布尔检查 | 全绿通过（`218.4 × 161.0 × 93.9 mm`，严守 `250 × 200 × 200 mm`） |
| **GCC 跨平台固件链接** | 15 个 C 模块全量编译与链接检查 | 零错误通过 |
| **主机与主控输出一致性** | 76 组相同输入场景对照 | 最大输出差值为 `0` |
| **MuJoCo D13R4 整圈回放** | 样本 `#72451519`（含四障） | 过线 `21.04 s`（含起停 `22.72 s`），赛段/避障/停车 `40/40/20`，零接触 |
| **L6 → L7 局部鲁棒性** | 三类路段 `1,920` 组相同摆位对照（`sync`） | 总计多通过 `66` 组；其中偏置单障 `76.8% → 91.9%`（`+58` 组） |

| 3D 装配干涉与尺寸包络检查 | MuJoCo SIL 闭环仿真验证 |
| :---: | :---: |
| ![52 件 1326 对 3D 零干涉投影图](reports/Assembly_Footprint_ClashCheck_V2CN.png) | ![MuJoCo 闭环仿真验证图](reports/MuJoCo_SIL_Authoritative_Verification.png) |

## 目录索引

- **`reports/`**
  - [`audit_and_rev2_fixes.md`](reports/audit_and_rev2_fixes.md) — Rev1 → Rev6 多轮独立审计与全量修复档案
  - [`sil_verification_report.md`](reports/sil_verification_report.md) — MuJoCo SIL 验证报告与实装采购前核对清单
  - `Assembly_Footprint_ClashCheck_V2CN.png`、`MuJoCo_SIL_Authoritative_Verification.png`
- **`scripts/`**
  - `run_authoritative_sim.py` — MuJoCo 闭环 SIL 主脚本
  - `audit_3d_assembly_clash.py` — 3D 布尔干涉与赛规尺寸硬断言
  - `verify_firmware_full_link.py` — 固件全模块链接校验
  - `verify_extended_physics_and_blueprint.py` — 物理场与蓝图核对
  - `fix_all_stls_trimesh.py` — STL 流形水密修复
  - `sil_bridge_v2cn.c` / `sil_bridge_v2pro.c` — C 固件与仿真桥接层

更多赛场实测与 D13R4 原始数据文件见 [`docs/data/`](../docs/data/)。
