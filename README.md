# MiG-15bis RC EDF 航模参数化 CAD 与 3D 气动/机动仿真工程

本仓库包含 **MiG-15bis 1:10（翼展 1008 mm）与 1.3 米翼展（1300 mm）RC 涵道喷气航模** 的完整参数化 3D CAD 生成脚本、STEP 装配体、耦合 3D 涡格法（VLM）+ 低雷诺数粘性气动求解器、高清工程 PDF 报告，以及免安装交互式 3D 气动仿真网页工具。

---

## 视觉预览

### 1. v5 参数化 CAD（顶部可拆磁吸大盖板 + 敞开式电池/飞控舱 + 7 处 Ø3mm 碳管同心合页）
![MiG-15bis v5 Overview](docs/images/MiG15_v5_Page1_Overview.png)
![MiG-15bis v5 Top Hatch & Battery/FC Bay](docs/images/MiG15_v5_Page2_TopHatchBay.png)

### 2. 1.0m 与 1.3m 翼展气动曲线、气动中心（AC/NP）与最佳效率诊断
![MiG-15bis 1.0m Aero Curves](docs/images/MiG15_v5_Aero_Page1_Curves.png)
![MiG-15bis 1.3m Wingspan Comparison](docs/images/MiG15_1300mm_Aero_Page1_Comparison.png)

---

## 目录结构

```text
20261227-mig15/
├── cad/                                      # 参数化 3D CAD 与 STEP 装配体
│   ├── build_mig15.py                        # CadQuery v5 生成脚本（27 个独立命名零件）
│   ├── render_v5_details.py                  # PyVista + ReportLab 5 页细节图渲染脚本
│   ├── MiG15_RC_Model_v5_TopHatch.stp        # v5 完整 STEP 装配体（0 无效实体）
│   └── mechanics_spec.json                   # 舵机/拉杆/合页/顶盖精确坐标规格
├── aero/                                     # 3D 涡格法 (VLM) + 低雷诺数粘性气动仿真
│   ├── aero_solver.py                        # 1:10 (1008 mm) 气动、稳定性与机动过载求解器
│   ├── aero_solver_1300.py                   # 1.3m (1300 mm) 加长翼 vs 等比放大求解器
│   ├── render_aero_report.py                 # 1.0m 2 页气动诊断报告生成脚本
│   ├── render_aero_report_1300.py            # 1.3m 2 页气动与效率报告生成脚本
│   ├── aero_results.json / aero_summary.csv  # 1.0m 气动仿真数据
│   └── aero_results_1300.json / _1300.csv    # 1.3m 气动仿真数据
├── web_simulators/                           # 免安装单文件交互式 3D 气动可视化应用
│   ├── MiG15_v5_Aero_Maneuver_Sim.html       # 1.0m 交互式 3D 气动与机动仿真
│   └── MiG15_1300mm_Aero_Sim.html            # 1.3m 交互式 3D 变形气动与效率仿真
├── reports/                                  # 高清 PDF 工程图纸与气动报告
│   ├── MiG15_RC_Model_v5_Details.pdf         # 5 页 CAD 细节与 1:10 三视图
│   ├── MiG15_v5_Aero_Optimization_Report.pdf # 2 页 1.0m 气动曲线与 5 项优化方案
│   └── MiG15_1300mm_Aero_Report.pdf          # 2 页 1.3m 两种构型与最佳效率报告
└── docs/images/                              # 高清展示图
```

---

## 核心技术规格总览

### A. v5 CAD 结构亮点（1:10，翼展 1008 mm / 机身 875 mm）
- **顶部快拆磁吸大盖板**：开口 `357 × 88 mm`（`X = 128..485 mm`，`Z = 51 mm` 水平分型，`0.8 mm` 缝隙），前端 `18 mm` 定位插舌 + 4 对 `Ø8 × 3 mm` 强磁锁扣，座舱盖内部等壁厚掏空。
- **敞开式电池与飞控舱**：净空 `338 × 76 × 60–98 mm`，全平底板（`Z = +14 mm`），配 3 对 `22 × 4.5 mm` 电池魔术贴穿槽及 `30.5 × 30.5 (M3)` / `20 × 20 (M2)` 飞控安装孔；中前段 S 形平滑下沉 70 mm 涵道彻底避让设备舱底板与 `Ø8 mm` 碳管主梁。
- **7 处 `Ø3.0 mm` 碳管同心合页 + 外置无干涉三孔舵角**：左/右副翼、左/右襟翼、左/右独立升降舵、方向舵全部预钻 `Ø3.2 mm` 同心穿孔与 `0.75 mm` 径向避让槽，外置舵角 100% 坐于活动舵面蒙皮上，数学验证 `±40°` 零干涉。
- **7 枚 9g 通用舵机平埋槽 + 机内暗线通道**：翼内与垂尾暗线全部汇入设备舱后侧壁。

### B. 气动仿真与最佳效率对比（优化后）

| 指标 | 1.0m 优化版（70 涵道, 1.50 kg） | 1.3m 仅加长机翼（70 涵道, 1.65 kg） | 1.3m 整机等比放大（90 涵道, 2.80 kg） |
| :--- | :---: | :---: | :---: |
| **翼展 / 展弦比 AR** | `1008 mm` / `5.05` | **`1300 mm` / `6.51`** | `1300 mm` / `5.05` |
| **机翼 AC / 全机 NP** | `453 / 485 mm` | `498 / 529 mm` | `584 / 627 mm` |
| **黄金重心 CG（11.5% SM）** | `461 mm` | `505 mm` | `596 mm` |
| **最佳滑翔（最大配平 $L/D$）** | `13.5 m/s · 8.1°` (`9.22`) | **`12.5 m/s · 7.5°` (`10.72`)** | `14.5 m/s · 7.6°` (`9.64`) |
| **涵道最远航程（最低 Wh/km）** | `15.0 m/s · 6.0°` (`1.08`) | **`13.5 m/s · 6.1°` (`1.06`)** | `15.5 m/s · 6.4°` (`1.91`) |
| **涵道最长留空（最低电功）** | `12.5 m/s · 9.8°` (`53.0 W`) | **`11.0 m/s · 10.5°` (`47.1 W`)** | `13.0 m/s · 10.2°` (`99.0 W`) |
| **平飞极速 / 持续盘旋过载** | `44.2 m/s` / `7.89 G` | `42.7 m/s` / **`8.69 G`** | **`49.5 m/s`** / `8.54 G` |

---

## 本地运行方式

1. **直接体验交互式 3D 仿真**：用任意现代浏览器双击打开 `web_simulators/MiG15_v5_Aero_Maneuver_Sim.html` 或 `web_simulators/MiG15_1300mm_Aero_Sim.html`。
2. **重新运行气动求解与报告生成**：
   ```bash
   pip install numpy scipy matplotlib reportlab
   python3 aero/aero_solver.py
   python3 aero/aero_solver_1300.py
   ```
3. **重新生成参数化 CAD 模型（STEP）**：
   ```bash
   pip install cadquery pyvista trimesh
   python3 cad/build_mig15.py
   ```
