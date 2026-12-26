# `kirch` — 纯 Rust AI 原生全闭环硬件 EDA 引擎

> **一个仅 `654 KB`、零第三方依赖的纯 Rust 单二进制文件**，一站打通：**声明式电路原理图 → 真 MNA SPICE 直流/交流/瞬态仿真 → 2/4 层 PCB 自动布局与 45° 自动布线 → GND 铺铜灌地与丝印避让 → ERC/DRC 体检自修复 → 直出送厂 Gerber/Excellon/BOM/CPL 与原生 KiCad 工程**。

[English README](README.md) · [竞品深度调研 (COMPETITOR_ANALYSIS.md)](COMPETITOR_ANALYSIS.md) · [性能与精度基准报告 (BENCHMARK_REPORT.md)](BENCHMARK_REPORT.md) · [全版本迭代日志 (ITERATION_LOG.md)](ITERATION_LOG.md)

---

## 核心特性与杀手级优势

传统硬件自动化不得不拼装庞大的异构工具链（`KiCad 6GB+` + `ngspice C` + `FreeRouting JVM` + `Python/Node 胶水脚本`）。**`kirch`** 将全部物理仿真、自动布线、光学渲染和制造导出全部用纯 Rust 标准库从零实现，编译成 **654.2 KB**（`release-lite`）的单一可执行文件，让 AI Agent 在 **300 毫秒内**一次性闭环验证电路“能不能通电、波形对不对、板子能不能直接打出来”。

- **极致轻量化零外部依赖**：`release-lite` (`fat LTO + strip`) 仅 **`654.2 KB`**（严格远低于 `<= 3.0 MB` 门槛），无 C++/ngspice/JVM/Python/Node/第三方 crate 依赖。
- **内置 40 种 IPC-7351 标准元件与物理封装库**：0402/0603/0805/1206 阻容、电解电容、电感、保险丝、普通/肖特基/齐纳二极管、LED、NPN/PNP/NMOS/PMOS、TO-252 功率管、运放、NE555、SOT-223/SOT-23-5 LDO、RP2040/ESP32/STM32 模块、BME280 I2C 传感器、USB-C、3.5mm 音频口、3225 晶振、轻触开关及多规格排针。
- **真物理 MNA SPICE 仿真内核**（拒绝一切模拟假数据）：
  - **DC 工作点与 DC 扫描**：Newton-Raphson + SPICE3 `pnjlim`（含严格 `NONCON` 收敛锁）+ Gmin/Source stepping；内置真实 Shockley 二极管/LED/齐纳、Ebers-Moll BJT、Shichman-Hodges Level-1 MOSFET、单极点轨钳位 OpAmp、压差与功率守恒 LDO 及 NE555 锁存振荡器物理模型。
  - **AC 频域小信号分析**：工作点线性化 + 复数 LU 求解 + 连续相位展开 + `-3 dB` 截止频率与相移精准提取（一阶 RC 与二阶 Sallen-Key 巴特沃斯误差 **< 0.1%**）。
  - **瞬态时域仿真**：后向欧拉 + 梯形法自适应步长积分，直接输出 Keysight 示波器风格多通道波形 PNG 与双联 Bode 图 PNG。
- **多层自动 PCB 布局、45° A* 拆线重布与阻焊渲染**：
  - 模拟退火低交叉布局（含 0°/90°/180°/270° 自动寻优与板边固定约束）。
  - 2 层/4 层 8 方向（45° octilinear）A* 自动布线器，严禁锐角转弯，支持电源宽线、USB 差分对并行引导、PathFinder 协商拥堵拆线重布与 DRC 校验的 90°→45° 倒角平滑。
  - GND 铺铜灌地（热焊盘十字桥 + 死铜孤岛清除）+ 丝印防压焊盘自动排布 + 激光平滑 SDF 绿油/黑油/蓝油沉金双面 PCB 渲染图 PNG。
- **完整工业制造与 AI 闭环**：
  - 直出标准 **RS-274X Gerber**、**Excellon `.drl` 钻孔**、JLCPCB 兼容 **BOM/CPL CSV**、以及原生 **`.kicad_sch` / `.kicad_pcb` / `.kicad_pro`**。
  - `eval --autofix` 硬件健康体检（ERC + 欧氏几何精确 DRC + SPICE 功耗与结温升估算 + 自动重布修复）。
  - **Slim 5 工具 MCP Server**（`kirch mcp`）：`kirch_compile`、`kirch_simulate`、`kirch_layout_route`、`kirch_eval`、`kirch_export`。

---

## 快速上手

### 1. 编译超轻单二进制（`654 KB`）

```bash
cargo build --profile release-lite
ls -lh target/release-lite/kirch
```

### 2. 一键全闭环构建内置真实硬件作品

```bash
# 作品 1：USB-C 5V→3.3V 低噪稳压电源与电源指示板（绿油沉金 2 层板）
./target/release-lite/kirch build examples/01_usbc_ldo.kirch -o out/01_usbc_ldo --autofix

# 作品 2：二阶 Sallen-Key 1kHz 有源低通音频滤波器（黑油沉金 2 层板，含 Bode + 双音瞬态滤波波形）
./target/release-lite/kirch build examples/02_sallen_key_lpf.kirch -o out/02_sallen_key_lpf --autofix

# 作品 3：RP2040 最小系统 + BME280 I2C 传感器 + 状态 LED 开发板（绿油沉金 2 层板）
./target/release-lite/kirch build examples/03_rp2040_i2c_devboard.kirch -o out/03_rp2040_i2c_devboard --autofix

# 作品 4：ESP32-C3 4 层 IoT 传感器节点（蓝油沉金 4 层板，含 In1.Cu/In2.Cu 内电层）
./target/release-lite/kirch build examples/04_esp32_4layer_iot.kirch -o out/04_esp32_4layer_iot --autofix
```

### 3. CLI 子命令一览

```bash
kirch build  <file.kirch> [-o <dir>] [--autofix] [--json]  # 全闭环一键生成全部图纸、波形、PCB 与制造包
kirch sim    <file.kirch> [-o <dir>] [--json]              # 运行 SPICE 仿真并输出示波器/Bode 图
kirch route  <file.kirch> [-o <dir>] [--json]              # 自动布局布线铺铜并输出双面 PCB 渲染图
kirch eval   <file.kirch> [--autofix] [--json]             # ERC + 欧氏 DRC + 功耗温升体检与自修复
kirch export <file.kirch> [-o <dir>] [--autofix]           # 导出 Gerber / Excellon / BOM / CPL / KiCad
kirch bench                                                # 全套实测性能、合规率与二进制体积基准
kirch parts                                                # 列出全部 40 种内置标准元件与封装
kirch mcp                                                  # 启动 Slim 5 工具 MCP JSON-RPC 2.0 服务
```

---

## 四大硬件作品端到端实测结果

| 硬件作品 | 层数与阻焊 | SPICE 核心指标 | 布通率 / 过孔 | ERC / DRC | Gerber 合规 | 总耗时 (`release`) |
| :--- | :---: | :--- | :---: | :---: | :---: | ---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L 绿油沉金 | `V3V3=3.2986V`, `LED_A=1.9947V`, 106.5mW | 100.0% / 4 过孔 | **0 / 0** | **6/6 PASS** | **301 ms** |
| **Sallen-Key 1kHz 音频滤波** | 2L 黑油沉金 | `fc(-3dB)=999.6Hz @ -90.0°`, 15kHz 衰减 >40dB | 100.0% / 7 过孔 | **0 / 0** | **6/6 PASS** | **310 ms** |
| **RP2040 + I2C 传感器开发板** | 2L 绿油沉金 | `V3V3=3.2977V`, `LED_A=2.0291V`, USB 差分对 | 100.0% / 21 过孔 | **0 / 0** | **6/6 PASS** | **336 ms** |
| **ESP32-C3 4 层 IoT 节点** | 4L 蓝油沉金 | `V3V3=3.2977V`, 167.4mW, 内电层完整导出 | 100.0% / 19 过孔 | **0 / 0** | **8/8 PASS** | **304 ms** |

---

## 质量验证门禁

```bash
RUSTFLAGS="-D warnings" cargo test
cargo clippy --all-targets -- -D warnings
```

全部 **37 项单元、SPICE 理论解析解、三大/四大硬件端到端、以及真实子进程 5 工具 MCP 集成测试** 100% 全绿通过。

## 许可协议

MIT
