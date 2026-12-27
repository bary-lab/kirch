# `kirch` — 纯 Rust AI 原生全闭环硬件 EDA 引擎

> **一个仅 `800 KB`、零第三方依赖、编译器级 `#![forbid(unsafe_code)]` 且支持 `wasm32-unknown-unknown` 编译的纯 Rust 单二进制文件**，一站打通：**层次化 `subckt` 电路 + 42 种封装（含 BGA-16/QFN-32）与原生 KiCad `.kicad_mod` 导入 → 真 MNA SPICE 仿真（DC/AC/瞬态/温漂/蒙特卡洛/噪声谱/FFT 失真/互感变压器 `K`/任意分段线性 `pwl`） → 2/4 层 PCB 自动布局、BGA 45° 狗骨扇出、蛇形等长、禁布区与泪滴 → IPC-2141 阻抗计算 → 工业级多拼板 V-Cut 拼版器（`kirch panel`）→ 一键打板 `fab_gerber.zip`、Gerber/Excellon/BOM/CPL、KiCad 工程、3D `.glb` 与零 CDN 交互式 HTML5 浏览器检查器**。

[English README](README.md) · [竞品深度调研 (COMPETITOR_ANALYSIS.md)](COMPETITOR_ANALYSIS.md) · [性能与精度基准报告 (BENCHMARK_REPORT.md)](BENCHMARK_REPORT.md) · [全版本迭代日志 (ITERATION_LOG.md)](ITERATION_LOG.md)

---

## 实机渲染作品预览（100% 由 `kirch v2.4.0` 零依赖内置引擎生成）

| 4 层 ESP32-C3 IoT 节点（蓝油沉金 + `RF_ANTENNA` 禁布区 + 泪滴） | 2 层 RP2040 + BME280 开发板（绿油沉金 + USB 差分对） |
| :---: | :---: |
| ![ESP32-C3 4层PCB](docs/previews/esp32_4layer_pcb.png) | ![RP2040 2层PCB](docs/previews/rp2040_pcb_top.png) |

| 二阶 Sallen-Key 1kHz 巴特沃斯波特图（`999.6 Hz @ -90.0°`） | 分层自动布线原理图（`Sallen-Key 1kHz Audio LPF`） |
| :---: | :---: |
| ![Sallen-Key 波特图](docs/previews/sallen_key_bode.png) | ![Sallen-Key 原理图](docs/previews/sallen_key_schematic.png) |

| SPICE `.noise` 噪声功率谱密度（`2.752 µVrms`, `SNR 111.2 dB`） | 工业 2×2 V-Cut 拼板（4 工艺定位孔 + 3 非对称 Mark 点） |
| :---: | :---: |
| ![Sallen-Key 噪声谱密度](docs/previews/sallen_key_noise.png) | ![USB-C LDO 2x2 拼板](docs/previews/usbc_ldo_panel_2x2.png) |

---

## 核心特性与杀手级优势

传统硬件自动化不得不拼装庞大的异构工具链（`KiCad 6GB+` + `ngspice C` + `FreeRouting JVM` + `Python/Node 胶水脚本`）。**`kirch`** 将全部物理仿真、高速信号完整性、自动布线、光学渲染和 3D/制造导出全部用纯 Rust 标准库从零实现，编译成 **703.1 KB**（`release-lite`）的单一可执行文件，让 AI Agent 在 **320–354 毫秒内**一次性闭环验证电路“能不能通电、温漂容差稳不稳、阻抗等长达不达标、板子能不能直接打出来”。

- **极致轻量化与工业级安全加固（v2.4.0）**：`release-lite` (`fat LTO + strip`) 仅 **`800.3 KB`**（严格低于 `<= 880 KB` 门槛），**0 外部 crate、编译器强制 `#![forbid(unsafe_code)]`、生产路径 0 `.unwrap()/.expect()`、`wasm32-unknown-unknown` 零告警编译**，全面覆盖 Linux / macOS / Windows 跨平台 CI 与 Release 自动化发布。
- **电力电子互感变压器 `K` 与任意分段线性 `pwl` 激励（v2.4.0）**：在 AC 小信号与瞬态 MNA 中原生求解互感 $M = k\sqrt{L_1 L_2}$（`couple K1 L1 L2 k=0.98`），精确模拟升压/降压变压器与隔离电源（1:2 与 2:1 匝比误差 `< 1.5%`）；支持 `pwl((t0, v0), (t1, v1), ...)` 任意三角/梯形/自定义激励波形。
- **工业多拼板 PCB 拼版器（`kirch panel`，v2.4.0）**：一键将任意单板平铺为 $M \times N$ 生产拼板，自动添加可配工艺边（默认 5 mm）、4 角落 2.0 mm NPTH 定位孔、3 颗非对称防呆光学 Mark 点（1.0 mm ENIG + 2.0 mm 开窗）及 V-Score 割线，直出拼板 Gerber/Excellon、倍增聚合 BOM、偏移坐标 CPL、高清 `panel_top.png` 与 `panel_fab_gerber.zip`。
- **SPICE 瞬态 Radix-2 FFT 频谱失真分析（v2.3.0）**：内置零依赖 Cooley-Tukey Radix-2 FFT + Hann 窗函数与自适应瞬态均匀重采样，精准计算基频、**总谐波失真（THD % / dBc）**、**无杂散动态范围（SFDR dB）**与 **有效位数（ENOB）**，支持 DSL `fft probe(VOUT)` 与 `assert fft thd(VOUT) < 1%` 并直出 `fft_spectrum.png`（1.0V + 0.1V 三次谐波理论 `10.00% THD` 实测误差 `< 0.35%`）。
- **一键送厂 `fab_gerber.zip` 与 BGA 自动狗骨扇出（v2.3.0）**：内置零依赖纯 Rust PKZIP 打包器（含完整 IEEE CRC-32 校验），`--fab-zip` 一键生成可直接拖拽上传 JLCPCB / PCBWay 的 `fab_gerber.zip`；新增 **`bga_16`**（4×4 BGA）与 **`qfn_32`** 封装并在路由器实现内层 BGA 焊球自动 45° 狗骨过孔扇出（100% 布通、0 DRC）。
- **层次化子电路与无限封装扩展（v2.2.0）**：
  - 支持可复用层次化 **`subckt` / `module` 与 `use` 实例化**（确定性前缀展平如 `S1_R1`、`S1_C1`），轻松复用多级滤波/电源/传感器子模块。
  - 内置零依赖 **KiCad v6/v7/v8/v9 `.kicad_mod` 原生封装解析器**（支持 `footprint("custom.kicad_mod")` DSL 引用及 `kirch import-footprint` CLI），彻底突破内置 40 种封装上限。
- **SPICE `.noise` 伴随矩阵噪声谱分析（v2.2.0）**：
  - 通过小信号伴随矩阵 $Y(j\omega)^T z = e_{\text{out}}$ 精确传播电阻 Johnson-Nyquist 热噪声（$4k_B T R$）、二极管/BJT 散粒噪声（$2qI$）、MOSFET 沟道热噪声与运放输入等效电压/电流及 $1/f$ 噪声；输出 `noise_psd.png` 双对数谱密度图、总 RMS 噪声、SNR (dB) 与 Top 噪声贡献源占比（实测精确符合 $\sqrt{4k_B T R B}$ 与 RC $\sqrt{k_B T / C}$ 定理，误差 `< 1.5%`）。
- **零 CDN 单文件交互式 HTML5 PCB/原理图/波形检查器（v2.2.0）**：
  - `kirch build ... --html` 直出单文件离线 `board_viewer.html`（~53 KB），支持图层开关（`F.Cu`/`B.Cu`/`In1/In2`/铺铜/泪滴/丝印/禁布区）、点击/悬停网络高亮、滚轮缩放拖拽与 BOM/SI/DRC/Bode/Noise 实时面板。
- **高速 PCB 与信号完整性（v2.1.0 核心升级）**：
  - **IPC-2141 / Hammerstad-Jensen 微带线与带状线特征阻抗求解器**：依据叠层参数（`substrate_er`、`copper_oz`、`thickness`、`prepreg`）精确计算单端 $Z_0$ 与边沿耦合差分阻抗 $Z_{\text{diff}}$，支持 DSL `@impedance(50ohm)` / `@diff_pair(..., impedance=90ohm)` 约束并在 `eval` / JSON 报告中给出推荐线宽。
  - **真蛇形 / 长号（Trombone）差分对等长布线**：自动在较短差分线上插入经全量 DRC 校验的 45° 倒角蛇形绕线，将板内差分偏斜（skew）压低至亚毫米级（如 ESP32 USB `DP/DN` 偏斜仅 `0.23 mm / 1.4 ps`）。
  - **板级禁布区（`keepout rect(...)`）全链路贯通**：自动布局、45° A* 路由器、GND 铺铜挖空、精确欧氏 `DRC-009` 体检、PCB 预览渲染与原生 KiCad Keepout Zone 导出全链路一致。
  - **铜皮泪滴过渡（Teardrops）**：在走线-焊盘与走线-过孔交界自动生成 DRC 安全的泪滴过渡，同步输出至 PCB PNG 渲染、RS-274X Gerber `G36/G37` 铜皮区与 KiCad 8/9 原生 `(teardrops ...)`。
- **真物理 MNA SPICE 深度仿真内核**：
  - **DC 工作点 / DC 扫描 / AC 波特图 / 自适应瞬态**：Newton-Raphson + SPICE3 `pnjlim`（`NONCON` 收敛锁）+ Gmin/Source stepping；完整建模二极管/LED/齐纳、Ebers-Moll BJT、Level-1 MOSFET、单极点运放、压差 LDO 与 NE555。
  - **温度扫描（`temp -40C..85C`）与蒙特卡洛容差分析（`mc runs=N`）**：真实建模 $V_T(T)=k_B T/q$、半导体带隙 $I_S(T)$ 缩放（硅管天然呈现 $-2\text{ mV}/^\circ\text{C}$ 温漂）与阻容感/基准 3σ 高斯容差分布。
- **纯 Rust 3D PCB 装配体导出与全栈制造**：
  - 直接生成标准二进制 **glTF 2.0 (`.glb`)** 3D PCB 模型（含 PBR 阻焊基材、ENIG 沉金焊盘/过孔、铜走线与 3D 拉伸元器件封装），无缝对接 `bary` 与 `voigt`。
  - 直出 **RS-274X Gerber**、**Excellon `.drl`**、JLCPCB **BOM/CPL CSV**、原生 **`.kicad_sch`/`.kicad_pcb`/`.kicad_pro`** 及 **Slim 5 工具 MCP Server**（`kirch mcp`）。

---

## 快速上手

### 1. 编译超轻单二进制（`800 KB`）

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

# 作品 4：ESP32-C3 4 层 IoT 传感器节点（蓝油沉金 4 层板，含 RF 禁布区、90Ω USB 差分对、温漂与蒙特卡洛）
./target/release-lite/kirch build examples/04_esp32_4layer_iot.kirch -o out/04_esp32_4layer_iot --autofix
```

### 3. CLI 子命令一览

```bash
kirch build  <file.kirch> [-o <dir>] [--autofix] [--html] [--fab-zip] [--json]  # 全闭环一键生成图纸、波形、PCB、3D GLB、HTML5 与打板 ZIP
kirch sim    <file.kirch> [-o <dir>] [--json]                                   # 运行 SPICE（含温漂/蒙特卡洛/噪声谱/FFT 失真）
kirch route  <file.kirch> [-o <dir>] [--json]                                   # 自动布局、BGA 扇出、等长、泪滴、铺铜并渲染 PCB
kirch eval   <file.kirch> [--autofix] [--json]                                  # ERC + 精确 DRC + 热分析 + 信号完整性阻抗审计
kirch export <file.kirch> [-o <dir>] [--autofix] [--fab-zip]                    # 导出 Gerber/Excellon/BOM/CPL/KiCad/GLB (+fab_gerber.zip)
kirch panel  <file.kirch> [--cols 2] [--rows 2] [--rail 5mm] [--vscore] [-o <dir>] [--fab-zip]  # 工业多拼板 + V-Score + 定位孔 + Mark 点
kirch import-footprint <file.kicad_mod> [--json]                                # 解析并检查原生 KiCad v6-v9 .kicad_mod 封装文件
kirch bench                                                                     # 全套实测性能、合规率、GLB 校验与二进制体积基准
kirch parts                                                                     # 列出全部 42 种内置标准元件（含 bga_16 / qfn_32）
kirch mcp                                                                       # 启动 Slim 5 工具 MCP JSON-RPC 2.0 服务
```

---

## 四大硬件作品端到端实测结果（`v2.3.0`）

| 硬件作品 | 层数与阻焊 | SPICE 与高速 SI 核心指标 | 布通率 / 过孔 | ERC / DRC | Gerber & 3D GLB | 总耗时 (`release`) |
| :--- | :---: | :--- | :---: | :---: | :---: | ---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L 绿油沉金 | `V3V3=3.2986V`, `LED_A=1.9947V`, 106.5mW | 100.0% / 4 过孔 | **0 / 0** | **6/6 + GLB PASS** | **337 ms** |
| **Sallen-Key 1kHz 音频滤波** | 2L 黑油沉金 | `fc=999.6Hz@-90.0°`, 噪声 `2.752µVrms` (`111.2dB SNR`) | 100.0% / 7 过孔 | **0 / 0** | **6/6 + GLB PASS** | **349 ms** |
| **RP2040 + I2C 传感器开发板** | 2L 绿油沉金 | `V3V3=3.2977V`, `LED_A=2.0291V`, 106 处泪滴 | 100.0% / 21 过孔 | **0 / 0** | **6/6 + GLB PASS** | **325 ms** |
| **ESP32-C3 4 层 IoT 节点** | 4L 蓝油沉金 | `Zdiff=97.6Ω`, USB skew `0.23mm`, RF 禁布区, Temp+MC | 100.0% / 19 过孔 | **0 / 0** | **8/8 + GLB PASS** | **297 ms** |

---

## 质量验证门禁

```bash
RUSTFLAGS="-D warnings" cargo clippy --all-targets -- -D warnings
RUSTFLAGS="-D warnings" cargo test
```

全部 **60 项单元、SPICE 解析物理（含 `.noise`、Radix-2 FFT `THD`/`SFDR`/`ENOB`、互感变压器 `K` 与 `pwl`）、工业拼板 `kirch panel`、层次化 `subckt`、KiCad `.kicad_mod`、HTML5 检查器、纯 Rust PKZIP `--fab-zip`、BGA-16 狗骨扇出 + QFN-32、高速 SI/禁布区/泪滴/3D-GLB、畸形输入零崩溃、WASM32 编译及真实子进程 5 工具 MCP 集成测试** 100% 全绿通过。

## 许可协议

MIT
