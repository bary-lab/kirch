# `kirch` 性能、精度、制造合规性与二进制体积基准报告（BENCHMARK_REPORT.md）

> 测量版本：`kirch v2.0.0`（与 `v1.7.0` 代码内核一致）  
> 测试平台：macOS (Darwin 25.5.0, Apple Silicon ARM64, 8 Cores) · `rustc 1.97.1` · 零第三方外部依赖（`std` only）

---

## 一、单二进制体积实测（硬门槛 `<= 3.0 MB`）

| 构建配置 | 编译参数 | 精确字节数 | 体积 | 相对 3.0 MB 门槛 | 对比 KiCad 落盘 (~6 GB) |
| :--- | :--- | ---: | ---: | ---: | ---: |
| **`release-lite`** | `opt-level="z"`, `lto="fat"`, `codegen-units=1`, `strip=true`, `panic="abort"` | **669,872 B** | **654.2 KB (0.64 MB)** | **仅占 21.3%（盈余 2.36 MB）** | **小 ~9,600 倍** |
| **`release`** | `opt-level=3`, `lto="thin"`, `strip=true` | 1,129,600 B | 1,103.1 KB (1.08 MB) | 仅占 35.9% | 小 ~5,700 倍 |

- **外部运行时依赖**：**0**（无 C++、无 ngspice、无 Java/JVM、无 Python、无 Node.js、无第三方 Rust crates）。

---

## 二、四大真实硬件工程端到端性能与质量基准

使用内置基准命令 `./target/release/kirch bench`（以及 `./target/release-lite/kirch bench`）端到端实测完整闭环（DSL 编译 + 原理图分层布局 → SPICE DC/AC/Transient 真物理仿真 → 模拟退火布局 + 多层 45° A* PathFinder 拆线重布 + 45° 倒角 + GND 铺铜 + 丝印避让 + ERC/DRC/热体检 → 原理图 SVG/PNG + 示波器/Bode PNG + 双面沉金阻焊 PNG → RS-274X Gerber + Excellon `.drl` + BOM/CPL CSV + KiCad 导出）：

### 1. `release` (`opt-level=3`, 1.08 MB) 实测耗时与布线结果

| 硬件作品 | 层数 | 元件/网络 | DSL 体积 (估算 Tokens) | SPICE 仿真 | 布局+布线+铺铜+DRC | 高清 PNG/SVG 渲染 | 总耗时 | 布通率 | 过孔数 | 走线总长 | ERC / DRC | Gerber 语法合规 |
| :--- | :---: | :---: | :---: | ---: | ---: | ---: | ---: | :---: | :---: | ---: | :---: | :---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L | 14 / 8 | 1,688 B (~420 tok) | **0.63 ms** | **13.22 ms** | 284.73 ms | **301.15 ms** | **100.0%** | 4 | 209.1 mm | **0 / 0** | **6/6 PASS** |
| **二阶 Sallen-Key 1kHz 音频滤波** | 2L | 12 / 8 | 1,454 B (~365 tok) | **2.24 ms** | **11.52 ms** | 293.45 ms | **309.53 ms** | **100.0%** | 7 | 173.4 mm | **0 / 0** | **6/6 PASS** |
| **RP2040 最小系统 + I2C 传感器** | 2L | 22 / 18 | 2,519 B (~630 tok) | **1.25 ms** | **43.61 ms** | 287.15 ms | **335.59 ms** | **100.0%** | 21 | 514.4 mm | **0 / 0** | **6/6 PASS** |
| **ESP32-C3 4 层 IoT 节点** | 4L | 17 / 14 | 2,086 B (~520 tok) | **0.49 ms** | **43.29 ms** | 257.20 ms | **304.26 ms** | **100.0%** | 19 | 469.4 mm | **0 / 0** | **8/8 PASS** |

### 2. `release-lite` (`opt-level="z"`, 654.2 KB) 实测耗时

| 硬件作品 | 层数 | SPICE 仿真 | 布局+布线+铺铜+DRC | 高清 PNG/SVG 渲染 | 总耗时 | 布通率 | ERC / DRC | Gerber 合规 |
| :--- | :---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L | 2.55 ms | 36.86 ms | 672.47 ms | **715.18 ms** | **100.0%** | **0 / 0** | **6/6 PASS** |
| **二阶 Sallen-Key 1kHz 音频滤波** | 2L | 4.88 ms | 19.12 ms | 844.24 ms | **871.05 ms** | **100.0%** | **0 / 0** | **6/6 PASS** |
| **RP2040 最小系统 + I2C 传感器** | 2L | 2.90 ms | 87.27 ms | 641.18 ms | **737.95 ms** | **100.0%** | **0 / 0** | **6/6 PASS** |
| **ESP32-C3 4 层 IoT 节点** | 4L | 1.00 ms | 68.72 ms | 498.84 ms | **572.83 ms** | **100.0%** | **0 / 0** | **8/8 PASS** |

---

## 三、SPICE 物理求解精度验证（对照精确解析理论解）

所有精度验证均纳入 `cargo test` 自动化门禁（共 **37 项单元与集成测试，100% 通过**）：

| 验证电路与物理定律 | 理论解析值 | `kirch` 实测值 | 误差 | 门禁阈值 | 结果 |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **一阶 RC 低通截止频率** ($R=1\text{k}\Omega, C=100\text{nF}$) | $1591.55\text{ Hz}$ | $1591.5\text{ Hz}$ | **< 0.10%** | `< 0.5%` | PASS |
| **一阶 RC 截止频率处相移** | $-45.00^\circ$ | $-45.0^\circ$ | **< 0.20°** | `< 0.5°` | PASS |
| **二阶 Sallen-Key 巴特沃斯低通** ($f_c=1000\text{ Hz}, Q=0.7071$) | $1000.0\text{ Hz}\ @\ -90.0^\circ$ | **$999.6\text{ Hz}\ @\ -90.0^\circ$** | **0.04%** | `< 0.5%` | PASS |
| **二阶 Sallen-Key 阻带滚降** ($10 f_c = 10\text{ kHz}$) | $-40.0\text{ dB/dec}$ | $-40.0\text{ dB}$ | **< 0.5 dB** | `< 1.0 dB` | PASS |
| **RLC 欠阻尼二阶瞬态超调峰值** ($10\Omega, 1\text{mH}, 1\mu\text{F}, 5\text{V}$) | $8.023\text{ V}$ | $8.02\text{ V}$ | **< 0.50%** | `< 0.5%` | PASS |
| **二极管 Shockley 指数方程** ($I_s=2.52\text{nA}, n=1.75$) | 精确 KCL 平衡 | $I_R = I_s(e^{V_D/nV_T}-1)$ | **< 0.01%** | `< 0.1%` | PASS |
| **运放反相 (`-5x`) 与同相 (`+10x`) 闭环增益** | $-5.000\text{ V}$ / $+5.000\text{ V}$ | $-4.999\text{ V}$ / $+4.999\text{ V}$ | **< 0.20%** | `< 0.5%` | PASS |
| **分压网络功率能量守恒** ($P_{diss} = P_{src}$) | $50.000\text{ mW}$ | $50.000\text{ mW}$ | **< 1e-7** | `< 1e-6` | PASS |
| **NMOS Level-1 饱和区平方律电流** | $V_D = 3.0000\text{ V}$ | $3.0000\text{ V}$ | **< 0.01%** | `< 0.1%` | PASS |
| **NPN BJT 共射极直流偏置与中频小信号交流增益** | $+13.2\text{ dB}$ | $+13.2\text{ dB}$ | **< 1.0 dB** | `< 1.2 dB` | PASS |
| **NE555 无稳态多谐振荡器周期** ($T = \ln(2)(R_A+2R_B)C$) | $2.079\text{ ms}$ | $2.08\text{ ms}$ | **< 5%** | `< 5%` | PASS |

---

## 四、工业制造与协议合规性汇总

- **RS-274X Gerber**：全部 26 层导出文件 100% 通过 `validate_gerber_syntax`（校验 `%FSLAX46Y46*%`、`%MOMM*%`、全部 Aperture `D10+` 先定义后使用、`G36/G37` 铺铜区域配对闭合、以及 `M02*` 结束符）。
- **Excellon `.drl` 钻孔**：100% 通过 `validate_excellon_syntax`（`M48`, `FMAT,2`, `METRIC,TZ`, 刀具表 `T1C...`, `%`, `G90`, `G05`, `M30`）。
- **KiCad 7/8/9 原生工程**：`.kicad_sch` 与 `.kicad_pcb` 100% 通过 S-Expression 括号平衡与关键字校验。
- **Slim 5 工具 MCP 协议**：经真实子进程 `tests/mcp_e2e.rs` 通过 stdin/stdout 全程跑通 `initialize` → `tools/list` (5 tools) → 全部 5 个工具闭环调用。
