# `kirch` 性能、精度、制造合规性与二进制体积基准报告（BENCHMARK_REPORT.md）

> 测量版本：`kirch v2.1.0`  
> 测试平台：macOS (Darwin, Apple Silicon ARM64, 8 Cores) · `rustc 1.97.1` · 零第三方外部依赖（`std` only）· `0 unsafe`

---

## 一、单二进制体积实测（`v2.1.0` 严格门槛 `< 850 KB`）

| 构建配置 | 编译参数 | 精确字节数 | 体积 | 相对 850 KB 门槛 | 对比 KiCad 落盘 (~6 GB) |
| :--- | :--- | ---: | ---: | ---: | ---: |
| **`release-lite`** | `opt-level="z"`, `lto="fat"`, `codegen-units=1`, `strip=true`, `panic="abort"` | **719,936 B** | **703.1 KB (0.69 MB)** | **仅占 82.7%（盈余 146.9 KB）** | **小 ~8,900 倍** |
| **`release`** | `opt-level=3`, `lto="thin"`, `strip=true` | 1,230,416 B | 1,201.6 KB (1.17 MB) | — | 小 ~5,200 倍 |

- **外部运行时依赖**：**0**（无 C++、无 ngspice、无 Java/JVM、无 Python、无 Node.js、无第三方 Rust crates）。
- **`unsafe` 代码块数量**：**0**。

---

## 二、四大真实硬件工程端到端性能与质量基准（`v2.1.0`）

使用内置基准命令 `./target/release/kirch bench` 与 `./target/release-lite/kirch bench` 端到端实测完整闭环（DSL 编译 + 原理图分层布局 → SPICE DC/AC/Transient/Temp/Monte Carlo 真物理仿真 → 禁布区感知模拟退火布局 + 多层 45° A* PathFinder 拆线重布 + 45° 倒角 + 差分蛇形等长 + 铜皮泪滴 + GND 铺铜 + 丝印避让 + ERC/DRC/热/SI 信号完整性审计 → 原理图 SVG/PNG + 示波器/Bode PNG + 双面沉金阻焊 PNG → RS-274X Gerber + Excellon `.drl` + BOM/CPL CSV + KiCad 7/8/9 + 3D `.glb` 装配模型导出与全量语法校验）：

### 1. `release` (`opt-level=3`, 1.17 MB) 实测耗时与布线结果

| 硬件作品 | 层数 | 元件 | SPICE 仿真 | 布局+布线+等长+泪滴+DRC | 高清 PNG/SVG 渲染 | 总耗时 | 布通率 | 过孔数 | ERC / DRC | Gerber & 3D GLB |
| :--- | :---: | :---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: | :---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L | 14 | **0.57 ms** | **14.77 ms** | 314.47 ms | **333.08 ms** | **100.0%** | 4 | **0 / 0** | **6/6 + GLB OK** |
| **二阶 Sallen-Key 1kHz 音频滤波** | 2L | 12 | **4.87 ms** | **14.29 ms** | 313.47 ms | **336.52 ms** | **100.0%** | 7 | **0 / 0** | **6/6 + GLB OK** |
| **RP2040 最小系统 + I2C 传感器** | 2L | 22 | **1.18 ms** | **46.64 ms** | 301.74 ms | **353.72 ms** | **100.0%** | 21 | **0 / 0** | **6/6 + GLB OK** |
| **ESP32-C3 4 层 IoT 节点** | 4L | 17 | **0.70 ms** | **37.29 ms** | 277.31 ms | **320.33 ms** | **100.0%** | 19 | **0 / 0** | **8/8 + GLB OK** |

### 2. `release-lite` (`opt-level="z"`, 703.1 KB) 实测耗时

| 硬件作品 | 层数 | SPICE 仿真 | 布局+布线+等长+泪滴+DRC | 高清 PNG/SVG 渲染 | 总耗时 | 布通率 | ERC / DRC | Gerber & 3D GLB |
| :--- | :---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L | 1.07 ms | 21.61 ms | 567.90 ms | **595.69 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **二阶 Sallen-Key 1kHz 音频滤波** | 2L | 5.03 ms | 20.19 ms | 578.77 ms | **608.19 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **RP2040 最小系统 + I2C 传感器** | 2L | 1.39 ms | 80.74 ms | 553.94 ms | **642.74 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **ESP32-C3 4 层 IoT 节点** | 4L | 1.71 ms | 64.49 ms | 520.35 ms | **592.27 ms** | **100.0%** | **0 / 0** | **8/8 + GLB OK** |

---

## 三、SPICE 物理与高速 SI 求解精度验证

所有精度与健壮性验证均纳入 `cargo test` 自动化门禁（共 **45 项单元、物理、高速 SI、3D 导出、畸形输入健壮性、端到端与 MCP 子进程测试，100% 通过**）：

| 验证电路 / 物理定律 | 理论解析值 | `kirch v2.1.0` 实测值 | 误差 / 门禁 | 结果 |
| :--- | :---: | :---: | :---: | :---: |
| **一阶 RC 低通截止频率** ($R=1\text{k}\Omega, C=100\text{nF}$) | $1591.55\text{ Hz}$ | $1591.5\text{ Hz}$ | `< 0.10%` | PASS |
| **二阶 Sallen-Key 巴特沃斯低通** ($f_c=1000\text{ Hz}, Q=0.7071$) | $1000.0\text{ Hz}\ @\ -90.0^\circ$ | **$999.6\text{ Hz}\ @\ -90.0^\circ$** | `0.04%` | PASS |
| **RLC 欠阻尼二阶瞬态超调峰值** | $8.023\text{ V}$ | $8.02\text{ V}$ | `< 0.50%` | PASS |
| **硅二极管温漂系数** (`temp -40C..85C`, $V_T=kT/q, I_S(T)$) | $\approx -2.0\text{ mV}/^\circ\text{C}$ | 负温漂严格单调下降 | `-1.0..-3.5 mV/°C` | PASS |
| **蒙特卡洛 40 次容差分析** (`mc runs=40 tol=5%`) | $f_c$ 均值 $\approx 1591.6\text{ Hz}$ | 确定性 3σ 高斯分布 & 100% 断言统计 | `std_dev > 5 Hz` | PASS |
| **Hammerstad-Jensen 50Ω 微带线综合与反算** ($h=0.2\text{mm}, \varepsilon_r=4.4$) | $50.00\,\Omega$ ($w \approx 0.353\text{ mm}$) | $50.00\,\Omega$ | `< 0.05 Ω` | PASS |
| **IPC-2141 90Ω 差分微带线与带状线耦合阻抗** | $Z_{\text{diff}} = 90.00\,\Omega < 2 Z_0$ | $90.00\,\Omega$ | `< 0.10 Ω` | PASS |
| **4 层 ESP32 USB 差分对等长匹配** (`DP/DN`) | 亚毫米级偏斜 | `17.72 / 17.50 mm` (skew `0.23 mm / 1.4 ps`) | `0 DRC` | PASS |

---

## 四、工业制造、3D 与协议合规性汇总

- **RS-274X Gerber**：全部 26 层导出文件（含 `G36/G37` 铺铜与泪滴多边形）100% 通过 `validate_gerber_syntax`。
- **Excellon `.drl` 钻孔**：100% 通过 `validate_excellon_syntax`。
- **KiCad 7/8/9 原生工程**：`.kicad_sch` 与 `.kicad_pcb`（含 `(teardrops ...)` 与 Keepout `(zone ... (keepout ...))`）100% 通过 S-Expression 平衡校验。
- **纯 Rust 二进制 glTF 2.0 (`.glb`) 3D 装配体**：全部 4 大作品 100% 通过 `validate_glb_syntax`（校验 `glTF` 魔数、版本 2、4 字节对齐 JSON/BIN 块与多材质网格结构）。
- **Slim 5 工具 MCP 协议**：经真实子进程 `tests/mcp_e2e.rs` 全程验证。
