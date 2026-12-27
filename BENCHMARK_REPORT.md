# `kirch` 性能、精度、制造合规性与二进制体积基准报告（BENCHMARK_REPORT.md）

> 测量版本：`kirch v2.5.0`  
> 测试平台：macOS (Darwin, Apple Silicon ARM64, 8 Cores) · `rustc 1.97.1` · 零第三方外部依赖（`std` only）· `#![forbid(unsafe_code)]` · 生产路径 `0 .unwrap()/.expect()` · `wasm32-unknown-unknown` 零告警通过

---

## 一、单二进制体积实测（`v2.5.0` 严格门槛 `<= 920 KB`）

| 构建配置 | 编译参数 | 精确字节数 | 体积 | 相对 920 KB 门槛 | 对比 KiCad 落盘 (~6 GB) |
| :--- | :--- | ---: | ---: | ---: | ---: |
| **`release-lite`** | `opt-level="z"`, `lto="fat"`, `codegen-units=1`, `strip=true`, `panic="abort"` | **852,768 B** | **832.8 KB (0.81 MB)** | **仅占 90.5%（盈余 87.2 KB）** | **小 ~7,400 倍** |
| **`release`** | `opt-level=3`, `lto="thin"`, `strip=true` | 1,546,832 B | 1,510.6 KB (1.48 MB) | — | 小 ~4,150 倍 |

- **外部运行时依赖**：**0**（无 C++、无 ngspice、无 Java/JVM、无 Python、无 Node.js、无第三方 Rust crates）。
- **安全性与跨平台保障**：crate 根节点 `#![forbid(unsafe_code)]`，生产路径 **0 `.unwrap()/.expect()`**，提供浏览器 `wasm32-unknown-unknown` 内存公共 API（`wasm_api`），Linux/macOS/Windows/`wasm32` 全平台零告警通过。

---

## 二、五大真实硬件工程端到端性能与质量基准（`v2.5.0`）

### 1. `release` (`opt-level=3`, 1.48 MB) 实测耗时与布线结果

| 硬件作品 | 层数 | 元件 | SPICE 仿真 | 布局+布线+等长+泪滴+DRC | 高清 PNG/SVG 渲染 | 总耗时 | 布通率 | 过孔数 | ERC / DRC | Gerber & 3D GLB |
| :--- | :---: | :---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: | :---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L | 14 | **1.00 ms** | **25.45 ms** | 302.75 ms | **333.12 ms** | **100.0%** | 4 | **0 / 0** | **6/6 + GLB OK** |
| **二阶 Sallen-Key 1kHz 滤波 (含 `.noise`)** | 2L | 12 | **2.31 ms** | **11.81 ms** | 325.56 ms | **342.10 ms** | **100.0%** | 7 | **0 / 0** | **6/6 + GLB OK** |
| **RP2040 最小系统 + I2C 传感器** | 2L | 22 | **0.47 ms** | **43.63 ms** | 276.55 ms | **324.64 ms** | **100.0%** | 21 | **0 / 0** | **6/6 + GLB OK** |
| **ESP32-C3 4 层 IoT 节点** | 4L | 17 | **0.66 ms** | **34.86 ms** | 256.92 ms | **296.05 ms** | **100.0%** | 19 | **0 / 0** | **8/8 + GLB OK** |
| **12V→5V Buck DC-DC 开关电源 (`sw`)** | 2L | 9 | **6.44 ms** | **5.31 ms** | 240.70 ms | **254.82 ms** | **100.0%** | 2 | **0 / 0** | **6/6 + GLB OK** |

### 2. `release-lite` (`opt-level="z"`, 832.8 KB) 实测耗时

| 硬件作品 | 层数 | SPICE 仿真 | 布局+布线+等长+泪滴+DRC | 高清 PNG/SVG 渲染 | 总耗时 | 布通率 | ERC / DRC | Gerber & 3D GLB |
| :--- | :---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L | 3.18 ms | 42.11 ms | 522.54 ms | **572.32 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **二阶 Sallen-Key 1kHz 滤波 (含 `.noise`)** | 2L | 6.63 ms | 20.85 ms | 591.88 ms | **622.69 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **RP2040 最小系统 + I2C 传感器** | 2L | 1.32 ms | 67.95 ms | 500.85 ms | **575.41 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **ESP32-C3 4 层 IoT 节点** | 4L | 1.64 ms | 60.88 ms | 474.79 ms | **542.10 ms** | **100.0%** | **0 / 0** | **8/8 + GLB OK** |
| **12V→5V Buck DC-DC 开关电源 (`sw`)** | 2L | 15.94 ms | 9.63 ms | 447.68 ms | **475.85 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |

---

## 三、SPICE 物理、开关电源、互感、KiCad 往返与 WASM API 精度验证

所有精度与健壮性验证均纳入 `cargo test` 自动化门禁（共 **63 项单元与集成测试，100% 通过**）：

| 验证电路 / 物理定律 / 制造模块 | 理论解析值 / 规格 | `kirch v2.5.0` 实测值 | 误差 / 门禁 | 结果 |
| :--- | :---: | :---: | :---: | :---: |
| **12V→5V Buck DC-DC 稳态输出** ($D=0.43, f_{\text{sw}}=50\text{kHz}$) | $V_{\text{out}} \approx D V_{\text{in}} = 5.16\text{ V}$（含压降 $\approx 5.0\text{ V}$） | `VOUT ≈ 5.01 V` (`4230` 自适应点) | `< 5%` | PASS |
| **Buck CCM 电感电流纹波 $\Delta I_L$** ($L=220\mu\text{H}, R=10\Omega$) | $\Delta I_L = \frac{(V_{\text{in}}-V_{\text{out}})D}{f_{\text{sw}}L} \approx 0.276\text{ A}$ | 精确吻合（断点钳位 + CCM） | `< 8%` | PASS |
| **KiCad `.kicad_sch` 全板导出→再导入往返** (`01_usbc_ldo`) | 14 元件 + 8 网络逐脚一致 | 14/14 元件 + 8/8 网络 100% 精确一致 | `100%` | PASS |
| **浏览器 `wasm_api` 零文件 I/O 内存闭环** | `compile_and_simulate_json` / `SVG` / `evaluate_dsl_json` | 全套 JSON + SVG + 100% 布通 + `wasm32` 零告警 | `0 warn` | PASS |
| **1:2 互感升压 & 2:1 降压变压器** ($k=0.98/0.99$) | $V_2/V_1 = k\sqrt{L_2/L_1}$ | AC 与 Transient 均精确吻合 | `< 1.5%` | PASS |
| **工业 2×2 V-Score 拼板** (`01_usbc_ldo`, `rail=5mm`) | `110×74mm`, 4 定位孔, 3 Mark 点, 6 割线, 56 CPL | Gerber + `.drl` + `panel_fab_gerber.zip` 全检通过 | 100% 合规 | PASS |
| **Radix-2 FFT 三次谐波失真** (`1.0V@1kHz + 0.1V@3kHz`) | `THD = 10.00%`, `SFDR = 20.0 dBc` | 精确吻合 + `fft_spectrum.png` | `< 0.35%` | PASS |
| **RC 低通 $kT/C$ 噪声定理** ($10\text{k}\Omega, 10\text{nF}$) | $\sqrt{k_B T/C} = 0.6436\,\mu\text{V}_{\text{rms}}$ | 精确吻合 + `noise_psd.png` | `< 1.5%` | PASS |
| **4 层 BGA-16 狗骨扇出 + QFN-32 自动布线** | 4 内球自动 45° 过孔扇出 | 100% 布通，0 DRC | `0 DRC` | PASS |
| **畸形 DSL / JSON / MCP / `.kicad_sch` 健壮性** | 0 Panic / 0 生产 `.unwrap()/.expect()` | 全部优雅返回 `Err` | `0 panic` | PASS |
