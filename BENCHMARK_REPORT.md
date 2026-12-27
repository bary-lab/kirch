# `kirch` 性能、精度、制造合规性与二进制体积基准报告（BENCHMARK_REPORT.md）

> 测量版本：`kirch v2.4.0`  
> 测试平台：macOS (Darwin, Apple Silicon ARM64, 8 Cores) · `rustc 1.97.1` · 零第三方外部依赖（`std` only）· `#![forbid(unsafe_code)]` · 生产路径 `0 .unwrap()/.expect()` · `wasm32-unknown-unknown` 零告警通过

---

## 一、单二进制体积实测（`v2.4.0` 严格门槛 `<= 880 KB`）

| 构建配置 | 编译参数 | 精确字节数 | 体积 | 相对 880 KB 门槛 | 对比 KiCad 落盘 (~6 GB) |
| :--- | :--- | ---: | ---: | ---: | ---: |
| **`release-lite`** | `opt-level="z"`, `lto="fat"`, `codegen-units=1`, `strip=true`, `panic="abort"` | **819,552 B** | **800.3 KB (0.78 MB)** | **仅占 90.9%（盈余 79.7 KB）** | **小 ~7,700 倍** |
| **`release`** | `opt-level=3`, `lto="thin"`, `strip=true` | 1,463,520 B | 1,429.2 KB (1.40 MB) | — | 小 ~4,400 倍 |

- **外部运行时依赖**：**0**（无 C++、无 ngspice、无 Java/JVM、无 Python、无 Node.js、无第三方 Rust crates）。
- **安全性与跨平台保障**：crate 根节点 `#![forbid(unsafe_code)]`，生产路径 **0 `.unwrap()/.expect()`**，Linux/macOS/Windows/`wasm32-unknown-unknown` 全平台零告警通过。

---

## 二、四大真实硬件工程端到端性能与质量基准（`v2.4.0`）

### 1. `release` (`opt-level=3`, 1.40 MB) 实测耗时与布线结果

| 硬件作品 | 层数 | 元件 | SPICE 仿真 | 布局+布线+等长+泪滴+DRC | 高清 PNG/SVG 渲染 | 总耗时 | 布通率 | 过孔数 | ERC / DRC | Gerber & 3D GLB |
| :--- | :---: | :---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: | :---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L | 14 | **0.58 ms** | **13.20 ms** | 531.78 ms | **548.60 ms** | **100.0%** | 4 | **0 / 0** | **6/6 + GLB OK** |
| **二阶 Sallen-Key 1kHz 滤波 (含 `.noise`)** | 2L | 12 | **2.28 ms** | **20.18 ms** | 600.48 ms | **630.13 ms** | **100.0%** | 7 | **0 / 0** | **6/6 + GLB OK** |
| **RP2040 最小系统 + I2C 传感器** | 2L | 22 | **1.02 ms** | **65.27 ms** | 374.88 ms | **449.50 ms** | **100.0%** | 21 | **0 / 0** | **6/6 + GLB OK** |
| **ESP32-C3 4 层 IoT 节点** | 4L | 17 | **0.67 ms** | **60.00 ms** | 497.55 ms | **567.12 ms** | **100.0%** | 19 | **0 / 0** | **8/8 + GLB OK** |

### 2. `release-lite` (`opt-level="z"`, 800.3 KB) 实测耗时

| 硬件作品 | 层数 | SPICE 仿真 | 布局+布线+等长+泪滴+DRC | 高清 PNG/SVG 渲染 | 总耗时 | 布通率 | ERC / DRC | Gerber & 3D GLB |
| :--- | :---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L | 1.08 ms | 20.39 ms | 536.47 ms | **564.17 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **二阶 Sallen-Key 1kHz 滤波 (含 `.noise`)** | 2L | 6.30 ms | 19.32 ms | 637.18 ms | **666.68 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **RP2040 最小系统 + I2C 传感器** | 2L | 1.40 ms | 75.13 ms | 541.17 ms | **623.16 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **ESP32-C3 4 层 IoT 节点** | 4L | 1.72 ms | 61.42 ms | 482.22 ms | **550.15 ms** | **100.0%** | **0 / 0** | **8/8 + GLB OK** |

---

## 三、SPICE 物理、互感变压器、FFT/噪声与拼板精度验证

所有精度与健壮性验证均纳入 `cargo test` 自动化门禁（共 **60 项单元与集成测试，100% 通过**）：

| 验证电路 / 物理定律 / 制造模块 | 理论解析值 / 规格 | `kirch v2.4.0` 实测值 | 误差 / 门禁 | 结果 |
| :--- | :---: | :---: | :---: | :---: |
| **1:2 互感升压变压器 AC 变比** ($L_1=1\text{mH}, L_2=4\text{mH}, k=0.98$) | $V_2/V_1 = k\sqrt{L_2/L_1} = 1.960$ | 精确吻合 | `< 1.5%` | PASS |
| **2:1 互感降压变压器瞬态变比** ($L_1=4\text{mH}, L_2=1\text{mH}, k=0.99$) | $V_{\text{pp}} = 9.900\text{ V}$ | 精确吻合 | `< 1.5%` | PASS |
| **`pwl` 三角波斜坡 RC 瞬态响应** ($5000\text{ V/s}, \tau=50\,\mu\text{s}$) | $V_{\text{out}}(1\text{ms}) = 4.750\text{ V}$ | 精确吻合 | `< 2.5%` | PASS |
| **工业 2×2 V-Score 拼板** (`01_usbc_ldo`, `rail=5mm`) | `110×74mm`, 4 定位孔, 3 Mark 点, 6 割线, 56 CPL | Gerber + `.drl` + `panel_fab_gerber.zip` 全检通过 | 100% 合规 | PASS |
| **Radix-2 FFT 三次谐波失真** (`1.0V@1kHz + 0.1V@3kHz`) | `THD = 10.00%`, `SFDR = 20.0 dBc` | 精确吻合 + `fft_spectrum.png` | `< 0.35%` | PASS |
| **RC 低通 $kT/C$ 噪声定理** ($10\text{k}\Omega, 10\text{nF}$) | $\sqrt{k_B T/C} = 0.6436\,\mu\text{V}_{\text{rms}}$ | 精确吻合 + `noise_psd.png` | `< 1.5%` | PASS |
| **4 层 BGA-16 狗骨扇出 + QFN-32 自动布线** | 4 内球自动 45° 过孔扇出 | 100% 布通，0 DRC | `0 DRC` | PASS |
