# `kirch` 性能、精度、制造合规性与二进制体积基准报告（BENCHMARK_REPORT.md）

> 测量版本：`kirch v2.3.0`  
> 测试平台：macOS (Darwin, Apple Silicon ARM64, 8 Cores) · `rustc 1.97.1` · 零第三方外部依赖（`std` only）· `#![forbid(unsafe_code)]` · 生产路径 `0 .unwrap()/.expect()`

---

## 一、单二进制体积实测（`v2.3.0` 严格门槛 `<= 850 KB`）

| 构建配置 | 编译参数 | 精确字节数 | 体积 | 相对 850 KB 门槛 | 对比 KiCad 落盘 (~6 GB) |
| :--- | :--- | ---: | ---: | ---: | ---: |
| **`release-lite`** | `opt-level="z"`, `lto="fat"`, `codegen-units=1`, `strip=true`, `panic="abort"` | **802,864 B** | **784.0 KB (0.77 MB)** | **仅占 92.2%（盈余 66.0 KB）** | **小 ~7,900 倍** |
| **`release`** | `opt-level=3`, `lto="thin"`, `strip=true` | 1,397,120 B | 1,364.4 KB (1.33 MB) | — | 小 ~4,600 倍 |

- **外部运行时依赖**：**0**（无 C++、无 ngspice、无 Java/JVM、无 Python、无 Node.js、无第三方 Rust crates）。
- **安全性保障**：crate 根节点编译器级 `#![forbid(unsafe_code)]`，生产代码路径 **0 个 `.unwrap()` / `.expect()`**。

---

## 二、四大真实硬件工程端到端性能与质量基准（`v2.3.0`）

### 1. `release` (`opt-level=3`, 1.33 MB) 实测耗时与布线结果

| 硬件作品 | 层数 | 元件 | SPICE 仿真 | 布局+布线+等长+泪滴+DRC | 高清 PNG/SVG 渲染 | 总耗时 | 布通率 | 过孔数 | ERC / DRC | Gerber & 3D GLB |
| :--- | :---: | :---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: | :---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L | 14 | **1.73 ms** | **29.49 ms** | 301.48 ms | **336.94 ms** | **100.0%** | 4 | **0 / 0** | **6/6 + GLB OK** |
| **二阶 Sallen-Key 1kHz 滤波 (含 `.noise`)** | 2L | 12 | **2.17 ms** | **11.55 ms** | 332.26 ms | **348.70 ms** | **100.0%** | 7 | **0 / 0** | **6/6 + GLB OK** |
| **RP2040 最小系统 + I2C 传感器** | 2L | 22 | **0.47 ms** | **43.63 ms** | 276.86 ms | **325.13 ms** | **100.0%** | 21 | **0 / 0** | **6/6 + GLB OK** |
| **ESP32-C3 4 层 IoT 节点** | 4L | 17 | **0.63 ms** | **35.35 ms** | 257.45 ms | **297.00 ms** | **100.0%** | 19 | **0 / 0** | **8/8 + GLB OK** |

### 2. `release-lite` (`opt-level="z"`, 784.0 KB) 实测耗时

| 硬件作品 | 层数 | SPICE 仿真 | 布局+布线+等长+泪滴+DRC | 高清 PNG/SVG 渲染 | 总耗时 | 布通率 | ERC / DRC | Gerber & 3D GLB |
| :--- | :---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L | 3.47 ms | 41.12 ms | 526.89 ms | **575.58 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **二阶 Sallen-Key 1kHz 滤波 (含 `.noise`)** | 2L | 5.44 ms | 18.58 ms | 596.17 ms | **623.42 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **RP2040 最小系统 + I2C 传感器** | 2L | 1.68 ms | 91.81 ms | 502.90 ms | **602.72 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **ESP32-C3 4 层 IoT 节点** | 4L | 1.70 ms | 60.66 ms | 472.40 ms | **539.92 ms** | **100.0%** | **0 / 0** | **8/8 + GLB OK** |

---

## 三、SPICE 物理、FFT 失真、噪声谱与高速 SI 求解精度验证

所有精度与健壮性验证均纳入 `cargo test` 自动化门禁（共 **57 项单元与集成测试，100% 通过**）：

| 验证电路 / 物理定律 | 理论解析值 | `kirch v2.3.0` 实测值 | 误差 / 门禁 | 结果 |
| :--- | :---: | :---: | :---: | :---: |
| **Radix-2 FFT 三次谐波失真** (`1.0V@1kHz + 0.1V@3kHz`) | `THD = 10.00%`, `SFDR = 20.0 dBc` | 精确吻合 + `fft_spectrum.png` | `< 0.35%` | PASS |
| **纯净正弦波 FFT 本底与 ENOB** (`1.0V@1kHz`) | `THD → 0%`, `ENOB > 8 bit` | `THD < 0.25%`, `ENOB > 8 bit` | `assert < 0.5%` | PASS |
| **电阻 Johnson-Nyquist 白噪声** ($10\text{k}\Omega, 10\text{Hz}..100\text{kHz}$) | $12.872\text{ nV}/\sqrt{\text{Hz}}$ / $4.070\,\mu\text{V}_{\text{rms}}$ | 精确吻合 | `< 0.5%` / `< 1.0%` | PASS |
| **RC 低通 $kT/C$ 噪声定理** ($10\text{k}\Omega, 10\text{nF}$) | $\sqrt{k_B T/C} = 0.6436\,\mu\text{V}_{\text{rms}}$ | 精确吻合（自动出 `noise_psd.png`） | `< 1.5%` | PASS |
| **两级级联 `subckt rc_stage` 滤波截止频率** | $f_c = 0.3742 f_0 = 595.6\text{ Hz}$ | 精确吻合 + 0 DRC | `< 1.0%` | PASS |
| **二阶 Sallen-Key 巴特沃斯低通** ($f_c=1000\text{ Hz}, Q=0.7071$) | $1000.0\text{ Hz}\ @\ -90.0^\circ$ | **$999.6\text{ Hz}\ @\ -90.0^\circ$** | `0.04%` | PASS |
| **4 层 BGA-16 狗骨扇出 + QFN-32 自动布线** | 4 内球自动 45° 过孔扇出 | 100% 布通，0 DRC，>= 4 扇出过孔 | `0 DRC` | PASS |
| **一键打板 `fab_gerber.zip` PKZIP CRC-32 往返校验** | 全部 Gerber + `.drl` 完整归档 | EOCD + CD + Local + CRC-32 全检通过 | 100% 字节一致 | PASS |
