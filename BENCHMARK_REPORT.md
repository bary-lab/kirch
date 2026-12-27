# `kirch` 性能、精度、制造合规性与二进制体积基准报告（BENCHMARK_REPORT.md）

> 测量版本：`kirch v2.2.0`  
> 测试平台：macOS (Darwin, Apple Silicon ARM64, 8 Cores) · `rustc 1.97.1` · 零第三方外部依赖（`std` only）· `0 unsafe`

---

## 一、单二进制体积实测（`v2.2.0` 严格门槛 `<= 850 KB`）

| 构建配置 | 编译参数 | 精确字节数 | 体积 | 相对 850 KB 门槛 | 对比 KiCad 落盘 (~6 GB) |
| :--- | :--- | ---: | ---: | ---: | ---: |
| **`release-lite`** | `opt-level="z"`, `lto="fat"`, `codegen-units=1`, `strip=true`, `panic="abort"` | **786,256 B** | **767.8 KB (0.75 MB)** | **仅占 90.3%（盈余 82.2 KB）** | **小 ~8,100 倍** |
| **`release`** | `opt-level=3`, `lto="thin"`, `strip=true` | 1,363,488 B | 1,331.5 KB (1.30 MB) | — | 小 ~4,700 倍 |

- **外部运行时依赖**：**0**（无 C++、无 ngspice、无 Java/JVM、无 Python、无 Node.js、无第三方 Rust crates）。
- **`unsafe` 代码块数量**：**0**。

---

## 二、四大真实硬件工程端到端性能与质量基准（`v2.2.0`）

### 1. `release` (`opt-level=3`, 1.30 MB) 实测耗时与布线结果

| 硬件作品 | 层数 | 元件 | SPICE 仿真 | 布局+布线+等长+泪滴+DRC | 高清 PNG/SVG 渲染 | 总耗时 | 布通率 | 过孔数 | ERC / DRC | Gerber & 3D GLB |
| :--- | :---: | :---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: | :---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L | 14 | **0.55 ms** | **12.37 ms** | 316.23 ms | **332.15 ms** | **100.0%** | 4 | **0 / 0** | **6/6 + GLB OK** |
| **二阶 Sallen-Key 1kHz 滤波 (含 `.noise`)** | 2L | 12 | **2.78 ms** | **12.50 ms** | 378.81 ms | **397.81 ms** | **100.0%** | 7 | **0 / 0** | **6/6 + GLB OK** |
| **RP2040 最小系统 + I2C 传感器** | 2L | 22 | **0.53 ms** | **48.94 ms** | 319.69 ms | **373.29 ms** | **100.0%** | 21 | **0 / 0** | **6/6 + GLB OK** |
| **ESP32-C3 4 层 IoT 节点** | 4L | 17 | **0.67 ms** | **38.66 ms** | 308.60 ms | **351.60 ms** | **100.0%** | 19 | **0 / 0** | **8/8 + GLB OK** |

### 2. `release-lite` (`opt-level="z"`, 767.8 KB) 实测耗时

| 硬件作品 | 层数 | SPICE 仿真 | 布局+布线+等长+泪滴+DRC | 高清 PNG/SVG 渲染 | 总耗时 | 布通率 | ERC / DRC | Gerber & 3D GLB |
| :--- | :---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L | 2.06 ms | 21.29 ms | 587.53 ms | **616.20 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **二阶 Sallen-Key 1kHz 滤波 (含 `.noise`)** | 2L | 6.59 ms | 21.99 ms | 733.12 ms | **765.43 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **RP2040 最小系统 + I2C 传感器** | 2L | 1.46 ms | 78.46 ms | 562.02 ms | **648.83 ms** | **100.0%** | **0 / 0** | **6/6 + GLB OK** |
| **ESP32-C3 4 层 IoT 节点** | 4L | 1.87 ms | 65.28 ms | 534.02 ms | **606.86 ms** | **100.0%** | **0 / 0** | **8/8 + GLB OK** |

---

## 三、SPICE 物理、噪声谱与高速 SI 求解精度验证

所有精度与健壮性验证均纳入 `cargo test` 自动化门禁（共 **52 项单元、物理、噪声谱、层次化 `subckt`、`.kicad_mod`、HTML5 检查器、高速 SI、3D 导出、畸形输入健壮性、端到端与 MCP 子进程测试，100% 通过**）：

| 验证电路 / 物理定律 | 理论解析值 | `kirch v2.2.0` 实测值 | 误差 / 门禁 | 结果 |
| :--- | :---: | :---: | :---: | :---: |
| **电阻 Johnson-Nyquist 白噪声** ($10\text{k}\Omega, 10\text{Hz}..100\text{kHz}$) | $12.872\text{ nV}/\sqrt{\text{Hz}}$ / $4.070\,\mu\text{V}_{\text{rms}}$ | 精确吻合 | `< 0.5%` / `< 1.0%` | PASS |
| **RC 低通 $kT/C$ 噪声定理** ($10\text{k}\Omega, 10\text{nF}$) | $\sqrt{k_B T/C} = 0.6436\,\mu\text{V}_{\text{rms}}$ | 精确吻合（自动出 `noise_psd.png`） | `< 1.5%` | PASS |
| **Sallen-Key 1kHz 音频滤波噪声与 SNR** (`OPA134`) | 1kHz 噪声峰值 + 8 nV/√Hz 本底 | `2.752 µVrms`, `SNR = 111.2 dB` | `U1 88.4%` | PASS |
| **两级级联 `subckt rc_stage` 滤波截止频率** | $f_c = 0.3742 f_0 = 595.6\text{ Hz}$ | 精确吻合 + 0 DRC | `< 1.0%` | PASS |
| **二阶 Sallen-Key 巴特沃斯低通** ($f_c=1000\text{ Hz}, Q=0.7071$) | $1000.0\text{ Hz}\ @\ -90.0^\circ$ | **$999.6\text{ Hz}\ @\ -90.0^\circ$** | `0.04%` | PASS |
| **RLC 欠阻尼二阶瞬态超调峰值** | $8.023\text{ V}$ | $8.02\text{ V}$ | `< 0.50%` | PASS |
| **硅二极管温漂系数** (`temp -40C..85C`) | $\approx -2.0\text{ mV}/^\circ\text{C}$ | 负温漂严格单调下降 | `-1.0..-3.5 mV/°C` | PASS |
| **Hammerstad-Jensen 50Ω 微带 & 90Ω 差分综合** | $50.00\,\Omega$ / $90.00\,\Omega$ | $50.00\,\Omega$ / $90.00\,\Omega$ | `< 0.10 Ω` | PASS |

---

## 四、工业制造、跨平台 CI 与协议合规性汇总

- **跨平台 CI 与自动发布**：GitHub Actions 全量覆盖 `ubuntu-latest`、`macos-latest` 与 `windows-latest`；Tag `v*` 自动构建三平台 `release-lite` 单二进制与 `SHA256SUMS.txt` 并发布至 GitHub Releases。
- **RS-274X Gerber / Excellon / KiCad / 3D GLB / HTML5**：全部产物 100% 通过内置语法与结构校验；`board_viewer.html` 100% 零外部 CDN 离线可用。
