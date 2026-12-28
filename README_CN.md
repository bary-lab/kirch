# `kirch` — 纯 Rust AI 原生全闭环硬件 EDA 引擎

> **一个仅 `962 KB`、零第三方依赖、编译器级 `#![forbid(unsafe_code)]` 且提供浏览器 `wasm32` 内存公共 API（`wasm_api`）的纯 Rust 单二进制文件**，一站打通：**参数化层次 `subckt` 电路 + 44 种封装（含压控开关 `sw`/测试点 `tp_1mm`/BGA-16/QFN-32）与双面 `@bottom` 贴装 + 机械 `corner_radius`/`mounting_hole`/内部高压隔离铣槽 `cutout` + 多线总线 `length_match` + 原生 KiCad `.kicad_mod` / `.kicad_sch` 双向导入 → 零仿真瞬时诊断 (`kirch inspect`)、DFM/BOM 阶梯报价、整板质量/重心、ICT 针床覆盖率与 IPC-7525 钢网面积比审计 (`kirch bom`) → 真 MNA SPICE/RF/PI 仿真（DC/AC 含波特环路裕度 `SIM-STAB`、AC 谐振 $Q$ 尖峰 `SIM-PEAK`、SPICE↔2D 热场 PDE 双向自洽电-热协同与热失控检测 `electro_thermal`/`THERM-RUNAWAY`、功率电感磁芯饱和与纹波电流审计 `SIM-ISAT`、伴随矩阵直流灵敏度 `sens`/`.SENS` 与小信号传输函数 `tf`/`.TF`、PDN 电源目标阻抗/反谐振峰 `SI-PDN` + `pdn_impedance.png`、小信号 `zin`/`zout`/`psrr` (`SIM-PSRR`)、有损/无损传输线 `tline`、全套四大线性受控源 `vcvs` `E`/`vccs` `G`/`cccs` `F`/`ccvs` `H` 与 IPC/NASA 元器件电应力降额安全审计 `DERATE-001`/二端口 S 参数与 Touchstone `.s2p`/确定性最坏极值角 `corner`/带断点钳位与阶跃指标 `t_r`/`%OS`/`t_s` 的开关电源瞬态/器件参数扫描 `sweep`/温漂/六西格玛蒙特卡洛良率与 $C_{pk}$ (`SIM-YIELD` + `mc_hist.png`)/噪声谱/FFT 失真/互感变压器 `K`/任意分段线性 `pwl`/Buck DC-DC） → 标准 SPICE3/ngspice `.cir` 导出（含 `T`/`E`/`G`/`F`/`H`/`.SENS`/`.TF` 卡） → 语义硬件与电气版本对比 (`kirch diff`) → 2/4 层 PCB 自动布局、BGA 45° 狗骨扇出、差分/多线总线蛇形等长 (`SI-SKEW`)、布线后物理走线传输线反标 (`tline_net` / `SI-RING`)、高速过孔 3D 寄生阻抗 (`SI-VIA`) 与伴随回流地孔审计及自动补放 (`SI-RETVIA` + `--autofix`)、自动 GND 缝合过孔 (`stitch_gnd`)、Courtyard 防重叠自动分离 (`DRC-010`)、板厂 CAM 全套审单（`DRC-011..015`）、禁布区/铣槽与泪滴 → IPC-2141 阻抗 + IPC-2221 载流温升/直流 IR-Drop (`SI-IRDROP`)/绕槽爬电感知高压安规间隙 (`DRC-HV`) + 平行走线串扰/3W 规则审计 (`SI-004`) → 工业级多拼板 V-Cut 拼版器（`kirch panel`，含双面 `F/B.Paste` 与 `B.SilkS`）→ 一键打板 `fab_gerber.zip`、全套 Gerber/Excellon/IPC-D-356/BOM/CPL、厂级 SMT 贴片装配图 `assembly_top/bot.svg`、ECAD-MCAD 标准 AutoCAD R12 `board_outline.dxf`、KiCad 工程、双面 2D `pcb_bottom.png` 与 3D `.glb`（含 Pin-1 圆点与二极管阴极条带）及零 CDN 交互式 HTML5 浏览器检查器（六视图几何一致 + Top/Bottom 翻转）**。

[English README](README.md) · [竞品深度调研 (COMPETITOR_ANALYSIS.md)](COMPETITOR_ANALYSIS.md) · [性能与精度基准报告 (BENCHMARK_REPORT.md)](BENCHMARK_REPORT.md) · [全版本迭代日志 (ITERATION_LOG.md)](ITERATION_LOG.md)

---

## 实机渲染作品预览（100% 由 `kirch v2.5.0` 零依赖内置引擎生成）

| 4 层 ESP32-C3 IoT 节点（蓝油沉金 + `RF_ANTENNA` 禁布区 + 泪滴） | 2 层 RP2040 + BME280 开发板（绿油沉金 + USB 差分对） |
| :---: | :---: |
| ![ESP32-C3 4层PCB](docs/previews/esp32_4layer_pcb.png) | ![RP2040 2层PCB](docs/previews/rp2040_pcb_top.png) |

| 二阶 Sallen-Key 1kHz 巴特沃斯波特图（`999.6 Hz @ -90.0°`） | 12V→5V Buck DC-DC 开关电源示波器（`VOUT=5.01V`, `SW`, `I(L1)`） |
| :---: | :---: |
| ![Sallen-Key 波特图](docs/previews/sallen_key_bode.png) | ![Buck DC-DC 瞬态波形](docs/previews/buck_dcdc_waveform.png) |

| SPICE `.noise` 噪声功率谱密度（`2.752 µVrms`, `SNR 111.2 dB`） | 工业 2×2 V-Cut 拼板（4 工艺定位孔 + 3 非对称 Mark 点） |
| :---: | :---: |
| ![Sallen-Key 噪声谱密度](docs/previews/sallen_key_noise.png) | ![USB-C LDO 2x2 拼板](docs/previews/usbc_ldo_panel_2x2.png) |

---

## 核心特性与杀手级优势

传统硬件自动化不得不拼装庞大的异构工具链（`KiCad 6GB+` + `ngspice C` + `FreeRouting JVM` + `Python/Node 胶水脚本`）。**`kirch`** 将全部物理仿真、高速信号与电源完整性、元器件电应力降额、高压安规与板厂 CAM 全量审计、自动布线、光学渲染和 3D/DXF/制造导出全部用纯 Rust 标准库从零实现，编译成 **962.2 KB**（`release-lite`）的单一可执行文件，让 AI Agent 在 **255–342 毫秒内**一次性闭环验证电路“能不能通电、器件会不会过载击穿、六西格玛良率与高速传输线/PDN/PSRR 稳不稳、高压安规与 CAM 审单达不达标、板子能不能直接打出来并与机箱结构 100% 匹配”。

- **功率电感磁芯饱和与纹波电流审计（`SIM-ISAT`）+ 高速换层过孔伴随回流地孔审计与自动补放（`SI-RETVIA` + `--autofix`）+ 突破 130 项测试里程碑并跨页瘦身回落 `962.2 KB`（v2.5.32）**：支持在电感器件声明饱和电流 `i_sat=`（如 `L1: ind_0805 = 100u i_sat=4A`），在 DC OP 与瞬态仿真中精确追踪电感支路峰值电流 $I_{L,\text{peak}}$、谷值与纹波 $\Delta I_L = I_{\max} - I_{\min}$（RL 阶跃充电误差 `< 1.0%`），输出 `simulation.inductor_saturation` 及 `derating` JSON，超 `80%` 发 Warning、超 `100%` 发 **`SIM-ISAT` Error** 拦截开关电源磁芯饱和炸管；同步审计全部高速信号换层过孔距最近 `GND` 回流过孔的距离（`> 2.5 mm` 触发 **`SI-RETVIA`** 并输出 `signal_integrity.return_vias` JSON），并在 `--autofix` 中自动于安全环内补放 DRC 安全 `GND` 回流地孔（补放后 `SI-RETVIA` 归零且 `0 DRC`）；通过对 `dsl.rs` / `library.rs` / `pipeline.rs` / `html_viewer.rs` / `export.rs` 查表化与消除单态化，将 `release-lite` 再次跨页压回 **`985,280 B (962.2 KB)`**（`-16.1 KB`）。

- **SPICE ↔ 2D 板级热场双向自洽电-热协同仿真（`electro_thermal` / `THERM-RUNAWAY`）+ 高速过孔 3D 寄生阻抗不连续审计（`SI-VIA`，v2.5.31）**：`sim { ... }` 新增 `electro_thermal [max_iter=6] [tol=0.2] [runaway_c=135]`，每轮将 `solve_board_thermal_map_with_traces` 解出的每颗器件局地温度 $T_{\text{local}}(x_i,y_i) + P_i R_{\theta JC}$ 反馈回逐器件独立温漂 SPICE 模型（电阻 `tc1`/`tc2`、二极管/BJT 独立 $V_T(T_i)$ 与 $I_S(T_i)$）迭代至自洽平衡（PTC 正温漂自限流平衡功率与 2D PDE 能量守恒误差 `< 1.0%`；NTC 负温漂正反馈精确检出单调升温失控并触发 **`THERM-RUNAWAY`** 严重告警）；同步基于经典 Howard Johnson / Bogatin 公式实现高速过孔寄生电感 $L_{\text{via}}$、寄生电容 $C_{\text{via}}$、特征阻抗 $Z_{\text{via}}=\sqrt{L_{\text{via}}/C_{\text{via}}}$ 与反射系数 $|\Gamma|$ 审计（误差 `< 0.5%`），输出至 `signal_integrity.via_impedance` JSON，失配超 `35%` 精准触发 **`SI-VIA`**（全 5 套内置示例板 0 误报）。

- **SPICE AC 谐振品质因数 $Q$ 与异常尖峰审计（`SIM-PEAK`）+ 铜走线焦耳发热反标 2D 电-热 PDE 闭环 + 跨页瘦身回落 `962.2 KB`（v2.5.30）**：AC 引擎新增对数抛物线顶点精化与双边 $-3\text{ dB}$ 交越插值，自动提取谐振峰频率 $f_0$、$-3\text{ dB}$ 带宽 $\text{BW}$、品质因数 $Q=f_0/\text{BW}$（串联 RLC 带通 $f_0=159.155\text{ kHz}, Q=10.000$ 误差 `< 1.0%`）及异常尖峰 `peaking_db`（支持 `max_peak=` 或低通 `> 3 dB` 触发 **`SIM-PEAK`** 建议加阻尼）；将 `ir_drop` 走线段焦耳热 $I^2 R_{\text{seg}}$ 沿实际走线几何反标沉积至 2D 热场 PDE（整板总能耗平衡误差 `< 1.0%`，高流细走线在热图上呈现真实温升）；同步通过 `Json::kv` 紧凑序列化（替换 111 处 `Json::obj`）与去内联 MNA 印记消除 `Location` 膨胀，将 `release-lite` 再次逆向压降 **`-16.1 KB` 回落至 `962.2 KB`**（`__DATA_CONST` 回落至 `31.4 KB`）。

- **高频趋肤效应/介质插入损耗预算与有损 AC `tline` + Onderdonk 铜走线熔断电流与 $I^2 t_{\text{melt}}$ 安全审计（`DFM-FUSE`，v2.5.29）**：新增板材损耗角正切 `tan_delta`（FR-4 默认 `0.02`）与高频铜趋肤深度 $\delta(f)$（1 GHz 实测 `2.090 µm` 误差 `< 0.5%`）、导体趋肤衰减 $\alpha_c(f)\propto\sqrt{f}$ 与介质极化衰减 $\alpha_d(f)\propto f\tan\delta$，为每条高速网输出 `1/5/10 GHz` 插入损耗预算至 `signal_integrity.insertion_loss` JSON，并在 AC `tline` 支持 `loss_db=` 有损传播常数 $\gamma=\alpha(f)+j\omega T_d$（匹配端接衰减误差 `< 0.5%`）；同步实现经典 **Onderdonk (1944)** 铜走线熔断积分 $I^2 t_{\text{melt}}$ 与 10 ms/100 ms 熔断电流（误差 `< 0.5%`），输出 `dfm_summary.fusing` 并自动交叉比对 `inrush` 浪涌能量，若 $I^2 t_{\text{melt}} < 2 I^2 t_{\text{inrush}}$ 精准触发 **`DFM-FUSE`** 严重告警（5 套内置示例板 0 误报）。

- **SPICE 交流功率因数与电流谐波畸变审计（`power_quality` / `PF` / `THD_I` / `SIM-PF`）+ 高速差分对紧耦合度与非耦合段审计（`SI-DIFF`，v2.5.28）**：`sim { ... }` 新增 `power_quality source(V_IN) freq=50 [min_pf=0.85] [max_thd=20]`，在瞬态末周期执行无频谱泄漏 128 点重采样与整数次 DFT 谐波分析，精确计算 $V_{\text{rms}}$、$I_{\text{rms}}$、有功功率 $P$、视在功率 $S$、无功/畸变功率 $Q$、真实功率因数 $\text{PF}$、位移因数与 2–9 次电流畸变率 `thd_i_pct`（纯阻负载 $\text{PF}=1.000$ 误差 `< 0.5%`，45° RL 滞后负载 $\text{PF}=0.7071$ 误差 `< 1.5%`，非线性二极管整流电容滤波精准检出 `THD_I > 25%` 并触发 **`SIM-PF`**）；同步新增沿线高速差分对耦合覆盖率 `coupled_pct` 与最大连续非耦合分离段长度 `max_uncoupled_mm` 审计，输出 `signal_integrity.diff_coupling` JSON 并超标触发 **`SI-DIFF`**。

- **电源上电浪涌电流与 $I^2 t$ 熔断积分审计（`inrush` / `SIM-INRUSH`）+ 120+ 测试里程碑与 `__TEXT` 跨页瘦身（v2.5.27）**：`sim { ... }` 新增 `inrush source(V_IN) [max_i=2.0] [max_i2t=0.05]` 及 `assert inrush(V_IN) < 2A`，在瞬态仿真中精确追踪独立电源支路电流并计算峰值浪涌电流 $I_{\text{peak}}$、稳态电流 $I_{\text{steady}}$、浪涌倍率、充电电荷 $Q=\int I\,dt$ 及精确分段二次熔断能量积分 $I^2 t=\int I^2\,dt$（RC 阶跃充电 $I_{\text{peak}}=5.00\,\text{A}$、$Q=1.00\,\text{mC}$ 误差 `< 1.5%`、$I^2 t=0.0025\,\text{A}^2\text{s}$ 误差 `< 2.0%`），超限时触发 **`SIM-INRUSH`** 建议添加软启动斜坡或 NTC 限流；同步拆解 `kirch::run` 子命令并剥离内部 `BTreeMap<usize,f64>`/`BTreeMap<String,String>`/`BTreeMap<String,usize>` 三组单态化，将 `release-lite` 逆向压降 **`-16.3 KB` 回落至 `962.1 KB`**。

- **参考平面跨分割返回路径 EMC 审计（`SI-RET`）+ 高速数字信道 PRBS 眼图裕度仿真与荧光眼图（`eye` / `SI-EYE` / `eye_diagram.png`，v2.5.26）**：自动检测高速走线跨越参考平面 `keepout`/`cutout` 无铜空洞以及双面板反面长垂直异网走线割裂底层 GND 返回铺铜，精确计算跨分割长度、返回绕行距离与附加环路电感 $\Delta L_{\text{ret}}$（nH），输出 `signal_integrity.return_path` JSON 并在超标时触发 **`SI-RET`**（全 5 套内置示例板 0 误报）；`sim { ... }` 新增 `eye input(V_IN) output(VOUT) bitrate=100M [bits=24] [rise=0.5ns] [min_eye=50]`，通过确定性 PRBS-7 PWL 瞬态仿真与互相关 CDR 相位锁定精确提取眼高（V & %）、眼宽（UI）与峰峰值抖动（ps），渲染带红框眼模板的荧光 **`eye_diagram.png`**，并在眼高不达标时触发 **`SI-EYE`**。

- **高速走线分支残桩与多层板通孔残桩 $\lambda/4$ 谐振审计（`SI-STUB`）+ MOSFET/BJT/LDO 全器件能量闭环损耗瀑布（v2.5.25）**：基于每条信号网的真实走线拓扑图与多层叠层厚度自动检测悬空走线残桩（`trace_stub`）、高速 T 型分支桩线（`t_branch`）及 4 层板未用通孔铜筒残桩（`via_stub`），按 $f_{\text{null}} = \frac{c}{4 L\sqrt{\varepsilon_{\text{eff}}}}$ 精确计算四分之一波长陷波谐振频率（误差 `< 1.0%`）并触发 **`SI-STUB`** 建议菊花链布线或背钻，输出至 `signal_integrity.stubs` JSON（全 5 套内置工程 0 误报）；同步将 **MOSFET**（$V_{DS}I_D$）、**BJT**（$V_{CE}I_C+V_{BE}I_B$）与 **LDO**（$(V_{\text{in}}-V_{\text{out}})I_{\text{out}} + V_{\text{in}}I_q$）瞬时功率积分纳入 `efficiency` 损耗瀑布（满足全器件能量守恒 $P_{\text{out}}+\sum P_{\text{loss}}\approx P_{\text{in}}$ 误差 `< 1%`），并在 `board_viewer.html` 侧边栏展示紧凑效率/损耗徽章。

- **电源瞬态转换效率与损耗分解审计（`efficiency` / `SIM-EFF`）+ DRC 安全散热过孔阵列与 2D 热场 PDE 物理耦合（`thermal_vias`，v2.5.24）**：新增 `efficiency input(V_IN) load(RL) [min_eff=80] [window_pct=25]`，对稳态末段瞬态窗口执行精确梯形积分输出输入功率 $P_{\text{in}}$、负载输出功率 $P_{\text{out}}$、精确转换效率 $\eta\%$（串联网络误差 `< 0.1%`）、输出纹波百分比及各电阻/二极管/开关器件损耗占比，低于规格触发 **`SIM-EFF`**；新增 `thermal_vias: true`（及 `--autofix` 对 `>= 0.25W` 发热件自动布孔）在发热器件周边安全布置 `0.30/0.60 mm` GND 散热过孔阵列（0 DRC），通过对称调和面内导热耦合进 2D 热场 PDE，严格保持全局能量守恒同时显著降低热点峰值温度 `> 3°C`。

- **射频史密斯圆图（`smith_chart.png`）与精确群延时（$\tau_g = -d\phi/d\omega$）+ PCB 铜平衡翘曲审计（`DFM-CU`）与 HTML5 红外热成像叠加层（v2.5.23）**：AC 与 2 端口 S 参数新增非均匀三点拉格朗日二阶求导精确群延时 $\tau_g$ 提取（一阶 RC 低通低频 `100 µs` 与截止点 `50 µs` 误差 `< 1.0%`）；启用 `sparam` 自动渲染标准 **射频史密斯圆图 `smith_chart.png`**（恒电阻圆、恒电抗圆弧、$S_{11}/S_{22}$ 轨迹与 Rollett $K$ 稳定徽章）；新增 `F.Cu`/`B.Cu` 栅格去重铜覆盖率平衡审计（失衡差 `> 20%` 触发 **`DFM-CU`** 防回流焊板弯翘曲）；`board_viewer.html` 新增一键切换 **`Thermal`** 红外热成像叠加层，打造零 CDN 四合一交互审查器。

- **2D 稳态 PCB 板级热传导 PDE 求解器与伪彩热成像图（`thermal_map.png` + `THERM-003`）+ SPICE 温漂系数（`tc1`/`tc2`）与射频 Rollett 稳定因子（$K, |\Delta|$ / `SIM-RFSTAB`，v2.5.22 — 突破 110 项测试）**：基于 SPICE 真实功耗与 FR-4/铜箔等效面内导热率、双面自然对流换热系数，使用零依赖有限体积 SOR 求解 2D 稳态热传导 PDE（绝热边界全局能量守恒误差 `< 1.0%`），精确刻画相邻发热器件的热叠加耦合，直出 Inferno 伪彩红外热成像图 **`thermal_map.png`** 与 `thermal_map` JSON（超 `85°C` 触发 **`THERM-003`**）；支持 `ppm`/`ppm/C` 单位与电阻/电容/LDO 二次温漂 `tc1`/`tc2`（误差 `< 0.01%`）；二端口 S 参数自动计算射频 Rollett 稳定因子 $K$ 与 $|\Delta|$，不满足 $K>1, |\Delta|<1$ 时精准触发 **`SIM-RFSTAB`**。

- **SPICE3 小信号直流传输函数（`tf` / `.TF` — 集齐 `.OP`/`.SENS`/`.TF` 三件套）+ PCB 内部机械开槽/高压隔离槽（`cutout`）与绕槽爬电感知 `DRC-HV`（v2.5.21）**：新增 `tf output(VOUT) input(V_VIN)`（同步导出标准 SPICE3 `.TF V(VOUT) V_VIN` 卡片及 `simulation.transfer_function` JSON），复用工作点精确雅可比矩阵 $\mathbf{J}(\mathbf{x}^*)$ 仅 2 次线性求解即可输出精确小信号增益 $A_v$、输入电阻 $R_{\text{in}}$ 与输出电阻 $R_{\text{out}}$（T 型电阻网络误差 `< 0.01%`，非线性硅二极管与 `vcvs` 闭环反馈放大器相对有限差分误差 `< 0.1%`）；`board { ... }` 新增 `cutout ["NAME"] (x, y, w, h)` 内部铣槽原语，六视图全链路贯通 `Edge.Cuts.gm1`、`board_outline.dxf`、`kicad_pcb`、`assembly_top/bot.svg`、2D `pcb_top/bottom.png`、3D `.glb` 与 `board_viewer.html`，并自动成为布局/布线/铺铜/DRC-009 硬禁布区；`DRC-HV` 升级为绕槽爬电感知安规审计（6 节点可见图精确求解沿板面绕槽最短爬电路径，同时保留 `>= 50%` 空气拉弧底线防击穿）。

- **SPICE 伴随矩阵直流灵敏度分析（`sens` / `.SENS`）+ 深度 Mach-O 减重瘦身（`release-lite` 狂降 `-65.2 KB` 至 `929.8 KB`，v2.5.20）**：新增 `sens output(VOUT)`（兼容导出标准 SPICE3 `.SENS V(VOUT)`），复用 DC OP 精确雅可比转置单次求解伴随方程 $\mathbf{J}^T \mathbf{z} = \mathbf{e}_{\text{out}}$，一次线性求解即可输出全部电阻、独立电压/电流源及 `vcvs`/`vccs` 的精确绝对灵敏度 $\frac{\partial V_{\text{out}}}{\partial p_i}$ 与归一化相对灵敏度 $S_{p_i}^{V_{\text{out}}}$（`% / 1%`），按 $|S|$ 降序接入 `simulation.sensitivity` JSON、CLI 与 `wasm_api`（分压器解析误差 `< 0.01%`，非线性二极管与 `vcvs` 闭环放大器相对中心有限差分误差 `< 0.1%`）；同时专项实施无损减重手术：以零分配 `compact_sort_by` 彻底清除全部 `core::slice::sort` 泛型单态化，剥离全库 15+ 个一次性 `BTreeMap`/`BTreeSet` 与全部 `HashMap`/`HashSet`/`hashbrown`，并为解析器/JSON/导出/绘图热路径加注精准 `#[inline(never)]`，在新增完整 `.SENS` 功能的同时将 `release-lite` 从 `994.9 KB` 强势压降至 **`929.8 KB`（`-65.2 KB`）**，全量 **106/106** 测试全绿！

- **SPICE 蒙特卡洛六西格玛良率与 $C_{pk}$ 审计（`SIM-YIELD` + `mc_hist.png`）+ 完整四大受控源（`cccs` `F` / `ccvs` `H`）+ 3D GLB 极性标识（v2.5.19）**：`mc` 蒙特卡洛分析现自动关联 `assert` 规格上下限（LSL/USL），计算精确制造良率 `yield_pct`、`overall_yield_pct` 与过程能力指数 $C_{pk} = \min(\frac{\text{USL}-\mu}{3\sigma}, \frac{\mu-\text{LSL}}{3\sigma})$（解析误差 `< 0.01%`），不达标（`< 99%` 或 $C_{pk} < 1.33$）触发 **`SIM-YIELD`** 并直出带 LSL/USL 规格红线与均值虚线的分布直方图 **`mc_hist.png`**；补全电流控制电流源 `cccs` `F` 与电流控制电压源 `ccvs` `H`（DC/AC/Transient 误差 `< 0.01%` + `.cir` 导出），实现 SPICE3 四大线性受控源（`E`/`G`/`F`/`H`）完整闭环；3D `.glb` 导出器新增顶/底双面白色 `Polarity_Marks` 材质几何（IC Pin-1 圆点与二极管/LED 阴极条带），并与 `assembly_top/bot.svg` 100% 一致；同时共享 DC/Transient 公共 MNA 印记、统一三端绘图管线与 `dsl.rs` 零分配关键字匹配，全量 **104/104** 测试通过并稳守 `< 1.0 MB`（`994.9 KB`）。

- **SPICE 线性受控源（`vcvs` `E` / `vccs` `G`）+ 布线后物理走线传输线反标（`tline_net` / `SI-RING`）+ 多线高速总线组等长匹配（`length_match` / `SI-SKEW`，v2.5.18 — 突破 101 项测试里程碑）**：新增 `vcvs` / `vccs` 线性受控源并全链路贯通 DC/AC/Transient MNA 与 SPICE3 `.cir` 导出（反相/同相反馈放大器与跨导级解析误差 `< 0.01%`，三极点 `vcvs` 环路与 `SIM-STAB` 精确联动）；新增布线后物理走线 SI 反标 `tline_net(NET) [max_overshoot=15 rs=15 rl=1M rise=0.25ns]`，自动从真实 PCB 布线提取走线长度 $L$、$Z_0$ 与 $T_d$ 并运行 Bergeron 瞬态反射仿真，输出 `post_route_si` JSON 并在过冲超限时触发 **`SI-RING`** 给出串联源端端接建议；新增 `length_match SPI (CLK, MOSI, MISO) tol=1.5mm` 多线总线组蛇形绕线补偿与偏斜审计，输出 `bus_skew` JSON 并在超限时触发 **`SI-SKEW`**。

- **SPICE 无损传输线（`tline` — Bergeron 时域反射 + AC 精确双曲导纳矩阵）+ HTML5 六视图翻转同步与二进制回落瘦身（v2.5.17）**：新增 `.kirch` `tline T1 (IN, [GND,] OUT[, GND]) z0=50 td=2ns` 及标准 SPICE3 `T` 卡片导出；时域实现带亚步长线性插值历史缓冲的 Bergeron 特征线诺顿等效模型，AC 频域写入精确双曲导纳矩阵（匹配端接 `< 1%` / `< 1% OS`、源端串联端接零振铃 `< 1%`、欠端接强反射首峰 $2\frac{Z_0}{R_s+Z_0}V_s=1.6667\,V_s$ 误差 `< 1.5%`、$\lambda/4$ 四分之一波长阻抗变换器误差 `< 1%`）；`board_viewer.html` 完整同步圆角板框、`mounting_holes`、`@bottom` 背面器件与 `Top/Bottom` 一键翻转按钮，实现 **Gerber / KiCad / DXF / 2D PNG / 3D GLB / HTML5 六视图 100% 几何一致**；并消除 Unicode 大小写折叠表、`library.rs` 静态引脚表零重定位压缩与 `pipeline.rs`/`dsl.rs` 去重，使 `release-lite` 反降 **`-16.5 KB`** 回落至 **`962.9 KB`**。

- **SPICE 小信号 `zin`/`zout`/`psrr`（`SIM-PSRR`）+ ECAD-MCAD AutoCAD R12 `board_outline.dxf` 与 KiCad 圆角/安装孔同步（v2.5.16）**：在 `src/spice_ac.rs` 复用复数 AC MNA 引擎新增 `zin node(NET)` / `zout node(NET)` 小信号戴维南阻抗扫描（RC 直流 $R$ 与 $f_c$ 处 $R/\sqrt{2}$ 误差 `< 0.5%`）以及 `psrr supply(VCC) output(VOUT) [min_db=40]` 电源抑制比审计（RC 滤波器 $10f_c$ 处实测与 $20.04\,\text{dB}$ 解析解误差 `< 0.5%`，不达标触发 **`SIM-PSRR`**）；新增纯 Rust AutoCAD R12 `generate_board_dxf`（写出 `board_outline.dxf` 与 `wasm_api::export_board_dxf`，含 `BOARD_OUTLINE` `LINE`/`ARC`、`MOUNTING_HOLES` `CIRCLE`、`COURTYARDS` 与 `KEEPOUTS` 图层），并在 `generate_kicad_pcb` 同步输出 `gr_arc` 圆角板框与 `MountingHole` 封装，实现 KiCad / Gerber / DXF / 3D GLB / SVG 五大视图 100% 几何一致。
- **SPICE 瞬态阶跃响应工程指标（$t_r$ / `%OS` / $t_s$）+ 机械圆角板框与安装孔全链路贯通（v2.5.15）**：瞬态求解器自动采用亚采样线性插值提取 10%–90% 上升时间 `rise_time_s`（RC 理论解 $\ln(9)RC$ 误差 `< 1.5%`）、超调百分比 `overshoot_pct`（$\zeta=0.25$ 欠阻尼 RLC 理论 `44.43%` 误差 `< 2.0%`）与 ±2% 整定时间 `settling_time_s`，支持 `assert [tran] overshoot/rise_time/settling_time(NET) < ...` 断言并输出至 JSON/`wasm_api`；`board { ... }` 新增机械结构原语 `corner_radius: 2.5mm` 与 `mounting_hole (x, y) drill=3.2mm [pad=5.8mm] [net=GND]`，全链路贯通 RS-274X `G75/G03` 圆弧 `Edge.Cuts.gm1`、Excellon `.drl`、铜层/阻焊开窗（钢网严格排除）、自动布局/布线/铺铜/DRC 禁布避让、`assembly_top/bot.svg`、2D `pcb_top.png` 与 3D `.glb` 圆角板体。
- **元器件电应力降额安全审计（`DERATE-001`）+ 丝印压焊盘（`DRC-014`）与悬空孤铜岛连通性清理（`DRC-015`，v2.5.14）**：基于 SPICE DC OP 与瞬态波形包络（电阻采用连续 RMS 热功耗 $V_{\text{rms}}^2/R$、电容采用瞬时峰值耐压 $|V_C|_{\max}$），按贴片/直插封装默认额定值（0402 `62.5 mW` / 0603 `100 mW` / 0805 `125 mW` / 1206 `250 mW` / 2512 `1.0 W`）及 `.kirch` 显式 `p_rated=`/`v_rated=`/`i_rated=` 属性自动审计降额率，电阻超 `70%/100%`、电容超 `80%/100%` 触发 **`DERATE-001`** 告警/报错并输出结构化 `derating` JSON；新增 **`DRC-014`** 同面丝印压 SMD 阻焊开窗（`+0.05 mm`）审计；并将铺铜清理升级为 BFS 电气连通性修剪（自动识别并移除被走线围死且未接目标网焊盘/过孔/热焊盘花焊的任意面积悬空孤铜岛，未修剪时触发 **`DRC-015`**，同步上报 `dead_copper_islands_removed` 至 `dfm_summary` JSON）。
- **板厂 CAM 审单三大退单杀手（`DRC-011` / `DRC-012` / `DRC-013`）+ 图表/Gerber/CLI 去重瘦身（v2.5.13）**：在 `src/check.rs` 与 `src/dfm.rs` 补齐工业板厂 CAM 必查三项规则：**`DRC-011`** 最小孔环宽（Annular Ring `< 0.10 mm` 报错）、**`DRC-012`** 同面相邻不同网络 SMD 焊盘阻焊桥/细丝审计（按单边 `0.05 mm` 阻焊扩张校验 `dam < 0.08 mm` 或无阻焊桥连锡风险）、**`DRC-013`** 同层同网络开阔区铜线锐角蚀刻陷阱（Acid Trap `< 60°`，自动排除焊盘/过孔实心铜覆盖交点），同步暴露 `min_annular_ring_mm` 与 `min_mask_dam_mm` 至 `dfm_summary` JSON，全部 5 个内置真实工程 0 误报；同时抽离 `plot.rs` 公共对数/线性网格与辉光折线、`export.rs`/`panel.rs` 共享 Gerber 瓦片写手、`check.rs` `push_diag` 与 `main.rs` 共享仿真打印器，将 `release-lite` 反降 **`-16.1 KB`** 回落至 **`946.6 KB`**。
- **直流走线 IR-Drop 压降审计（`SI-IRDROP`）+ `pdn_impedance.png` 双对数图 + IPC-2221B 电压感知高压安规间隙审计（`DRC-HV`，v2.5.12）**：在 `src/si.rs` 与 `src/check.rs` 基于实际走线长度/线宽/铜厚（1 oz = `35 µm`）、铜电阻率温升修正及过孔桶壁电阻结合 SPICE DC 电流精确计算走线电阻 $R_{\text{net}}$、压降 $\Delta V_{\text{drop}}$ 与焦耳损耗 $P_{\text{loss}}$（闭式解析误差 `< 0.5%`），超 `2%` 或 `50 mV` 时触发 **`SI-IRDROP`** 并输出 `ir_drop` JSON；新增 `render_pdn_png` 自动绘制带 $Z_{\text{target}}$ 红色虚线与反谐振峰标注的双对数 **`pdn_impedance.png`**；新增 **IPC-2221B Table 6-1** 电压感知高压电气间隙 DRC（**`DRC-HV`**），按 SPICE DC 节点压差自动检查走线/焊盘安全间距（如 `200 V` 要求 `0.80 mm`），所有低压工程零误报。
- **PDN 电源分配网络目标阻抗谱与反谐振峰审计（`pdn` / `SI-PDN`）+ 双面 2D `pcb_bottom.png` 与拼板钢网全链路闭环（v2.5.11）**：在 `src/spice_ac.rs` 与 `src/check.rs` 支持 `pdn rail(V3V3) [z_target=0.25 | v_ripple=50mV i_step=0.2A] [f_start=1e3 f_stop=1e8 points=80]`，注入 1 A AC 电流源并按封装物理规律建模去耦电容串联寄生 `ESR`/`ESL`，精确求解自谐振谷（$f_{\text{SRF}}$ 与 ESR 误差 `< 1%`）与并联去耦电容反谐振峰并触发 **`SI-PDN`** 诊断（同步输出 `pdn_audit` JSON）；在 `src/pcb_render.rs` 补齐 `@bottom` 器件底面封装、Pin-1 极性点与镜像丝印位号渲染（`pcb_bottom.png`），并在 `src/panel.rs` 拼板包同步阵列拼接 `F.Paste.gtp`、`B.Paste.gbp`、`B.SilkS.gbo` 与双面 CPL。
- **SMT 锡膏钢网 Gerber（`F.Paste.gtp`/`B.Paste.gbp`）+ IPC-7525 面积比审计（`DFM-PASTE`）+ 双面 `@bottom` 3D GLB 与二进制瘦身（v2.5.10）**：在 Gerber 与 `fab_gerber.zip` 制造包中补齐顶面锡膏钢网层 `F.Paste.gtp`（以及双面板同步输出 `B.Paste.gbp` 与 `B.SilkS.gbo`），采用 5% 标准线性内缩且严格排除通孔焊盘与测试点；新增 **IPC-7525** 激光钢网面积比审计（$AR = \frac{LW}{2t(L+W)}$ / $AR = \frac{D}{4t}$，默认 `0.12 mm` 钢网），细间距焊盘 $AR < 0.66$ 触发 **`DFM-PASTE`** 告警并建议减薄至 `0.10 mm` 钢网；双面 `@bottom` 器件现完整向板底面（$-Y$）生成 3D GLB 焊盘与实体封装；并通过无损重构 `library.rs` 引脚别名、`canvas.rs` `u8` 矢量字体表、共享 Gerber 写手与紧凑 HTML5 模板，将 `release-lite` 体积反降 **16.5 KB** 回落至 **`946.5 KB`**。
- **SPICE 环路稳定性与波特图裕度审计（`SIM-STAB`）+ 厂级 SMT 贴片装配图导出（`assembly_top.svg` / `assembly_bot.svg`，v2.5.9）**：在 `src/spice_ac.rs` 与 `src/check.rs` 自动对 AC 曲线采用对数频率线性插值提取单位增益交越频率 $f_{\text{ugf}}$、相位裕度 $\text{PM}^\circ$、$-180^\circ$ 相位交越 $f_{180}$、增益裕度 $\text{GM dB}$ 与共振峰值（三极点闭式解析解全指标误差 `< 0.5%` / `< 0.5°` / `< 0.2 dB`），支持 `stability min_pm=45 min_gm=6 max_peak=6` 并在不满足裕度或严重欠阻尼谐振时触发 **`SIM-STAB`** 诊断；新增纯 Rust 矢量 SMT 贴片装配图导出器（自动输出 `assembly_top.svg`，存在 `@bottom` 背面器件时同步镜像输出 `assembly_bot.svg`），内置板框与尺寸标尺、钻孔十字、3 颗非对称光学 Fiducial 靶、Pin-1 红点与 45° 倒角极性标记、自适应旋转居中 RefDes 及装配信息标题栏。
- **确定性最坏极值角分析（`corner`）+ `tp_1mm` 测试点与 ICT 针床测试覆盖率审计（v2.5.8）**：在 `src/spice.rs` / `src/dsl.rs` 新增航空/车规级确定性极值角分析 `corner temp=-40C..85C tol=5% [probe(...)]`，基于局部灵敏度 $\partial y / \partial p_i$ 仅用 $O(K+2)$ 次求解即可锁定 DC 节点电压与 AC `-3 dB` 截止频率的精确最坏极值上下界与 RSS 容差（分压器解析误差 `< 0.001%`），同步输出至 CLI、`worst_case_corners` JSON、`wasm_api` 与 MCP `kirch_simulate`；内置第 44 种封装 **`tp_1mm`**（1.0 mm ENIG SMD 圆形测试点）并在 `src/dfm.rs` 计算 ICT 针床测试覆盖率（`test_coverage_pct` 与 `uncovered_nets`），直出至 `kirch inspect` 与 `dfm_summary`。
- **平行走线串扰与 3W 规则审计（`SI-004`）+ 整板物理质量与 2D 重心遥测（v2.5.7）**：在 `src/si.rs` 与 `src/check.rs` 实现同层相邻平行走线重叠段检测与微带线近端串扰耦合系数 $K_b = \frac{1}{1+(s/h)^2}$ 及 NEXT 百分比计算，对违反 3W 规则（$s < 3w$）的敏感平行段输出 **`SI-004`** 告警并接入 `si.crosstalk` JSON（全部 5 个内置真实工程维持 0 ERC / 0 DRC 错误）；在 `src/dfm.rs` 新增 FR-4 基材（$1.85\,\text{g/cm}^3$）、铜箔（$8.96\,\text{g/cm}^3$）与贴装器件质量汇总及 2D 质心 `(cog_x_mm, cog_y_mm)` 计算，同步输出至 `dfm_summary.physical` JSON 与 `kirch inspect` / `kirch bom`，便于无人机/航电质量预算与 `voigt` 模态结构联合仿真。
- **DFM 工艺复杂度与多批量 BOM 成本估算（`kirch bom`）+ `DRC-010` 封装禁占区重叠检测与自动分离（v2.5.6）**：新增 `src/dfm.rs` 与 `kirch bom <file.kirch> [--qty 100] [--json]`，确定性计算板面积、IPC-6012 Class 2/3 与 JLCPCB Standard/Advanced 工艺档位、钻孔与焊点统计、合并 BOM 飞达数及 `qty=5/10/100/1000` 透明制板+贴片+物料阶梯报价（同步接入 `eval` / `inspect` JSON 与 `wasm_api::bom_dsl_json`）；新增 **`DRC-010`** 元件 Courtyard 重叠检测并在 `--autofix` 时自动推开重叠器件并重布线，防止 SMT 贴片吸嘴碰撞。
- **IPC-D-356 裸板飞针电测网表与零仿真秒级诊断（`kirch inspect`，v2.5.5）**：新增标准 **IPC-D-356** 导出器（`P  JOB`、`P  UNITS CUST 1`、`317` 通孔/过孔与 `327` SMD 焊盘测试记录、`999` 终止符），随制造包自动落盘 `{slug}.ipc`（同步提供 `wasm_api::export_ipc_d356`）；新增 `kirch inspect <file.kirch> [--json]`（补齐 5/5 套件统一 `inspect` 命令），不运行仿真/布线即可毫秒级输出板材叠层、BOM 分类、网络类分布、子电路展开数、预估 Token 数与静态 ERC 汇总。
- **射频二端口 S 参数提取（Touchstone `.s2p`）与 DRC 安全 GND 自动缝合过孔（`stitch_gnd`，v2.5.4）**：复用复数 AC MNA 引擎支持 `sparam 1kHz..100MHz pts 100 z0=50ohm port1(VIN) port2(VOUT)`，精确求解 $S_{11},S_{21},S_{12},S_{22}$、回波损耗、插入损耗与 VSWR（无损二阶 LC 巴特沃斯全频段幺正无源性 $|S_{11}|^2+|S_{21}|^2=1.0000$ 误差 `< 1e-4`）并直出 Touchstone 1.1 `.s2p` 文件；支持 `stitch_gnd: 4.0mm` / `--stitch-gnd` 自动布置板边屏蔽环与内部网格 GND 缝合过孔，严格避让禁布区/焊盘/走线，保持 **0 DRC**。
- **标准 SPICE3/ngspice `.cir` 网表导出与语义硬件版本对比（`kirch diff`，v2.5.3）**：`kirch export`/`build` 同步输出标准 SPICE3/ngspice/LTspice `.cir` 网表（覆盖 `R`/`C`/`L`/`K` 互感/`D`/`Q`/`M`/`S` 压控开关、`V`/`I` 激励、`.model` 与 `.op`/`.dc`/`.ac`/`.tran`/`.noise`/`.dc temp` 指令，一键外部交叉验证）；新增 `kirch diff <old.kirch> <new.kirch> [--json]`，面向硬件 CI/CD PR 审查输出板材规则、器件 BOM、网表连接与 SPICE DC 工作点/功耗/AC `-3dB` 截止频率偏移语义对比。
- **IPC-2221 铜箔载流温升审计与自动加宽 + SPICE 器件参数扫描（v2.5.2）**：内置完整 **IPC-2221** 外层/内层走线载流与温升公式（$\Delta T = [I/(k A^{0.725})]^{1/0.44}$，1 oz 外层 2 A @ 10°C 精确计算 `0.78 mm` 误差 `< 1.5%`），结合 SPICE 真实网表电流输出 `THERM-002`/`SI-003` 并在 `--autofix` 时自动加宽大电流走线；新增 SPICE 器件参数扫描 `sweep R1 1k..10k pts 5 [log]`（覆盖 OP / AC `-3dB` / Transient 汇总并直出 CLI/JSON/MCP）。
- **参数化层次子电路与工业级 ERC 加固（v2.5.1）**：`subckt` 现支持命名默认参数与 `$param` 实例化覆写（如 `subckt rc_lpf(IN, OUT, GND; r=10k, c=10nF)` / `use S1: rc_lpf(..., r=4.7k, c=4.7nF)`），支持器件值与行内参数替换及精准错误提示；ERC 新增 **`ERC-006`**（短路独立电压源/冲突电源轨输出报错）与 **`ERC-007`**（有源 IC 电源引脚缺失去耦电容告警）；优化 CI 触发避免 `main`+tag 双重排队。
- **压控开关 `sw` + Buck DC-DC 开关电源仿真 + 波形断点钳位（v2.5.0）**：实现 $C^\infty$ 对数电导 Logistic 平滑压控开关模型（`ron`/`roff`/`vth`/`vhyst`）及 SPICE 级 PWM/Step/PWL 精确断点钳位与电感电流探针 `I(L1)`；内置 `examples/05_buck_dcdc_converter.kirch`（12V→5V 50kHz Buck 变换器），稳态输出电压精准匹配 $D \cdot V_{\text{in}}$（误差 `< 5%`）、CCM 电感电流纹波精准匹配 $\Delta I_L = \frac{(V_{\text{in}}-V_{\text{out}})D}{f_{\text{sw}}L}$。
- **原生 KiCad `.kicad_sch` 原理图双向导入器（`kirch import-kicad-sch`，v2.5.0）**：复用零依赖 S-Expression 解析器解析 KiCad v7/v8/v9 `.kicad_sch`（含 `lib_symbols`、`symbol`、`wire`、`junction`、`label`/`global_label` 及 `power:*` 电源符号），并查集几何提取完整网表并反译为可直接编译的 `.kirch` DSL，通过 14 器件全板导出→再导入 100% 往返一致验证。
- **浏览器 WASM 内存公共 API（`src/wasm_api.rs`，v2.5.0）**：提供零文件 I/O、零外部依赖的 `compile_and_simulate_json`、`compile_and_render_svg`、`evaluate_dsl_json` 与 `import_kicad_sch_dsl` 接口，全面通过 `wasm32-unknown-unknown` 零告警编译验证。
- **极致轻量化与工业级安全加固（v2.5.0）**：`release-lite` (`fat LTO + strip`) 仅 **`832.8 KB`**（严格低于 `<= 920 KB` 门槛），**0 外部 crate、编译器强制 `#![forbid(unsafe_code)]`、生产路径 0 `.unwrap()/.expect()`、`wasm32-unknown-unknown` 零告警编译**，全面覆盖 Linux / macOS / Windows 跨平台 CI 与 Release 自动化发布。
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

### 1. 编译超轻单二进制（`930 KB`）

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

# 作品 5：12V→5V Buck DC-DC 开关电源变换器（50kHz PWM、平滑压控开关 sw、肖特基续流与 I(L1) 纹波）
./target/release-lite/kirch build examples/05_buck_dcdc_converter.kirch -o out/05_buck_dcdc --autofix
```

### 3. CLI 子命令一览

```bash
kirch build  <file.kirch> [-o <dir>] [--autofix] [--html] [--fab-zip] [--json]  # 全闭环一键生成图纸、波形、PCB、3D GLB、HTML5 与打板 ZIP
kirch sim    <file.kirch> [-o <dir>] [--json]                                   # 运行 SPICE（含开关电源/温漂/蒙特卡洛/噪声谱/FFT 失真）
kirch route  <file.kirch> [-o <dir>] [--json]                                   # 自动布局、BGA 扇出、等长、泪滴、铺铜并渲染 PCB
kirch eval   <file.kirch> [--autofix] [--json]                                  # ERC + 精确 DRC + 热分析 + 信号完整性阻抗审计
kirch export <file.kirch> [-o <dir>] [--autofix] [--fab-zip]                    # 导出 Gerber/Excellon/BOM/CPL/KiCad/GLB (+fab_gerber.zip)
kirch panel  <file.kirch> [--cols 2] [--rows 2] [--rail 5mm] [--vscore] [-o <dir>] [--fab-zip]  # 工业多拼板 + V-Score + 定位孔 + Mark 点
kirch diff   <old.kirch> <new.kirch> [--json]                                   # 语义硬件 BOM / 网表 / SPICE 电气偏移版本对比
kirch inspect <file.kirch> [--json]                                             # 零仿真毫秒级 BOM / 网表 / 叠层与静态 ERC 诊断
kirch bom    <file.kirch> [--qty 10] [--json]                                   # 合并 BOM 表格、IPC/JLCPCB DFM 档位与多批量阶梯报价
kirch import-footprint <file.kicad_mod> [--json]                                # 解析并检查原生 KiCad v6-v9 .kicad_mod 封装文件
kirch import-kicad-sch <file.kicad_sch> [-o <out.kirch>] [--json]               # 导入原生 KiCad v7-v9 .kicad_sch 原理图为 .kirch DSL
kirch bench                                                                     # 全套 5 工程实测性能、合规率、GLB 校验与二进制体积基准
kirch parts                                                                     # 列出全部 44 种内置标准元件（含 sw / tp_1mm / bga_16 / qfn_32）
kirch mcp                                                                       # 启动 Slim 5 工具 MCP JSON-RPC 2.0 服务
```

---

## 五大硬件作品端到端实测结果（`v2.5.0`）

| 硬件作品 | 层数与阻焊 | SPICE 与高速 SI 核心指标 | 布通率 / 过孔 | ERC / DRC | Gerber & 3D GLB | 总耗时 (`release`) |
| :--- | :---: | :--- | :---: | :---: | :---: | ---: |
| **USB-C 5V→3.3V 低噪 LDO** | 2L 绿油沉金 | `V3V3=3.2986V`, `LED_A=1.9947V`, 106.5mW | 100.0% / 4 过孔 | **0 / 0** | **6/6 + GLB PASS** | **333 ms** |
| **Sallen-Key 1kHz 音频滤波** | 2L 黑油沉金 | `fc=999.6Hz@-90.0°`, 噪声 `2.752µVrms` (`111.2dB SNR`) | 100.0% / 7 过孔 | **0 / 0** | **6/6 + GLB PASS** | **342 ms** |
| **RP2040 + I2C 传感器开发板** | 2L 绿油沉金 | `V3V3=3.2977V`, `LED_A=2.0291V`, 106 处泪滴 | 100.0% / 21 过孔 | **0 / 0** | **6/6 + GLB PASS** | **325 ms** |
| **ESP32-C3 4 层 IoT 节点** | 4L 蓝油沉金 | `Zdiff=97.6Ω`, USB skew `0.23mm`, RF 禁布区, Temp+MC | 100.0% / 19 过孔 | **0 / 0** | **8/8 + GLB PASS** | **296 ms** |
| **12V→5V Buck DC-DC 开关电源** | 2L 绿油沉金 | `VOUT=5.012V`, `SW=-0.3..12.0V`, CCM `I(L1)=0.53A`, 50kHz | 100.0% / 2 过孔 | **0 / 0** | **6/6 + GLB PASS** | **255 ms** |

---

## 质量验证门禁

```bash
RUSTFLAGS="-D warnings" cargo clippy --all-targets -- -D warnings
RUSTFLAGS="-D warnings" cargo check --lib --target wasm32-unknown-unknown
RUSTFLAGS="-D warnings" cargo test
```

全部 **104 项单元、SPICE/RF/高速信号解析物理（含六西格玛蒙特卡洛良率与 $C_{pk}$ `SIM-YIELD`/`mc_hist.png`、完整四大受控源 `vcvs`/`vccs`/`cccs`/`ccvs` (`E`/`G`/`F`/`H`)、3D GLB Pin-1 与二极管阴极条带、布线后物理走线传输线反标 `tline_net` / `SI-RING`、多线高速总线组 `length_match` 蛇形绕线与 `SI-SKEW`、无损传输线 `tline` Bergeron 时域反射与 AC $\lambda/4$ 变换器、小信号 `zin`/`zout`/`psrr` `SIM-PSRR`、瞬态阶跃指标 `t_r`/`%OS`/`t_s`、PDN 目标阻抗与反谐振峰 `SI-PDN`、波特环路稳定性 `SIM-STAB`、IPC/NASA 电应力降额 `DERATE-001`、二端口 S 参数无源性与 Touchstone `.s2p`、Buck DC-DC 开关电源 `sw`、器件参数扫描 `sweep`、`.noise`、Radix-2 FFT `THD`/`SFDR`/`ENOB`、互感变压器 `K` 与 `pwl`）、ECAD-MCAD AutoCAD R12 `board_outline.dxf`、机械圆角板框与安装孔、HTML5 六视图翻转同步、DFM/BOM 多批量报价与质量/重心/ICT/IPC-7525 钢网审计 (`kirch bom`)、板厂 CAM 全套审单（`DRC-010..015` / `DRC-HV` / `SI-IRDROP` / `SI-004`）、IPC-D-356 飞针电测网表、零仿真 `kirch inspect` 诊断、DRC 安全 GND 缝合过孔 (`stitch_gnd`)、标准 SPICE3/ngspice `.cir` 导出、语义硬件版本对比 `kirch diff`、IPC-2221 铜箔载流温升审计与 `--autofix` 自动加宽、参数化 `subckt`（`$param` 覆写）、工业级 ERC（`ERC-006` / `ERC-007`）、原生 KiCad `.kicad_sch` / `.kicad_mod` 双向导入、浏览器 `wasm_api` 内存调用、工业拼板 `kirch panel`、纯 Rust PKZIP `--fab-zip`、BGA-16 狗骨扇出 + QFN-32、高速 SI/禁布区/泪滴/3D-GLB、畸形输入零崩溃及真实子进程 5 工具 MCP 集成测试** 100% 全绿通过。

## 许可协议

MIT
