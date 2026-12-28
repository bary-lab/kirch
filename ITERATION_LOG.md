# `kirch` 研发迭代日志（ITERATION_LOG.md）


---

## `v0.1.0` — 项目初始化、竞品分析与零依赖核心基建
- **变更内容**：
  - 完成全网竞品调研并输出 `COMPETITOR_ANALYSIS.md`，确立纯 Rust 零外部依赖单二进制 `< 3.0 MB` 技术路线。
  - 初始化本地 Git 仓库 `kirch`，配置 `Cargo.toml`（含 `release-lite` 极简配置：`opt-level = "z"`, `lto = "fat"`, `codegen-units = 1`, `strip = true`, `panic = "abort"`）。
  - 构建底层公共数学与编码基建：`math`（复数 `Complex64`、工程单位解析与格式化、2D 几何线段距离与包围盒）、`json`（纯 Rust RFC 8259 完整 JSON 解析/序列化器）、`png`（纯 Rust RFC 1950/1951 压缩无损 PNG 编码器）。
- **验证状态**：`cargo test`（6/6 通过）、`clippy --all-targets -- -D warnings` 全绿、`release-lite` 单二进制编译通过。

## `v0.2.0` — 内置标准元件库与 IPC-7351 封装库
- **变更内容**：
  - 新增 `src/library.rs`，内置 38 种标准元件与 IPC-7351 物理封装：0402/0603/0805/1206 阻容、0603/0805/1210 电感、保险丝、SOD-123 普通/肖特基/齐纳二极管、0603/0805 LED、SOT-23 NPN/PNP/NMOS/PMOS、SOIC-8 运放与 NE555、SOT-223/SOT-23-5 LDO、3225 晶振、轻触开关、LGA-8 I2C 传感器、RP2040/ESP32/STM32 模块、USB-C、3.5mm 音频口及多种 2.54mm 排针。
  - 每个封装均包含真实物理焊盘坐标、钻孔径、丝印体、布局安全包络（Courtyard）、热阻 $R_{\theta JA}$、电气引脚方向（用于 ERC）及引脚别名。
  - 新增单测自动校验全部 38 种封装的任意相邻焊盘边缘安全间距 $\ge 0.24\text{ mm}$。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.3.0` — 紧凑 `.kirch` DSL 词法/语法分析器与强类型网表编译器
- **变更内容**：
  - 新增 `src/circuit.rs` 强类型电路 IR（BoardSpec、DesignRules、PartInstance、NetClass 含信号/电源/差分对/铺铜、Waveform 含 DC/AC/Sin/TwoTone/Pulse/Step、SimSpec 含 OP/DC/AC/Tran/Assert）。
  - 新增 `src/dsl.rs` 手写递归下降 `.kirch` 词法与语法编译器，支持行/列精准错误定位、元件引脚别名解析、引脚冲突短路检测与同名网络合并。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.4.0` — 纯 Rust MNA 非线性 DC 工作点与 DC 扫描 SPICE 内核
- **变更内容**：
  - 新增 `src/spice.rs`：实现完整改进节点分析法（MNA）编译器与非线性 Newton-Raphson 求解器（含 SPICE3 `pnjlim` 对数电压阻尼、Gmin stepping、Source stepping）。
  - 实现全套真实半导体物理模型：Shockley 二极管/肖特基/LED/齐纳击穿、Ebers-Moll NPN/PNP BJT、Shichman-Hodges Level-1 NMOS/PMOS、单极点轨钳位 OpAmp 宏模型、压差+静态电流+能量守恒 LDO 宏模型。
  - 实现 DC OP、DC Sweep、以及精确元件实时功耗与结温升估算。
  - 新增 5 项硬核物理理论单测：分压网络功率守恒（误差 `< 1e-7`）、二极管 Shockley 指数方程（误差 `< 0.01%`）、运放反相 `-5x` 与同相 `+10x` 放大（误差 `< 0.2%`）、LDO 稳压与压差扫描、NMOS 饱和区电流验证。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.5.0` — 纯 Rust AC 频域小信号复数 MNA 求解器与 Bode 理论解校验
- **变更内容**：
  - 新增 `src/spice_ac.rs`：基于 DC 工作点自动冻结全部非线性元件雅可比小信号电导/跨导，含运放主极点米勒电容 $C_{int}=g_{m0}/(2\pi\cdot\text{GBW})$，在每个对数频点执行复数 MNA LU 求解，实现连续相位展开（Phase Unwrapping）与对数插值 `-3 dB` 截止频率/相移提取。
  - 新增硬核理论解析解单测：一阶 RC 低通滤波器（$f_c=1591.55\text{ Hz}$ 误差 `< 0.2%`，相移 `-45.0°`）、二阶 Sallen-Key 巴特沃斯有源低通滤波器（$f_c=1000.0\text{ Hz}$ 误差 `< 0.5%`，相移 `-90°`，阻带 `-40 dB/dec` 滚降）。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.6.0` — 纯 Rust 自适应步长瞬态时域 SPICE 内核（Backward-Euler + Trapezoidal）
- **变更内容**：
  - 新增 `src/spice_tran.rs`：实现后向欧拉与梯形法混合自适应步长时域积分，内置运放主极点动态电容、非线性器件 `pnjlim` 迭代、真实 NE555 锁存振荡器模型及多通道 `Vpp/RMS/Avg/Ripple` 统计。
  - 新增 3 项硬核瞬态物理单测：RLC 欠阻尼二阶阶跃解析解验证（峰值超调误差 `< 0.5%`）、Sallen-Key 双音（400 Hz + 15 kHz）音频滤波瞬态验证、NE555 无稳态多谐振荡器理论周期 $T=\ln(2)(R_A+2R_B)C$ 验证。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.7.0` — 纯 Rust SDF 抗锯齿 2D 矢量光栅化画布与 CAD 矢量字体引擎
- **变更内容**：
  - 新增 `src/canvas.rs`：实现基于距离场（SDF）的抗锯齿图形原语（圆角矩形、圆、圆环、圆头粗线段、虚线、圆弧、2x2 超采样三角形、Porter-Duff Alpha 混合）。
  - 内置无锯齿 CAD 单线矢量笔画字体（覆盖全部 ASCII 与 `Ω`, `µ`, `°`, `→`），支持任意字号与任意角度旋转渲染。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.8.0` — 专业示波器多通道波形图、双联 Bode 图与 DC 扫描曲线渲染器
- **变更内容**：
  - 新增 `src/plot.rs`：实现 Keysight 风格深色荧光示波器多通道瞬态波形图（含荧光外晕、漂亮刻度 Nice-Tick 算法、底部通道 `Vpp/Avg/RMS/Min/Max/Ripple` 仪器测量卡片）。
  - 实现双联 AC Bode 图（对数频标主副网格、幅频 dB + 连续展开相频、`-3 dB` 虚线参考线与实测截止频率 $f_c$ 发光十字靶标）及 DC 传输扫描图。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.9.0` — 规范原理图自动布局、正交避障走线与高清 SVG/PNG 渲染引擎
- **变更内容**：
  - 新增 `src/schematic.rs`：实现左→右信号流 5 列分层自动布局 + Barycenter 跨列低交叉排序；针对 GND 与高扇出电源轨自动生成局部 IEEE 接地/电源符号以消除长线交叉；针对信号网络运行正交 A* 障碍物避让走线器与三通节点圆点检测。
  - 实现经典工程图纸风格的完整 IEEE/IEC 电子符号（电阻/电容/电感/保险丝/二极管/肖特基/齐纳/LED/晶体管/运放/晶振/开关/IC/连接器）高清 PNG 与矢量 SVG 双导出。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.10.0` — PCB 物理数据结构与模拟退火低交叉自动布局引擎
- **变更内容**：
  - 新增 `src/pcb.rs`：定义支持 2 层/4 层的 PCB 核心物理结构（`CopperLayer`, `PadWorld`, `PlacedPart`, `TraceSegment`, `Via`, `CopperPour`, `SilkLabel`, `PcbBoard`）。
  - 实现确定性模拟退火（Simulated Annealing）自动布局器：联合优化加权半周线长（HPWL）、焊盘朝向亲和度（0°/90°/180°/270° 自动旋转）、飞线交叉数惩罚、板边安全距以及 1.6mm 布线走廊间隙，同时严格尊重固定接口位置约束。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.11.0` — 多图层 8 方向 45° A* 自动布线器与 PathFinder 拆线重布引擎
- **变更内容**：
  - 新增 `src/router.rs`：实现支持 2 层/4 层的 8 方向（45° octilinear）A* 自动布线引擎，内建严格防锐角转弯约束、斜线穿缝防护、保守安全胀大（零 DRC 保证）、过孔代价、层偏好、同网 T 型共享与差分对并行引导。
  - 实现 PathFinder 协商拥堵 Rip-up & Reroute 迭代，以及同层共线走线段自动合并优化。
  - 新增双层与四层板 100% 布通单测。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.12.0` — GND 铺铜灌地、丝印防压焊盘调整与 2D 沉金阻焊 PCB 渲染器
- **变更内容**：
  - 新增 `src/pcb_render.rs`：实现多图层 GND 铺铜灌地（`0.20mm` 精度间隙沟渠、4 向热焊盘十字连接桥、BFS 死铜孤岛清除）。
  - 实现丝印防压焊盘自动排布引擎（多候选点碰撞评分，杜绝丝印压焊盘/过孔/重叠/出界）。
  - 实现高清 1600×1080 2D 顶层/底层阻焊渲染器（绿油/黑油/蓝油/红油/白油 + ENIG 沉金焊盘高光 + 真实钻孔 + 铺铜隔离沟渠 + 10mm 标尺）。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.13.0` — ERC/DRC 硬件体检、SPICE 功耗温升估算与 `--autofix` 自修复闭环
- **变更内容**：
  - 新增 `src/check.rs`：实现全面 ERC（悬空引脚、单端孤网、电源对地短路、未驱动输入、LED 无串联限流电阻）与精确欧氏几何 DRC（未布通飞线、最小线宽、走线-走线/走线-焊盘/焊盘-焊盘/过孔间距、丝印压焊盘、板边铜距）。
  - 集成 SPICE DC OP 真实元件功耗与结温升（$\Delta T = P \cdot R_{\theta JA}$）热审查。
  - 实现 `eval --autofix` 硬件自修复闭环：自动丝印避让、多退火种子布局优化 + 拆线重布迭代直至达成 `0 DRC`。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.14.0` — 完整工业制造导出器（RS-274X Gerber / Excellon / BOM / CPL / KiCad）与语法校验
- **变更内容**：
  - 新增 `src/export.rs`：实现标准 RS-274X Gerber 导出（F.Cu/B.Cu/In1.Cu/In2.Cu/F.Mask/B.Mask/F.SilkS/Edge.Cuts，含 `G36/G37` 铺铜与热焊盘桥）、Excellon 公制钻孔 `.drl`、JLCPCB 兼容 BOM & CPL CSV、以及原生 KiCad 7/8/9 `.kicad_pro`/`.kicad_sch`/`.kicad_pcb` S-Expression 导出。
  - 新增严格 `validate_gerber_syntax`、`validate_excellon_syntax`、`validate_sexpr_balanced` 校验器与端到端单测。
- **验证状态**：`cargo test` + `clippy -D warnings` 全绿。

## `v0.15.0` — Slim 5 工具 MCP Server 与全闭环 CLI 编排引擎
- **变更内容**：
  - 新增 `src/pipeline.rs`：实现全流程计时与端到端闭环编排（`run_full_build`）以及结构化 JSON 报告序列化。
  - 新增 `src/mcp.rs`：实现零依赖标准 MCP JSON-RPC 2.0 stdio 服务（兼容 NDJSON 与 Content-Length 帧），精炼暴露 5 大闭环工具：`kirch_compile`、`kirch_simulate`、`kirch_layout_route`、`kirch_eval`、`kirch_export`。
  - 完善 `src/main.rs` 完整 CLI：`build` / `sim` / `route` / `eval --autofix` / `export` / `mcp` / `parts`。
- **验证状态**：`cargo test` + `clippy -D warnings` + `release-lite` 体积实测通过。

## `v1.0.0` — 里程碑大版本：三大完整真实硬件作品全闭环跑通与首轮审图物理修复
- **变更内容**：
  - 交付三大真实硬件作品：`examples/01_usbc_ldo.kirch`（USB-C 5V→3.3V 低噪 LDO 稳压电源与指示板）、`examples/02_sallen_key_lpf.kirch`（二阶巴特沃斯 1kHz Sallen-Key 有源音频滤波器）、`examples/03_rp2040_i2c_devboard.kirch`（RP2040 最小系统 + BME280 I2C 传感器 + 晶振 + 状态 LED 开发板）。
  - 基于首轮 `read_file` 肉眼审图与物理热审计发现的问题进行精准修复：
    - 修复 `src/spice.rs` 中高 $V_f$ LED 的指数外推截断问题（改用 $C^1$ 连续切线外推，彻底消除 LED DC 电压漂移与虚假过热报错）。
    - 增强 `src/spice_tran.rs` 在 `uic` 上电初期与大跳变处的后向欧拉阻尼步数，彻底消除电容阶跃梯形振铃过冲。
    - 修正 `01_usbc_ldo` 假负载阻值至 `220Ω` 并为去耦电容补全真实 `0.05Ω` ESR，使全套 3 个作品实现 `0 ERC / 0 DRC / 0 热过载 / 100% 布通`。
  - 新增 `tests/e2e_projects.rs` 端到端集成测试，自动校验全部 3 大作品的 SPICE 物理断言、0 DRC、Gerber/Excellon/KiCad 语法与视觉 PNG 生成。
- **验证状态**：全部单元与端到端集成测试 + `clippy -D warnings` 全绿。

## `v1.1.0` — 原理图视觉大师级精雕（全图 12px 网格对齐、零文字碰撞、电源汇流排合并与 T 型节点圆点）
- **变更内容**：
  - 将 `src/schematic.rs` 中全部元件中心与引脚间距精确对齐至 `12px` 工程网格，彻底消除引脚端导线微抖锯齿。
  - 针对 `IcBox`（居中内置位号与型号）、`OpAmp`（右上/右下侧避开电源竖线）、`Crystal`（顶部双行避开底部 GND）、`Led`（抬高位号避开箭头）优化标注位置，并扩大 A* 障碍物上下保护边距，彻底杜绝文字被导线或电源符碰撞。
  - 实现同元件同侧相邻电源/地引脚自动合并汇流排（Bus Merge），彻底消除连接器上电源/GND 符号叠罗汉现象。
  - 增加 T 型导线交汇检测，精准补画实心节点圆点（Junction Dot）与带胶囊背景的网络标签。
- **验证状态**：全量单测 + 端到端集成测试 + `clippy -D warnings` 全绿，并经 `read_file` 三图肉眼复审确认。

## `v1.2.0` — 矢量字体补全、示波器读数卡精修与原理图电源符号避让
- **变更内容**：
  - 在 `src/canvas.rs` 补全 `@`, `~`, `*`, `?`, `&`, `'` 矢量字符，使 Bode 图 `fc(-3dB) = 999.6Hz @ -90.0°` 标识完整锐利。
  - 优化 `src/plot.rs` 示波器底部测量卡片噪声门限（`< 0.1mV` 归零显示 `0V`）与卡片排版，彻底消除右边缘拥挤与皮伏级浮点噪声。
  - 在 `src/schematic.rs` 实现两遍走线（先摆电源/GND 符号并标记避让障碍框，再走信号线），杜绝导线穿越 `V3V3` 电源符号文字。
- **验证状态**：32/32 单元与 E2E 测试 + `clippy -D warnings` 全绿。

## `v1.3.0` — PCB 布线器过孔精简与 DRC 校验的 90°→45° 自动倒角平滑
- **变更内容**：
  - 在 `src/router.rs` 优化过孔代价（`165`）与层偏置，降低不必要跳层过孔数。
  - 新增 `chamfer_traces` 后处理引擎：自动识别同网同层连续 90° 直角拐点，在严格校验异网焊盘/过孔/走线欧氏安全间距后，自动将其平滑为 `0.40 mm` 规范 45° 斜角倒角。
- **验证状态**：32/32 单元与 E2E 测试 + `clippy -D warnings` 全绿，三大板 0 DRC 违例。

## `v1.4.0` — 激光平滑 SDF 铺铜隔离沟渠与 3D 凸起铜箔高光 PCB 阻焊渲染
- **变更内容**：
  - 升级 `src/pcb_render.rs`：将 2D 阻焊视图中的铺铜隔离沟渠由 `0.20mm` 栅格方块升级为纯 SDF 连续抗锯齿雕刻（围绕异网走线、圆角焊盘、过孔与本网热焊盘形成如激光蚀刻般零锯齿的光滑隔离带）。
  - 为活动层走线增加凸起铜箔内芯高光脊线，显著增强绿油/黑油沉金 PCB 渲染图的真实光学立体感。
- **验证状态**：32/32 单元与 E2E 测试 + `clippy -D warnings` 全绿，经 `read_file` 全量复审确认。

## `v1.5.0` — 4 层板实战验证（ESP32-C3 IoT 节点）与硬核物理理论解析解测试套件
- **变更内容**：
  - 新增 4 层板实战作品 `examples/04_esp32_4layer_iot.kirch`（蓝油沉金 4 层板 `F.Cu + In1.Cu + In2.Cu + B.Cu`，ESP32-C3 + USB 差分对 + LDO + BME280 + 复位按钮 + 状态 LED），直出全部 8 层 RS-274X Gerber 且 0 DRC。
  - 新增 `tests/physics_verification.rs` 独立物理精度回归套件：覆盖 RC 低通 `< 0.2%` 误差、NPN BJT 共射极直流偏置与中频小信号交流增益（~13.2 dB）、5.1V 齐纳反向击穿并联稳压以及 4 层板 8 层 Gerber 语法 100% 校验。
- **验证状态**：全部 36 项单测与集成测试 + `clippy -D warnings` 全绿。

## `v1.6.0` — 内置 `kirch bench` 性能基准子命令与 40 种封装库扩展
- **变更内容**：
  - 在 `src/library.rs` 扩展 `cap_elec_5mm`（径向电解电容）与 `mosfet_to252`（DPAK 大功率 MOSFET），内置封装库扩充至 40 种标准 IPC-7351 封装。
  - 在 `src/main.rs` 新增 `kirch bench` 子命令，全自动实测所有工程的 SPICE 仿真耗时、布局布线耗时与通率、渲染耗时、Gerber/Excellon/KiCad 语法合规率及单二进制体积。
- **验证状态**：36/36 测试 + `clippy -D warnings` 全绿。

## `v1.7.0` — 真实子进程 Slim 5 工具 MCP JSON-RPC 全闭环集成测试
- **变更内容**：
  - 新增 `tests/mcp_e2e.rs`：通过真实子进程启动 `kirch mcp`，按 MCP JSON-RPC 2.0 协议经 stdio 顺序驱动 `initialize` → `tools/list`（校验恰好 5 工具）→ `kirch_compile` → `kirch_simulate` → `kirch_layout_route` → `kirch_eval(autofix=true)` → `kirch_export` 全闭环并验证所有产物落盘。
- **验证状态**：37/37 单元与集成测试 + `clippy -D warnings` 全绿。

## `v2.0.0` — 正式发布大版本：全量基准测试报告、中英文文档定稿与终版全量验收
- **变更内容**：
  - 产出详实透明的 `BENCHMARK_REPORT.md`（记录 `release-lite` 654.2 KB 与 `release` 1.08 MB 双档实测速度、布通率、过孔数、Gerber 26/26 合规率及 11 项 SPICE 解析理论解精度表）。
  - 产出完整英文 `README.md` 与简体中文 `README_CN.md`。
  - 使用最终 `v2.0.0` `release-lite` 单二进制重新生成全部 4 大真实硬件作品终版产物并完成最终全绿验证。
- **总版本数**：累计 **24 个本地迭代版本**（`v0.1.0`..`v0.15.0` → `v1.0.0`..`v1.7.0` → `v2.0.0`），全程本地 Git 历史与 Tag 管理，无任何远程推送。
- **验证状态**：37/37 全部测试 + `RUSTFLAGS="-D warnings"` + `clippy --all-targets -- -D warnings` 全绿，`release-lite` 二进制体积 **~654 KB（<< 3.0 MB）**。

---

### `v2.1.0` — 高速 PCB 信号完整性、等长/禁布区/泪滴、SPICE 温漂与蒙特卡洛、纯 Rust 3D GLB 与全量健壮性加固
- **CI 与 Rust 1.101 兼容修复**：
  - 移除 `Cargo.toml` 冗余 `homepage` 字段以消除 `cargo::redundant_homepage` 告警，版本号升级至 `2.1.0`。
  - 修复 `src/schematic.rs:341` 及 `src/library.rs` / `src/pcb.rs` 中全部 `clippy::needless_range_loop` 模式。
- **高速 PCB 与信号完整性 (`src/si.rs`, `src/router.rs`, `src/pcb.rs`, `src/pcb_render.rs`, `src/check.rs`, `src/export.rs`)**：
  - 实现 **IPC-2141 / Hammerstad-Jensen** 微带线与带状线单端 $Z_0$ 及边沿耦合差分阻抗 $Z_{\text{diff}}$ 计算器与目标线宽反算，支持 `thickness`/`substrate_er`/`copper_oz`/`prepreg` 叠层参数与 `@impedance(50ohm)` / `@diff_pair(..., impedance=90ohm)` 约束，并接入 `eval` / JSON / MCP 信号完整性审计。
  - 在 `src/router.rs` 实现面向 `@diff` / `@diff_pair` 网络的 **DRC 安全 45° 倒角蛇形/长号（Trombone）差分等长绕线**，以及焊盘/过孔**铜皮泪滴过渡（Teardrops）**（同步渲染至 PNG 并导出至 Gerber `G36/G37` 与 KiCad `(teardrops ...)`）。
  - 贯通 **`keepout rect(...)` 板级禁布区**：布局惩罚避让、A* 路由器硬阻断、铜皮铺铜挖空、精确欧氏 `DRC-009` 体检、PCB 视觉高亮标注与 KiCad Keepout Zone 导出。
- **SPICE 深度分析与 3D 互操作 (`src/spice.rs`, `src/export_3d.rs`)**：
  - 新增 **SPICE 温度扫描（`temp -40C..85C`）**（$V_T = k_B T/q$ 与硅/肖特基/LED 带隙 $I_S(T)$ 物理缩放）与 **蒙特卡洛容差分析（`mc runs=N`）**（3σ 高斯 R/C/L/LDO 容差抽样与 AC 截止频率分布统计）。
  - 新增零依赖纯 Rust **二进制 glTF 2.0 (`.glb`) 3D PCB 装配体导出器**（FR-4 阻焊基材、ENIG 沉金焊盘/过孔、铜走线及多材质 3D 拉伸元器件封装），并内置 `validate_glb_syntax` 严格校验。
- **健壮性加固与 GitHub 展示完善**：
  - 全面清理非测试代码路径中的 `.unwrap()` / `.expect()`，为 JSON 解析器增加 128 层递归深度防护、为 MCP 增加 16 MiB `Content-Length` 防护，新增 `tests/v21_features.rs` 畸形输入/模糊健壮性与新特性集成测试。
  - 生成 4 张高清水印级作品预览图至 `docs/previews/`（合计仅 **700 KB** << 2 MB）并嵌入中英文双语 README。
- **验证状态**：**45/45** 全部单元、物理、高速 SI、3D GLB、健壮性与 MCP 集成测试 100% 通过；`RUSTFLAGS="-D warnings" cargo clippy --all-targets -- -D warnings` 零告警；`release-lite` 体积 **719,936 B (703.1 KB < 850 KB)**，0 外部依赖，0 `unsafe`。

---

### `v2.2.0` — SPICE `.noise` 伴随噪声谱分析、层次化 `subckt`、原生 KiCad `.kicad_mod` 导入、单文件 HTML5 浏览器与三平台自动化发布
- **SPICE `.noise` 小信号噪声谱密度分析 (`src/spice_ac.rs`, `src/spice.rs`, `src/plot.rs`)**：
  - 抽取统一小信号线性化矩阵组装并实现伴随矩阵 $Y(j\omega)^T z = e_{\text{out}}$ 噪声传播引擎，精确建模电阻 Johnson-Nyquist 热噪声（$4k_B T R$）、二极管/BJT 散粒噪声（$2qI$）、MOSFET 沟道热噪声（$\frac{8}{3}k_B T g_m$）及运放输入等效电压/电流与 $1/f$ 闪烁噪声。
  - 计算各频点点噪声（$\text{nV}/\sqrt{\text{Hz}}$）、积分总有效值噪声（$\mu\text{V}_{\text{rms}}$）、信噪比 SNR (dB) 与 Top 贡献源占比，并新增双对数噪声谱密度图 `noise_psd.png`（实测精确符合 $\sqrt{4k_B T R B}$ 与 RC $\sqrt{k_B T / C}$ 解析定理，误差 `< 1.5%`）。
- **层次化可复用 `subckt` / `module` 子电路 (`src/dsl.rs`)**：
  - 支持 `subckt name(PORTS...) { parts {...} nets {...} }` 与 `use INST: name(PORT=NET, ...)`（支持最多 8 层嵌套），自动以确定性前缀展平（如 `S1_R1`, `S1_C1`）并隔离内部私有网络。
- **原生 KiCad `.kicad_mod` 封装导入器 (`src/kicad_mod.rs`, `src/dsl.rs`, `src/main.rs`)**：
  - 零依赖 S-Expression 解析器支持导入真实 KiCad v6/v7/v8/v9 `.kicad_mod` 封装（SMD/THT/NPTH 焊盘、旋转、钻孔、丝印边框与 Courtyard），同时打通 DSL `footprint("custom.kicad_mod")` 与 CLI `kirch import-footprint <file.kicad_mod> [--json]`。
- **零 CDN 单文件交互式 HTML5 检查器 (`src/html_viewer.rs`)**：
  - `kirch build ... --html` 直出离线单文件 `board_viewer.html`（~53 KB），内置 PCB 多层矢量图层开关、悬停/点击网络高亮、缩放平移、内嵌原理图 SVG、交互式 Bode/Noise 画布与 BOM/SI/DRC 体检面板。
- **Windows 跨平台 CI 与自动 Release 工作流 (`.github/workflows/ci.yml`, `.github/workflows/release.yml`)**：
  - 全面排查跨平台路径拼装并在 CI 中加入 `windows-latest`（Linux + macOS + Windows 三平台全测）；新增 `release.yml` 在 `v*` tag 推送时自动编译 `macos-arm64` / `linux-x86_64` / `windows-x86_64` `release-lite` 二进制、生成 `SHA256SUMS.txt` 并发布至 GitHub Releases。
- **验证状态**：**52/52** 全部测试 + `RUSTFLAGS="-D warnings" cargo clippy --all-targets -- -D warnings` 全绿；`release-lite` 体积 **786,256 B (767.8 KB <= 850 KB)**；0 外部依赖，0 `unsafe`。

---

### `v2.3.0` — 编译器级 `#![forbid(unsafe_code)]`、零生产 Panic、SPICE FFT 谐波失真、一键打板 ZIP 与 BGA 自动狗骨扇出
- **编译器级安全与零 Panic 加固 (`src/lib.rs`, `src/main.rs`, `src/dsl.rs`)**：
  - 在 `src/lib.rs` 与 `src/main.rs` 顶部启用 `#![forbid(unsafe_code)]`，编译期彻底杜绝任何 `unsafe` 代码。
  - 将 `Parser::expect` 规范重命名为 `Parser::expect_tok`，静态扫描确认全部 `src/*.rs` 非测试生产代码路径 **0 个 `.unwrap()` / `.expect()`**。
- **SPICE 瞬态 Radix-2 FFT 频谱失真分析 (`src/math.rs`, `src/spice_tran.rs`, `src/plot.rs`, `src/dsl.rs`)**：
  - 实现零依赖原地迭代 **Cooley-Tukey Radix-2 FFT**、自适应瞬态均匀重采样与周期 Hann 窗能量积分，输出基频、**THD（% / dBc）**、**SFDR（dBc）**、**SINAD（dB）**与 **ENOB（bits）**，支持 DSL `fft [pts N] probe(...)`、`assert fft thd(NET) < ...` 及 `fft_spectrum.png` 频谱仪渲染（`1.0V@1kHz + 0.1V@3kHz` 精确复现 `10.00% THD`，误差 `< 0.35%`）。
- **一键打板 PKZIP 打包器 (`src/zip.rs`, `src/export.rs`, `src/main.rs`, `src/mcp.rs`)**：
  - 零依赖纯 Rust 实现标准 PKZIP 归档写入器（复用 IEEE CRC-32）与严格 Central Directory / CRC-32 校验器，`kirch build/export --fab-zip` 与 MCP `kirch_export` 一键生成可直接上传 JLCPCB/PCBWay 的 `fab_gerber.zip`。
- **BGA-16 / QFN-32 封装与自动 45° 狗骨过孔扇出 (`src/library.rs`, `src/router.rs`)**：
  - 内置标准封装库扩充至 **42 种**（新增 4×4 `bga_16` 与 32 脚 `qfn_32`），并在自动布线器实现 BGA 内层焊球自动 45° 狗骨过孔扇出（`generate_bga_dogbone_fanout`），自动校验 DRC 间距并直通底层/内层布线，实测 100% 布通且 0 DRC。
- **验证状态**：**57/57** 全部测试 + `RUSTFLAGS="-D warnings" cargo clippy --all-targets -- -D warnings` 全绿；`release-lite` 体积 **802,864 B (784.0 KB <= 850 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.4.0` — 电力电子互感变压器 `K`、任意分段线性 `pwl`、工业级 PCB 多拼板与 WASM32 兼容
- **SPICE 互感耦合电感/变压器 (`K`) 与 `pwl` 激励 (`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/spice_ac.rs`, `src/spice_tran.rs`)**：
  - 在 AC 小信号与瞬态 MNA（后向欧拉 + 梯形积分）中原生实现互感矩阵项 $M = k\sqrt{L_1 L_2}$（$|k| < 1$），支持 DSL `couple K1 L1 L2 k=0.98`，实测 1:2 升压与 2:1 降压变压器变比误差均 **`< 1.5%`**。
  - 新增任意分段线性激励 `pwl((t0, v0), (t1, v1), ...)`，通过三角斜坡 RC 瞬态响应精确解析验证。
- **工业多拼板 PCB 拼版器 (`src/panel.rs`, `src/main.rs`)**：
  - 新增 `kirch panel <file.kirch> --cols 2 --rows 2 --rail 5mm --vscore -o out/panel [--fab-zip] [--json]`，自动生成 $M \times N$ 拼板、可配工艺边、4 角落 2.0 mm NPTH 定位孔、3 颗非对称防呆光学 Mark 点（1.0 mm ENIG + 2.0 mm 阻焊开窗）及 V-Score 机械割线。
  - 完整输出拼板 RS-274X Gerber、Excellon `.drl`、倍增聚合 BOM、精确偏移坐标 CPL、高清 `panel_top.png`（已嵌入 `docs/previews/usbc_ldo_panel_2x2.png`）与一键打板 `panel_fab_gerber.zip`。
- **浏览器 WASM32 编译兼容与 CI 门禁 (`src/pipeline.rs`, `.github/workflows/ci.yml`)**：
  - 为 `Timer` 增加 `#[cfg(not(target_arch = "wasm32"))]` 跨平台守卫，`RUSTFLAGS="-D warnings" cargo check --lib --target wasm32-unknown-unknown` 零告警通过并写入 GitHub Actions CI。
- **验证状态**：**60/60** 全部测试 + `clippy --all-targets -- -D warnings` + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **819,552 B (800.3 KB <= 880 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.0` — 压控开关 `sw` + Buck DC-DC 开关电源仿真、原生 KiCad `.kicad_sch` 双向导入器与浏览器 WASM API
- **平滑压控开关 `sw`、瞬态断点钳位与 Buck DC-DC 验证 (`src/library.rs`, `src/circuit.rs`, `src/spice.rs`, `src/spice_ac.rs`, `src/spice_tran.rs`, `src/plot.rs`, `examples/05_buck_dcdc_converter.kirch`)**：
  - 在内置标准元件库扩充至 **43 种**，新增 4 脚压控开关 `sw`（`ron`/`roff`/`vth`/`vhyst`），采用 $C^\infty$ 对数电导 Logistic 平滑过渡与精确解析雅可比矩阵，杜绝开关抖动并在 DC/AC/Transient MNA 中均实现二次收敛。
  - 在瞬态求解器新增 **SPICE 波形断点钳位**（`Waveform::next_breakpoint` 覆盖 `Pulse`/`Step`/`Pwl` 精确边沿）与支路电流探针 `I(L1)`（同步升级示波器卡片电流单位 `A`/`mA` 显示）。
  - 新增 `examples/05_buck_dcdc_converter.kirch`（12V→5V 50kHz Buck DC-DC 开关电源），`release` 仅需 `6.44 ms` 完成 150 个开关周期瞬态仿真，稳态输出 `VOUT ≈ 5.01 V` 精确匹配 $D \cdot V_{\text{in}}$（误差 `< 5%`）、CCM 电感纹波精准匹配 $\Delta I_L = \frac{(V_{\text{in}}-V_{\text{out}})D}{f_{\text{sw}}L}$（误差 `< 8%`），全板 100.0% 布通、0 ERC、0 DRC；生成并嵌入 `docs/previews/buck_dcdc_waveform.png`。
- **原生 KiCad `.kicad_sch` 双向导入器 (`src/kicad_sch.rs`, `src/kicad_mod.rs`, `src/export.rs`, `src/main.rs`)**：
  - 复用 `kicad_mod` 零依赖 S-Expression 解析器实现完整 KiCad v7/v8/v9 `.kicad_sch` 导入（支持 `lib_symbols`、`symbol`、旋转/镜像引脚坐标变换、`wire`、`junction`、`label`/`global_label` 及 `power:*` 电源符号），通过并查集几何连接图提取完整网表并生成可直接编译的 `.kirch` DSL，新增 CLI `kirch import-kicad-sch <file.kicad_sch> [-o <out.kirch>] [--json]`。
  - 同步升级 `generate_kicad_sch` 输出标准 `lib_symbols` 引脚与精准锚定的 `label`/`global_label`，`01_usbc_ldo` 14 元件 + 8 网络导出→再导入 100% 逐脚精确往返一致。
- **浏览器 WASM 内存公共 API (`src/wasm_api.rs`)**：
  - 暴露零文件 I/O、零外部依赖的 `compile_and_simulate_json`、`compile_and_render_svg`、`evaluate_dsl_json` 与 `import_kicad_sch_dsl`，通过 `RUSTFLAGS="-D warnings" cargo check --lib --target wasm32-unknown-unknown` 零告警验证。
- **验证状态**：**63/63** 全部测试 + `clippy --all-targets -- -D warnings` + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **852,768 B (832.8 KB <= 920 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.1` — 参数化子电路 `subckt($param)`、工业级 ERC 加固 (`ERC-006`/`ERC-007`) 与 CI 队列优化
- **CI 队列优化 (`.github/workflows/ci.yml`)**：
  - 移除 `ci.yml` 中冗余的 `tags: ["v*"]` 触发器（保留 `branches: [main]` 与 `pull_request`），避免推送 `main` + `v*` 标签时与 `release.yml` 冲突导致 `macos-latest` 重复排队与取消。
- **参数化层次子电路 (`src/dsl.rs`)**：
  - 升级 `subckt` 支持命名默认参数（如 `subckt rc_lpf(IN, OUT, GND; r=10k, c=10nF, esr=0.01)`）及 `use` 实例化参数覆写（如 `use S2: rc_lpf(IN=VIN, OUT=VOUT2, GND=GND, r=4.7k, c=4.7nF, esr=0.02)`），支持器件值与行内 `(k=$param)` 参数替换（含嵌套子电路透传），并对未定义 `$param`、未知覆写键名与顶层误用 `$param` 返回精准行列报错。
- **工业级 ERC 加固 (`src/check.rs`)**：
  - 新增 **`ERC-006` (Error)**：检测同节点对上的多个独立电压源短路（如两个不同 DC 电源驱动同一 `(VCC, GND)`）以及同一网络上的多个 `PowerOut` 电源输出冲突。
  - 新增 **`ERC-007` (Warning)**：检测有源 IC（`OpAmp`/`Ldo`/`Mcu`/`Sensor`/`Timer555`）`PowerIn` 引脚所在电源网络是否缺失去耦电容。
  - 全部 5 个内置真实硬件工程维持 **0 ERC 错误**。
- **验证状态**：**65/65** 全部测试 + `clippy --all-targets -- -D warnings` + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **852,816 B (832.8 KB <= 920 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.2` — IPC-2221 铜箔载流温升审计与自动加宽 + SPICE 器件参数扫描 (`sweep`)
- **IPC-2221 铜箔载流与温升审计 + `--autofix` (`src/si.rs`, `src/check.rs`, `src/pipeline.rs`, `src/wasm_api.rs`, `src/main.rs`)**：
  - 在 `src/si.rs` 实现标准 IPC-2221 走线温升、安全载流与最小推荐线宽函数（`ipc2221_temp_rise_c` / `ipc2221_ampacity_a` / `ipc2221_min_width_mm`），外层 $k=0.048$、内层 $k=0.024$，依据实际 `copper_oz` 厚度精确求解（1 oz 外层 2 A @ 10°C 理论 `~0.77 mm`，实测 `0.780 mm` 误差 `< 1.5%`）。
  - 在 `src/check.rs` 结合 SPICE DC OP 支路电流估算网络最大电流，对超温走线输出 **`THERM-002`**（$\Delta T > 20^\circ\text{C}$）与 **`SI-003`**（$\Delta T > 10^\circ\text{C}$）诊断并纳入 `si.ampacity` JSON；启用 `--autofix` 时在自动布线前通过 `autofix_high_current_net_widths` 自动加宽大电流网络线宽至满足 $\Delta T \le 10^\circ\text{C}$。
  - 顺带清理 `run_drc` 末尾一处历史重复代码，保持 `run_erc` / `run_drc` 职责纯粹。
- **SPICE 器件参数扫描 (`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/pipeline.rs`, `src/main.rs`, `src/mcp.rs`)**：
  - 支持在 `sim { ... }` 中声明 `sweep <TARGET> <START>..<STOP> pts <N> [log|lin] [probe(...)]`（支持电阻/电容/电感器件值、`PART.param` 与电源扫描），在每个扫描点求解 DC OP、AC `-3 dB` 截止频率与瞬态统计，并输出至 CLI、JSON、`wasm_api` 与 MCP `kirch_simulate`（RC 滤波器扫 `R1` `1k..10k` 5 点单调满足 $f_c = 1/(2\pi R_1 C_1)$，全点误差 `< 1%`）。
- **验证状态**：**67/67** 全部测试 + `clippy --all-targets -- -D warnings` + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **869,440 B (849.1 KB <= 935 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.3` — 标准 SPICE3/ngspice `.cir` 网表导出器与语义硬件版本对比 (`kirch diff`)
- **标准 SPICE3 / ngspice / LTspice `.cir` 导出器 (`src/export.rs`, `src/wasm_api.rs`)**：
  - 新增 `generate_spice_netlist` 与 `wasm_api::export_spice_cir`，并在 `export_all_manufacturing` 同步输出 `{slug}.cir`（纳入 `ExportManifest.spice_cir`）。
  - 完整映射 `GND`→`0` 及 `R`/`C`（含串联 ESR）/`L`/`K` 互感/`D`（普通/肖特基/齐纳/LED）/`Q`（NPN/PNP）/`M`（NMOS/PMOS）/`S` 压控开关、OpAmp/LDO 宏模型、`V`/`I` 全部激励（DC/AC/SIN/TwoTone/PULSE/Step/PWL）、去重 `.model` 卡、`.op`/`.dc`/`.ac dec`/`.tran`/`.noise`/`.dc temp` 控制卡及 `.end`，支持一键导入 ngspice/LTspice 独立交叉验证。
- **语义硬件版本对比 (`src/diff.rs`, `src/main.rs`, `src/wasm_api.rs`)**：
  - 新增 `kirch diff <old.kirch> <new.kirch> [--json]` 与 `wasm_api::diff_dsl_json`，自动对比两版电路的板材叠层/设计规则、BOM 增删改、网表拓扑引脚增删与网络类别变更，并自动运行 SPICE 对比 DC OP 节点电压漂移、总功耗变化与 AC `-3 dB` 截止频率偏移。
- **验证状态**：**69/69** 全部测试 + `clippy --all-targets -- -D clippy::needless_range_loop -D clippy::manual_slice_fill -D warnings` + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **902,784 B (881.6 KB <= 950 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.4` — 二端口 S 参数提取 (Touchstone `.s2p`) 与 DRC 安全 GND 自动缝合过孔 (`stitch_gnd`)
- **二端口 S 参数 ($S_{11}, S_{21}, S_{12}, S_{22}$) 与 Touchstone 1.1 `.s2p` 导出 (`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/spice_ac.rs`, `src/export.rs`, `src/pipeline.rs`, `src/wasm_api.rs`)**：
  - 在 `sim { ... }` 新增 `sparam <f_start>..<f_stop> pts <N> z0=<Z0> port1(<P1>) port2(<P2>)`，基于复数 AC MNA + 诺顿端口终端 $G_0 = 1/Z_0$ 精确求解四项 S 参数、回波损耗、插入损耗、VSWR 与 `-3 dB` 截止频率。
  - 新增标准 Touchstone 1.1 导出器 `generate_touchstone_s2p`（`# HZ S RI R 50`）与 `wasm_api::export_touchstone_s2p`，自动随 `build` / `sim` 落盘 `sparams.s2p` 并输出至 JSON/MCP。
  - 理论验证：50 Ω 匹配直通线 $|S_{11}| < 10^{-6}, |S_{21}| = 1.0000$；10 MHz 无损二阶 LC 巴特沃斯低通滤波器全 120 频点满足精确幺正无源性 $|S_{11}|^2 + |S_{21}|^2 = 1.0000$（误差 `< 1e-4`）、互易性 $|S_{21}-S_{12}| < 10^{-6}$ 及 `-3.01 dB` 截止点误差 `< 0.5%`。
- **DRC 安全 GND 自动缝合过孔 (`src/router.rs`, `src/circuit.rs`, `src/dsl.rs`, `src/main.rs`)**：
  - 支持 `board { stitch_gnd: 4.0mm }` 及 CLI `--stitch-gnd 4.0mm`（覆盖 `build`/`route`/`eval`/`export`），在自动布线后、铺铜与丝印前自动生成板边屏蔽环与内部均匀网格 GND 缝合过孔，严格校验板边安全距、禁布区、全部焊盘、异网走线及已有过孔间距；4 层 ESP32 含 `RF_ANTENNA` 禁布区实测新增 20+ 缝合过孔且维持 **0 DRC**，同步完整导出至 Gerber/Excellon/KiCad/3D `.glb`。
- **验证状态**：**71/71** 全部测试 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **919,344 B (897.8 KB <= 980 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.5` — IPC-D-356 裸板飞针电测网表导出器与零仿真 `kirch inspect` 诊断
- **IPC-D-356 裸板电气测试网表导出 (`src/export.rs`, `src/wasm_api.rs`, `src/main.rs`)**：
  - 实现符合标准的 `generate_ipc_d356` 与严格校验器 `validate_ipc_d356_syntax`（输出 `P  JOB`、`P  UNITS CUST 1` 毫米制 Y-up 坐标、`317` 通孔焊盘/过孔含钻孔径与 `327` SMD 焊盘测试记录及 `999` 终止符），同步写入 `export_all_manufacturing`（`{slug}.ipc`）、`ExportManifest.ipc_d356`、`kirch bench` 校验门禁及 `wasm_api::export_ipc_d356`。
- **零仿真毫秒级硬件诊断 (`kirch inspect <file.kirch> [--json]`，`src/main.rs`, `src/wasm_api.rs`)**：
  - 补齐 `kirch`/`rugor`/`strath`/`tendo`/`voigt` 5/5 套件统一 `inspect` CLI，跳过仿真与布线直接输出板材尺寸/叠层/阻抗概要、BOM 分类统计、网络类分布（信号/电源/差分/铺铜/控阻）、层次化子电路器件数、仿真分析配置、源码预估 Token 数及静态 ERC 诊断汇总（同步提供 `wasm_api::inspect_dsl_json`）。
- **验证状态**：**73/73** 全部测试 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **919,360 B (897.8 KB <= 990 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.6` — DFM 工艺复杂度与 BOM 阶梯报价估算器 (`kirch bom`) + `DRC-010` 封装禁占区防重叠自动分离
- **DFM 工艺复杂度与 BOM 成本估算引擎 (`src/dfm.rs`, `src/main.rs`, `src/pipeline.rs`, `src/wasm_api.rs`)**：
  - 实现 `analyze_dfm`、`dfm_to_json`、`format_bom_table` 与 CLI `kirch bom <file.kirch> [--qty N] [--json]`，输出板面积（$\text{cm}^2$）、IPC-6012 Class 2/3 与 JLCPCB Standard/Advanced 工艺档位识别、最小线宽/间距/钻孔、SMD/THT 贴装计数、总焊点数、钻孔总数与刀具种类数、合并 BOM 飞达数以及 `qty=5/10/100/1000` 透明制板/贴片/物料阶梯报价。
  - 将 `dfm_summary` 同步接入 `eval --json`、`build --json`、`wasm_api::inspect_dsl_json`、`wasm_api::evaluate_dsl_json` 与 `wasm_api::bom_dsl_json`。
- **`DRC-010` 元件 Courtyard 重叠检测与 `--autofix` 自动分离 (`src/check.rs`)**：
  - 新增 `DRC-010` (Error) 检测任意两器件封装 Courtyard 重叠（防止真实 SMT 贴片吸嘴碰撞），并在 `--autofix` 启用时通过 `separate_overlapping_courtyards` 自动分离重叠器件、刷新焊盘并重新布线铺铜（全部 5 个内置真实工程 0 `DRC-010` 错误）。
- **验证状态**：**75/75** 全部测试 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **935,968 B (914.0 KB <= 995 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.7` — 平行走线串扰与 3W 规则信号完整性审计 (`SI-004`) + 物理板重/铜重/2D 重心遥测
- **平行走线串扰与 3W 规则审计 (`src/si.rs`, `src/check.rs`, `src/pipeline.rs`)**：
  - 实现 `microstrip_crosstalk_kb(s, h) = 1 / (1 + (s/h)^2)` 及 `analyze_parallel_crosstalk` 同层平行段投影重叠检测（自动跳过 GND 与 `@diff_pair` 内部成对网络），按平行长度、中心间距、3W 最小安全距与介质高度计算 `CrosstalkPairReport`（含 `kb_ratio`、`crosstalk_pct` 与 `violates_3w`），并序列化至 `si.crosstalk` JSON。
  - 在 `evaluate_hardware` 对平行长 $\ge 4\text{ mm}$、间距违反 3W 规则且估算 NEXT $\ge 2\%$ 的网络对输出 **`SI-004`** (Warning)；理论单测校验 $K_b(s=h)=0.5$、$K_b(s=20h)=1/401$ 及紧耦合平行段触发/拉宽至 $\ge 3W$ 后消除告警，全部 5 个内置真实工程维持 **0 ERC / 0 DRC** 错误。
- **物理整板质量、铜重与 2D 重心遥测 (`src/dfm.rs`, `src/main.rs`)**：
  - 在 `src/dfm.rs` 新增 `PhysicalMassReport`（`fr4_mass_g`, `copper_mass_g`, `components_mass_g`, `total_mass_g`, `cog_x_mm`, `cog_y_mm`），基于真实 FR-4 密度 ($1.85\,\text{g/cm}^3$)、铜箔密度 ($8.96\,\text{g/cm}^3$)、层数/铜厚及已布局器件坐标计算整板质量与 2D 质心，输出至 `dfm_summary.physical` JSON、`kirch inspect` 与 `kirch bom` 终端报表（对称布局质心误差 `< 1e-4 mm`，非对称连接器正确偏移质心）。
- **验证状态**：**77/77** 全部测试 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **952,544 B (930.2 KB <= 998 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.8` — 确定性最坏极值角分析 (`corner`) + `tp_1mm` 测试点与 ICT 针床测试覆盖率审计
- **确定性最坏极值角分析 (`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/pipeline.rs`, `src/main.rs`)**：
  - 支持在 `sim { ... }` 中声明 `corner temp=-40C..85C tol=5% [probe(VOUT, ...)]`，通过局部灵敏度 $\partial y / \partial p_k$ 仅以 $O(K+2)$ 次求解（替代 $2^K$ 指数组合）确定性锁定全部阻/容/感/LDO 容差与温度极值组合，输出精确 DC 节点电压与 AC `-3 dB` 截止频率最坏极值 `[wc_min, wc_max]`、RSS 容差与极值角配置说明，同步接入 CLI、`worst_case_corners` JSON、`wasm_api` 与 MCP `kirch_simulate`（10V 分压器 $\pm 5\%$ 精确验证 `4.7500V / 5.2500V` 误差 `< 0.1%`，RC 低通 `-3 dB` 截止频率上下界误差 `< 0.5%`）。
- **`tp_1mm` 测试点与 ICT 针床测试覆盖率审计 (`src/library.rs`, `src/dfm.rs`, `src/export.rs`, `src/export_3d.rs`, `src/schematic.rs`, `src/main.rs`)**：
  - 内置第 44 种标准封装 **`tp_1mm`**（`PartKind::TestPoint`，1.0 mm 圆形 ENIG SMD 测试焊盘，无塑料 3D 壳体且质量/物料成本归零）。
  - 在 `src/dfm.rs` 新增 `IctCoverageReport`（`total_nets`, `covered_nets`, `testpoint_count`, `tht_accessible_nets`, `test_coverage_pct`, `uncovered_nets`），统计通过专用测试点或通孔引脚可触达的 ICT 针床覆盖率并同步输出至 `dfm_summary` JSON、`kirch inspect` 与 `kirch bom`。
- **验证状态**：**79/79** 全部测试 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **969,120 B (946.4 KB <= 998 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.9` — SPICE 环路稳定性与波特图裕度审计 (`SIM-STAB`) + 厂级 SMT 贴片装配图 (`assembly_top/bot.svg`)
- **SPICE 环路稳定性与波特图裕度审计 (`src/spice_ac.rs`, `src/spice.rs`, `src/check.rs`, `src/dsl.rs`, `src/pipeline.rs`, `src/main.rs`)**：
  - 实现 `compute_bode_stability`（自动接入所有 `AcResult.stability`），基于对数频率线性插值高精度提取 Unity-Gain Crossover ($f_{\text{ugf}}$)、Phase Margin ($\text{PM}^\circ$)、$-180^\circ$ Phase Crossover ($f_{180}$)、Gain Margin ($\text{GM dB}$) 及共振峰值（dB）；闭式三极点传递函数理论单测误差全部满足 $f_{\text{ugf}}/f_{180} < 0.5\%$、$\text{PM} < 0.5^\circ$、$\text{GM} < 0.2\text{ dB}$。
  - 支持在 `sim { ... }` 中声明 `stability [output(NET)] [min_pm=45] [min_gm=6] [max_peak=6]`，通过 `audit_ac_stability` 在 $\text{PM} < 45^\circ$、$\text{GM} < 6\text{ dB}$ 或欠阻尼谐振峰超限时输出 **`SIM-STAB`** 告警（同步接入 `build`/`sim`/`eval` 与 JSON 报表，现有 Sallen-Key 巴特沃斯工程 0 误报）。
- **厂级 SMT 贴片装配图导出与双面 `@bottom` 支持 (`src/export.rs`, `src/pcb.rs`, `src/circuit.rs`, `src/dsl.rs`, `src/wasm_api.rs`)**：
  - 支持在 `.kirch` DSL 中为器件标记 `@bottom` 或 `@ (x, y, rot, bottom)` 实现双面贴装（同步贯通 `PadWorld::on_layer`、`DRC-010` 同面校验与 CPL `top`/`bottom` 标注）。
  - 新增纯 Rust 矢量 `generate_assembly_svg`（随 `export_all_manufacturing` 自动输出 `assembly_top.svg`，若存在背面器件同步水平镜像输出 `assembly_bot.svg`，并提供 `wasm_api::export_assembly_svg`），完整绘制板框与尺寸标尺、安装/通孔十字、3 颗非对称光学 Fiducial 靶、器件外形+虚线 Courtyard、Pin-1 红点与 45° 倒角极性标记、自适应居中/旋转 RefDes 及装配信息标题栏。
- **验证状态**：**81/81** 全部测试 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **985,696 B (962.6 KB <= 998 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.10` — SMT 锡膏钢网 Gerber (`F/B.Paste`) + IPC-7525 面积比审计 (`DFM-PASTE`) + 双面 `@bottom` 3D GLB + 二进制瘦身
- **SMT 锡膏钢网 Gerber 层与 IPC-7525 面积比 DFM 审计 (`src/export.rs`, `src/dfm.rs`, `src/check.rs`)**：
  - 在制造导出流水线与 `fab_gerber.zip` 打包中新增 `F.Paste.gtp`（存在 `@bottom` 背面器件时同步输出 `B.Paste.gbp` 与 `B.SilkS.gbo`，同时 `generate_kicad_pcb` 也为背面器件准确设置 `B.Cu`/`B.Paste`/`B.Mask`），采用标准 5% 线性内缩且严格仅对 SMD 焊盘开窗（排除通孔焊盘与 `tp_1mm` 测试点）。
  - 实现 `ipc7525_area_ratio` 与 `compute_stencil_audit`（默认 `0.12 mm` 钢网与 5% 内缩），按 $AR=\frac{LW}{2t(L+W)}$ / $AR=\frac{D}{4t}$ 检查所有 SMD 开窗；细间距封装 $AR < 0.66$ 触发 **`DFM-PASTE`** 告警并建议减薄钢网至 `0.10 mm`，标准 0402/0603/0805 零误报，同步序列化至 `dfm_summary.stencil` JSON。
- **双面 `@bottom` 器件 3D GLB 全链路闭环 (`src/export_3d.rs`)**：
  - 为 `@bottom` 焊盘与 3D 封装体沿板底面（$-Y$）精确生成 ENIG 底层焊盘与朝下 3D 器件几何，单测解析 `.glb` 二进制 Accessor 边界确认顶面（$y > +2.0\text{ mm}$）与底面（$y < -2.0\text{ mm}$）双面 3D 顶点同时存在。
- **`release-lite` 无损二进制瘦身 (`src/library.rs`, `src/canvas.rs`, `src/panel.rs`, `src/html_viewer.rs`, `src/mcp.rs`, `src/export.rs`, `src/main.rs`)**：
  - 将 `library.rs` 152 处 `&[&str]` 引脚别名切片改为紧凑 `&str`、将 `canvas.rs` 矢量笔画字体表从 `(f32,f32,f32,f32)`（16 B）量化压缩为 `[u8; 4]`（4 B）、复用 `export.rs` `ApertureTable` 消除 `panel.rs` 重复实现、精简 `html_viewer.rs`/`mcp.rs` 模板字符串与合并静态 `writeln!`——在新增两大特性的同时将 `release-lite` 体积反降 **16.5 KB** 至 **`969,168 B`（`946.5 KB <= 960 KB`）**！
- **验证状态**：**83/83** 全部测试 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **969,168 B (946.5 KB <= 960 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.11` — PDN 电源目标阻抗谱与反谐振峰审计 (`SI-PDN`) + 双面 2D `pcb_bottom.png` 与拼板钢网全链路闭环
- **PDN 电源分配网络目标阻抗谱与反谐振峰审计 (`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/spice_ac.rs`, `src/check.rs`, `src/pipeline.rs`, `src/main.rs`)**：
  - 支持 `sim { pdn rail(V3V3) [z_target=0.25 | v_ripple=50mV i_step=0.2A] [f_start=1e3 f_stop=1e8] [points=80] }`，对目标电源轨相对 `GND` 注入单位交流电流 `1 A AC`，按封装默认或显式 `esr=`/`esl=` 参数建模去耦电容串联 RLC 寄生，通过黄金分割对数频域细化精确锁定自谐振谷（单颗 `100nF, 0.05Ω, 1nH` 实测 $f_{\text{SRF}}$ 与 ESR 误差 `< 1%`）及多并联电容反谐振峰（`10µF || 100nF` 实测 `11.785 MHz / 0.2704 Ω` 精确匹配闭式解析解）。
  - 新增 **`SI-PDN`** 诊断并在 `sim_to_json` / `wasm_api` / CLI 输出 `pdn_audit` 结构化字段。
- **双面 2D `pcb_bottom.png` 真实渲染与拼板同步钢网层 (`src/pcb.rs`, `src/pcb_render.rs`, `src/panel.rs`)**：
  - `SilkLabel` 新增 `bottom: bool`；`render_pcb_png` 在 `PcbViewSide::Bottom` 视图水平镜像渲染 `@bottom` 器件底面外形、Pin-1 极性点与避让焊盘位号（`pcb_bottom.png`）。
  - `export_panel_manufacturing` 同步阵列输出 `{prefix}-F.Paste.gtp`（双面板同步输出 `B.Paste.gbp`、`B.SilkS.gbo` 与双面 CPL `top`/`bottom`），一并打包进 `panel_fab_gerber.zip`。
- **验证状态**：**85/85** 全部测试 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **969,280 B (946.6 KB <= 998 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.12` — 直流走线 IR-Drop 压降审计 (`SI-IRDROP`) + `pdn_impedance.png` + IPC-2221B 电压感知高压安规间隙 (`DRC-HV`)
- **走线铜阻直流 IR-Drop 与焦耳损耗审计 + PDN 双对数图 (`src/si.rs`, `src/check.rs`, `src/plot.rs`, `src/pipeline.rs`, `src/main.rs`)**：
  - 实现 `copper_trace_resistance_ohm`（$\rho_{20^\circ\text{C}} = 1.724\times 10^{-8}\,\Omega\cdot\text{m}$、$\alpha_{\text{Cu}} = 0.00393/\text{K}$、1 oz = `35 µm`）与 `via_resistance_ohm`（25 µm 孔壁镀铜），结合 SPICE DC OP 电流计算每个电源/大电流网络的铜阻 $R_{\text{net}}$、直流压降 $\Delta V_{\text{drop}}$、压降百分比与焦耳发热功率 $P_{\text{loss}}$（闭式解析误差 `< 0.5%`），超过 `2%` 或 `50 mV` 时输出 **`SI-IRDROP`** 并序列化 `signal_integrity.ir_drop` JSON。
  - 新增纯 Rust `render_pdn_png`，在启用 `pdn` 分析时自动绘制带 $Z_{\text{target}}$ 红色虚线参考与反谐振峰标注的双对数 **`pdn_impedance.png`**。
- **IPC-2221B 电压感知高压电气间隙安规审计 (`src/si.rs`, `src/check.rs`)**：
  - 实现 `ipc2221b_min_clearance_mm`（完整覆盖 IPC-2221B Table 6-1 B4 阶梯间距 `0..15V: 0.10mm` → `151..300V: 0.80mm` → `301..500V: 1.50mm` → `>500V` 线性延伸）与 `run_hv_clearance_drc`，自动读取 SPICE DC OP 节点压差检查所有同层走线/焊盘对；`200 V` 与 `GND` 间距 `0.25 mm` 时精确触发 **`DRC-HV`** 错误（要求 `0.80 mm`），拉大至 `1.00 mm` 后清零，且全部 5 个内置低压工程 0 误报。
- **验证状态**：**87/87** 全部测试 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **985,840 B (962.7 KB <= 998 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.13` — 板厂 CAM 审单三连 (`DRC-011` 孔环 / `DRC-012` 阻焊桥 / `DRC-013` 锐角蚀刻陷阱) + `plot/export/panel` 无损去重瘦身
- **板厂 CAM 级制造规则三连 (`src/check.rs`, `src/dfm.rs`)**：
  - **`DRC-011`（最小孔环宽 Annular Ring）**：校验全部过孔与通孔焊盘的环形铜宽 `(min_dim - drill) / 2.0`，低于板厂标准 `0.10 mm` 时触发 `Severity::Error` 并精确报告坐标与实测值。
  - **`DRC-012`（阻焊桥/细丝 Solder Mask Dam / Sliver）**：对同面相邻不同网络 SMD 焊盘按标准阻焊单边扩张 `0.05 mm` 计算残余绿油桥宽 `pad_gap - 0.10 mm`，低于 `0.08 mm` 时区分细丝（`0 < dam < 0.08`）与无阻焊桥连锡风险（`dam <= 0`）触发 `Severity::Warning`。
  - **`DRC-013`（铜线锐角蚀刻陷阱 Acid Trap）**：检测同层同网络相连走线段交点夹角 `< 60°`（自动跳过被同层焊盘/过孔实心铜覆盖的内部交点），精准报出坐标与实测夹角。
  - 在 `DfmSummary` 与 `dfm_summary` JSON 暴露 `min_annular_ring_mm` 与 `min_mask_dam_mm`；新增 2 项集成测试分别验证违例命中、修正清零以及全部 5 个内置真实工程 0 误报。
- **`plot.rs` / `export.rs` / `panel.rs` / `main.rs` 无损去重瘦身**：
  - 抽离 `plot.rs` 公共 `draw_plot_header` / `draw_plot_box` / `draw_log_x_grid` / `draw_log_y_grid` / `draw_lin_x_grid` / `draw_lin_y_grid` / `draw_glow_polyline`；统一 `export.rs` 与 `panel.rs` 共享 Gerber 瓦片写手 `write_copper_gerber_tile` / `write_pad_flash_tile`；抽离 `check.rs` `push_diag`、`pipeline.rs` 路径/JSON 舍入助手与 `main.rs` 共享 `print_sim_summary` / `load_circuit` / `build_routed_board`，并紧凑化 `html_viewer.rs` 内联模板，回收整页 Mach-O `__TEXT` 空间，将 `release-lite` 反降 **`-16.1 KB`** 至 **`969,360 B`（`946.6 KB <= 955 KB`）**！
- **验证状态**：**89/89** 全部测试 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **969,360 B (946.6 KB <= 955 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.14` — 元器件电应力降额审计 (`DERATE-001`) + 丝印压焊盘 (`DRC-014`) + 悬空孤铜岛 BFS 连通性清理 (`DRC-015`)
- **IPC/NASA 元器件电应力与降额安全审计 (`src/check.rs`, `src/pipeline.rs`, `src/wasm_api.rs`, `src/main.rs`)**：
  - 实现 `audit_component_derating` 与 `refresh_derating_with_sim`，结合 SPICE DC OP 与瞬态包络（电阻按热功耗 RMS $V_{\text{rms}}^2/R$、电容按瞬时击穿峰值 $|V_C|_{\max}$），支持贴片/直插默认额定值（`0402: 62.5 mW`、`0603: 100 mW`、`0805: 125 mW`、`1206: 250 mW`、`2512: 1.0 W`）及 `.kirch` 显式 `p_rated=` / `v_rated=` / `i_rated=` 属性。
  - 电阻超 `70%` 发 Warning、超 `100%` 发 Error；电容超 `80%` 发 Warning、超 `100%` 发 Error（规则码 `DERATE-001`）；同步输出结构化 `derating` JSON（`compliant`, `worst_designator`, `worst_stress_pct`, `items`）至 `build`/`eval`/`wasm_api`，全部 5 个内置示例工程 0 误报。
- **丝印压焊盘 (`DRC-014`) 与悬空孤铜岛连通性修剪 (`src/pcb_render.rs`, `src/pcb.rs`, `src/check.rs`, `src/dfm.rs`)**：
  - 新增 **`DRC-014`**（Silk-over-Pad）：检测双面丝印位号包围盒与同面 SMD 焊盘阻焊开窗（`+0.05 mm`）重叠，并在 `--autofix` 时自动重排避让。
  - 将 `generate_copper_pours` 升级为 `prune_floating_copper_islands`（基于同网焊盘、热焊盘花焊、过孔与同层走线锚点的 BFS 连通分量清理），彻底移除任意面积被走线围死的悬空死铜 EMI 天线；新增 **`DRC-015`** 检测未修剪悬空孤铜，并在 `dfm_summary` JSON 记录 `dead_copper_islands_removed`。
- **验证状态**：**91/91** 全部测试通过（突破 90+ 里程碑）+ 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **985,920 B (962.8 KB <= 970 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.15` — SPICE 瞬态阶跃响应工程指标 (`t_r` / `%OS` / `t_s`) + 圆角板框 (`corner_radius`) 与显式安装孔 (`mounting_hole`) 全链路贯通
- **SPICE 瞬态阶跃响应核心指标与断言 (`src/spice_tran.rs`, `src/spice.rs`, `src/circuit.rs`, `src/dsl.rs`, `src/pipeline.rs`)**：
  - 实现 `compute_step_response_metrics`，对瞬态通道波形以线性亚采样插值自动提取 10%–90% 上升时间 `rise_time_s`、稳态超调百分比 `overshoot_pct` 与 ±2% 整定时间 `settling_time_s`，同步序列化至 `sim_to_json` / `wasm_api`。
  - 支持 `.kirch` 断言 `assert [tran] overshoot(NET) < 10%`、`rise_time(NET) < ...`、`settling_time(NET) < ...`；实测一阶 RC 上升时间与 $(\ln 9)RC$ 误差 `< 1.5%`、$\zeta=0.25$ 欠阻尼 RLC 超调与 $44.43\%$ 理论值误差 `< 2.0%`。
- **机械圆角板框 (`corner_radius`) 与安装孔 (`mounting_hole`) 全链路贯通 (`src/circuit.rs`, `src/dsl.rs`, `src/pcb.rs`, `src/router.rs`, `src/pcb_render.rs`, `src/check.rs`, `src/export.rs`, `src/export_3d.rs`)**：
  - `board { ... }` 新增 `corner_radius: <mm>` 与 `mounting_hole (x, y) drill=<mm> [pad=<mm>] [net=GND]`（兼容 NPTH 非金属化孔与 PTH 接地螺柱孔）。
  - 全链路贯通：RS-274X `Edge.Cuts.gm1` 合法 `G75*`/`G03*` 四角圆弧、Excellon `.drl` 钻孔表、PTH 铜层/阻焊开窗（钢网严格排除）、SA 布局/A* 路由器/缝合过孔/GND 铺铜与 `DRC-009` 禁布避让、`assembly_top/bot.svg` 圆角与安装孔十字、2D `pcb_top.png` 及 3D `.glb` 圆角板体挤压网格。
- **验证状态**：**93/93** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **985,936 B (962.8 KB <= 985 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.16` — SPICE 小信号 `zin`/`zout`/`psrr` (`SIM-PSRR`) + ECAD-MCAD `board_outline.dxf` 与 KiCad 圆角/安装孔同步
- **SPICE 小信号输入/输出阻抗与电源抑制比 (`src/spice_ac.rs`, `src/spice.rs`, `src/circuit.rs`, `src/dsl.rs`, `src/check.rs`, `src/pipeline.rs`)**：
  - 支持 `zin node(NET)` / `zout node(NET)` 小信号戴维南阻抗扫频（独立源置零，目标节点直连理想电压源自动开路以正确测得输入阻抗），RC 网络 DC 与 $f_c$ 处 $|Z_{\text{out}}|$（$R$、$R/\sqrt{2}$）及 $|Z_{\text{in}}|$ 解析误差 `< 0.5%`。
  - 支持 `psrr supply(VCC) output(VOUT) [min_db=40]` 注入 `1 V AC` 纹波并计算 $\text{PSRR}(f) = -20\log_{10}|V_{\text{out}}/V_{\text{supply}}|$，RC 电源滤波器 $10f_c$ 处实测与 $20.0432\,\text{dB}$ 解析解误差 `< 0.5%`，低于 `min_db` 时触发 **`SIM-PSRR`** 诊断并输出结构化 `impedances` / `psrr` JSON。
- **AutoCAD R12 `board_outline.dxf` 与 KiCad 圆角/安装孔同步 (`src/export.rs`, `src/wasm_api.rs`, `src/pipeline.rs`)**：
  - 新增纯 Rust `generate_board_dxf`（随 `export_all_manufacturing` 写出 `board_outline.dxf`，同步暴露 `wasm_api::export_board_dxf`），按 AutoCAD R12 标准输出 `BOARD_OUTLINE`（`LINE` + 圆角 `ARC`）、`MOUNTING_HOLES`/`MOUNTING_PADS`（`CIRCLE`）、`COURTYARDS` 与 `KEEPOUTS` 分层实体。
  - `generate_kicad_pcb` 同步输出 `corner_radius` 的 4 段 `gr_line` + 4 段 `gr_arc` 圆角外框与 `MountingHole` PTH/NPTH 封装，实现 KiCad / Gerber / DXF / 3D GLB / SVG 五视图几何 100% 一致。
- **验证状态**：**95/95** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **1,002,496 B (979.0 KB <= 988 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.17` — SPICE 无损传输线 (`tline` Bergeron + AC) + HTML5 六视图翻转同步 + `release-lite` 体积瘦身 (`-16.5 KB`)
- **SPICE 无损传输线元件 (`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/spice_ac.rs`, `src/spice_tran.rs`, `src/export.rs`)**：
  - `.kirch` `sim { ... }` 新增 `tline T1 (IN, GND, OUT, GND) z0=50 td=2ns` 及简洁二端口语法 `tline T1 (IN, OUT) z0=50 td=2ns`（默认参考 `GND`），同步支持标准 SPICE3 `.cir` `T1 p1p p1n p2p p2n Z0=... TD=...` 卡片导出。
  - **DC**：1 mΩ 理想直流连通导通；**AC**：精确双曲/三角二端口导纳矩阵（$\gamma l = 10^{-6} + j\omega T_d$，自动规避半波奇异点）；**Transient**：经典 Bergeron 特征线诺顿等效模型（端口电导 $G=1/Z_0$ + 亚步长线性插值历史缓冲受控电流源，自动限制 $h_{\max} \le 0.1 T_d$）。
  - **解析黄金验证**：匹配端接（$R_s=Z_0=R_L=50\,\Omega$）负载精确阶跃至 $V_s/2$（误差 `< 1%`、超调 `< 1%`）；源端串联端接 + 开路负载（$R_s=50\,\Omega, R_L=1\,\text{M}\Omega$）源端呈现 $V_s/2$ 平台、负载在 $t=T_d$ 精确翻倍至 $V_s$ 且零振铃（误差 `< 1%`）；欠端接强反射（$R_s=10\,\Omega, Z_0=50\,\Omega$）首峰精确命中 $2\frac{Z_0}{R_s+Z_0}V_s = 1.6667\,V_s$（误差 `< 1.5%`）；AC $\lambda/4$ 四分之一波长变换器（$125\,\text{MHz}, R_L=100\,\Omega$）实测 $Z_{\text{in}} = 25.0\,\Omega$（误差 `< 1%`）。
- **HTML5 查看器六视图几何同步与 Top/Bottom 一键翻转 (`src/html_viewer.rs`)**：
  - `board_viewer.html` 新增 `corner_radius` 圆角板框/铺铜、`mounting_holes` 金属化/非金属化安装孔、`@bottom` 背面器件/焊盘/丝印及 `Top/Bottom` 一键镜像翻转按钮（`id="flp"`, `flip()`），实现 **Gerber / KiCad / DXF / 2D PNG / 3D GLB / HTML5 六视图 100% 几何一致**。
- **`release-lite` 体积无损回落瘦身 (`src/math.rs`, `src/main.rs`, `src/library.rs`, `src/dsl.rs`, `src/pipeline.rs`, `src/export.rs`, `src/json.rs`)**：
  - 消除全库最后 4 处 Unicode `.to_lowercase()`/`.to_uppercase()`（保留 `Ω`/`ω`/`µ`/`μ` 精确解析）剥离标准库 Unicode 大小写折叠表；将 `library.rs` 12 组多引脚封装表重构为无 `__DATA_CONST` 指针重定位的紧凑静态表；抽离 `dsl.rs` 键值/范围解析器、`pipeline.rs` 统一 JSON 舍入与路径助手、`export.rs` 倒角多边形循环与 `json.rs` 零分配数字格式化，将 `release-lite` 反降 **`-16.5 KB`** 回落至 **`985,968 B`（`962.9 KB <= 968 KB`）**！
- **验证状态**：**97/97** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **985,968 B (962.9 KB <= 968 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.18` — 突破 101 测试里程碑：SPICE 受控源 (`vcvs`/`vccs`) + 布线后 SI 反标 (`tline_net`/`SI-RING`) + 多线总线等长 (`length_match`/`SI-SKEW`)
- **SPICE 线性受控源 (`vcvs` `E` / `vccs` `G`，`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/spice_ac.rs`, `src/spice_tran.rs`, `src/export.rs`)**：
  - `.kirch` `sim { ... }` 新增 `vcvs E1 (OUT, [GND,] INP[, INN]) gain=100` 与 `vccs G1 (OUT, [GND,] INP[, INN]) gm=10m`（兼容 2 节点/4 节点语法），在 DC、AC 与 Transient MNA 求解器中精确写入支路/跨导印记，并导出标准 SPICE3 `E`/`G` 卡片至 `.cir`。
  - **解析验证**：反相/同相反馈放大器（$A=10^5$）DC/AC 误差 `< 0.01%`；跨导级 $V_{\text{out}}=-g_m R_L V_{\text{in}}$ DC/AC 误差 `< 0.01%`、级联瞬态正弦 `Vpp` 误差 `< 1%`；三极点 `vcvs` 闭环环路精准匹配 $f_{180}=\sqrt{3}f_p$、$\text{GM}=-21.94\text{ dB}$、$\text{PM}=-52.66^\circ$ 并与 `SIM-STAB` 精确联动。
- **布线后物理走线传输线 SI 反标 (`tline_net` / `SI-RING`，`src/si.rs`, `src/spice_tran.rs`, `src/check.rs`, `src/pipeline.rs`)**：
  - 支持 `tline_net(NET) [max_overshoot=15] [rs=15] [rl=1M] [rise=0.25ns]`，自动从真实布线拓扑提取长度 $L$、微带/带状线 $Z_0$ 与传播延时 $T_d$，通过内置 Bergeron 瞬态求解器 (`simulate_tline_step_overshoot`) 仿真反射过冲，输出 `signal_integrity.post_route_si` JSON 并在超标时触发 **`SI-RING`** 给出串联源端端接阻值建议。
- **多线高速总线组等长匹配与偏斜审计 (`length_match` / `SI-SKEW`，`src/circuit.rs`, `src/dsl.rs`, `src/router.rs`, `src/si.rs`, `src/check.rs`, `src/pipeline.rs`)**：
  - `board { ... }` 新增 `length_match SPI (CLK, MOSI, MISO) tol=1.5mm`；将 `router.rs` 蛇形绕线器泛化为 `meander_net_towards_target`，同步服务 `@diff_pair` 与多线总线组（保持 0 DRC）；在 `si.rs` 计算组内 `min`/`max`/`skew_mm`/`skew_ps` 与每线需补长 `add_length_mm`，超限时触发 **`SI-SKEW`** 并输出 `signal_integrity.bus_skew` JSON。
- **验证状态**：**101/101** 全部测试通过（正式迈过 100+ 里程碑）+ 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **1,002,576 B (979.1 KB <= 998 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.19` — 蒙特卡洛六西格玛良率与 $C_{pk}$ (`SIM-YIELD` + `mc_hist.png`) + `cccs`/`ccvs` 四大受控源闭环 + 3D GLB 极性标识
- **蒙特卡洛制造良率与六西格玛过程能力指数 (`src/spice.rs`, `src/check.rs`, `src/plot.rs`, `src/pipeline.rs`, `src/wasm_api.rs`)**：
  - `run_monte_carlo` 自动关联 `OpVoltageRange` / `AcCutoffRange` 断言规格上下限（LSL/USL），计算精确制造良率 `yield_pct`、`overall_yield_pct` 与 $C_{pk} = \min(\frac{\text{USL}-\mu}{3\sigma}, \frac{\mu-\text{LSL}}{3\sigma})$（与闭式公式误差 `< 0.01%`）。
  - 新增 `audit_mc_yield`（当良率 `< 99%` 或 $C_{pk} < 1.33$ 时触发 **`SIM-YIELD`** 并接入 `eval`/`build`/`wasm_api`）与 `render_mc_hist_png`（输出带 LSL/USL 规格红线、均值虚线与 `Yield/Cpk` 徽章的 **`mc_hist.png`**）。
- **补全 SPICE3 四大线性受控源 (`cccs` `F` / `ccvs` `H`，`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/spice_ac.rs`, `src/spice_tran.rs`, `src/export.rs`)**：
  - 支持 `.kirch` 声明 `cccs F1 (OUT, GND) ctrl=V1 gain=50` 与 `ccvs H1 (OUT, GND) ctrl=V1 rm=100`，精确接入 DC/AC/Transient MNA 与 `.cir` `F`/`H` 卡片导出（电流放大与互阻 DC/AC 误差 `< 0.01%`，正弦瞬态 `< 1%`）。
- **3D GLB Pin-1 极性点与二极管阴极条带 + 代码共享去重 (`src/export_3d.rs`, `src/spice.rs`, `src/spice_tran.rs`, `src/library.rs`, `src/dsl.rs`, `src/export.rs`, `src/panel.rs`, `src/pipeline.rs`, `src/main.rs`, `src/mcp.rs`)**：
  - `export_3d.rs` 新增顶/底双面白色 `Polarity_Marks` 几何（IC Pin-1 圆点与二极管/LED 阴极条带），与 `assembly_top/bot.svg` 100% 几何一致。
  - 共享 DC/Transient 公共 MNA 印记（`-85` 行）、统一三端仿真图表渲染与 `eval_summary_json`、压缩 `library.rs` 3 组 16-pin MCU 静态表（释放 `-2.2 KB` `__DATA_CONST`）及 `dsl.rs` 零分配 `eat_kw`（`-132` 行），全量新增能力同时将 `release-lite` 稳守在 `994.9 KB <= 998 KB`。
- **验证状态**：**104/104** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **1,018,816 B (994.9 KB <= 998 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.20` — 深度 Mach-O 无损减重（`-65.2 KB` → `929.8 KB`）+ SPICE 伴随矩阵直流灵敏度分析 (`sens` / `.SENS`)
- **专项 `release-lite` 无损减重手术 (`src/math.rs`, `src/dsl.rs`, `src/json.rs`, `src/export.rs`, `src/plot.rs`, `src/main.rs`, `src/si.rs`, `src/check.rs`, `src/dfm.rs`, `src/spice.rs`, `src/panel.rs`, `src/kicad_sch.rs`, `src/diff.rs`, `src/schematic.rs`, `src/router.rs`)**：
  - 在 `src/math.rs` 新增零堆分配、零 `unwrap`、零 `unsafe` 的紧凑 Knuth 希尔排序 `compact_sort_by` / `compact_sort`，替换 `src/` 全部 10 处 `.sort*()`，彻底清除 `kirch` 全部 `core::slice::sort` 泛型单态化膨胀。
  - 将全库 15+ 处小集合一次性 `BTreeMap`/`BTreeSet` 与全部 `HashMap`/`HashSet` 替换为紧凑 `Vec` / 直接索引数组，将 `hashbrown`/`SipHash`/`RandomState` 从二进制彻底剥离；同时合并 `dsl.rs` 重复 `tline` 解析、移除 `TokKind` `Debug` 格式化、提炼 `main.rs` `next_arg` 与 `#[inline(never)]` 边界。
  - 在完整新增 `.SENS` 伴随灵敏度引擎的前提下，将 `release-lite` 从 `1,018,816 B (994.9 KB)` 强势压降至 **`952,096 B (929.8 KB)`**（净减 **`-66,720 B` / `-65.2 KB`**，跌破 `930 KB` 冲刺目标，重新腾出 **`68 KB`** `< 998 KB` 充裕余量！）。
- **SPICE 伴随矩阵直流灵敏度分析 (`sens output(VOUT)` / `.SENS V(OUT)`, `src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/export.rs`, `src/pipeline.rs`, `src/wasm_api.rs`, `src/main.rs`)**：
  - 从 `solve_nr_dc` 抽取无重复 `assemble_dc_system`，在收敛工作点 $\mathbf{x}^*$ 处构造无 `pnjlim` 限幅的精确雅可比 $\mathbf{J}$，单次求解转置伴随线性系统 $\mathbf{J}^T \mathbf{z} = \mathbf{e}_{\text{out}}$，以与器件数无关的 $O(1)$ 次求解同时输出全部电阻、独立电压/电流源及 `vcvs`/`vccs` 的精确绝对灵敏度 $\frac{\partial V_{\text{out}}}{\partial p_i}$ 与归一化相对灵敏度 $S_{p_i}^{V_{\text{out}}}$（`% / 1%`）。
  - 按 $|S_{\text{rel}}|$ 降序输出至 `simulation.sensitivity` JSON、CLI 汇总、`wasm_api` 及标准 SPICE3 `.cir` `.SENS V(<node>)` 卡片。
  - **黄金解析验证**：电阻分压器（$R_1=3\text{k}, R_2=1\text{k}, V_{\text{in}}=10\text{V}$）精确命中 $S_{V_{\text{in}}}=+1.0000$、$S_{R_1}=-0.7500$、$S_{R_2}=+0.7500$（误差 `< 0.01%`）；非线性 1N4148 二极管并联电阻电路与 `vcvs` 闭环反馈放大器（含 `E1.gain`）全部参数伴随灵敏度与中心有限差分相对误差均 `< 0.1%`。
- **验证状态**：**106/106** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **952,096 B (929.8 KB < 930 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.21` — SPICE3 小信号直流传输函数 (`tf` / `.TF`) + PCB 内部机械开槽 (`cutout`) 六视图闭环与绕槽爬电感知 `DRC-HV`
- **SPICE3 小信号直流传输函数 (`tf output(VOUT) input(V_VIN)` / `.TF`, `src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/export.rs`, `src/pipeline.rs`, `src/wasm_api.rs`, `src/main.rs`)**：
  - 复用精确收敛工作点雅可比矩阵 $\mathbf{J}(\mathbf{x}^*)$，2 次 `solve_linear_real` 即可精确计算小信号直流增益 $A_v = \partial V_{\text{out}}/\partial V_{\text{in}}$、输入电阻 $R_{\text{in}}$（兼容电压源/电流源）与输出电阻 $R_{\text{out}}$，同步支持 `.cir` 标准 `.TF V(<out>) <src>` 卡片导出、`simulation.transfer_function` JSON、CLI 汇总与 `wasm_api`，正式集齐经典 SPICE3 静态小信号三件套（`.OP` / `.SENS` / `.TF`）。
  - **解析黄金验证**：T 型电阻网络（$R_1=2\text{k}, R_2=3\text{k}, R_3=1\text{k}, R_4=4\text{k}$）精确命中 $A_v=12/31$、$R_{\text{in}}=3875\,\Omega$、$R_{\text{out}}=44000/31\,\Omega$（误差 `< 0.01%`）；非线性 1N4148 二极管网络相对小扰动有限差分误差 `< 0.1%`；`vcvs` 闭环反馈放大器输出阻抗收缩至 `4.7596 Ω` 误差 `< 0.05%`。
- **PCB 内部机械开槽/高压安规隔离槽 (`cutout`) 全链路六视图贯通 + 绕槽爬电感知 `DRC-HV` (`src/circuit.rs`, `src/dsl.rs`, `src/pcb.rs`, `src/router.rs`, `src/pcb_render.rs`, `src/export.rs`, `src/export_3d.rs`, `src/html_viewer.rs`, `src/check.rs`)**：
  - `board { ... }` 新增 `cutout ["NAME"] (x, y, w, h)`（及 `rect(...)` 兼容语法），全链路贯通 `Edge.Cuts.gm1` 闭合铣槽轮廓、AutoCAD R12 `board_outline.dxf` (`BOARD_OUTLINE` + `CUTOUTS` 图层)、`kicad_pcb` (`gr_rect` on `Edge.Cuts`)、`assembly_top/bot.svg` (`class="cutout"`)、2D `pcb_top/bottom.png`、3D `.glb` 与 `board_viewer.html`（含 Top/Bottom 翻转镜像），并自动作为 SA 布局、A* 路由器、缝合过孔、蛇形绕线、泪滴、GND 铺铜与 `DRC-009` 的硬禁布区。
  - `run_hv_clearance_drc` 升级为绕槽爬电感知安规审计：基于 Liang-Barsky 线段裁剪 + 6 节点栈上可见图最短路（`compute_hv_creepage_mm`）精确计算沿板面绕过隔离槽的最短爬电距离，同时强制保留空气电气间隙 `>= 50%` 规范底线防止空气击穿拉弧。
- **验证状态**：**108/108** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **952,160 B (929.8 KB, 仅增 +64 B)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.22` — 2D 稳态板级热场 PDE 与红外热成像图 (`thermal_map.png` / `THERM-003`) + `tc1`/`tc2` 温漂 + 射频 Rollett 稳定因子 (`SIM-RFSTAB`)
- **2D 稳态 PCB 热传导 PDE 求解器与伪彩热成像图 (`src/pcb_render.rs`, `src/check.rs`, `src/pipeline.rs`, `src/wasm_api.rs`)**：
  - 基于 SPICE 真实功耗、FR-4/铜箔等效面内导热率 $\kappa = k_{\text{FR4}} t + k_{\text{Cu}} t_{\text{cu,eff}}$ 与双面自然对流换热系数 $2 h_{\text{conv}} = 24\,\text{W/(m}^2\cdot\text{K)}$，用零依赖有限体积 SOR 求解 $-k_{\text{eff}} t \nabla^2 T + 2 h (T - T_{\text{amb}}) = q''$，精确刻画相邻大功率器件热叠加耦合。
  - 直出 Inferno 伪彩双线性插值红外热成像图 **`thermal_map.png`**（叠加器件轮廓/位号、最热热点十字标与右侧温度色标），将 `thermal_map` 接入 `eval`/`build`/`wasm_api` JSON，峰值板温超 `85°C` 触发 **`THERM-003`** 告警。
  - **解析验证**：`50×40 mm` 2W 发热板绝热边界全局平均温升精确匹配 $\frac{P}{2 h A} = 41.67^\circ\text{C}$（误差 `< 1.0%`）；近距并排 1W 电阻峰值温升显著高于对角远距摆放（`> +5°C`）且精准触发 `THERM-003`。
- **SPICE `tc1`/`tc2` 二次温漂 + 二端口射频 Rollett 稳定因子 $K, |\Delta|$ (`src/math.rs`, `src/spice.rs`, `src/spice_ac.rs`, `src/check.rs`, `src/pipeline.rs`)**：
  - `parse_eng_value` 支持 `ppm` / `ppm/C` / `ppm/K`；`netlist_at_temp` 升级为完整二阶多项式温漂 $X(T) = X_0[1 + tc_1\Delta T + tc_2\Delta T^2]$（覆盖电阻、电容 `tc1`/`tcc` 与 LDO 基准），分压器温漂解析误差 `< 0.01%`。
  - `run_sparam_analysis` 全频段自动计算 Rollett 稳定因子 $K$ 与行列式模 $|\Delta|$，输出 `min_rollett_k`、`max_delta_mag`、`unconditionally_stable` 至 `sparams` JSON，潜在不稳定有源射频放大器精准触发 **`SIM-RFSTAB`**。
- **验证状态**：**110/110** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **968,704 B (946.0 KB <= 960 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.23` — 射频史密斯圆图 (`smith_chart.png`) 与精确群延时 ($\tau_g$) + PCB 铜平衡审计 (`DFM-CU`) 与 HTML5 热图叠加层
- **精确群延时 $\tau_g(\omega) = -d\phi/d\omega$ 与标准射频史密斯圆图 (`src/spice.rs`, `src/spice_ac.rs`, `src/plot.rs`, `src/pipeline.rs`)**：
  - `compute_group_delay` 采用非均匀对数频点三点二阶拉格朗日微分，精确提取 AC 传递函数及 2 端口 $S_{21}$ 群延时曲线与低频/峰值/截止点指标（一阶 RC 低通 $R=1\text{k}, C=100\text{nF}$ 实测低频 `100 µs`、截止点 `50 µs` 误差均 `< 1.0%`）。
  - 新增 `render_smith_chart_png` 自动输出 **`smith_chart.png`**（单位圆、恒电阻圆 $r\in\{0.2,0.5,1,2,5\}$、恒电抗圆弧 $x\in\{\pm 0.5,\pm 1,\pm 2\}$、$S_{11}/S_{22}$ 复平面轨迹、起止频点标注与 Rollett $K$ 稳定徽章）。
- **PCB 顶底层铜覆盖平衡率翘曲审计 (`DFM-CU`) + HTML5 `Thermal` 热成像叠加层 (`src/dfm.rs`, `src/check.rs`, `src/html_viewer.rs`)**：
  - `compute_copper_balance` 在 0.5 mm 栅格上去重统计 `F.Cu`/`B.Cu` 铺铜、走线、焊盘与过孔实际铜覆率，失衡差 `> 20%` 时触发 **`DFM-CU`** 告警防回流焊翘曲，并输出 `copper_balance` 至 `dfm_summary` JSON（内置均衡工程 0 误报）。
  - `board_viewer.html` 新增 `Thermal` 复选框开关与紧凑 0..255 热场网格叠加渲染（含热点白色十字与温度读数，支持 Top/Bottom 翻转）。
- **验证状态**：**112/112** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **968,736 B (946.0 KB, 仅增 +32 B)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.24` — 电源瞬态转换效率与损耗分解 (`efficiency` / `SIM-EFF`) + 散热过孔阵列与 2D 热场 PDE 耦合 (`thermal_vias`)
- **电源瞬态转换效率与器件损耗分解审计 (`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/spice_tran.rs`, `src/check.rs`, `src/pipeline.rs`, `src/wasm_api.rs`, `src/main.rs`)**：
  - `sim { ... }` 新增 `efficiency input(V_IN) load(RL) [min_eff=80] [window_pct=25]`，对瞬态稳态末段窗口执行精确梯形积分（无 `tran` 时自动回退 DC OP），输出 $P_{\text{in}}$、$P_{\text{out}}$、$P_{\text{loss}}$、转换效率 $\eta\%$、输出纹波百分比及各非负载电阻/二极管/压控开关损耗占比至 `simulation.efficiency` JSON，低于 `min_eff` 触发 **`SIM-EFF`** 告警。
  - **解析验证**：`Rs=1Ω, RL=9Ω` 串联损耗网络瞬态末段实测转换效率精确等于 **`90.00%`**（误差 `< 0.1%`）；脉动整流滤波电路精准分解 `RS` + `D1` 损耗与输出纹波并触发 `SIM-EFF`。
- **DRC 安全散热过孔阵列 (`thermal_vias`) 与 2D 热场 PDE 物理耦合 (`src/circuit.rs`, `src/dsl.rs`, `src/router.rs`, `src/pcb_render.rs`, `src/check.rs`)**：
  - `board { ... }` 新增 `thermal_vias: true`（`--autofix` 对 `>= 0.25W` 或热点 `> 85°C` 器件亦可自动布置），围绕发热器件安全放置 `0.30/0.60 mm` GND 散热过孔阵列（全套 DRC 校验，0 违例，同步落盘 Gerber/Excellon/KiCad/2D/3D/HTML5）。
  - `solve_board_thermal_map` 引入过孔高斯热扩散增强 + 对称调和面导热有限体积格式，在保持全局能量守恒误差 `< 1.0%` 的前提下，开启 `thermal_vias` 使 2W 双电阻热点板峰值温度显著下降 **`> 3°C`**！
- **验证状态**：**114/114** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **985,296 B (962.2 KB <= 975 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.25` — 高速走线分支/通孔残桩 $\lambda/4$ 谐振审计 (`SI-STUB`) + MOSFET/BJT/LDO 全器件能量闭环损耗瀑布
- **高速走线残桩与 4 层板通孔背钻四分之一波长谐振审计 (`src/si.rs`, `src/check.rs`, `src/pipeline.rs`)**：
  - 在 `analyze_stubs` 中构建每条非地网络的空间走线图（含 T 型交点自动劈分与跨层过孔连通），自动检测未端接悬空铜线（`trace_stub`）、高速网多分支短桩（`t_branch`）及 4 层板局部层切换未用铜筒残桩（`via_stub`），精确计算 $f_{\text{null}} = \frac{c}{4 L\sqrt{\varepsilon_{\text{eff}}}}$ 并结构化输出至 `signal_integrity.stubs` JSON；超标时精准触发 **`SI-STUB`** 建议修剪/菊花链布线或背钻。
  - **解析验证**：`10.0 mm` FR-4 微带悬空残桩与 4 层板 `F.Cu→In1.Cu` `1.40 mm` 通孔残桩的桩长及 $f_{\text{null}}$ 相对闭式解析式误差均 **`< 1.0%`**，修剪后告警清零，且全部 5 个内置示例板 0 误报。
- **MOSFET / BJT / LDO 瞬时开关与导通损耗全器件能量闭环 (`src/spice.rs`, `src/html_viewer.rs`)**：
  - `run_efficiency_analysis` 补齐 Shichman-Hodges MOSFET ($V_{DS}I_D$)、Ebers-Moll BJT ($V_{CE}I_C+V_{BE}I_B$) 与含静态电流 $I_q$ 的 LDO ($(V_{\text{in}}-V_{\text{out}})I_{\text{out}} + V_{\text{in}}I_q$) 瞬时功率梯形积分；LDO、MOSFET 与 BJT 电路均验证全器件能量守恒 $P_{\text{out}} + \sum P_{\text{loss},i} \approx P_{\text{in}}$（误差 `< 1%`）。
  - `board_viewer.html` 侧边栏同步展示紧凑 `Eff` / `Loss` 效率与损耗瀑布徽章及 `SI-STUB` 提示。
- **验证状态**：**116/116** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **985,328 B (962.2 KB, 仅增 +32 B)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.26` — 参考平面跨分割返回路径 EMC 审计 (`SI-RET`) + 高速数字信道 PRBS 眼图仿真与 `eye_diagram.png` (`eye` / `SI-EYE`)
- **参考平面跨分割返回路径不连续审计 (`src/si.rs`, `src/check.rs`, `src/pipeline.rs`)**：
  - `analyze_return_path` 结合 Liang-Barsky 线段矩形裁剪与 2D 跨层正交走线求交，检测高速网络跨越 `keepout`/`cutout` 无铜空洞（`keepout_split`/`cutout_split`）及 2 层板正下方反面长异网走线割裂 GND 返回铺铜（`ref_trace_slot`），计算跨分割长度、绕行距离与附加环路电感 $\Delta L_{\text{ret}}$（nH），输出 `signal_integrity.return_path` JSON，超标触发 **`SI-RET`**（全 5 套内置示例板 0 误报，人为跨槽与跨底层长走线均精准拦截）。
- **高速数字信道 PRBS-7 眼图裕度仿真与荧光眼图渲染 (`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/plot.rs`, `src/check.rs`, `src/pipeline.rs`, `src/main.rs`, `src/wasm_api.rs`, `src/export.rs`)**：
  - 新增 `eye input(V_IN) output(VOUT) bitrate=100M [bits=24] [rise=0.5ns] [min_eye=50]`，生成 8-bit 校准前导 + PRBS-7 分段线性激励驱动瞬态 MNA 引擎，经互相关 CDR 延迟锁定与 1.5-UI 折叠提取眼高（V & %）、眼宽（UI）与峰峰值抖动（ps），输出 `simulation.eye` JSON，并渲染带红框眼模板的 **`eye_diagram.png`**，超标触发 **`SI-EYE`**。
  - **解析验证**：宽带宽 RC 信道（$f_c=3.18\,\text{GHz}\gg 100\,\text{Mbps}$）眼高 `> 90%`、眼宽 `> 0.85 UI`、0 告警；严重带宽受限 RC 信道（$f_c=19.9\,\text{MHz}\approx 0.20\cdot\text{bitrate}$）精准闭合 `< 55%` 并触发 `SI-EYE`、直出合法 `eye_diagram.png`（$f_c=25\,\text{MHz}$ 实测 `57.7%` 吻合闭式解 $1-2e^{-\text{UI}/\tau}=58.4\%$）。
- **无损 `__DATA_CONST` 瘦身 (`src/library.rs`, `src/dsl.rs`)**：将 44 项 `all_canonical_types()` 静态切片压缩为单管道字符串并抽取 `err_at` 辅助函数，将 `__DATA_CONST` 压回 `32,768 B`（净省 `-16.5 KB`）。
- **验证状态**：**118/118** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **1,001,904 B (978.4 KB <= 985 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.27` — 电源上电浪涌电流与 $I^2 t$ 熔断能量审计 (`inrush` / `SIM-INRUSH`) + `__TEXT` 跨页减重至 `962.1 KB` (突破 120 项测试里程碑)
- **SPICE 上电浪涌电流与 $I^2 t$ 熔断积分审计 (`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/check.rs`, `src/pipeline.rs`, `src/export.rs`, `src/wasm_api.rs`, `src/main.rs`)**：
  - `sim { ... }` 新增 `inrush source(V_IN) [max_i=2.0] [max_i2t=0.05]` 与 `assert inrush(V_IN) < 2A`，复用扁平瞬态状态捕获精确计算 $I_{\text{peak}}$、$t_{\text{peak}}$、末段稳态电流 $I_{\text{steady}}$、浪涌倍率、总充电电荷 $Q = \int I\,dt$ 及分段精确二次积分 $I^2 t = \int I^2\,dt$，输出至 `simulation.inrush` JSON 与 `wasm_api`，超限触发 **`SIM-INRUSH`** 建议添加软启动或 NTC 限流。
  - **黄金解析验证**：RC 容性阶跃充电（$V_0=10\,\text{V}, R=2\,\Omega, C=100\,\mu\text{F}$）实测 $I_{\text{peak}}=5.00\,\text{A}$（误差 `< 1.5%`）、$Q=1.00\,\text{mC}$（误差 `< 1.5%`）、$I^2 t=0.0025\,\text{A}^2\text{s}$（误差 `< 2.0%`）；增大软启动斜坡至 `1.0 ms` 后浪涌回落至 `~1.0 A` 并清零 `SIM-INRUSH` 与断言。
- **定向 `__TEXT` 跨页减重手术 (`src/main.rs`, `src/math.rs`, `src/check.rs`, `src/export.rs`, `src/dsl.rs`, `src/spice.rs`, `src/spice_tran.rs`, `src/kicad_sch.rs`, `src/diff.rs`)**：
  - 拆解 `kirch::run`（`39.9 KB`）为独立 `#[inline(never)]` 子命令并合并单缓冲格式化输出，同时彻底移除 `BTreeMap<usize, f64>`、`BTreeMap<String, String>`（`StrMap`）与 `BTreeMap<String, usize>`（`StrIdxMap`）三组内部单态化，将 `__TEXT` 总段净减 **`-13.5 KB`** 压穿 `917.5 KB` 页界，`release-lite` 逆向回落 **`-16.3 KB` 至 `962.1 KB`**（低于 `v2.5.24`/`v2.5.25` 体积！）。
- **验证状态**：**120/120** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **985,184 B (962.1 KB <= 963 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.28` — SPICE 交流功率因数与谐波畸变审计 (`power_quality` / `SIM-PF`) + 高速差分对紧耦合与非耦合段审计 (`SI-DIFF`)
- **SPICE 交流功率质量与电流谐波畸变审计 (`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/check.rs`, `src/pipeline.rs`, `src/export.rs`, `src/wasm_api.rs`, `src/main.rs`)**：
  - `sim { ... }` 新增 `power_quality source(V_IN) freq=50 [min_pf=0.85] [max_thd=20]`，在瞬态末周期 $T=1/f$ 上执行 128 点等距重采样与无泄漏整数次 DFT，精确计算 $V_{\text{rms}}, I_{\text{rms}}, P, S, Q$、真实功率因数 $\text{PF}=|P|/S$、位移因数与 2–9 次电流总谐波畸变率 `thd_i_pct`，输出 `simulation.power_quality` JSON 与 `wasm_api`，超限触发 **`SIM-PF`**。
  - **黄金解析验证**：纯阻负载 $\text{PF}=1.000$（误差 `< 0.5%`）、`THD_I < 1%`、0 告警；45° RL 滞后负载（$R=10\,\Omega, L=31.831\,\text{mH}$ @ 50 Hz）$\text{PF}=0.7071$（误差 `< 1.5%`）并触发 `SIM-PF`；二极管整流电容滤波负载精准检出 `THD_I > 25%` 与低功率因数。
- **高速差分对紧耦合度与非耦合段审计 (`src/si.rs`, `src/check.rs`, `src/pipeline.rs`)**：
  - `analyze_diff_coupling` 沿每个 `@diff_pair` 正负同层走线以 `0.25 mm` 细步长采样边缘间距，统计紧耦合占比 `coupled_pct`、平均耦合间距与最大连续非耦合分离段长度 `max_uncoupled_mm`，输出 `signal_integrity.diff_coupling` JSON，在 `coupled_pct < 70%` 或 `max_uncoupled_mm > 5.0 mm` 时触发 **`SI-DIFF`**（紧耦合平行对 `> 95%` 零误报，14 mm 分离绕道精准拦截）。
- **验证状态**：**122/122** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **985,232 B (962.1 KB, 仅增 +48 B)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.29` — 高频趋肤/介质插入损耗预算与有损 AC `tline` + Onderdonk 铜走线熔断 $I^2 t_{\text{melt}}$ 审计 (`DFM-FUSE`)
- **高频有损微带/带状线插入损耗预算与有损 AC `tline` (`src/circuit.rs`, `src/dsl.rs`, `src/si.rs`, `src/spice.rs`, `src/spice_ac.rs`, `src/pipeline.rs`)**：
  - `board { ... }` 新增 `tan_delta`（FR-4 默认 `0.02`）；`src/si.rs` 实现 `copper_skin_depth_um`、`conductor_loss_db_per_cm`（$\alpha_c \propto \sqrt{f}$）与 `dielectric_loss_db_per_cm`（$\alpha_d \propto f\tan\delta$），自动输出高速网 `1/5/10 GHz` 插入损耗至 `signal_integrity.insertion_loss` JSON。
  - `tline` 新增可选 `loss_db=`（1 GHz 插入损耗 dB），在 `src/spice_ac.rs` 引入频变有损传播常数 $\gamma = \alpha(f) + j\omega T_d$。
  - **闭式验证**：1 GHz 铜趋肤深度误差 `< 0.5%`、$\alpha_c(4f)/\alpha_c(f)=2.000$ 与 $\alpha_d(10f)/\alpha_d(f)=10.000$ 误差 `< 0.1%`、匹配端接有损 `tline` 在 1 GHz（`-3.0 dB`）与 4 GHz（`-6.0 dB`）处相对 $e^{-\alpha l}$ 误差 `< 0.5%`。
- **Onderdonk (1944) 铜走线熔断电流与 $I^2 t_{\text{melt}}$ 短路安全审计 (`src/dfm.rs`, `src/check.rs`, `src/pipeline.rs`, `src/main.rs`)**：
  - 实现 `onderdonk_i2t_melt` / `onderdonk_fusing_current_a` 并在 `dfm_summary.fusing` JSON 输出每条供电网的 $A_{\text{cmil}}$、$I^2 t_{\text{melt}}$ 与 10 ms / 100 ms 熔断电流；`audit_trace_fusing` 自动交叉核对 `sim.inrush`，若 $I^2 t_{\text{melt}} < 2\cdot I^2 t_{\text{inrush}}$ 精准触发 **`DFM-FUSE`** Error。
  - **闭式验证**：1 oz `0.25 mm` 走线 `25°C` 熔断积分与 10 ms 熔断电流误差 `< 0.5%`；0.5 oz `0.15 mm` 细电源线配 10 mF 容性浪涌精准触发 `DFM-FUSE`，加宽至 `2.0 mm` 后清零，且全部 5 套内置示例板 0 误报。
- **验证状态**：**124/124** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **1,001,776 B (978.3 KB <= 985 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.30` — SPICE AC 谐振品质因数 $Q$ 与异常尖峰审计 (`SIM-PEAK`) + 铜走线焦耳热反标 2D 电-热 PDE + 跨页瘦身回落 `962.2 KB`
- **SPICE AC 谐振频率 $f_0$、$-3\text{ dB}$ 带宽与品质因数 $Q$ 提取 (`src/circuit.rs`, `src/dsl.rs`, `src/spice.rs`, `src/spice_ac.rs`, `src/check.rs`, `src/pipeline.rs`)**：
  - 在 `run_ac_analysis` 中通过 3 点对数抛物线精化求解谐振峰 $f_0$ 与峰值增益 `peak_db`，结合左右 $-3.0103\text{ dB}$ 对数线性交越精确提取带宽 `bw_3db_hz` 与品质因数 $Q = f_0/\text{BW}$，输出至 `simulation.ac` JSON 与 `wasm_api`；支持 `ac ... max_peak=`（或低通响应 `> 3.0 dB` 尖峰）触发 **`SIM-PEAK`** 阻尼建议。
  - **黄金解析验证**：串联 RLC 带通（$R=10\,\Omega, L=100\,\mu\text{H}, C=10\,\text{nF} \Rightarrow f_0=159.155\,\text{kHz}, Q=10.000$）实测 $f_0$ 与 $Q$ 误差均 **`< 1.0%`**；轻阻尼 LC 滤波精准触发 `SIM-PEAK`，加阻尼电阻后清零。
- **铜走线焦耳发热 ($I^2 R$) 反标耦合 2D 板级热场 PDE (`src/pcb_render.rs`, `src/check.rs`, `src/pipeline.rs`)**：
  - 新增 `solve_board_thermal_map_with_traces`，将 `ir_drop` 各高流铜走线段焦耳热 $P_{\text{seg}} = I^2 R_{\text{seg}}$ 沿实际走线几何沉积至 2D 热源栅格 $q''(x, y)$，并输出 `thermal_map.trace_joule_w` 至 JSON；验证高流细走线显著抬升板温（`> +3°C`）且整板能量守恒误差 **`< 1.0%`**。
- **`__DATA_CONST` 与 `__TEXT` 双段跨页瘦身 (`src/json.rs`, `src/pipeline.rs`, `src/dfm.rs`, `src/html_viewer.rs`, `src/diff.rs`, `src/wasm_api.rs`, `src/mcp.rs`, `src/main.rs`, `src/spice.rs`, `src/spice_ac.rs`, `src/spice_tran.rs`)**：
  - 新增 `Json::kv("k1|k2|...", vec![...])` 替换 111 处 `Json::obj` 调用消除每键 `&str` 指针与元组膨胀（`__text` 净省 `-6.6 KB`），并将 MNA 印记辅助函数去内联 + `.get_mut()` 消除数百处 24B `core::panic::Location` 静表（`__DATA_CONST` 从 `33,168 B` 降至 `32,160 B / 31.4 KB`），使 `release-lite` 净降 **`-16.1 KB` 回到 `962.2 KB`**！
- **验证状态**：**126/126** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **985,248 B (962.2 KB <= 963 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.31` — SPICE ↔ 2D 板级热场双向自洽电-热协同仿真 (`electro_thermal` / `THERM-RUNAWAY`) + 高速过孔 3D 寄生阻抗审计 (`SI-VIA`)
- **双向自洽电-热协同迭代求解器 (`src/circuit.rs`, `src/dsl.rs`, `src/pcb_render.rs`, `src/spice.rs`, `src/check.rs`, `src/pipeline.rs`, `src/wasm_api.rs`, `src/export.rs`, `src/main.rs`)**：
  - `sim { ... }` 新增 `electro_thermal [max_iter=6] [tol=0.2] [runaway_c=135]`；扩展 `SpiceNetlist` 支持逐器件独立局部温度 `part_temps_c`（电阻 `tc1`/`tc2`、电容、LDO、二极管/BJT 逐器件独立 $V_T(T_i)$ 与 $I_S(T_i)$）。
  - `run_electro_thermal_cosim` 耦合 `solve_board_thermal_map_with_traces` 与 SPICE DC OP，按 $T_i = T_{\text{local}}(x_i,y_i) + P_i R_{\theta JC}$ 迭代直至 $\max_i |\Delta T_i| < \text{tol}$ 收敛或发散超限，输出 `simulation.electro_thermal` JSON（含迭代步数、收敛/失控标志、初末峰值温度与功耗、温度历史与逐器件结温），热失控精准触发 **`THERM-RUNAWAY`**（Error）。
  - **黄金解析验证**：PTC（`tc1 = +0.008 /K`）自发热电阻自洽收敛至解析平衡点 $P(T) = V^2/R(T)$ 且满足 2D PDE 全局能量守恒（误差均 **`< 1.0%`**）；NTC（`tc1 = -0.008 /K`）正反馈电路从低于限值的初始冷态逐轮单调升温并精准触发 **`THERM-RUNAWAY`**。
- **高速过孔 3D 寄生 L/C 与阻抗不连续审计 (`src/si.rs`, `src/check.rs`, `src/pipeline.rs`)**：
  - 实现 Howard Johnson / Bogatin 过孔寄生电感 $L_{\text{via}} = 5.08 h_{\text{in}}(\ln(4 h_{\text{in}}/d_{\text{in}})+1)$、寄生电容 $C_{\text{via}} = \frac{1.41 \varepsilon_r h_{\text{in}} D_{1,\text{in}}}{D_{2,\text{in}} - D_{1,\text{in}}}$、特征阻抗 $Z_{\text{via}} = \sqrt{L_{\text{via}}/C_{\text{via}}}$ 与反射系数 $|\Gamma|$（误差 **`< 0.5%`**），审计全部高速网过孔输出至 `signal_integrity.via_impedance` JSON，阻抗失配超 `35%` 精准触发 **`SI-VIA`** 告警（超大焊盘精准命中、优化焊盘后清零，全部 5 套内置示例板 0 误报）。
- **验证状态**：**128/128** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **1,001,776 B (978.3 KB <= 980 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。

---

### `v2.5.32` — 功率电感磁芯饱和审计 (`SIM-ISAT`) + 高速过孔伴随回流地孔与自动补放 (`SI-RETVIA`) + 130+ 测试里程碑与跨页瘦身至 `962.2 KB`
- **功率电感磁芯饱和峰值与纹波电流审计 (`src/dsl.rs`, `src/spice.rs`, `src/check.rs`, `src/pipeline.rs`, `src/main.rs`)**：
  - 支持在 `.kirch` 电感器件上声明 `i_sat=`（兼容 `L1: ind_0805 = 100u i_sat=4A` 裸键值及 `(i_sat=4A)` 写法），自动在 DC OP 与瞬态状态轨迹中提取每颗电感的峰值电流 $I_{L,\text{peak}}$、谷值与纹波 $\Delta I_L = I_{\max} - I_{\min}$，输出至 `simulation.inductor_saturation` 与 `derating` JSON；超 `80%` 发 Warning、超 `100%` 发 **`SIM-ISAT` Error**。
  - **黄金解析验证**：RL 瞬态阶跃充电（$V=10\,\text{V}, R=2\,\Omega, L=100\,\mu\text{H}, I_{\text{final}}=5.00\,\text{A}$）实测 $I_{L,\text{peak}}$ 误差 **`< 1.0%`**，`i_sat=4A` 精准触发 `SIM-ISAT Error`、`i_sat=5.5A` 触发 `Warning`、`i_sat=8A` 清零告警。
- **高速换层过孔伴随回流地孔审计与 `--autofix` 自动补放 (`src/si.rs`, `src/router.rs`, `src/check.rs`, `src/pipeline.rs`)**：
  - `analyze_return_vias` 审计全部高速网络信号过孔距最近 `GND` 过孔/通孔地脚的距离 `nearest_gnd_via_mm`，输出至 `signal_integrity.return_vias` JSON，`> 2.5 mm` 精准触发 **`SI-RETVIA`**；`place_return_gnd_vias` 在 `--autofix` 中复用 `is_gnd_via_spot_safe` 自动于 `1.15..2.25 mm` 安全环补放 DRC 安全 `GND` 回流过孔，验证补放后 `SI-RETVIA` 归零且 `0 DRC` 错误（5 套内置示例板 0 误报）。
- **系统化跨页无损瘦身 (`src/dsl.rs`, `src/library.rs`, `src/json.rs`, `src/pipeline.rs`, `src/html_viewer.rs`, `src/dfm.rs`, `src/diff.rs`, `src/export.rs`, `src/mcp.rs`, `src/canvas.rs`, `src/check.rs`, `src/main.rs`)**：
  - 通过 `SimClause` 统一 14 条分析解析分支、纯文本零指针查表压缩 36 款内置封装、消除 55+ 处 `Iterator::collect` 闭包单态化与去内联 `blend_pixel`/`stamp_rhs`/`svg_rect`/`svg_circle`，在新增两项完整功能的同时将 `release-lite` 从 `1,001,776 B (978.3 KB)` 逆向跨页压降 **`-16.1 KB` 回到 `985,280 B (962.2 KB)`**（`__DATA_CONST = 32,256 B` 余 `512 B`）。
- **验证状态**：**130/130** 全部测试通过 + 严格 Clippy + `wasm32-unknown-unknown` 全绿；`release-lite` 体积 **985,280 B (962.2 KB <= 963 KB)**；0 外部依赖，`#![forbid(unsafe_code)]`，0 生产 `.unwrap()/.expect()`。
