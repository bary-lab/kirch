# 竞品深度调研与差异化定位分析（COMPETITOR_ANALYSIS.md）

> 调研日期：2026-12-26  
> 目标产品：**`kirch`** — 纯 Rust 单二进制、零外部依赖的 AI 原生全闭环硬件 EDA 引擎

---

## 一、行业现状与两代 EDA 工具全景剖析

当前电子设计自动化（EDA）生态分化为两大阵营：**传统 GUI 桌面套件（老牌工具）** 与 **代码驱动硬件（Hardware-as-Code 现代竞品）**。然而在 AI Agent 自主硬件研发的闭环场景中，两者都存在根本性的断层。

### 1. 老牌工具（桌面重型套件与分立内核）

| 工具 | 技术栈 | 体积与依赖 | 核心优势 | 在 AI 闭环中的致命痛点 |
| :--- | :--- | :--- | :--- | :--- |
| **KiCad** | C++ / wxWidgets | 安装包 ~1.5 GB，落盘 **6–10 GB**（含符号/封装/3D 库） | 开源免费、工业级 PCB 能力、S-Expression 文本格式、支持最多 32 层 | 体积庞大难以嵌入轻量沙箱；缺少内置全板自动布线器；仿真需外挂 `ngspice`；AI 无法一键完成“写电路 → 仿真波形 → 自动布线 → 0 DRC 检修复” |
| **ngspice** | C / Berkeley SPICE3 | 二进制 ~7.6 MB（外加系统数学库） | 经典工业级混合信号 SPICE 仿真，支持 DC/AC/Transient | 仅是纯仿真引擎，无原理图渲染、无封装库、无 PCB 布局布线、无制造导出；原始网表语法对现代模块化硬件开发不友好 |
| **Altium Designer** | C++ / Windows 专有 | 数 GB，仅限 64 位 Windows + 独立 GPU | 商业旗舰、MCAD/ECAD 3D 联动、高速约束与供应链 ActiveBOM | 闭源昂贵、强绑定 Windows GUI、无原生零依赖 CLI 闭环，AI Agent 难以在标准容器/终端中直接驱动 |
| **LTspice** | C++ / Analog Devices 专有 | 数百 MB（桌面 GUI） | 极快的开关电源与模拟瞬态收敛、海量原厂模型 | 纯仿真器，不处理封装、PCB 布局、布线或 Gerber；封闭 GUI 架构，自动化批处理和视觉提取繁琐 |
| **FreeRouting** | Java (JVM) | JAR + 整套 JRE/JDK（**150–300 MB+**） | 经典 Specctra DSN/SES 外部自动布线器，弥补 KiCad 缺失 | 必须引入笨重的 JVM；需通过 DSN/SES 中间格式手工/脚本倒手；独立于原理图与 ERC/SPICE，无法感知电气仿真结果 |

### 2. 现代竞品（Hardware-as-Code / AI 时代新兴工具）

| 工具 | 技术栈与语言 | 运行环境与依赖体积 | 核心优势 | 核心短板与结构性缺口 |
| :--- | :--- | :--- | :--- | :--- |
| **atopile** | Python + 自定义 `.ato` DSL | PyPI 源码包 ~95 MB，完整 Python 虚拟环境 **150–300 MB+**（ANTLR4, Pydantic 等） | 强类型参数与约束断言、模块化复用理念优秀、面向专业硬件工程师 | 底层强依赖 KiCad 生态与外部布局/布线流程；缺乏自带零依赖的纯原生 SPICE 仿真器与自包含阻焊/波形渲染闭环 |
| **tscircuit** | TypeScript / React (JSX/TSX) | Node.js 运行时 + `node_modules` **80–200 MB+** | Web-first 即时预览、对熟悉 React 的全栈开发者和 LLM 友好、已探索 WASM ngspice 与 JS 布线器 | 重度绑定 JS/TS/Node 生态与 WASM 胶水层；非传统硬件工程师常用工具链；依赖树深、冷启动与容器部署体积远高于原生单二进制 |
| **SKiDL** | 纯 Python 库 | Python 解释器 + KiCad 符号库 | 成熟稳定、可用 Python 循环批量生成复杂重复网表 | **只管原理图网表生成**，不管 SPICE 仿真、不管 PCB 布局布线、不管 Gerber 输出，后续必须回到 KiCad 手工操作 |
| **pcbcraft** | Python / JS 脚本框架 | 脚本运行时 | 擅长用数学公式程序化生成规则几何图形（如环形 LED、天线） | 仅覆盖局部版图几何生成，不是端到端 EDA 解决方案 |

---

## 二、核心洞察：现有工具的三大“断层”

1. **工具链拼装地狱（Toolchain Fragmentation）**：
   想让 AI Agent 自动设计一块能实际打板点亮的电路板，目前往往要拼接：`Python/Node DSL` → `KiCad CLI (6GB)` → `ngspice (C)` → `FreeRouting (JVM)` → `Python matplotlib 画图` → `自定义脚本查 DRC`。部署沉重、版本脆弱、报错跨层难以回传。
2. **“能画板”与“能通电”割裂**：
   绝大多数代码 EDA 要么只输出网表/PCB 却不做物理级电路仿真（画出来的电路实际无法工作或烧毁元件），要么只跑 SPICE 却落不到带真实封装、铺铜和 Gerber 的可制造 PCB。
3. **缺少 AI 视觉与规则双闭环（Closed-Loop Verification）**：
   AI Agent 极度依赖 **紧凑低 Token DSL + 结构化物理断言 + 一键自检自修复（ERC/DRC/功耗温升）+ 高清可读渲染图（原理图/示波器波形/PCB 绿油图）**，才能在极少交互轮次内独立交付“能通电、波形对、0 DRC、能直接发板厂”的硬件。

---

## 三、`kirch` 的杀手级差异化定位

> **一句话定位**：`kirch` 是一个 `< 3.0 MB`（目标 `< 1.5 MB`）的**纯 Rust 零外部依赖单二进制**全闭环硬件 EDA 引擎，将「声明式电路编译 → 真 MNA SPICE 仿真 → 多层自动布局布线铺铜 → ERC/DRC 体检自修复 → 高清图纸/波形/阻焊渲染 → 工业级 Gerber/Excellon/KiCad 导出 → Slim 5 工具 MCP」全部熔铸于一个可执行文件中。

| 维度 | 传统拼接方案 (KiCad + ngspice + FreeRouting) | 现代代码竞品 (atopile / tscircuit / SKiDL) | **`kirch` (纯 Rust 单二进制)** |
| :--- | :--- | :--- | :--- |
| **交付形态** | 多个独立软件 + GUI + JVM + C++ 库 | Python/Node 运行时 + 大量第三方包 + 外挂工具 | **单一原生二进制（严格 ≤ 3.0 MB，零外部依赖）** |
| **启动与执行速度** | 秒级冷启动 + 多进程 IPC 文件倒手 | 解释器启动 + 胶水层转换开销 | **毫秒级原生启动与全流程内存内闭环** |
| **真物理 SPICE 仿真** | 需独立配置 ngspice 模型与网表 | 缺失或需胶水 WASM/外部调用 | **内置纯 Rust MNA 求解器（DC/AC Bode/Transient 非线性全支持）** |
| **自动布局与多层布线** | 依赖外部 Java FreeRouting | 部分支持或移交 KiCad 手工布局 | **内置模拟退火布局 + 8 方向 45° A* PathFinder 拆线重布 + GND 铺铜 + 丝印避让** |
| **视觉反馈能力** | 截图困难、风格割裂 | 需浏览器/无头 Chromium | **纯 Rust 零依赖高清光栅化：工程原理图 + 荧光示波器/Bode 图 + 绿油/黑油沉金 PCB 渲染图** |
| **AI 原生接口** | 无原生紧凑协议 | 代码较冗长（JSX/Python 模板噪声多） | **`< 1,000` token 紧凑 `.kirch` DSL + `eval --autofix` 闭环 + Slim 5 工具 MCP** |
| **工业制造兼容性** | 原生强 | 需二次转换 | **直出 RS-274X Gerber + Excellon `.drl` + JLCPCB BOM/CPL + 原生 `.kicad_sch`/`.kicad_pcb`** |

---

## 四、命名说明：`kirch`

- 取自电路理论奠基人 **Gustav Kirchhoff**（基尔霍夫电流定律 KCL / 电压定律 KVL — 正是改进节点分析法 MNA 的数学基石）。
- 5 个字母简短响亮、CLI 敲击流畅（`kirch build` / `kirch sim` / `kirch route` / `kirch eval` / `kirch export` / `kirch mcp`），经全网检索在 EDA、PCB 与 Rust crate 生态中无命名冲突。
