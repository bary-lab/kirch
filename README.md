# `kirch` — AI-Native Closed-Loop Hardware EDA Engine in Pure Rust

> **One `< 700 KB` zero-dependency pure-Rust binary** taking declarative circuits all the way from **schematic → real MNA SPICE simulation → multi-layer 45° PCB auto-layout & routing → GND copper pour → ERC/DRC autofix → fab-ready Gerber/Excellon/BOM/CPL & native KiCad projects**.

[简体中文文档 (README_CN.md)](README_CN.md) · [Competitor Analysis](COMPETITOR_ANALYSIS.md) · [Benchmark Report](BENCHMARK_REPORT.md) · [Iteration Log](ITERATION_LOG.md)

---

## Why `kirch`?

Existing EDA toolchains force AI agents and engineers into fragmented multi-gigabyte glue stacks (`KiCad 6GB+` + `ngspice C` + `FreeRouting JVM` + `Python/Node scripts`). **`kirch`** fuses the entire electrical and physical verification loop into **one self-contained 654 KB Rust binary** with **zero external crates and zero runtime dependencies**:

| Capability | Legacy Stack (`KiCad + ngspice + FreeRouting`) | Modern Code-EDA (`atopile / tscircuit / SKiDL`) | **`kirch` (v2.0.0)** |
| :--- | :--- | :--- | :--- |
| **Binary / Footprint** | 6–10 GB + C++ + JVM | 150–300 MB Python/Node runtime | **654 KB (`release-lite`), 0 dependencies** |
| **Circuit DSL** | GUI / verbose netlists | Python / TSX boilerplate | **Compact `.kirch` DSL (`< 650` tokens per full board)** |
| **Real SPICE Engine** | External `ngspice` | External or WASM glue | **Native pure-Rust MNA (DC OP/Sweep, AC Bode, adaptive Transient)** |
| **PCB Layout & Routing** | External Java FreeRouting | External handoff or partial | **Simulated Annealing + 2L/4L 45° A* Rip-up & Reroute + Chamfer + GND Pour** |
| **Visual Inspection** | GUI screenshots | Browser / headless Chrome | **Zero-dep SDF anti-aliased PNG/SVG: Schematic, Scope, Bode, ENIG PCB** |
| **AI Closed Loop** | Manual | Partial | **`eval --autofix` (ERC/DRC/Thermal) + Slim 5-tool MCP stdio server** |
| **Manufacturing Output** | KiCad / Gerber | Via KiCad or custom | **RS-274X Gerber + Excellon `.drl` + JLCPCB BOM/CPL + `.kicad_sch`/`.kicad_pcb`** |

---

## Architecture Overview

```text
  .kirch DSL (< 1,000 tokens)
         │
         ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │ 1. Strongly-Typed Compiler & 40-Part IPC-7351 Footprint Library     │
  │    -> Tiered 12px-grid Schematic Auto-Layout + SVG / PNG Renderer   │
  ├─────────────────────────────────────────────────────────────────────┤
  │ 2. Pure-Rust MNA SPICE Physics Engine (Zero Approximation Fakes)    │
  │    • DC OP & Sweep: NR + pnjlim (NONCON) + Gmin / Source stepping   │
  │      Models: Shockley Diode/LED/Zener, Ebers-Moll BJT, Level-1 MOS, │
  │              Single-Pole Rail-Clamped OpAmp, Dropout LDO, NE555     │
  │    • AC Small-Signal: Complex LU + phase unwrapping + -3dB fc       │
  │    • Transient: Adaptive Backward-Euler / Trapezoidal + Scope PNG   │
  ├─────────────────────────────────────────────────────────────────────┤
  │ 3. Multi-Layer PCB Engine (2-Layer & 4-Layer)                       │
  │    • Simulated Annealing low-crossing placement + auto-rotation     │
  │    • 8-dir 45° A* PathFinder Rip-up & Reroute + 90°->45° Chamfer    │
  │    • GND Copper Pour (thermal relief spokes + dead-copper pruning)  │
  │    • Pad-avoiding Silkscreen + Laser-smooth SDF ENIG Mask Renderer  │
  ├─────────────────────────────────────────────────────────────────────┤
  │ 4. Hardware Audit & Industrial Export + Slim 5-Tool MCP Server      │
  │    • ERC + Exact Euclidean DRC + SPICE Thermal Audit (`--autofix`)  │
  │    • RS-274X Gerber + Excellon .drl + BOM/CPL CSV + KiCad 7/8/9     │
  └─────────────────────────────────────────────────────────────────────┘
```

---

## Quick Start

### Build Ultra-Compact Single Binary (`654 KB`)

```bash
cargo build --profile release-lite
ls -lh target/release-lite/kirch
```

### Run End-to-End Closed-Loop Build

```bash
# 1. USB-C 5V -> 3.3V Low-Noise LDO Power Supply (Green ENIG, 2-Layer)
./target/release-lite/kirch build examples/01_usbc_ldo.kirch -o out/01_usbc_ldo --autofix

# 2. 2nd-Order Sallen-Key 1kHz Butterworth Audio Filter (Black ENIG, 2-Layer)
./target/release-lite/kirch build examples/02_sallen_key_lpf.kirch -o out/02_sallen_key_lpf --autofix

# 3. RP2040 Minimum System + BME280 I2C Sensor + LED DevBoard (Green ENIG, 2-Layer)
./target/release-lite/kirch build examples/03_rp2040_i2c_devboard.kirch -o out/03_rp2040_i2c_devboard --autofix

# 4. ESP32-C3 IoT Sensor Node (Blue ENIG, 4-Layer Stackup)
./target/release-lite/kirch build examples/04_esp32_4layer_iot.kirch -o out/04_esp32_4layer_iot --autofix
```

### Other CLI Commands

```bash
kirch sim    examples/02_sallen_key_lpf.kirch -o out/sim --json
kirch route  examples/01_usbc_ldo.kirch -o out/route
kirch eval   examples/01_usbc_ldo.kirch --autofix --json
kirch export examples/03_rp2040_i2c_devboard.kirch -o out/fab --autofix
kirch bench                               # Full benchmark suite + binary size
kirch parts                               # List all 40 built-in IPC-7351 components
kirch mcp                                 # Start Slim 5-tool MCP JSON-RPC 2.0 server
```

---

## Slim 5-Tool MCP Server (`kirch mcp`)

Connect any AI coding agent to `kirch mcp` over stdio JSON-RPC 2.0 to close the entire hardware verification loop in 5 tools:

1. **`kirch_compile`** — Compile `.kirch` DSL, return BOM/ERC diagnostics, and render schematic SVG & PNG.
2. **`kirch_simulate`** — Run MNA SPICE (DC OP/Sweep, AC Bode, Transient) and render oscilloscope/Bode PNGs.
3. **`kirch_layout_route`** — Auto-place, route 2L/4L 45° traces, pour GND copper, place silkscreen, and render top/bottom ENIG PCB PNGs.
4. **`kirch_eval`** — Audit ERC, exact Euclidean DRC, and SPICE power/temperature rise with `autofix: true`.
5. **`kirch_export`** — Export fab-ready RS-274X Gerbers, Excellon `.drl`, JLCPCB BOM/CPL CSV, and native KiCad files.

---

## Compact `.kirch` DSL Example (`< 370` tokens)

```kirch
board "Sallen-Key 1kHz Audio LPF" {
  size: 54mm x 34mm
  layers: 2
  mask: black
  rules { trace: 0.25mm; power_trace: 0.45mm; clearance: 0.20mm }
}

parts {
  J1: audio_jack   = AUDIO_IN  @ (6.5mm, 17mm, 0deg)
  R1: res_0603     = 10k
  R2: res_0603     = 10k
  C1: cap_0603     = 22.508nF
  C2: cap_0603     = 11.254nF
  U1: opamp_soic8  = OPA134 (gbw=8MHz, aol=100000)
  C3: cap_0603     = 100nF
  C4: cap_0603     = 100nF
  R3: res_0603     = 100
  R4: res_0603     = 10k
  J2: audio_jack   = AUDIO_OUT @ (47.5mm, 17mm, 180deg)
  J3: header_1x3   = PWR_RAIL  @ (27mm, 4.5mm, 90deg)
}

nets {
  VIN  { J1.TIP, R1.1 }
  N1   { R1.2, R2.1, C1.1 }
  N2   { R2.2, C2.1, U1.INP }
  VAMP { U1.OUT, U1.INM, C1.2, R3.1 }
  VOUT { R3.2, R4.1, J2.TIP }
  VCC  { J3.1, U1.VCC, C3.1 } @power(width=0.45mm)
  VEE  { J3.3, U1.VEE, C4.1 } @power(width=0.45mm)
  GND  { J1.SLEEVE, J2.SLEEVE, J3.2, C2.2, C3.2, C4.2, R4.2 } @pour
}

sim {
  supply VCC = dc(12V)
  supply VEE = dc(-12V)
  supply VIN = twotone(amp1=1.0V, f1=400Hz, amp2=0.6V, f2=15kHz)
  op
  ac 10Hz..100kHz pts 240 input(V_VIN) output(VOUT)
  tran 0s..6ms step 10us probe(VIN, VOUT)
  assert ac fc(VOUT) in 990Hz..1010Hz
}
```

---

## Verified Benchmark Highlights (`release`, 1.08 MB / `release-lite`, 654 KB)

| Showcase Board | Stackup | SPICE Sim | Layout + Route | Total Build | Routing | ERC / DRC | Gerber Check |
| :--- | :---: | ---: | ---: | ---: | :---: | :---: | :---: |
| USB-C 5V→3.3V LDO | 2L Green | 0.63 ms | 13.22 ms | 301 ms | 100.0% (4 vias) | 0 / 0 | 6/6 OK |
| Sallen-Key 1kHz LPF | 2L Black | 2.24 ms | 11.52 ms | 310 ms | 100.0% (7 vias) | 0 / 0 | 6/6 OK |
| RP2040 I2C DevBoard | 2L Green | 1.25 ms | 43.61 ms | 336 ms | 100.0% (21 vias) | 0 / 0 | 6/6 OK |
| ESP32-C3 IoT Node | 4L Blue | 0.49 ms | 43.29 ms | 304 ms | 100.0% (19 vias) | 0 / 0 | 8/8 OK |

All 37 unit, analytical SPICE physics, E2E hardware, and subprocess MCP tests pass with `RUSTFLAGS="-D warnings"` and `cargo clippy --all-targets -- -D warnings`.

## License

MIT
