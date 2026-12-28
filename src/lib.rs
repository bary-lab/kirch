#![forbid(unsafe_code)]
//! `kirch` — AI-Native Closed-Loop Hardware EDA Engine in Pure Rust.

pub mod canvas;
pub mod check;
pub mod circuit;
pub mod dfm;
pub mod diff;
pub mod dsl;
pub mod export;
pub mod export_3d;
pub mod html_viewer;
pub mod json;
pub mod kicad_mod;
pub mod kicad_sch;
pub mod library;
pub mod math;
pub mod mcp;
pub mod panel;
pub mod pcb;
pub mod pcb_render;
pub mod pipeline;
pub mod plot;
pub mod png;
pub mod router;
pub mod schematic;
pub mod si;
pub mod spice;
pub mod spice_ac;
pub mod spice_tran;
pub mod wasm_api;
pub mod zip;
