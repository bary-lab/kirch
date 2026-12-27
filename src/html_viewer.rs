//! Zero-CDN single-file interactive HTML5 PCB / Schematic / SPICE Waveform viewer (`board_viewer.html`).
//! Supports multi-layer visibility toggles, click/hover net highlighting, smooth zoom/pan,
//! inline schematic SVG, interactive Bode/Noise/Transient canvases, and BOM/SI/DRC inspection.

use std::fs;
use std::path::Path;

use crate::check::EvalReport;
use crate::circuit::Circuit;
use crate::json::Json;
use crate::pcb::PcbBoard;
use crate::pipeline::{diag_to_json, si_to_json, sim_to_json};
use crate::schematic::{SchematicLayout, render_schematic_svg_string};
use crate::spice::SimReport;

/// Build the complete zero-CDN interactive HTML5 viewer document as a UTF-8 string.
pub fn generate_html_viewer(
    circuit: &Circuit,
    sch: &SchematicLayout,
    board: &PcbBoard,
    sim: &SimReport,
    eval: &EvalReport,
) -> String {
    let r3 = |v: f64| (v * 1000.0).round() / 1000.0;

    let parts_json: Vec<Json> = board
        .placements
        .iter()
        .map(|pl| {
            let p = &circuit.parts[pl.part_idx];
            let br = pl.body_rect(circuit);
            Json::obj(vec![
                ("ref", Json::str_val(&p.designator)),
                ("val", Json::str_val(&p.value_str)),
                ("fp", Json::str_val(&p.spec.footprint_name)),
                ("x", Json::Number(r3(pl.x))),
                ("y", Json::Number(r3(pl.y))),
                ("rot", Json::Number(pl.rot_deg)),
                ("bx0", Json::Number(r3(br.min_x))),
                ("by0", Json::Number(r3(br.min_y))),
                ("bw", Json::Number(r3(br.width()))),
                ("bh", Json::Number(r3(br.height()))),
            ])
        })
        .collect();

    let nets_json: Vec<Json> = circuit
        .nets
        .iter()
        .enumerate()
        .map(|(ni, n)| {
            let len: f64 = board
                .traces
                .iter()
                .filter(|t| t.net_idx == ni)
                .map(|t| t.length())
                .sum();
            Json::obj(vec![
                ("id", Json::Number(ni as f64)),
                ("name", Json::str_val(&n.name)),
                ("w", Json::Number(r3(n.trace_width(&circuit.board.rules)))),
                ("len", Json::Number((len * 100.0).round() / 100.0)),
                ("gnd", Json::Bool(n.is_ground)),
            ])
        })
        .collect();

    let pads_json: Vec<Json> = board
        .pads
        .iter()
        .map(|p| {
            Json::obj(vec![
                ("net", p.net_idx.map(|i| Json::Number(i as f64)).unwrap_or(Json::Null)),
                ("part", Json::str_val(&circuit.parts[p.part_idx].designator)),
                ("pin", Json::str_val(&p.pin_name)),
                ("x", Json::Number(r3(p.x))),
                ("y", Json::Number(r3(p.y))),
                ("w", Json::Number(r3(p.w))),
                ("h", Json::Number(r3(p.h))),
                ("tht", Json::Bool(p.is_through_hole())),
                ("drill", p.drill.map(|d| Json::Number(r3(d))).unwrap_or(Json::Null)),
                ("circ", Json::Bool(matches!(p.shape, crate::library::PadShape::Circle))),
            ])
        })
        .collect();

    let traces_json: Vec<Json> = board
        .traces
        .iter()
        .map(|t| {
            Json::obj(vec![
                ("net", Json::Number(t.net_idx as f64)),
                ("layer", Json::str_val(t.layer.kicad_name())),
                ("x0", Json::Number(r3(t.x0))),
                ("y0", Json::Number(r3(t.y0))),
                ("x1", Json::Number(r3(t.x1))),
                ("y1", Json::Number(r3(t.y1))),
                ("w", Json::Number(r3(t.width))),
            ])
        })
        .collect();

    let tds_json: Vec<Json> = board
        .teardrops
        .iter()
        .map(|td| {
            Json::obj(vec![
                ("net", Json::Number(td.net_idx as f64)),
                ("layer", Json::str_val(td.layer.kicad_name())),
                (
                    "pts",
                    Json::Array(
                        td.pts
                            .iter()
                            .map(|&(x, y)| Json::Array(vec![Json::Number(r3(x)), Json::Number(r3(y))]))
                            .collect(),
                    ),
                ),
            ])
        })
        .collect();

    let vias_json: Vec<Json> = board
        .vias
        .iter()
        .map(|v| {
            Json::obj(vec![
                ("net", Json::Number(v.net_idx as f64)),
                ("x", Json::Number(r3(v.x))),
                ("y", Json::Number(r3(v.y))),
                ("sz", Json::Number(r3(v.size))),
                ("dr", Json::Number(r3(v.drill))),
            ])
        })
        .collect();

    let keepouts_json: Vec<Json> = circuit
        .board
        .keepouts
        .iter()
        .map(|ko| {
            Json::obj(vec![
                ("name", Json::str_val(&ko.name)),
                ("x0", Json::Number(r3(ko.rect.min_x))),
                ("y0", Json::Number(r3(ko.rect.min_y))),
                ("w", Json::Number(r3(ko.rect.width()))),
                ("h", Json::Number(r3(ko.rect.height()))),
            ])
        })
        .collect();

    let silk_json: Vec<Json> = board
        .silk_labels
        .iter()
        .map(|s| {
            Json::obj(vec![
                ("t", Json::str_val(&s.text)),
                ("x", Json::Number(r3(s.x))),
                ("y", Json::Number(r3(s.y))),
                ("h", Json::Number(r3(s.height_mm))),
                ("rot", Json::Number(s.rot_deg)),
            ])
        })
        .collect();

    // Compact AC/Noise/Transient series for interactive canvas plots
    let ac_plots: Vec<Json> = sim
        .ac
        .iter()
        .map(|a| {
            Json::obj(vec![
                ("net", Json::str_val(&a.output_net)),
                ("f", Json::Array(a.freqs_hz.iter().map(|&v| Json::Number((v * 10.0).round() / 10.0)).collect())),
                ("db", Json::Array(a.mag_db.iter().map(|&v| Json::Number((v * 100.0).round() / 100.0)).collect())),
                ("ph", Json::Array(a.phase_deg.iter().map(|&v| Json::Number((v * 10.0).round() / 10.0)).collect())),
                ("fc", a.cutoff_3db_hz.map(Json::Number).unwrap_or(Json::Null)),
            ])
        })
        .collect();

    let noise_plots: Vec<Json> = sim
        .noise
        .iter()
        .map(|n| {
            Json::obj(vec![
                ("net", Json::str_val(&n.output_net)),
                ("f", Json::Array(n.freqs_hz.iter().map(|&v| Json::Number((v * 10.0).round() / 10.0)).collect())),
                ("nv", Json::Array(n.spot_nv_rt_hz.iter().map(|&v| Json::Number((v * 1000.0).round() / 1000.0)).collect())),
                ("rms_uv", Json::Number((n.total_rms_uv * 1000.0).round() / 1000.0)),
                ("snr_db", Json::Number((n.snr_db * 100.0).round() / 100.0)),
            ])
        })
        .collect();

    let payload = Json::obj(vec![
        ("name", Json::str_val(&circuit.board.name)),
        ("version", Json::str_val(env!("CARGO_PKG_VERSION"))),
        ("w", Json::Number(board.width_mm)),
        ("h", Json::Number(board.height_mm)),
        ("layers", Json::Number(board.layers as f64)),
        ("mask", Json::str_val(circuit.board.mask.as_str())),
        ("has_pour", Json::Bool(!board.pours.is_empty())),
        ("edge_clr", Json::Number(circuit.board.rules.edge_clearance_mm)),
        ("route_pct", Json::Number((board.routing_completion_pct(circuit) * 100.0).round() / 100.0)),
        ("erc_errs", Json::Number(eval.erc_errors() as f64)),
        ("drc_errs", Json::Number(eval.drc_errors() as f64)),
        ("erc", Json::Array(eval.erc.iter().map(diag_to_json).collect())),
        ("drc", Json::Array(eval.drc.iter().map(diag_to_json).collect())),
        ("si", si_to_json(&eval.si)),
        ("sim", sim_to_json(sim)),
        ("ac_plots", Json::Array(ac_plots)),
        ("noise_plots", Json::Array(noise_plots)),
        ("parts", Json::Array(parts_json)),
        ("nets", Json::Array(nets_json)),
        ("pads", Json::Array(pads_json)),
        ("traces", Json::Array(traces_json)),
        ("teardrops", Json::Array(tds_json)),
        ("vias", Json::Array(vias_json)),
        ("keepouts", Json::Array(keepouts_json)),
        ("silk", Json::Array(silk_json)),
    ]);

    let safe_json = payload.to_compact_string().replace("</", "<\\/");
    let sch_svg = render_schematic_svg_string(circuit, sch);
    let title = circuit
        .board
        .name
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;");

    format!(
        r#"<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>{title} — kirch v{ver} Interactive Inspector</title>
<style>
:root{{--bg:#0d1117;--panel:#161b22;--bd:#30363d;--fg:#e6edf3;--mut:#8b949e;--acc:#58a6ff;--ok:#3fb950;--err:#f85149;--gold:#e4bc44}}
*{{box-sizing:border-box;margin:0;padding:0}}
body{{background:var(--bg);color:var(--fg);font:13px/1.45 -apple-system,BlinkMacSystemFont,Segoe UI,Roboto,sans-serif;height:100vh;display:flex;flex-direction:column;overflow:hidden}}
header{{display:flex;align-items:center;gap:12px;padding:8px 16px;background:var(--panel);border-bottom:1px solid var(--bd)}}
.brand{{background:#1f6feb;color:#fff;font-weight:700;padding:3px 8px;border-radius:5px;font-size:12px}}
.tabs{{display:flex;gap:6px;margin-left:14px}}
.tab{{background:transparent;color:var(--mut);border:1px solid var(--bd);padding:4px 11px;border-radius:6px;cursor:pointer;font-size:12px}}
.tab.active{{background:#1f6feb22;color:var(--acc);border-color:var(--acc)}}
.pill{{margin-left:auto;padding:3px 9px;border-radius:99px;font-size:11px;font-weight:600}}
.pill.ok{{background:#23863633;color:var(--ok);border:1px solid #238636}}
.pill.err{{background:#da363333;color:var(--err);border:1px solid #da3633}}
main{{flex:1;display:flex;min-height:0}}
.stage{{flex:1;position:relative;overflow:hidden;background:#0a0e14;display:flex;align-items:center;justify-content:center}}
.view{{display:none;width:100%;height:100%;position:relative}}
.view.active{{display:flex;flex-direction:column;align-items:center;justify-content:center}}
canvas#pcb{{width:100%;height:100%;cursor:grab}}
canvas#pcb:active{{cursor:grabbing}}
.toolbar{{position:absolute;top:10px;left:10px;display:flex;flex-wrap:wrap;gap:6px;background:#161b22dd;border:1px solid var(--bd);padding:6px 9px;border-radius:8px;backdrop-filter:blur(4px);z-index:2}}
.toolbar label{{display:flex;align-items:center;gap:4px;font-size:11px;color:var(--fg);cursor:pointer}}
.toolbar button{{background:#21262d;color:var(--fg);border:1px solid var(--bd);border-radius:4px;padding:2px 8px;cursor:pointer;font-size:11px}}
.hud{{position:absolute;bottom:10px;left:10px;background:#161b22dd;border:1px solid var(--bd);padding:5px 10px;border-radius:6px;font:11px monospace;color:var(--mut)}}
aside{{width:320px;background:var(--panel);border-left:1px solid var(--bd);overflow-y:auto;padding:12px;display:flex;flex-direction:column;gap:12px}}
h3{{font-size:11px;text-transform:uppercase;letter-spacing:.06em;color:var(--mut);margin-bottom:6px}}
.card{{background:#0d1117;border:1px solid var(--bd);border-radius:7px;padding:9px}}
.net-list{{display:flex;flex-wrap:wrap;gap:4px;max-height:140px;overflow-y:auto}}
.net-chip{{font:11px monospace;padding:2px 7px;border-radius:4px;background:#21262d;border:1px solid var(--bd);cursor:pointer;color:var(--fg)}}
.net-chip.sel{{background:#e4bc4433;border-color:var(--gold);color:var(--gold)}}
table{{width:100%;border-collapse:collapse;font-size:11px}}
th,td{{text-align:left;padding:3px 4px;border-bottom:1px solid #21262d}}
th{{color:var(--mut)}}
#schWrap{{width:100%;height:100%;overflow:auto;background:#fff;padding:12px}}
#schWrap svg{{max-width:100%;height:auto}}
#simWrap{{width:100%;height:100%;overflow:auto;padding:16px;display:flex;flex-direction:column;gap:14px;align-items:center}}
.plotCanvas{{background:#0e1520;border:1px solid var(--bd);border-radius:8px;max-width:96%}}
</style>
</head>
<body>
<header>
  <span class="brand">kirch v{ver}</span>
  <strong>{title}</strong>
  <div class="tabs">
    <button class="tab active" onclick="showTab('pcb',this)">PCB Layout</button>
    <button class="tab" onclick="showTab('sch',this)">Schematic</button>
    <button class="tab" onclick="showTab('sim',this)">SPICE / Bode / Noise</button>
  </div>
  <span id="healthPill" class="pill ok"></span>
</header>
<main>
  <section class="stage">
    <div id="view-pcb" class="view active">
      <div class="toolbar">
        <label><input type="checkbox" id="lyFCu" checked>F.Cu</label>
        <label><input type="checkbox" id="lyBCu" checked>B.Cu</label>
        <label><input type="checkbox" id="lyInner" checked>In1/In2</label>
        <label><input type="checkbox" id="lyPour" checked>GND Pour</label>
        <label><input type="checkbox" id="lyTd" checked>Teardrops</label>
        <label><input type="checkbox" id="lySilk" checked>Silk</label>
        <label><input type="checkbox" id="lyKo" checked>Keepouts</label>
        <button onclick="resetView()">Reset View</button>
        <button onclick="selectNet(null)">Clear Net</button>
      </div>
      <canvas id="pcb"></canvas>
      <div class="hud" id="hud">Scroll: zoom | Drag: pan | Click trace/pad: highlight net</div>
    </div>
    <div id="view-sch" class="view"><div id="schWrap">{sch_svg}</div></div>
    <div id="view-sim" class="view"><div id="simWrap"></div></div>
  </section>
  <aside>
    <div class="card"><h3>Stackup &amp; Signal Integrity</h3><div id="siBox"></div></div>
    <div class="card"><h3>Nets (Click to Highlight)</h3><div class="net-list" id="netList"></div></div>
    <div class="card"><h3>BOM ({n_parts} Parts)</h3><div style="max-height:190px;overflow:auto"><table id="bomTbl"><thead><tr><th>Ref</th><th>Value</th><th>Footprint</th></tr></thead><tbody></tbody></table></div></div>
    <div class="card"><h3>ERC / DRC Health</h3><div id="drcBox"></div></div>
  </aside>
</main>
<script>
const D = {safe_json};
const MASK = {{green:['#0d4224','#176638','#2ea85c'],black:['#14171c','#222830','#404a58'],blue:['#0f2a54','#184480','#3076c6'],red:['#601416','#8a1e22','#c63836'],white:['#e1e4e8','#d0d5db','#b8c0ca']}}[D.mask]||['#0d4224','#176638','#2ea85c'];
let selNet = null, hoverNet = null, zoom = 1, panX = 0, panY = 0, drag = false, lx = 0, ly = 0;

function showTab(id, btn){{
  document.querySelectorAll('.tab').forEach(b=>b.classList.remove('active'));
  document.querySelectorAll('.view').forEach(v=>v.classList.remove('active'));
  btn.classList.add('active');
  document.getElementById('view-'+id).classList.add('active');
  if(id==='pcb') drawPcb();
  if(id==='sim') renderSimPlots();
}}

const pill = document.getElementById('healthPill');
pill.textContent = `${{D.layers}}L | ${{D.route_pct}}% Routed | ERC ${{D.erc_errs}} | DRC ${{D.drc_errs}}`;
pill.className = 'pill ' + ((D.erc_errs===0 && D.drc_errs===0)?'ok':'err');

const st = D.si.stackup;
document.getElementById('siBox').innerHTML =
  `<div style="font:11px monospace;line-height:1.6">Size: ${{D.w}}×${{D.h}}mm (${{st.thickness_mm}}mm, εr=${{st.substrate_er}}, ${{st.copper_oz}}oz)<br>`+
  `Z0(ms): <b>${{st.default_microstrip_z0_ohm}}Ω</b> | Zdiff: <b>${{st.default_diff_z_ohm}}Ω</b><br>`+
  `w(50Ω): ${{st.recommended_50ohm_width_mm}}mm` +
  (D.si.diff_pairs.length? `<br>Diff Skew: ` + D.si.diff_pairs.map(p=>`${{p.pair}}=${{p.skew_mm}}mm (${{p.skew_ps}}ps)`).join(', ') : '') +
  `</div>`;

const netList = document.getElementById('netList');
D.nets.forEach(n=>{{
  const b = document.createElement('button');
  b.className = 'net-chip';
  b.textContent = n.name;
  b.title = `Width ${{n.w}}mm | Length ${{n.len}}mm`;
  b.onclick = ()=> selectNet(selNet===n.id? null : n.id);
  b.dataset.id = n.id;
  netList.appendChild(b);
}});

const tbody = document.querySelector('#bomTbl tbody');
D.parts.forEach(p=>{{
  const tr = document.createElement('tr');
  tr.innerHTML = `<td><b>${{p.ref}}</b></td><td>${{p.val}}</td><td style="color:var(--mut)">${{p.fp}}</td>`;
  tbody.appendChild(tr);
}});

const drcBox = document.getElementById('drcBox');
const allDiag = [...D.erc, ...D.drc];
drcBox.innerHTML = allDiag.length===0
  ? `<span style="color:var(--ok)">✓ 0 ERC errors, 0 DRC errors</span>`
  : allDiag.map(d=>`<div style="font-size:11px;color:${{d.severity==='error'?'var(--err)':'var(--gold)'}}">[${{d.code}}] ${{d.message}}</div>`).join('');

function selectNet(id){{
  selNet = id;
  document.querySelectorAll('.net-chip').forEach(el=>el.classList.toggle('sel', Number(el.dataset.id)===selNet));
  drawPcb();
}}

const cv = document.getElementById('pcb'), ctx = cv.getContext('2d');
function getTransform(){{
  const cw = cv.width, ch = cv.height;
  const base = Math.min((cw-80)/D.w, (ch-100)/D.h);
  const sc = base * zoom;
  const ox = (cw - D.w*sc)/2 + panX;
  const oy = (ch - D.h*sc)/2 + panY;
  return {{sc, ox, oy}};
}}
function resetView(){{ zoom=1; panX=0; panY=0; drawPcb(); }}

function drawPcb(){{
  const rect = cv.getBoundingClientRect();
  cv.width = Math.max(300, Math.floor(rect.width * devicePixelRatio));
  cv.height = Math.max(300, Math.floor(rect.height * devicePixelRatio));
  ctx.setTransform(1,0,0,1,0,0);
  ctx.clearRect(0,0,cv.width,cv.height);
  const {{sc, ox, oy}} = getTransform();
  const tx = x => ox + x*sc, ty = y => oy + y*sc;
  const active = selNet !== null ? selNet : hoverNet;

  ctx.fillStyle = MASK[0];
  ctx.strokeStyle = '#b4ac78';
  ctx.lineWidth = Math.max(1.5, 0.25*sc);
  ctx.fillRect(tx(0), ty(0), D.w*sc, D.h*sc);
  ctx.strokeRect(tx(0), ty(0), D.w*sc, D.h*sc);

  if(document.getElementById('lyPour').checked && D.has_pour){{
    const e = D.edge_clr;
    ctx.fillStyle = MASK[1];
    ctx.fillRect(tx(e), ty(e), (D.w-2*e)*sc, (D.h-2*e)*sc);
  }}

  const showF = document.getElementById('lyFCu').checked;
  const showB = document.getElementById('lyBCu').checked;
  const showI = document.getElementById('lyInner').checked;
  const layerVis = l => (l==='F.Cu'&&showF)||(l==='B.Cu'&&showB)||((l==='In1.Cu'||l==='In2.Cu')&&showI);

  const drawTraces = (pred, colFn) => {{
    ctx.lineCap = 'round';
    for(const t of D.traces){{
      if(!pred(t.layer) || !layerVis(t.layer)) continue;
      const hi = active !== null && t.net === active;
      ctx.strokeStyle = hi ? '#ffe047' : colFn(t.layer);
      ctx.globalAlpha = (active !== null && !hi) ? 0.28 : 1.0;
      ctx.lineWidth = Math.max(1.2, t.w * sc);
      ctx.beginPath(); ctx.moveTo(tx(t.x0), ty(t.y0)); ctx.lineTo(tx(t.x1), ty(t.y1)); ctx.stroke();
    }}
    ctx.globalAlpha = 1;
  }};
  drawTraces(l=>l!=='F.Cu', l=>l==='B.Cu'?'#3b82f6':'#a855f7');
  if(document.getElementById('lyTd').checked && showF){{
    for(const td of D.teardrops){{
      if(td.layer!=='F.Cu') continue;
      const hi = active!==null && td.net===active;
      ctx.fillStyle = hi ? '#ffe047' : MASK[2];
      ctx.globalAlpha = (active!==null && !hi)?0.25:1;
      ctx.beginPath();
      td.pts.forEach((p,i)=> i? ctx.lineTo(tx(p[0]),ty(p[1])) : ctx.moveTo(tx(p[0]),ty(p[1])));
      ctx.closePath(); ctx.fill();
    }}
    ctx.globalAlpha = 1;
  }}
  drawTraces(l=>l==='F.Cu', ()=>MASK[2]);

  for(const v of D.vias){{
    const hi = active!==null && v.net===active;
    ctx.fillStyle = hi ? '#ffe047' : '#e4bc44';
    ctx.beginPath(); ctx.arc(tx(v.x), ty(v.y), v.sz*0.5*sc, 0, Math.PI*2); ctx.fill();
    ctx.fillStyle = '#0d1117';
    ctx.beginPath(); ctx.arc(tx(v.x), ty(v.y), Math.max(1.2, v.dr*0.5*sc), 0, Math.PI*2); ctx.fill();
  }}
  for(const p of D.pads){{
    const hi = active!==null && p.net===active;
    ctx.fillStyle = hi ? '#ffe047' : '#e4bc44';
    ctx.globalAlpha = (active!==null && !hi)?0.4:1;
    if(p.circ){{
      ctx.beginPath(); ctx.arc(tx(p.x), ty(p.y), Math.max(p.w,p.h)*0.5*sc, 0, Math.PI*2); ctx.fill();
    }} else {{
      ctx.fillRect(tx(p.x-p.w/2), ty(p.y-p.h/2), p.w*sc, p.h*sc);
    }}
    if(p.drill){{
      ctx.fillStyle = '#0d1117';
      ctx.beginPath(); ctx.arc(tx(p.x), ty(p.y), Math.max(1.4, p.drill*0.5*sc), 0, Math.PI*2); ctx.fill();
    }}
  }}
  ctx.globalAlpha = 1;

  if(document.getElementById('lySilk').checked){{
    ctx.strokeStyle = 'rgba(244,247,250,0.8)';
    ctx.lineWidth = Math.max(1, 0.14*sc);
    for(const p of D.parts) ctx.strokeRect(tx(p.bx0), ty(p.by0), p.bw*sc, p.bh*sc);
    ctx.fillStyle = '#f4f7fa';
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    for(const s of D.silk){{
      ctx.save(); ctx.translate(tx(s.x), ty(s.y)); ctx.rotate(s.rot*Math.PI/180);
      ctx.font = `600 ${{Math.max(8, s.h*sc)}}px monospace`; ctx.fillText(s.t, 0, 0); ctx.restore();
    }}
  }}
  if(document.getElementById('lyKo').checked){{
    ctx.save(); ctx.setLineDash([6,4]); ctx.strokeStyle='#f5b242'; ctx.fillStyle='rgba(245,178,66,0.14)';
    ctx.lineWidth=1.5;
    for(const k of D.keepouts){{
      ctx.fillRect(tx(k.x0),ty(k.y0),k.w*sc,k.h*sc);
      ctx.strokeRect(tx(k.x0),ty(k.y0),k.w*sc,k.h*sc);
      ctx.fillStyle='#f5b242'; ctx.font='11px monospace'; ctx.textAlign='center';
      ctx.fillText('KEEPOUT: '+k.name, tx(k.x0+k.w/2), ty(k.y0+k.h/2));
      ctx.fillStyle='rgba(245,178,66,0.14)';
    }}
    ctx.restore();
  }}
}}

function pickNet(mx, my){{
  for(const p of D.pads){{
    if(p.net!==null && Math.abs(mx-p.x)<=p.w*0.6 && Math.abs(my-p.y)<=p.h*0.6) return p.net;
  }}
  for(const t of D.traces){{
    const dx=t.x1-t.x0, dy=t.y1-t.y0, l2=dx*dx+dy*dy||1e-9;
    const u=Math.max(0,Math.min(1,((mx-t.x0)*dx+(my-t.y0)*dy)/l2));
    const d=Math.hypot(mx-(t.x0+u*dx), my-(t.y0+u*dy));
    if(d<=Math.max(0.35, t.w)) return t.net;
  }}
  return null;
}}

cv.addEventListener('wheel', e=>{{ e.preventDefault(); zoom = Math.max(0.4, Math.min(12, zoom * (e.deltaY<0?1.15:0.87))); drawPcb(); }});
cv.addEventListener('mousedown', e=>{{ drag=true; lx=e.clientX; ly=e.clientY; }});
window.addEventListener('mouseup', ()=>{{ drag=false; }});
cv.addEventListener('mousemove', e=>{{
  const r = cv.getBoundingClientRect();
  if(drag){{ panX += (e.clientX-lx)*devicePixelRatio; panY += (e.clientY-ly)*devicePixelRatio; lx=e.clientX; ly=e.clientY; drawPcb(); return; }}
  const {{sc, ox, oy}} = getTransform();
  const mx = ((e.clientX-r.left)*devicePixelRatio - ox)/sc;
  const my = ((e.clientY-r.top)*devicePixelRatio - oy)/sc;
  const hn = pickNet(mx, my);
  if(hn !== hoverNet){{ hoverNet = hn; drawPcb(); }}
  const nName = hn!==null && D.nets[hn] ? ` | Net: ${{D.nets[hn].name}} (${{D.nets[hn].len}}mm)` : '';
  document.getElementById('hud').textContent = `X=${{mx.toFixed(2)}}mm  Y=${{my.toFixed(2)}}mm  Zoom=${{zoom.toFixed(1)}}x${{nName}}`;
}});
cv.addEventListener('click', e=>{{
  const r = cv.getBoundingClientRect(), {{sc, ox, oy}} = getTransform();
  const mx = ((e.clientX-r.left)*devicePixelRatio - ox)/sc, my = ((e.clientY-r.top)*devicePixelRatio - oy)/sc;
  const hn = pickNet(mx, my);
  if(hn !== null) selectNet(selNet===hn? null : hn);
}});
document.querySelectorAll('.toolbar input').forEach(i=>i.addEventListener('change', drawPcb));
window.addEventListener('resize', drawPcb);
drawPcb();

function renderSimPlots(){{
  const w = document.getElementById('simWrap');
  w.innerHTML = '';
  if(D.ac_plots.length===0 && D.noise_plots.length===0){{
    w.innerHTML = `<div class="card" style="max-width:680px;width:100%"><h3>SPICE Summary</h3><pre style="font:11px monospace;overflow:auto">${{JSON.stringify(D.sim,null,2)}}</pre></div>`;
    return;
  }}
  D.ac_plots.forEach(ac=> drawSeries(w, `AC Bode Magnitude V(${{ac.net}}) [fc=${{ac.fc?ac.fc.toFixed(1)+'Hz':'N/A'}}]`, ac.f, ac.db, '#38bdf8', 'dB', true, false));
  D.noise_plots.forEach(ns=> drawSeries(w, `Noise Spectral Density V(${{ns.net}}) [RMS=${{ns.rms_uv}}uVrms, SNR=${{ns.snr_db}}dB]`, ns.f, ns.nv, '#c084fc', 'nV/rtHz', true, true));
}}
function drawSeries(parent, title, xs, ys, color, unit, logX, logY){{
  const c = document.createElement('canvas'); c.width=920; c.height=320; c.className='plotCanvas'; parent.appendChild(c);
  const g = c.getContext('2d'), pad={{l:70,r:24,t:36,b:36}}, pw=c.width-pad.l-pad.r, ph=c.height-pad.t-pad.b;
  g.fillStyle='#e6edf3'; g.font='600 13px sans-serif'; g.fillText(title, pad.l, 22);
  const fx = v => logX? Math.log10(Math.max(1e-3,v)) : v;
  const fy = v => logY? Math.log10(Math.max(1e-6,v)) : v;
  const x0=fx(xs[0]), x1=fx(xs[xs.length-1]);
  let y0=Infinity, y1=-Infinity; ys.forEach(v=>{{ const u=fy(v); if(isFinite(u)){{y0=Math.min(y0,u);y1=Math.max(y1,u);}} }});
  if(y1-y0<1e-3){{ y0-=1; y1+=1; }}
  g.strokeStyle='#243040'; g.strokeRect(pad.l,pad.t,pw,ph);
  g.strokeStyle=color; g.lineWidth=2.2; g.beginPath();
  xs.forEach((x,i)=>{{
    const sx = pad.l + ((fx(x)-x0)/(x1-x0||1))*pw;
    const sy = pad.t + ph - ((fy(ys[i])-y0)/(y1-y0||1))*ph;
    i? g.lineTo(sx,sy) : g.moveTo(sx,sy);
  }});
  g.stroke();
  g.fillStyle='#8b949e'; g.font='11px monospace';
  g.fillText(`${{ys[0].toFixed(2)}} ${{unit}}`, 8, pad.t+14);
  g.fillText(`${{xs[0]}} Hz`, pad.l, c.height-12);
  g.fillText(`${{xs[xs.length-1]}} Hz`, pad.l+pw-70, c.height-12);
}}
</script>
</body>
</html>
"#,
        ver = env!("CARGO_PKG_VERSION"),
        n_parts = board.placements.len(),
    )
}

/// Write the single-file interactive HTML5 inspector to `path`.
pub fn export_html_viewer(
    circuit: &Circuit,
    sch: &SchematicLayout,
    board: &PcbBoard,
    sim: &SimReport,
    eval: &EvalReport,
    path: &Path,
) -> Result<(), String> {
    let html = generate_html_viewer(circuit, sch, board, sim, eval);
    fs::write(path, html).map_err(|e| format!("write {}: {e}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::check::evaluate_hardware;
    use crate::dsl::parse_kirch;
    use crate::pcb::auto_place_pcb;
    use crate::pcb_render::{generate_copper_pours, place_silkscreen_labels};
    use crate::router::route_pcb;
    use crate::schematic::layout_schematic;
    use crate::spice::run_all_simulations;

    #[test]
    fn test_html_viewer_single_file_zero_cdn() {
        let dsl = r#"
            board "HTML Test" {
                size: 40mm x 26mm
                keepout "NO_CU" rect(28mm, 2mm, 36mm, 8mm)
            }
            parts {
                R1: res_0603 = 1k
                C1: cap_0603 = 100nF
            }
            nets {
                VIN  { R1.1 }
                VOUT { R1.2, C1.1 }
                GND  { C1.2 } @pour
            }
            sim {
                supply VIN = ac(1V)
                ac 10Hz..100kHz pts 40 input(V_VIN) output(VOUT)
                noise 10Hz..100kHz pts 40 output(VOUT)
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let sch = layout_schematic(&c);
        let sim = run_all_simulations(&c).unwrap();
        let mut board = auto_place_pcb(&c, 0);
        route_pcb(&c, &mut board, 4);
        generate_copper_pours(&c, &mut board);
        place_silkscreen_labels(&c, &mut board);
        let eval = evaluate_hardware(&c, &mut board, true);
        let html = generate_html_viewer(&c, &sch, &board, &sim, &eval);
        assert!(html.starts_with("<!DOCTYPE html>"));
        assert!(
            !html.contains("<script src") && !html.contains("<link ") && !html.contains("https://"),
            "HTML viewer must be 100% zero-CDN"
        );
        assert!(html.contains("NO_CU"));
        assert!(html.contains("<svg"));
        assert!(html.contains("noise_plots"));
    }
}
