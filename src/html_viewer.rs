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
                ("bot", Json::Bool(pl.bottom)),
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
                ("bot", Json::Bool(p.on_bottom)),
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

    let cutouts_json: Vec<Json> = circuit
        .board
        .cutouts
        .iter()
        .map(|co| {
            Json::obj(vec![
                ("name", Json::str_val(&co.name)),
                ("x0", Json::Number(r3(co.rect.min_x))),
                ("y0", Json::Number(r3(co.rect.min_y))),
                ("w", Json::Number(r3(co.rect.width()))),
                ("h", Json::Number(r3(co.rect.height()))),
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
                ("bot", Json::Bool(s.bottom)),
            ])
        })
        .collect();

    let mhs_json: Vec<Json> = board
        .mounting_holes
        .iter()
        .map(|m| {
            Json::obj(vec![
                ("x", Json::Number(r3(m.x_mm))),
                ("y", Json::Number(r3(m.y_mm))),
                ("d", Json::Number(r3(m.drill_mm))),
                ("p", m.pad_mm.map(|v| Json::Number(r3(v))).unwrap_or(Json::Null)),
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

    let tm = &eval.thermal_map;
    let t_span = (tm.t_max_c - tm.t_amb_c).max(1.0);
    let th_grid: Vec<Json> = tm
        .temp_grid_c
        .iter()
        .map(|&t| Json::Number((((t - tm.t_amb_c) / t_span).clamp(0.0, 1.0) * 255.0).round()))
        .collect();
    let th_json = Json::obj(vec![
        ("c", Json::Number(tm.cols as f64)),
        ("r", Json::Number(tm.rows as f64)),
        ("lo", Json::Number((tm.t_amb_c * 10.0).round() / 10.0)),
        ("hi", Json::Number((tm.t_max_c * 10.0).round() / 10.0)),
        ("hx", Json::Number(r3(tm.hotspot_mm.0))),
        ("hy", Json::Number(r3(tm.hotspot_mm.1))),
        ("g", Json::Array(th_grid)),
    ]);

    let payload = Json::obj(vec![
        ("name", Json::str_val(&circuit.board.name)),
        ("version", Json::str_val(env!("CARGO_PKG_VERSION"))),
        ("w", Json::Number(board.width_mm)),
        ("h", Json::Number(board.height_mm)),
        ("cr", Json::Number(r3(circuit.board.corner_radius_mm))),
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
        ("th", th_json),
        ("ac_plots", Json::Array(ac_plots)),
        ("noise_plots", Json::Array(noise_plots)),
        ("parts", Json::Array(parts_json)),
        ("nets", Json::Array(nets_json)),
        ("pads", Json::Array(pads_json)),
        ("traces", Json::Array(traces_json)),
        ("teardrops", Json::Array(tds_json)),
        ("vias", Json::Array(vias_json)),
        ("keepouts", Json::Array(keepouts_json)),
        ("cutouts", Json::Array(cutouts_json)),
        ("mhs", Json::Array(mhs_json)),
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
        concat!(
            r#"<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>{title} — kirch v{ver}</title><style>"#,
            r#":root{{--b:#0d1117;--p:#161b22;--d:#30363d;--f:#e6edf3;--m:#8b949e;--a:#58a6ff;--o:#3fb950;--e:#f85149;--g:#e4bc44}}"#,
            r#"*{{box-sizing:border-box;margin:0;padding:0}}body{{background:var(--b);color:var(--f);font:13px/1.4 system-ui,sans-serif;height:100vh;display:flex;flex-direction:column;overflow:hidden}}"#,
            r#"header{{display:flex;align-items:center;gap:12px;padding:8px 14px;background:var(--p);border-bottom:1px solid var(--d)}}.br{{background:#1f6feb;color:#fff;font:700 12px sans-serif;padding:3px 8px;border-radius:5px}}"#,
            r#".ts{{display:flex;gap:6px;margin-left:12px}}.t{{background:0;color:var(--m);border:1px solid var(--d);padding:4px 10px;border-radius:6px;cursor:pointer;font-size:12px}}.t.on{{background:#1f6feb22;color:var(--a);border-color:var(--a)}}"#,
            r#".pl{{margin-left:auto;padding:3px 9px;border-radius:99px;font:600 11px sans-serif}}.pl.ok{{background:#23863633;color:var(--o);border:1px solid #238636}}.pl.er{{background:#da363333;color:var(--e);border:1px solid #da3633}}"#,
            r#"main{{flex:1;display:flex;min-height:0}}.st{{flex:1;position:relative;overflow:hidden;background:#0a0e14;display:flex;align-items:center;justify-content:center}}.v{{display:none;width:100%;height:100%;position:relative}}.v.on{{display:flex;flex-direction:column;align-items:center;justify-content:center}}"#,
            r#"#pcb{{width:100%;height:100%;cursor:grab}}#pcb:active{{cursor:grabbing}}.tb{{position:absolute;top:10px;left:10px;display:flex;flex-wrap:wrap;gap:6px;background:#161b22dd;border:1px solid var(--d);padding:6px 9px;border-radius:8px;z-index:2}}"#,
            r#".tb label{{display:flex;align-items:center;gap:4px;font-size:11px;cursor:pointer}}.tb button{{background:#21262d;color:var(--f);border:1px solid var(--d);border-radius:4px;padding:2px 8px;cursor:pointer;font-size:11px}}"#,
            r#"#hud{{position:absolute;bottom:10px;left:10px;background:#161b22dd;border:1px solid var(--d);padding:5px 9px;border-radius:6px;font:11px monospace;color:var(--m)}}"#,
            r#"aside{{width:310px;background:var(--p);border-left:1px solid var(--d);overflow-y:auto;padding:10px;display:flex;flex-direction:column;gap:10px}}h3{{font-size:11px;text-transform:uppercase;color:var(--m);margin-bottom:5px}}"#,
            r#".cd{{background:var(--b);border:1px solid var(--d);border-radius:7px;padding:8px}}#nl{{display:flex;flex-wrap:wrap;gap:4px;max-height:140px;overflow-y:auto}}.nc{{font:11px monospace;padding:2px 6px;border-radius:4px;background:#21262d;border:1px solid var(--d);cursor:pointer;color:var(--f)}}.nc.s{{background:#e4bc4433;border-color:var(--g);color:var(--g)}}"#,
            r#"table{{width:100%;border-collapse:collapse;font-size:11px}}th,td{{text-align:left;padding:3px 4px;border-bottom:1px solid #21262d}}th{{color:var(--m)}}#sw{{width:100%;height:100%;overflow:auto;background:#fff;padding:12px}}#sw svg{{max-width:100%;height:auto}}#mw{{width:100%;height:100%;overflow:auto;padding:14px;display:flex;flex-direction:column;gap:12px;align-items:center}}.pc{{background:#0e1520;border:1px solid var(--d);border-radius:8px;max-width:96%}}</style></head><body>"#,
            r#"<header><span class="br">kirch v{ver}</span><strong>{title}</strong><div class="ts"><button class="t on" onclick="tab('pcb',this)">PCB</button><button class="t" onclick="tab('sch',this)">Schematic</button><button class="t" onclick="tab('sim',this)">SPICE</button></div><span id="hp" class="pl ok"></span></header>"#,
            r#"<main><section class="st"><div id="v-pcb" class="v on"><div class="tb"><label><input type="checkbox" id="lF" checked>F.Cu</label><label><input type="checkbox" id="lB" checked>B.Cu</label><label><input type="checkbox" id="lI" checked>In1/2</label><label><input type="checkbox" id="lP" checked>Pour</label><label><input type="checkbox" id="lT" checked>TD</label><label><input type="checkbox" id="lS" checked>Silk</label><label><input type="checkbox" id="lK" checked>KO</label><label><input type="checkbox" id="lH">Thermal</label><button id="flp" onclick="flip()">Top</button><button onclick="rst()">Reset</button><button onclick="sel(null)">Clear</button></div><canvas id="pcb"></canvas><div id="hud">Scroll:zoom | Drag:pan | Click:net</div></div><div id="v-sch" class="v"><div id="sw">{sch_svg}</div></div><div id="v-sim" class="v"><div id="mw"></div></div></section>"#,
            r#"<aside><div class="cd"><h3>Stackup &amp; SI</h3><div id="si"></div></div><div class="cd"><h3>Nets</h3><div id="nl"></div></div><div class="cd"><h3>BOM ({n_parts})</h3><div style="max-height:190px;overflow:auto"><table id="bt"><thead><tr><th>Ref</th><th>Val</th><th>FP</th></tr></thead><tbody></tbody></table></div></div><div class="cd"><h3>ERC / DRC</h3><div id="db"></div></div></aside></main><script>"#,
            r#"const D={safe_json},G=i=>document.getElementById(i),Q=s=>document.querySelectorAll(s),M={{green:['#0d4224','#176638','#2ea85c'],black:['#14171c','#222830','#404a58'],blue:['#0f2a54','#184480','#3076c6'],red:['#601416','#8a1e22','#c63836'],white:['#e1e4e8','#d0d5db','#b8c0ca']}}[D.mask]||['#0d4224','#176638','#2ea85c'];"#,
            r#"let sn=null,hn=null,zm=1,px=0,py=0,dg=0,lx=0,ly=0,bot=0;"#,
            r#"function flip(){{bot^=1;G('flp').textContent=bot?'Bottom':'Top';drw();}}"#,
            r#"function tab(i,b){{Q('.t,.v').forEach(e=>e.classList.remove('on'));b.classList.add('on');G('v-'+i).classList.add('on');if(i=='pcb')drw();if(i=='sim')sim();}}"#,
            r#"const hp=G('hp');hp.textContent=`${{D.layers}}L|${{D.route_pct}}%|ERC ${{D.erc_errs}}|DRC ${{D.drc_errs}}`;hp.className='pl '+(D.erc_errs||D.drc_errs?'er':'ok');"#,
            r#"const st=D.si.stackup,ef=D.sim.efficiency,sb=(D.si.stubs||[]).filter(s=>s.exceeds_limit);G('si').innerHTML=`<div style="font:11px monospace;line-height:1.5">${{D.w}}×${{D.h}}mm (${{st.thickness_mm}}mm,εr=${{st.substrate_er}},${{st.copper_oz}}oz)<br>Z0:<b>${{st.default_microstrip_z0_ohm}}Ω</b> Zdiff:<b>${{st.default_diff_z_ohm}}Ω</b> w50:${{st.recommended_50ohm_width_mm}}mm${{D.si.diff_pairs.length?'<br>Skew:'+D.si.diff_pairs.map(p=>`${{p.pair}}=${{p.skew_mm}}mm`).join(','):''}}${{sb.length?`<br><span style="color:var(--g)">Stubs:${{sb.length}} (${{sb[0].net}} ${{sb[0].length_mm}}mm/${{sb[0].f_null_ghz}}GHz)</span>`:''}}${{ef?`<br><span style="color:${{ef.meets_spec?'var(--o)':'var(--g)'}}">Eff:<b>${{ef.efficiency_pct}}%</b> (${{(ef.p_out_w*1e3).toFixed(1)}}/${{(ef.p_in_w*1e3).toFixed(1)}}mW)</span>`+(ef.losses&&ef.losses.length?'<br>Loss:'+ef.losses.slice(0,3).map(l=>`${{l.designator}}:${{(l.power_w*1e3).toFixed(1)}}mW`).join(','):''):''}}</div>`;"#,
            r#"D.nets.forEach(n=>{{const b=document.createElement('button');b.className='nc';b.textContent=n.name;b.title=`W=${{n.w}} L=${{n.len}}`;b.onclick=()=>sel(sn===n.id?null:n.id);b.dataset.i=n.id;G('nl').appendChild(b);}});"#,
            r#"const tb=document.querySelector('#bt tbody');D.parts.forEach(p=>{{const r=document.createElement('tr');r.innerHTML=`<td><b>${{p.ref}}</b></td><td>${{p.val}}</td><td style="color:var(--m)">${{p.fp}}</td>`;tb.appendChild(r);}});"#,
            r#"const ad=[...D.erc,...D.drc];G('db').innerHTML=ad.length?ad.map(d=>`<div style="font-size:11px;color:${{d.severity=='error'?'var(--e)':'var(--g)'}}">[${{d.code}}] ${{d.message}}</div>`).join(''):'<span style="color:var(--o)">✓ 0 ERC, 0 DRC</span>';"#,
            r#"function sel(i){{sn=i;Q('.nc').forEach(e=>e.classList.toggle('s',+e.dataset.i===sn));drw();}}"#,
            r#"const cv=G('pcb'),C=cv.getContext('2d'),tf=()=>{{const w=cv.width,h=cv.height,sc=Math.min((w-80)/D.w,(h-100)/D.h)*zm;return{{sc,ox:(w-D.w*sc)/2+px,oy:(h-D.h*sc)/2+py}};}};function rst(){{zm=1;px=py=0;drw();}}"#,
            r#"function rr(x,y,w,h,r){{C.beginPath();C.roundRect?C.roundRect(x,y,w,h,r):C.rect(x,y,w,h);}}"#,
            r#"function drw(){{const r=cv.getBoundingClientRect(),dp=devicePixelRatio;cv.width=Math.max(300,r.width*dp|0);cv.height=Math.max(300,r.height*dp|0);C.setTransform(1,0,0,1,0,0);C.clearRect(0,0,cv.width,cv.height);const{{sc,ox,oy}}=tf(),tx=x=>ox+(bot?D.w-x:x)*sc,ty=y=>oy+y*sc,rx=(x,w)=>bot?tx(x+w):tx(x),a=sn!==null?sn:hn,cr=(D.cr||0)*sc;"#,
            r#"C.fillStyle=M[0];C.strokeStyle='#b4ac78';C.lineWidth=Math.max(1.5,.25*sc);rr(ox,oy,D.w*sc,D.h*sc,cr);C.fill();C.stroke();"#,
            r#"if(G('lP').checked&&D.has_pour){{const e=D.edge_clr;C.fillStyle=M[1];rr(ox+e*sc,oy+e*sc,(D.w-2*e)*sc,(D.h-2*e)*sc,Math.max(0,cr-e*sc));C.fill();}}"#,
            r#"const sF=G('lF').checked,sB=G('lB').checked,sI=G('lI').checked,vis=l=>(l=='F.Cu'&&sF)||(l=='B.Cu'&&sB)||((l=='In1.Cu'||l=='In2.Cu')&&sI),topL=bot?'B.Cu':'F.Cu';"#,
            r#"const dt=(pr,cf)=>{{C.lineCap='round';for(const t of D.traces){{if(!pr(t.layer)||!vis(t.layer))continue;const hi=a!==null&&t.net===a;C.strokeStyle=hi?'#ffe047':cf(t.layer);C.globalAlpha=a!==null&&!hi?.28:1;C.lineWidth=Math.max(1.2,t.w*sc);C.beginPath();C.moveTo(tx(t.x0),ty(t.y0));C.lineTo(tx(t.x1),ty(t.y1));C.stroke();}}C.globalAlpha=1;}};"#,
            r#"dt(l=>l!=topL,l=>(l=='B.Cu'||l=='F.Cu')?'#3b82f6':'#a855f7');if(G('lT').checked&&vis(topL)){{for(const td of D.teardrops){{if(td.layer!=topL)continue;const hi=a!==null&&td.net===a;C.fillStyle=hi?'#ffe047':M[2];C.globalAlpha=a!==null&&!hi?.25:1;C.beginPath();td.pts.forEach((p,i)=>i?C.lineTo(tx(p[0]),ty(p[1])):C.moveTo(tx(p[0]),ty(p[1])));C.closePath();C.fill();}}C.globalAlpha=1;}}dt(l=>l==topL,()=>M[2]);"#,
            r#"for(const v of D.vias){{C.fillStyle=a!==null&&v.net===a?'#ffe047':'#e4bc44';C.beginPath();C.arc(tx(v.x),ty(v.y),v.sz*.5*sc,0,6.283);C.fill();C.fillStyle='#0d1117';C.beginPath();C.arc(tx(v.x),ty(v.y),Math.max(1.2,v.dr*.5*sc),0,6.283);C.fill();}}"#,
            r#"for(const m of D.mhs||[]){{if(m.p){{C.fillStyle='#e4bc44';C.beginPath();C.arc(tx(m.x),ty(m.y),m.p*.5*sc,0,6.283);C.fill();}}C.fillStyle='#0d1117';C.beginPath();C.arc(tx(m.x),ty(m.y),Math.max(1.8,m.d*.5*sc),0,6.283);C.fill();}}"#,
            r#"for(const co of D.cutouts||[]){{C.fillStyle='#0a0e14';C.strokeStyle='#b4ac78';C.lineWidth=Math.max(1.2,.2*sc);C.fillRect(rx(co.x0,co.w),ty(co.y0),co.w*sc,co.h*sc);C.strokeRect(rx(co.x0,co.w),ty(co.y0),co.w*sc,co.h*sc);}}"#,
            r#"for(const p of D.pads){{if(!p.tht&&!!p.bot!=!!bot)continue;const hi=a!==null&&p.net===a;C.fillStyle=hi?'#ffe047':'#e4bc44';C.globalAlpha=a!==null&&!hi?.4:1;if(p.circ){{C.beginPath();C.arc(tx(p.x),ty(p.y),Math.max(p.w,p.h)*.5*sc,0,6.283);C.fill();}}else C.fillRect(tx(p.x)-p.w*.5*sc,ty(p.y)-p.h*.5*sc,p.w*sc,p.h*sc);if(p.drill){{C.fillStyle='#0d1117';C.beginPath();C.arc(tx(p.x),ty(p.y),Math.max(1.4,p.drill*.5*sc),0,6.283);C.fill();}}}}C.globalAlpha=1;"#,
            r#"if(G('lS').checked){{C.strokeStyle='rgba(244,247,250,.8)';C.lineWidth=Math.max(1,.14*sc);for(const p of D.parts)if(!!p.bot==!!bot)C.strokeRect(rx(p.bx0,p.bw),ty(p.by0),p.bw*sc,p.bh*sc);C.fillStyle='#f4f7fa';C.textAlign='center';C.textBaseline='middle';for(const s of D.silk)if(!!s.bot==!!bot){{C.save();C.translate(tx(s.x),ty(s.y));C.rotate(s.rot*Math.PI/180);C.font=`600 ${{Math.max(8,s.h*sc)}}px monospace`;C.fillText(s.t,0,0);C.restore();}}}}"#,
            r#"if(G('lK').checked){{C.save();C.setLineDash([6,4]);C.strokeStyle='#f5b242';C.lineWidth=1.5;for(const k of D.keepouts){{C.fillStyle='rgba(245,178,66,.14)';C.fillRect(rx(k.x0,k.w),ty(k.y0),k.w*sc,k.h*sc);C.strokeRect(rx(k.x0,k.w),ty(k.y0),k.w*sc,k.h*sc);C.fillStyle='#f5b242';C.font='11px monospace';C.textAlign='center';C.fillText('KO:'+k.name,tx(k.x0+k.w/2),ty(k.y0+k.h/2));}}C.restore();}}"#,
            r#"if(G('lH').checked&&D.th&&D.th.g.length){{const th=D.th,cw=D.w/th.c,ch=D.h/th.r,ic=v=>{{const u=v/255;return u<.33?`rgba(${{14+u*290|0}},${{12+u*36|0}},${{48+u*218|0}},.62)`:u<.67?`rgba(${{110+(u-.33)*315|0}},${{24+(u-.33)*127|0}},${{120-(u-.33)*224|0}},.68)`:`rgba(${{214+(u-.67)*115|0}},${{66+(u-.67)*563|0}},${{46+(u-.67)*539|0}},.75)`;}};for(let r=0;r<th.r;r++)for(let c=0;c<th.c;c++){{C.fillStyle=ic(th.g[r*th.c+c]);C.fillRect(rx(c*cw,cw),ty(r*ch),cw*sc+.6,ch*sc+.6);}}const hx=tx(th.hx),hy=ty(th.hy);C.strokeStyle='#fff';C.lineWidth=1.6;C.beginPath();C.moveTo(hx-7,hy);C.lineTo(hx+7,hy);C.moveTo(hx,hy-7);C.lineTo(hx,hy+7);C.stroke();C.fillStyle='#fff';C.font='700 11px monospace';C.textAlign='left';C.fillText(`${{th.hi}}C`,hx+8,hy-6);}}}}"#,
            r#"function pk(x,y){{for(const p of D.pads)if(p.net!==null&&Math.abs(x-p.x)<=p.w*.6&&Math.abs(y-p.y)<=p.h*.6)return p.net;for(const t of D.traces){{const dx=t.x1-t.x0,dy=t.y1-t.y0,l=dx*dx+dy*dy||1e-9,u=Math.max(0,Math.min(1,((x-t.x0)*dx+(y-t.y0)*dy)/l));if(Math.hypot(x-(t.x0+u*dx),y-(t.y0+u*dy))<=Math.max(.35,t.w))return t.net;}}return null;}}"#,
            r#"cv.onwheel=e=>{{e.preventDefault();zm=Math.max(.4,Math.min(12,zm*(e.deltaY<0?1.15:.87)));drw();}};cv.onmousedown=e=>{{dg=1;lx=e.clientX;ly=e.clientY;}};onmouseup=()=>dg=0;"#,
            r#"cv.onmousemove=e=>{{const r=cv.getBoundingClientRect(),dp=devicePixelRatio;if(dg){{px+=(e.clientX-lx)*dp;py+=(e.clientY-ly)*dp;lx=e.clientX;ly=e.clientY;drw();return;}}const{{sc,ox,oy}}=tf(),rx=((e.clientX-r.left)*dp-ox)/sc,x=bot?D.w-rx:rx,y=((e.clientY-r.top)*dp-oy)/sc,h=pk(x,y);if(h!==hn){{hn=h;drw();}}G('hud').textContent=`${{bot?'BOT':'TOP'}} X=${{x.toFixed(2)}} Y=${{y.toFixed(2)}} ${{zm.toFixed(1)}}x${{h!==null&&D.nets[h]?'|'+D.nets[h].name:''}}`;}};"#,
            r#"cv.onclick=e=>{{const r=cv.getBoundingClientRect(),dp=devicePixelRatio,{{sc,ox,oy}}=tf(),rx=((e.clientX-r.left)*dp-ox)/sc,h=pk(bot?D.w-rx:rx,((e.clientY-r.top)*dp-oy)/sc);if(h!==null)sel(sn===h?null:h);}};Q('.tb input').forEach(i=>i.onchange=drw);onresize=drw;drw();"#,
            r#"function sim(){{const w=G('mw');w.innerHTML='';if(!D.ac_plots.length&&!D.noise_plots.length){{w.innerHTML=`<div class="cd" style="max-width:680px;width:100%"><h3>SPICE</h3><pre style="font:11px monospace;overflow:auto">${{JSON.stringify(D.sim,null,2)}}</pre></div>`;return;}}D.ac_plots.forEach(a=>ds(w,`AC V(${{a.net}}) fc=${{a.fc?a.fc.toFixed(1)+'Hz':'N/A'}}`,a.f,a.db,'#38bdf8','dB',1,0));D.noise_plots.forEach(n=>ds(w,`Noise V(${{n.net}}) ${{n.rms_uv}}uVrms SNR=${{n.snr_db}}dB`,n.f,n.nv,'#c084fc','nV/rtHz',1,1));}}"#,
            r#"function ds(pr,ti,xs,ys,co,un,lx,ly){{const c=document.createElement('canvas');c.width=920;c.height=320;c.className='pc';pr.appendChild(c);const g=c.getContext('2d'),pw=826,ph=248;g.fillStyle='#e6edf3';g.font='600 13px sans-serif';g.fillText(ti,70,22);const fx=v=>lx?Math.log10(Math.max(1e-3,v)):v,fy=v=>ly?Math.log10(Math.max(1e-6,v)):v,x0=fx(xs[0]),x1=fx(xs[xs.length-1]);let y0=1e9,y1=-1e9;ys.forEach(v=>{{const u=fy(v);if(isFinite(u)){{y0=Math.min(y0,u);y1=Math.max(y1,u);}}}});if(y1-y0<1e-3){{y0--;y1++;}}g.strokeStyle='#243040';g.strokeRect(70,36,pw,ph);g.strokeStyle=co;g.lineWidth=2.2;g.beginPath();xs.forEach((x,i)=>{{const sx=70+((fx(x)-x0)/(x1-x0||1))*pw,sy=36+ph-((fy(ys[i])-y0)/(y1-y0||1))*ph;i?g.lineTo(sx,sy):g.moveTo(sx,sy);}});g.stroke();g.fillStyle='#8b949e';g.font='11px monospace';g.fillText(`${{ys[0].toFixed(2)}} ${{un}}`,8,50);g.fillText(`${{xs[0]}}Hz`,70,308);g.fillText(`${{xs[xs.length-1]}}Hz`,pw,308);}}</script></body></html>"#,
        ),
        title = title,
        sch_svg = sch_svg,
        safe_json = safe_json,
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
