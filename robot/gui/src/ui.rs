//! 画面
use crate::{arm::*, cam::{self, Cam}, config::{self, CamCfg, KINDS}, view::View};
use eframe::egui::{self, Color32, RichText, Vec2};
use egui_plot::{HLine, Legend, Line, Plot, PlotPoints};
use serde_json::json;
use std::{path::PathBuf, sync::{atomic::Ordering::Relaxed, Arc, Mutex}, time::Instant};
#[derive(PartialEq, Clone, Copy)]
enum Tab { Arm, Motor, Cam, Model, Three, Calib, Update, Link }
const TABS: [(Tab, &str); 8] = [(Tab::Arm, "操作"), (Tab::Motor, "モータ"), (Tab::Cam, "カメラ"), (Tab::Model, "モデル"), (Tab::Three, "3D"), (Tab::Calib, "較正"), (Tab::Update, "更新"), (Tab::Link, "接続")];
const RED: Color32 = Color32::from_rgb(198, 40, 40); const GREEN: Color32 = Color32::from_rgb(46, 125, 50); const AMBER: Color32 = Color32::from_rgb(178, 106, 0);
pub struct App {
    tab: Tab, arm: Arm, cams: Vec<Cam>, tex: Vec<Option<egui::TextureHandle>>, big: Option<usize>, edit: Vec<CamCfg>, webcams: Vec<String>, cfg_err: String,
    rec: Arc<Mutex<Option<PathBuf>>>, joint: usize, paused: Option<Vec<Sample>>, file: Option<(String, Vec<Sample>)>, loading: Arc<Mutex<Option<Result<(String, Vec<Sample>), String>>>>,
    ask_off: bool, model: String, mode: &'static str, piece: &'static str, src: i32, dst: i32, note: String, shots: Option<(PathBuf, Instant, usize, bool)>, det_t: Instant,
    port: String, ask: Option<(&'static str, &'static str, &'static str)>, zero: Option<(Vec<i32>, Vec<f32>)>,
    calib: crate::calib::CalibUi, upd: crate::update::UpdateUi,
    cmp: Option<Cmp>, cmp_wait: Option<String>, fig: Option<(PathBuf, Instant, bool)>, view: View, at: f32, play: bool, sref: Option<(String, Option<SimRef>)>, speed: f32,
}
fn fonts(ctx: &egui::Context) {
    let mut f = egui::FontDefinitions::default();
    let home = std::env::var("HOME").unwrap_or_default();
    for p in ["C:/Windows/Fonts/YuGothM.ttc".to_string(), "C:/Windows/Fonts/meiryo.ttc".into(), "C:/Windows/Fonts/msgothic.ttc".into(), format!("{home}/.fonts/NotoSansJP-Regular.ttf")] {
        if let Ok(b) = std::fs::read(&p) { f.font_data.insert("jp".into(), egui::FontData::from_owned(b).tweak(egui::FontTweak { y_offset_factor: if p.contains("YuGoth") { 0.18 } else { 0.0 }, ..Default::default() })); for k in [egui::FontFamily::Proportional, egui::FontFamily::Monospace] { let v = f.families.entry(k).or_default(); v.insert(0, "jp".into()); } break; }
    }
    ctx.set_fonts(f); let mut v = egui::Visuals::light(); for w in [&mut v.widgets.inactive, &mut v.widgets.noninteractive] { w.fg_stroke.color = Color32::from_gray(40); } v.widgets.inactive.bg_stroke = egui::Stroke::new(1.0_f32, Color32::from_gray(150)); v.widgets.inactive.weak_bg_fill = Color32::from_gray(225); ctx.set_visuals(v);
    let mut s = (*ctx.style()).clone(); for (k, v) in [(egui::TextStyle::Body, 15.0), (egui::TextStyle::Button, 15.0), (egui::TextStyle::Heading, 18.0), (egui::TextStyle::Small, 12.0), (egui::TextStyle::Monospace, 14.0)] { s.text_styles.insert(k, egui::FontId::proportional(v)); }
    s.spacing.item_spacing = Vec2::new(8.0, 6.0); s.spacing.button_padding = Vec2::new(10.0, 6.0); ctx.set_style(s);
}
impl App {
    pub fn new(cc: &eframe::CreationContext) -> Self {
        fonts(&cc.egui_ctx); let (c, cfg_err) = config::cameras(); let rec: Arc<Mutex<Option<PathBuf>>> = Default::default();
        let a: Vec<String> = std::env::args().collect(); let shots = a.iter().position(|x| x == "--shots").and_then(|i| a.get(i + 1)).map(|d| (PathBuf::from(d), Instant::now(), 0, false));
        let cmp: Option<Cmp> = a.iter().position(|x| x == "--cmp").and_then(|i| a.get(i + 1)).and_then(|f| std::fs::read_to_string(f).ok()).and_then(|x| serde_json::from_str(&x).ok());      // 試験用: 比べた結果を開いた状態で始める
        let at = if cmp.is_some() { 9.0 } else { 0.0 };
        // 図を作る用: --rec <記録のフォルダ> [--ep <何番目の手か>] で記録を開き、--joint <0〜5> で関節を選び、--fig <png> で 1 枚撮って閉じる
        let arg = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned();
        let file = arg("--rec").and_then(|d| { let d = PathBuf::from(d); let n = d.file_name().unwrap_or_default().to_string_lossy().to_string(); let mut v = load_csv(&d.join("motor.csv")).ok()?;
            if let Some(k) = arg("--ep").and_then(|k| k.parse::<usize>().ok()) { let x = std::fs::read_to_string(d.join("episodes.csv")).ok()?; let c: Vec<f64> = x.lines().nth(k)?.split(',').take(2).filter_map(|y| y.parse().ok()).collect(); if c.len() < 2 { return None } v.retain(|s| s.t >= c[0] && s.t <= c[1]); return Some((format!("{n} の {k} 番目"), v)); }
            Some((n, v)) });
        let joint = arg("--joint").and_then(|j| j.parse::<usize>().ok()).filter(|j| *j < 6).unwrap_or(0); let fig = arg("--fig").map(|f| (PathBuf::from(f), Instant::now(), false));
        let tab = if file.is_some() || cmp.is_some() { Tab::Motor } else { Tab::Arm };
        App { tab, arm: Arm::new(), cams: c.iter().map(|x| Cam::start(x.clone(), rec.clone(), cc.egui_ctx.clone())).collect(), tex: c.iter().map(|_| None).collect(), big: None, edit: c, webcams: vec![], cfg_err, rec, joint, paused: None, file, loading: Default::default(),
            ask_off: false, model: "g3g".into(), mode: "dry", piece: "ring_s", src: -60, dst: 60, note: String::new(), shots, det_t: Instant::now(), port: String::new(), ask: None, zero: None, calib: Default::default(), upd: Default::default(), cmp, cmp_wait: None, fig, view: View::new(), at, play: false, sref: None, speed: 0.25 }
    }
    fn stop(&mut self) { self.arm.stop(); }
    fn textures(&mut self, ctx: &egui::Context) {
        for (c, t) in self.cams.iter().zip(&mut self.tex) {
            let mut s = c.s.lock().unwrap(); if !s.new { continue; } s.new = false;
            let Some(i) = s.img.as_ref() else { continue }; let n = Instant::now();
            let ci = egui::ColorImage::from_rgba_unmultiplied([i.width() as usize, i.height() as usize], i.as_raw());
            match t { Some(h) => h.set(ci, Default::default()), None => *t = Some(ctx.load_texture(&c.cfg.id, ci, Default::default())) }
            s.tex_ms = n.elapsed().as_secs_f32() * 1e3;
        }
    }
    fn cam_view(&self, ui: &mut egui::Ui, i: usize, size: Vec2) -> bool {
        let c = &self.cams[i]; let age = c.age(); let (st, status, det) = { let s = c.s.lock().unwrap(); (s.st.clone(), s.status.clone(), s.det.clone()) };
        let old = age.map_or(true, |a| a > 0.5);
        ui.vertical(|ui| {
            ui.set_width(size.x);
            ui.horizontal(|ui| { ui.label(RichText::new(format!("カメラ {} {}", i + 1, c.cfg.name)).strong()); ui.label(format!("{:.0} fps", st.fps)); ui.colored_label(if old { RED } else { Color32::DARK_GRAY }, age.map_or("映像なし".into(), |a| format!("{a:.1} 秒前"))); if st.errors > 0 { ui.colored_label(AMBER, format!("エラー {}", st.errors)); } if let Some(m) = &st.m { if m.dropped_frames > 0 { ui.colored_label(AMBER, format!("取りこぼし {}", m.dropped_frames)); } } if st.motion { ui.colored_label(AMBER, "動きあり"); }});
            let (r, resp) = ui.allocate_exact_size(size - Vec2::new(0.0, 26.0), egui::Sense::click()); let p = ui.painter_at(r);
            p.rect_filled(r, 4.0, Color32::from_rgb(45, 50, 56));
            if let Some(t) = &self.tex[i] {
                let z = t.size_vec2(); let k = (r.width() / z.x).min(r.height() / z.y); let d = egui::Rect::from_center_size(r.center(), z * k);
                p.image(t.id(), d, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
                for x in &det { let b = egui::Rect::from_min_size(d.min + Vec2::new(x.bbox[0] * d.width(), x.bbox[1] * d.height()), Vec2::new(x.bbox[2] * d.width(), x.bbox[3] * d.height())); p.rect_stroke(b, 0.0, egui::Stroke::new(2.0, Color32::YELLOW)); p.text(b.left_top(), egui::Align2::LEFT_BOTTOM, format!("{} {} 傾き {}° 確かさ {:.1}", x.color, x.piece, x.tilt_deg.map_or("見えない".into(), |v| format!("{v:.1}")), x.confidence), egui::FontId::proportional(13.0), Color32::YELLOW); }
            }
            if c.cfg.id == "cam2" { self.stand_view(&p, r, self.tex[i].as_ref().map(|t| { let z = t.size_vec2(); let k = (r.width() / z.x).min(r.height() / z.y); egui::Rect::from_center_size(r.center(), z * k) }), &c.cfg); }
            if c.cfg.id == "cam2" { let (on, v, err) = { let s = self.arm.s.lock().unwrap(); (s.ov_on, if s.ov_on { s.ov.clone() } else { None }, s.ov_err.clone()) };      // (T91)距離の重ね描き。オフなら何もしない
                if on { crate::overlay::draw(&p, r, self.tex[i].as_ref().map(|t| crate::overlay::fit(r, t.size_vec2())), &c.cfg, v.as_ref(), &err, age.map(|a| cam::unix() - a as f64)); } }
            if !status.is_empty() { p.text(r.center(), egui::Align2::CENTER_CENTER, status, egui::FontId::proportional(15.0), Color32::WHITE); }
            p.rect_stroke(r.shrink(1.5), 4.0, egui::Stroke::new(3.0, if old { RED } else { Color32::TRANSPARENT }));
            resp.clicked()
        }).inner
    }
    /// (2026-12-13)cam2 の映像の上に、台座の基準(赤)と今(緑)、動かす向きと量を描く。座標は保存した画像(向きを変える前)の画素
    fn stand_view(&self, p: &egui::Painter, r: egui::Rect, d: Option<egui::Rect>, cfg: &CamCfg) {
        let (on, v, err, t) = { let s = self.arm.s.lock().unwrap(); (s.stand_on, s.stand.clone(), s.stand_err.clone(), s.stand_t) };
        if !on { return; }
        let (green, font) = (Color32::from_rgb(60, 220, 60), egui::FontId::proportional(15.0));
        let mut lines: Vec<(String, Color32)> = vec![];
        match (&v, d) {
            (None, _) => lines.push((if err.is_empty() { "台座: 読んでいます…".into() } else { format!("台座: {err}") }, AMBER)),
            (Some(v), _) if v["ref"] == false => lines.push(("台座の基準がありません。台座を正しく置いてから「基準を取る」を押す".into(), AMBER)),
            (Some(_), None) => lines.push(("cam2 の映像がありません".into(), AMBER)),
            (Some(v), Some(d)) => {
                let (w, h) = (v["size"][0].as_f64().unwrap_or(1280.0) as f32, v["size"][1].as_f64().unwrap_or(720.0) as f32);
                let rot = cfg.rotate != 0;
                let at = |x: f32, y: f32| { let (x, y) = (if cfg.flip_h { w - x } else { x }, if cfg.flip_v { h - y } else { y }); d.min + Vec2::new(x / w * d.width(), y / h * d.height()) };
                if v["cam"]["moved"] == true { lines.push((format!("cam2 が基準のときから動いた(横 {}・縦 {} 画素)", v["cam"]["dx"], v["cam"]["dy"]), RED)); lines.push(("cam2 を基準のときの置き場所に戻すか、基準を取り直す".into(), RED)); }
                else if v["ok"] == true { lines.push(("台座: 全部 OK(2 mm 以内)".into(), green)); } else { lines.push(("台座: まだ合っていない".into(), AMBER)); }
                if v["age_s"].as_f64().map_or(false, |a| a > 3.0) { lines.push((format!("cam2 の画像が {:.0} 秒前のもの(記録が止まっている?)", v["age_s"].as_f64().unwrap_or(0.0)), RED)); }
                if rot { lines.push(("cam2 を回して映しているので、印は出さない".into(), AMBER)); }
                for x in v["discs"].as_array().into_iter().flatten() {
                    let good = x["good"] == true; let col = if good { green } else { AMBER };
                    if rot { lines.push((format!("{}°: {}", x["rod"], x["move"].as_str().unwrap_or("")), col)); continue; }
                    let k = d.width() / w;
                    for (e, c) in [(&x["ref"], Color32::from_rgb(255, 60, 60)), (&x["now"], green)] {
                        let (Some(cx), Some(cy), Some(cw)) = (e[0].as_f64(), e[1].as_f64(), e[2].as_f64()) else { continue };
                        let (cx, cy, cw) = (cx as f32, cy as f32, cw as f32 / 2.0);
                        p.line_segment([at(cx - cw, cy), at(cx + cw, cy)], egui::Stroke::new(2.0, c)); p.line_segment([at(cx, cy - 15.0), at(cx, cy + 15.0)], egui::Stroke::new(2.0, c));
                    }
                    if let (Some(cx), Some(cy)) = (x["ref"][0].as_f64(), x["ref"][1].as_f64()) { let q = at(cx as f32, cy as f32) + Vec2::new(0.0, 22.0 * k.max(0.6)); let g = p.layout_no_wrap(format!("{}° {}", x["rod"], if good { "OK".to_string() } else { x["move"].as_str().unwrap_or("").to_string() }), font.clone(), col); let b = egui::Rect::from_center_size(q, g.size() + Vec2::splat(6.0)); p.rect_filled(b, 3.0, Color32::from_black_alpha(170)); p.galley(b.min + Vec2::splat(3.0), g, col); }
                }
                lines.push(("赤 = 基準、緑 = 今".into(), Color32::WHITE));
            }
        }
        if t.map_or(false, |t| t.elapsed().as_secs_f32() > 4.0) { lines.push(("台座の答えが 4 秒以上来ていない".into(), RED)); }
        let mut y = r.min.y + 6.0;
        for (s, c) in lines { let g = p.layout_no_wrap(s, font.clone(), c); let b = egui::Rect::from_min_size(egui::pos2(r.min.x + 6.0, y), g.size() + Vec2::splat(6.0)); p.rect_filled(b, 3.0, Color32::from_black_alpha(170)); p.galley(b.min + Vec2::splat(3.0), g, c); y += b.height() + 2.0; }
    }
    fn arm_tab(&mut self, ui: &mut egui::Ui, st: &Status, alive: bool) {
        // カメラ(「使わない」は並べない)
        let idx: Vec<usize> = (0..self.cams.len()).filter(|&i| self.cams[i].cfg.kind != "off").collect();
        let h = (ui.available_height() - 290.0).max(200.0); let w = ui.available_width(); let mut hit = None;
        ui.horizontal(|ui| match self.big.filter(|b| idx.contains(b)) {
            Some(b) => { let n = idx.len().saturating_sub(1).max(1) as f32; if self.cam_view(ui, b, Vec2::new(w * 0.72, h)) { hit = Some(None); } ui.vertical(|ui| for &i in idx.iter().filter(|&&i| i != b) { if self.cam_view(ui, i, Vec2::new(w * 0.26, (h / n - 8.0).min(260.0))) { hit = Some(Some(i)); } }); }
            None => { let n = idx.len().max(1) as f32; for &i in &idx { if self.cam_view(ui, i, Vec2::new(w / n - 8.0, h)) { hit = Some(Some(i)); } } }
        });
        if let Some(x) = hit { self.big = x; }
        ui.separator();
        let can = alive && matches!(st.state.as_str(), "HOLD" | "MOVING") && st.model.phase != "running";
        ui.horizontal_top(|ui| {
            egui::Grid::new("j").num_columns(7).spacing([18.0, 4.0]).striped(true).show(ui, |ui| {
                for s in ["関節(度)", "目標", "指令", "実際", "差", "温度", "押す間だけ動く"] { ui.label(RichText::new(s).strong()); } ui.end_row();
                let f = |x: Option<f32>| x.map_or("—".into(), |v| format!("{v:.1}"));
                for (i, n) in NAMES.iter().enumerate() {
                    let j = st.joints.get(i).cloned().unwrap_or_default(); ui.label(*n); for x in [j.target, j.cmd, j.present] { ui.label(f(x)); }
                    let d = j.cmd.zip(j.present).map(|(a, b)| a - b); ui.colored_label(if d.map_or(false, |x| x.abs() > 10.0) { RED } else { Color32::BLACK }, f(d)); let hot = j.temp.zip(st.link.temp_max.get(i).copied()).map_or(0, |(t, m)| if t >= m { 2 } else if t >= m - 10.0 { 1 } else { 0 }); ui.colored_label([Color32::BLACK, AMBER, RED][hot], j.temp.map_or("—".into(), |x| format!("{x:.0} ℃")));
                    ui.horizontal(|ui| for (s, v) in [("−", -1.0), ("＋", 1.0)] { let b = ui.add_enabled(can, egui::Button::new(s).min_size(Vec2::new(46.0, 24.0)).sense(egui::Sense::click_and_drag())); if b.is_pointer_button_down_on() { self.arm.hold(Hold::Jog(i, v)); ui.ctx().request_repaint(); } });
                    ui.end_row();
                }
            });
            ui.add_space(20.0);
            ui.vertical(|ui| {
                let sz = Vec2::new(190.0, 36.0);
                ui.horizontal(|ui| {
                    if ui.add_enabled(alive && st.state == "OFF", egui::Button::new("トルクを入れる").min_size(sz)).clicked() { self.arm.send("torque", json!({"on": true})); }
                    if ui.add_enabled(alive && (st.state != "OFF" || st.link.torque), egui::Button::new(RichText::new("脱力(腕が落ちます)").color(RED)).min_size(sz)).clicked() { self.ask_off = true; }
                });
                ui.horizontal(|ui| {
                    if ui.add_enabled(alive && st.state == "STOPPED", egui::Button::new("停止を解く").min_size(sz)).clicked() { self.arm.send("clear", json!({})); }
                    let b = ui.add_enabled(can && st.slow, egui::Button::new("始めの姿勢へ(押す間)").min_size(sz).sense(egui::Sense::click_and_drag())).on_disabled_hover_text("トルクを入れ、「ゆっくり」を入れると使えます"); if b.is_pointer_button_down_on() { self.arm.hold(Hold::Home); ui.ctx().request_repaint(); }
                });
                let mut slow = st.slow; if ui.add_enabled(alive && st.model.phase != "running", egui::Checkbox::new(&mut slow, "ゆっくり(20°/秒)")).changed() { self.arm.send("slow", json!({"on": slow})); }
                // (T95)カメラの確かめ: 「入っていない」と見たときに止めるか。オフ = 記録だけ(推論中も変えられる)。設定で見ない("off")ときは押せない
                let mut cstop = st.cam_after == "stop"; if ui.add_enabled(alive && (st.cam_after == "stop" || st.cam_after == "log"), egui::Checkbox::new(&mut cstop, "コマが入っていないと止める(カメラの確かめ)")).on_hover_text("オフ: カメラの確かめは記録だけして、止めずに次の手へ進む").changed() { self.arm.send("cam_after_stop", json!({"on": cstop})); }
                // (T100)試し A・試し B のオン・オフ(推論中も変えられる。設定を読み直しても保つ。サーバーを起動し直すと設定に戻る)
                let mut pb = st.hover_probe; if ui.add_enabled(alive, egui::Checkbox::new(&mut pb, "試し A: 置く前に奥行きを動かして、画像の効きを測る")).on_hover_text("設定の手(既定 4 手目)の待つ間に、奥行きを 0 → −3 → −6 → 0 mm と 2 秒ずつ止めて、画像の値を記録します(events.csv)。高さは変えません。1 回で約 10 秒のびます").changed() { self.arm.send("hover_probe", json!({"on": pb})); }
                let mut go = st.grip_offset; if ui.add_enabled(alive, egui::Checkbox::new(&mut go, "試し B: つかんだずれで、置く奥行きを直す")).on_hover_text("設定の手(既定 4 手目)で、左の台座でつかんで持ち上げた時の画像から、指の中のコマのずれを測ります。線(−2.5 mm)以下なら、置く前の待つ間に奥行きを内へ同じ量(上限 8 mm)寄せます").changed() { self.arm.send("grip_offset", json!({"on": go})); }
                // (T109)上の口のずれで奥行きを手前へ寄せる手(既定 7 手目)の 目標・上限。「送る」で次の待つ間から効く。サーバーを起動し直すと設定に戻る
                if let Some((kk, v)) = st.hover_top.iter().next().filter(|(_, v)| v.len() == 3) {
                    let id = egui::Id::new(("hover_top", kk.clone())); let k: i64 = kk.parse().unwrap_or(7);
                    let (mut g, mut mx) = ui.data_mut(|d| *d.get_temp_mut_or_insert_with(id, || (v[0], v[2])));
                    ui.horizontal(|ui| {
                        ui.label(format!("{k} 手目 口の目標")); ui.add_enabled(alive, egui::DragValue::new(&mut g).speed(0.1).clamp_range(-30.0..=30.0).suffix(" mm").fixed_decimals(1));
                        ui.label("寄せの上限"); ui.add_enabled(alive, egui::DragValue::new(&mut mx).speed(0.1).clamp_range(0.0..=12.0).suffix(" mm").fixed_decimals(1));
                        let diff = (g - v[0]).abs() > 1e-6 || (mx - v[2]).abs() > 1e-6;
                        if ui.add_enabled(alive && diff, egui::Button::new("送る")).on_hover_text(format!("今のサーバーの値: 目標 {:+.1} mm、上限 {:.1} mm、係数 {:.2}。口のずれが 目標 + 0.5 mm を越えたら、(口 − 目標) ÷ 係数 だけ手前へ寄せる(上限まで)", v[0], v[2], v[1])).clicked() { self.arm.send("hover_top", json!({"k": k, "goal_mm": g, "max_mm": mx})); }
                        if ui.add_enabled(diff, egui::Button::new("戻す")).clicked() { g = v[0]; mx = v[2]; }
                    });
                    ui.data_mut(|d| d.insert_temp(id, (g, mx)));
                }
                let on = self.rec.lock().unwrap().is_some(); let low = st.disk_gb > 0.0 && st.disk_gb < 5.0;
                let r = if on { RichText::new("● 映像の記録を止める").color(RED) } else { RichText::new("映像の記録を始める") };
                if ui.add_enabled(on || (!st.data_dir.is_empty() && !low), egui::Button::new(r).min_size(sz)).clicked() { *self.rec.lock().unwrap() = if on { None } else { Some(cam::rec_root()) }; }
                // 台座の案内(2026-12-13)。カメラの見出しの横では、窓が狭いと隠れるので、ここに置く
                ui.horizontal(|ui| {
                    let mut s = self.arm.s.lock().unwrap(); let has = self.cams.iter().any(|c| c.cfg.id == "cam2" && c.cfg.kind != "off");
                    ui.add_enabled(has, egui::Checkbox::new(&mut s.stand_on, "台座の案内(カメラ 2 の映像に出す)")).on_disabled_hover_text("カメラ 2 を使う設定にすると使えます");
                    if ui.add_enabled(s.stand_on, egui::Button::new("基準を取る")).clicked() { s.ask_ref = true; }
                    for c in &self.cams { if c.cfg.id == "cam2" { c.live.store(s.stand_on, Relaxed); } }
                });
                { let mut s = self.arm.s.lock().unwrap(); let has = self.cams.iter().any(|c| c.cfg.id == "cam2" && c.cfg.kind != "off");      // (T91)
                  ui.add_enabled(has, egui::Checkbox::new(&mut s.ov_on, "距離の重ね描き(カメラ 2。置く間の e・隙間・倍率)")).on_hover_text("制御サーバーのカメラの測り(置く間)を、カメラ 2 の映像に重ねます。測るのは置く間だけ。1 秒より古い結果は薄く、3 秒より古いと線は出しません").on_disabled_hover_text("カメラ 2 を使う設定にすると使えます"); }
                let (n, d) = self.cams.iter().fold((0, 0), |a, c| { let s = c.s.lock().unwrap(); (a.0 + s.st.saved, a.1 + s.st.save_drop) });
                ui.label(RichText::new(format!("モータの記録: {}  映像 {n} 枚{}  空き {:.0} GB", if st.data_dir.is_empty() { "なし" } else if st.log_error.is_empty() { "記録中" } else { "失敗" }, if d > 0 { format!("(残せず {d})") } else { String::new() }, st.disk_gb)).small());
                if low { ui.colored_label(RED, "空き容量が 5 GB を切りました。映像は記録しません"); *self.rec.lock().unwrap() = None; }
            });
        });
    }
    fn motor_tab(&mut self, ui: &mut egui::Ui) {
        if let Some(r) = self.loading.lock().unwrap().take() { match r { Ok(x) => self.file = Some(x), Err(e) => self.arm.say(format!("記録が開けません: {e}")) } }
        ui.horizontal(|ui| {
            for (i, n) in NAMES.iter().enumerate() { ui.selectable_value(&mut self.joint, i, *n); } ui.separator();
            if self.file.is_some() { if ui.button("今の値に戻る").clicked() { self.file = None; } } else {
                let p = self.paused.is_some(); if ui.button(if p { "続ける" } else { "一時停止" }).clicked() { self.paused = if p { None } else { Some(self.arm.s.lock().unwrap().hist.iter().cloned().collect()) }; }
            }
            ui.menu_button("記録を開く", |ui| {
                let mut d: Vec<PathBuf> = std::fs::read_dir(config::kit_dir().join("data")).map(|r| r.flatten().map(|e| e.path()).filter(|p| p.join("motor.csv").exists()).collect()).unwrap_or_default(); d.sort(); d.reverse();
                if d.is_empty() { ui.label("記録がありません"); }
                egui::ScrollArea::vertical().max_height(300.0).show(ui, |ui| for p in d { let n = p.file_name().unwrap_or_default().to_string_lossy().to_string(); if ui.button(&n).clicked() { let l = self.loading.clone(); let c = ui.ctx().clone(); std::thread::spawn(move || { *l.lock().unwrap() = Some(load_csv(&p.join("motor.csv")).map(|v| (n, v))); c.request_repaint(); }); ui.close_menu(); } });
            });
            if let Some((n, v)) = &self.file { ui.label(format!("記録 {n}({} 点)", v.len())); }
            ui.separator(); self.cmp_menu(ui);
        });
        if self.cmp.is_some() { self.cmp_view(ui); return; }
        let live: Vec<Sample>; let data: &[Sample] = match (&self.file, &self.paused) { (Some((_, v)), _) => v, (_, Some(v)) => v, _ => { live = self.arm.s.lock().unwrap().hist.iter().cloned().collect(); &live } };
        let Some(t1) = data.last().map(|s| s.t) else { ui.label("まだ値がありません"); return }; let t0 = if self.file.is_some() { data[0].t } else { t1 }; let j = self.joint;
        let pts = |k: usize| -> PlotPoints { data.iter().filter(|s| self.file.is_some() || s.t > t1 - 30.0).filter(|s| s.v[k][j].is_finite()).map(|s| [s.t - t0, s.v[k][j] as f64]).collect() };
        let h = ui.available_height(); let w = ui.available_width(); let live_now = self.file.is_none() && self.paused.is_none(); let sess = if live_now { "live" } else { "still" };
        let hov = self.fig.is_none();      // 図を撮るときは、マウスの位置の数値を出さない
        let mk = |n: &str, hh: f32| { let p = Plot::new((n.to_string(), sess)).height(hh).width(w).link_axis(format!("x{sess}"), true, false).y_axis_width(4).show_x(hov).show_y(hov).allow_scroll(false); if live_now { p.include_x(-30.0).include_x(0.0).allow_drag(false).allow_zoom(false) } else { p } };
        ui.label(RichText::new("角度(度)").small());
        mk("角度", h * 0.34).legend(Legend::default().position(egui_plot::Corner::LeftTop)).show(ui, |p| for (k, n, c) in [(0, "モデルの出力", Color32::from_rgb(142, 68, 173)), (1, "目標", Color32::GRAY), (2, "指令", Color32::from_rgb(21, 101, 192)), (3, "実際", Color32::from_rgb(211, 84, 0))] { p.line(Line::new(pts(k)).name(n).color(c).width(2.0)); });
        let diff: PlotPoints = data.iter().filter(|s| self.file.is_some() || s.t > t1 - 30.0).filter(|s| s.v[2][j].is_finite() && s.v[3][j].is_finite()).map(|s| [s.t - t0, (s.v[2][j] - s.v[3][j]) as f64]).collect();
        ui.label(RichText::new("指令 − 実際(度)").small()); mk("差", h * 0.13).show(ui, |p| { p.line(Line::new(diff).color(Color32::DARK_GRAY)); if j < 5 { for y in [20.0, -20.0] { p.hline(HLine::new(y).color(RED)); } } });
        for (k, n) in [(5, "負荷(%)"), (6, "電流(生の値)"), (8, "温度(℃)")] { ui.label(RichText::new(n).small()); mk(n, h * 0.11).show(ui, |p| p.line(Line::new(pts(k)).color(Color32::DARK_GRAY))); }
    }
    /// どの記録の、何番目の手を、シミュレーションと比べるか
    fn cmp_menu(&mut self, ui: &mut egui::Ui) {
        let mut go = None;
        ui.menu_button("シミュレーションと比べる", |ui| {
            let mut d: Vec<PathBuf> = std::fs::read_dir(config::kit_dir().join("data")).map(|r| r.flatten().map(|e| e.path()).collect()).unwrap_or_default(); d.sort(); d.reverse(); let mut any = false;
            egui::ScrollArea::vertical().max_height(320.0).show(ui, |ui| for p in d {
                let Ok(x) = std::fs::read_to_string(p.join("episodes.csv")) else { continue }; let n = p.file_name().unwrap_or_default().to_string_lossy().to_string();
                for (k, l) in x.lines().skip(1).filter(|l| !l.is_empty()).enumerate() { let c: Vec<&str> = l.split(',').collect(); if c.len() < 8 { continue } any = true;
                    let mode = match c[3] { "dry" => "試し", "one" => "1 手", "seven" => "7 手", "seven_auto" => "7 手続けて", "replay" => "指令を送る", o => o }; let pc = match c[5] { "ring_l" => "大", "ring_m" => "中", _ => "小" };
                    if ui.button(format!("{n} の {} 番目: {pc} {}° → {}°({mode})", k + 1, c[6], c[7])).clicked() { go = Some((n.clone(), k + 1, if c[2].is_empty() { "g3g".to_string() } else { c[2].to_string() })); ui.close_menu(); } }
            });
            if !any { ui.label("まだ、動かした手の記録がありません"); }
        });
        if let Some((r, k, m)) = go { self.cmp_wait = Some(format!("data/{r}/compare_{k}.json")); self.arm.send("compare", json!({"record": r, "k": k, "model": m})); }
        let st = self.arm.s.lock().unwrap().st.as_ref().map(|s| s.compare.clone()).unwrap_or_default();
        if let Some(w) = self.cmp_wait.clone() {
            if st.phase == "done" && st.file == w { self.cmp_wait = None; match std::fs::read_to_string(config::kit_dir().join(&w)).map_err(|e| e.to_string()).and_then(|x| serde_json::from_str::<Cmp>(&x).map_err(|e| e.to_string())) { Ok(c) => { self.cmp = Some(c); self.at = 0.0; } Err(e) => self.arm.say(format!("比べた結果が読めません: {e}")) } }
            else if st.phase == "error" { self.cmp_wait = None; self.arm.say(st.message.clone()); } else { ui.spinner(); }
        }
    }
    fn cmp_view(&mut self, ui: &mut egui::Ui) {
        let Some(c) = self.cmp.clone() else { return }; let j = self.joint; let Some(x) = c.joints.get(j) else { return };
        ui.horizontal(|ui| { ui.heading(&c.title); ui.label(format!("シミュレーションのデモ {} 回と比較", c.ref_n)); if ui.button("閉じる").clicked() { self.cmp = None; } if ui.button("3D で見る").clicked() { self.tab = Tab::Three; } });
        ui.columns(2, |u| {
            for s in &c.find { u[0].label(format!("・{s}")); } for s in &c.note { u[0].colored_label(AMBER, format!("注意: {s}")); }
            egui::Grid::new("cmp").num_columns(7).spacing([16.0, 3.0]).striped(true).show(&mut u[1], |ui| {
                for s in ["関節", "幅の外", "最大", "遅れ(秒)", "デモの遅れ", "ずれ", "K(Nm/rad)"] { ui.strong(s); } ui.end_row();
                for (i, a) in c.joints.iter().enumerate() { ui.label(if i == j { RichText::new(NAMES[i]).strong().underline() } else { RichText::new(NAMES[i]) }); ui.colored_label(if a.out.pct > 5.0 { AMBER } else { Color32::BLACK }, format!("{:.0} %", a.out.pct)); ui.label(format!("{:.1}°", a.out.max));
                    let f = a.fit.as_ref().filter(|f| f.ok); ui.label(f.map_or("—".into(), |f| format!("{:.2}", f.total))); ui.label(a.simfit.as_ref().map_or("—".into(), |f| format!("{:.2}", f.total))); ui.label(f.map_or("—".into(), |f| format!("{:+.1}°", f.offset))); ui.label(f.and_then(|f| f.k).map_or("—".into(), |k| format!("{k:.0}"))); ui.end_row(); }
            });
        });
        let p = |v: &[f32]| -> PlotPoints { c.t.iter().zip(v).map(|(a, b)| [*a as f64, *b as f64]).collect() }; let gr = Color32::from_rgb(120, 170, 215);
        ui.label(RichText::new(format!("{} の角度(度)。横は秒。点線は、つかむ・放すの時点", NAMES[j])).small());
        let hov = self.fig.is_none(); Plot::new(("cmp", j)).show_x(hov).show_y(hov).height(ui.available_height()).legend(Legend::default().position(egui_plot::Corner::RightTop)).allow_scroll(false).y_axis_width(4).show(ui, |u| {
            u.line(Line::new(p(&x.lo)).color(gr).width(1.0).name("シミュレーションの幅")); u.line(Line::new(p(&x.hi)).color(gr).width(1.0).name("シミュレーションの幅"));
            u.line(Line::new(p(&x.med)).color(Color32::from_rgb(21, 101, 192)).width(2.0).name("シミュレーション")); u.line(Line::new(p(&x.cmd)).color(Color32::from_gray(160)).width(1.0).name("この記録の指令")); u.line(Line::new(p(&x.real)).color(Color32::from_rgb(211, 84, 0)).width(2.0).name("この記録の実際"));
            for e in &c.events { u.vline(egui_plot::VLine::new(*e as f64).color(Color32::DARK_GRAY).style(egui_plot::LineStyle::dashed_loose())); }
        });
    }
    /// 腕の 3D。比べた結果があればそれを再生し、なければ今の腕を出す
    fn three_tab(&mut self, ui: &mut egui::Ui, st: &Status, alive: bool) {
        let or = Color32::from_rgb(236, 140, 60); let bl = Color32::from_rgb(70, 140, 220); let mut arms: Vec<([f32; 6], Color32, u8)> = vec![]; let mut what = String::new();
        if let Some(c) = self.cmp.clone().filter(|c| c.joints.len() == 6 && !c.t.is_empty()) {
            let end = *c.t.last().unwrap(); if self.play { self.at += ui.input(|i| i.stable_dt).min(0.1); if self.at >= end { self.at = end; self.play = false; } }
            ui.horizontal(|ui| { ui.heading(&c.title); if ui.button("今の腕に戻る").clicked() { self.cmp = None; }
                if ui.button(if self.play { "止める" } else { "再生" }).clicked() { if !self.play && self.at >= end { self.at = 0.0; } self.play = !self.play; } ui.spacing_mut().slider_width = 420.0; ui.add(egui::Slider::new(&mut self.at, 0.0..=end).suffix(" 秒").fixed_decimals(1)); });
            let n = c.t.iter().position(|t| *t >= self.at).unwrap_or(c.t.len() - 1); let g = |f: fn(&CJoint) -> &Vec<f32>| -> [f32; 6] { std::array::from_fn(|i| f(&c.joints[i]).get(n).copied().unwrap_or(0.0)) };
            arms.push((g(|j| &j.med), bl, 110)); arms.push((g(|j| &j.real), or, 255)); what = "青(半透明): シミュレーション  橙: この記録".into();
        } else {
            let q: Vec<f32> = st.joints.iter().filter_map(|j| j.present).collect(); let have = alive && q.len() == 6;
            ui.horizontal(|ui| { ui.heading("今の腕"); self.cmp_menu(ui); });
            let mut ghost = None;
            if let Some(m) = st.model.mv.as_ref().filter(|_| st.model.phase == "running" && st.model.mode != "replay") {
                let key = format!("models/{}/sim_ref/{}_{}_{}_{}_{}.json", st.model.model, m.piece, m.src, m.dst, m.src_level, m.dst_level);
                if self.sref.as_ref().map_or(true, |x| x.0 != key) { let r = std::fs::read_to_string(config::kit_dir().join(&key)).ok().and_then(|s| serde_json::from_str(&s).ok()); self.sref = Some((key, r)); }
                ghost = self.sref.as_ref().and_then(|x| x.1.as_ref()).and_then(|r| r.at(st.model.t)); if ghost.is_some() { what = "青(半透明): シミュレーションの同じ時刻  橙: 今の腕".into(); }
            }
            if ghost.is_none() { let c: Vec<f32> = st.joints.iter().filter_map(|j| j.cmd).collect(); if c.len() == 6 { ghost = Some(std::array::from_fn(|i| c[i])); what = "青(半透明): 指令  橙: 実際".into(); } }
            if let Some(g) = ghost { arms.push((g, bl, 110)); }
            if have { arms.push((std::array::from_fn(|i| q[i]), or, 255)); } else { ui.colored_label(RED, "角度が分からないので、腕を描けません(「接続」の画面を見てください)"); }
        }
        let z = Vec2::new(ui.available_width(), (ui.available_height() - 28.0).max(100.0)); let tips = self.view.show(ui, z, &arms);
        ui.horizontal(|ui| { ui.label(what); if tips.len() == 2 { let d = ((0..3).map(|k| (tips[0][k] - tips[1][k]).powi(2)).sum::<f32>()).sqrt() * 1e3; ui.strong(format!("手の位置の差 {d:.1} mm")); } ui.label(RichText::new("ドラッグで回す、ホイールで拡大").color(Color32::GRAY)); if ui.small_button("向きを戻す").clicked() { let v = View::new(); self.view.yaw = v.yaw; self.view.pitch = v.pitch; self.view.zoom = v.zoom; } });
    }
    fn cam_tab(&mut self, ui: &mut egui::Ui) {
        let mut apply = false; if self.cfg_err.len() > 0 { ui.colored_label(RED, &self.cfg_err); }
        egui::ScrollArea::vertical().show(ui, |ui| {
            for i in 0..self.cams.len() {
                let c = &self.cams[i]; let s = { let g = c.s.lock().unwrap(); (g.st.clone(), g.tex_ms, g.status.clone()) }; let e = &mut self.edit[i];
                ui.group(|ui| {
                    ui.set_width(ui.available_width()); ui.heading(format!("カメラ {} {}", i + 1, c.cfg.name));
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_id_source(("k", i)).width(180.0).selected_text(KINDS.iter().find(|k| k.0 == e.kind).map_or("?", |k| k.1)).show_ui(ui, |ui| for (k, n) in KINDS { ui.selectable_value(&mut e.kind, k.into(), n); });
                        match e.kind.as_str() {
                            "spresense_wifi" => { ui.label("IP アドレス"); ui.add(egui::TextEdit::singleline(&mut e.address).desired_width(150.0)); }
                            "spresense_usb" => { ui.label("ポート(空なら自動)"); ui.add(egui::TextEdit::singleline(&mut e.address).desired_width(100.0)); }
                            "webcam" => { if ui.button("探す").clicked() { self.webcams = cam::list_webcams(); if self.webcams.is_empty() { self.arm.say("Web カメラが見つかりません".into()); } } let cur = if e.address.is_empty() { "0" } else { &e.address }; egui::ComboBox::from_id_source(("w", i)).selected_text(cur.to_string()).show_ui(ui, |ui| for w in &self.webcams { ui.selectable_value(&mut e.address, w.clone(), w); }); }
                            _ => {}
                        }
                        if ui.add_enabled(*e != c.cfg, egui::Button::new("この設定で使う")).clicked() { apply = true; }
                        let t = |ui: &mut egui::Ui, b: &std::sync::atomic::AtomicBool, n: &str| { let mut v = b.load(Relaxed); if ui.checkbox(&mut v, n).changed() { b.store(v, Relaxed); } };
                        t(ui, &c.motion, "動体検知"); t(ui, &c.detect, "検出(模擬)"); if c.cfg.kind == "mock" { t(ui, &c.freeze, "映像を止める(試験)"); }
                    });
                    if !s.2.is_empty() { ui.colored_label(AMBER, &s.2); }
                    let (st, tex) = (&s.0, s.1); let o = |x: Option<f32>, u: &str| x.map_or("—".into(), |v| format!("{v:.1}{u}")); let m = |g: fn(&crate::protocol::MetricsPacket) -> u32| st.m.as_ref().map_or("—".to_string(), |x| g(x).to_string()); let ms = |g: fn(&crate::protocol::MetricsPacket) -> u32| st.m.as_ref().map_or("—".to_string(), |x| format!("{:.1} ms", g(x) as f32 / 1000.0));
                    let items: Vec<(&str, String)> = vec![("PC の fps", format!("{:.1}", st.fps)), ("Spresense の fps", o(st.sp_fps, "")), ("枚数", st.frames.to_string()), ("エラー", st.errors.to_string()), ("復号", format!("{:.1} ms", st.decode_ms)), ("受信", o(st.read_ms, " ms")), ("描画の準備", format!("{tex:.1} ms")), ("JPEG", o(st.jpeg_kb, " KB")),
                        ("カメラの fps", o(st.cam_fps, "")), ("カメラの枚数", m(|x| x.camera_frames)), ("送った数", m(|x| x.usb_packets)), ("待ちの数", m(|x| x.action_q_depth)), ("カメラのエラー", m(|x| x.errors)), ("送信 平均", ms(|x| x.tcp_avg_send_us)), ("送信 最大", ms(|x| x.tcp_max_send_us)), ("取りこぼし", m(|x| x.dropped_frames)), ("取りこぼしの回数", m(|x| x.drop_events)), ("送信 移動平均(ms)", m(|x| x.tcp_health_moving_avg_ms)), ("送信の急な遅れ", m(|x| x.tcp_health_total_spikes)), ("動きありの割合", if c.motion.load(Relaxed) { format!("{:.1} %", st.motion_rate) } else { "—".into() })];
                    egui::Grid::new(("m", i)).num_columns(8).spacing([16.0, 4.0]).show(ui, |ui| for (n, (a, b)) in items.iter().enumerate() { ui.label(RichText::new(*a).color(Color32::DARK_GRAY)); ui.label(RichText::new(b).strong()); if n % 4 == 3 { ui.end_row(); } });
                });
            }
        });
        if apply {
            if let Err(e) = config::save_local(&self.edit) { self.cfg_err = e; }
            for i in 0..self.cams.len() { if self.cams[i].cfg != self.edit[i] { self.cams[i] = Cam::start(self.edit[i].clone(), self.rec.clone(), ui.ctx().clone()); self.tex[i] = None; } }
        }
    }
    fn model_tab(&mut self, ui: &mut egui::Ui, st: &Status, alive: bool) {
        let ms = self.arm.s.lock().unwrap().models.clone(); let m = &st.model; let free = alive && matches!(m.phase.as_str(), "idle" | "ready"); let seq = m.mode == "seven" && m.k > 1 && m.phase == "ready";
        ui.group(|ui| { ui.set_width(ui.available_width()); ui.heading("1 モデルを選ぶ");
            ui.horizontal(|ui| { ui.add_enabled_ui(free && !seq, |ui| egui::ComboBox::from_id_source("model").width(200.0).selected_text(self.model.clone()).show_ui(ui, |ui| for x in &ms { ui.add_enabled_ui(x.ready, |ui| ui.selectable_value(&mut self.model, x.dir.clone(), &x.name)); }));
                if let Some(x) = ms.iter().find(|x| x.dir == self.model) { ui.vertical(|ui| { ui.label(&x.note); ui.label(format!("シミュレーションの成績: {}", x.sim_result)); }); } else { ui.colored_label(RED, "モデルがありません(models/ を確かめてください)"); } }); });
        ui.group(|ui| { ui.set_width(ui.available_width()); ui.heading("2 動かし方"); ui.add_enabled_ui(free && !seq, |ui| {
            ui.horizontal(|ui| for (k, n) in [("dry", "試し(腕は動かさない)"), ("one", "1 手だけ"), ("seven", "7 手(1 手ごとに確認)"), ("seven_auto", "7 手続けて(確認なし)"), ("replay", "シミュレーションの指令を送る(コマなし)")] { if ui.add(egui::SelectableLabel::new(self.mode == k, n)).clicked() { self.mode = k; } });
            ui.horizontal(|ui| {
                if self.mode == "replay" { self.piece = "ring_s"; ui.label("速さ"); for (v, n) in [(0.25, "1/4"), (0.5, "1/2"), (1.0, "同じ")] { ui.selectable_value(&mut self.speed, v, n); } ui.separator(); }
                if self.mode == "one" || self.mode == "dry" { ui.label("コマ"); for (k, n) in [("ring_s", "小"), ("ring_m", "中"), ("ring_l", "大")] { ui.selectable_value(&mut self.piece, k, n); } ui.separator(); }
                for (n, v) in [("元の棒", &mut self.src), ("先の棒", &mut self.dst)] { ui.label(n); for a in [-60, 0, 60] { ui.selectable_value(v, a, format!("{a}°")); } ui.separator(); }
            });
            if self.mode == "seven_auto" { ui.colored_label(AMBER, "1 手ごとの確認をせずに、7 手を続けて動かします。手が普通に終わったら、1 秒止まって次の手へ。途中で止まったら、そこで終わります。結果は最後(か止まった手)に付けます。電源のスイッチに手を置いて見てください"); } else if self.mode == "replay" { ui.colored_label(RED, "腕のくせを測るためのものです。コマを全部外してください。はじめは 1/4 の速さで。終わったら「モータ」の「シミュレーションと比べる」へ"); } else { ui.label(RichText::new("コマは棒に正しく刺しておく(1 手だけのときは、動かすコマ 1 個だけ)。カメラで測るまでは、コマの位置を推定で入れるため").small()); } }); });
        let same = seq || (m.mode == self.mode && m.model == self.model && m.mv.as_ref().map_or(false, |x| x.src == self.src && (m.mode == "seven" || m.mode == "seven_auto" || (x.dst == self.dst && x.piece == self.piece))) && (m.mode != "replay" || (m.speed - self.speed).abs() < 0.01));
        ui.horizontal_top(|ui| {
            let w = ui.available_width() / 2.0 - 20.0;
            ui.group(|ui| { ui.set_width(w); ui.set_min_height(170.0); ui.vertical(|ui| { ui.heading("3 準備");
                if ui.add_enabled(free && self.src != self.dst, egui::Button::new(if seq { "始めからやり直す" } else { "準備する" }).min_size(Vec2::new(150.0, 36.0))).clicked() { let b = json!({"model": self.model, "mode": self.mode, "piece": self.piece, "src": self.src, "dst": self.dst, "speed": self.speed}); self.arm.send("model/prepare", b); }
                if m.phase == "loading" { ui.horizontal(|ui| { ui.spinner(); ui.label(&m.message); }); }
                // 選び直したのに「準備する」を押していないと、前の速さ・前の向きのまま動いてしまう。違っていたら始めさせない
                if m.phase == "ready" && !same { ui.colored_label(RED, "・選んだものと、準備したものが違います。「準備する」を押してください"); }
                for b in &m.blocked { if m.phase == "ready" || m.phase == "idle" { ui.colored_label(AMBER, format!("・{b}")); } }
                if m.phase == "ready" && m.blocked.is_empty() && same { ui.colored_label(GREEN, "始められます"); } }); });
            ui.group(|ui| { ui.set_width(w); ui.set_min_height(170.0); ui.vertical(|ui| { ui.heading("4 実行");
                let name = m.mv.as_ref().filter(|_| m.phase != "idle").map(|x| format!("{} 手目 / {}: {} を {}° → {}°", m.k, m.n, match x.piece.as_str() { "ring_l" => "大", "ring_m" => "中", _ => "小" }, x.src, x.dst)).unwrap_or_default() + if m.mode == "replay" && m.phase != "idle" { match m.speed { x if x < 0.4 => " / 速さ 1/4", x if x < 0.9 => " / 速さ 1/2", _ => " / 速さ 同じ" } } else { "" }; ui.label(name);
                ui.horizontal(|ui| {
                    let mode = match m.mode.as_str() { "dry" => "試しを開始(動かない)", "replay" => "指令を送る(腕が動く)", _ => "推論を開始(腕が動く)" };
                    if ui.add_enabled(alive && m.phase == "ready" && m.blocked.is_empty() && same, egui::Button::new(RichText::new(mode).color(Color32::WHITE).strong()).fill(GREEN).min_size(Vec2::new(190.0, 40.0))).clicked() { self.arm.send("model/start", json!({"gui": true})); }
                    if ui.add_enabled(m.phase == "running", egui::Button::new("中止").min_size(Vec2::new(80.0, 40.0))).clicked() { self.arm.send("model/abort", json!({})); }
                });
                if m.phase == "running" { ui.label(format!("実行中 {:.1} 秒(推論 {:.0} ms)", m.t, m.infer_ms)); } else if !m.message.is_empty() && m.phase != "loading" { ui.label(&m.message); }
                if m.phase == "wait" { ui.label("結果を付けてください"); ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut self.note).hint_text("メモ(失敗の様子など)").desired_width(180.0));
                    for (n, ok) in [("置けた", true), ("失敗", false)] { if ui.add(egui::Button::new(n).min_size(Vec2::new(80.0, 34.0))).clicked() { let b = json!({"ok": ok, "note": self.note}); self.arm.send("model/result", b); self.note.clear(); } } }); }
            }); });
        });
        if let Some(i) = (0..self.cams.len()).rev().find(|&i| self.cams[i].cfg.kind != "off") { let z = Vec2::new(ui.available_width() - 8.0, (ui.available_height() - 8.0).max(120.0)); self.cam_view(ui, i, z); }
    }
    fn link_tab(&mut self, ui: &mut egui::Ui, st: &Status, alive: bool) {
        let l = &st.link; let hm = &l.homing; let servo = matches!(st.backend.as_str(), "real" | "fake"); let off = alive && st.state == "OFF" && !l.torque; let sz = Vec2::new(190.0, 34.0);
        egui::ScrollArea::vertical().auto_shrink([false; 2]).show(ui, |ui| {
        ui.group(|ui| { ui.set_width(ui.available_width()); ui.heading("1 腕につなぐ");
            ui.label("つないだだけでは、腕は動きません。脱力しているときだけ、つなぎ替えられます。");
            let free = off && matches!(hm.phase.as_str(), "" | "idle") && matches!(st.model.phase.as_str(), "idle" | "ready"); let ports = self.arm.s.lock().unwrap().ports.clone();
            ui.horizontal(|ui| {
                if ui.add_enabled(alive, egui::Button::new("USB を調べる")).clicked() { self.arm.find_ports(); }
                egui::ComboBox::from_id_source("port").width(360.0).selected_text(if self.port.is_empty() { "選ぶ" } else { self.port.as_str() }).show_ui(ui, |ui| for p in &ports { ui.selectable_value(&mut self.port, p.port.clone(), format!("{} {}{}", p.port, p.name, if p.usb { "" } else { "(USB ではない)" })); });
                if ui.add_enabled(free && !self.port.is_empty(), egui::Button::new("実機につなぐ")).clicked() { self.zero = None; self.arm.send("arm/connect", json!({"kind": "real", "port": self.port})); }
                if ui.add_enabled(alive && (free || st.joints.iter().all(|j| j.present.is_none())), egui::Button::new("切る")).clicked() { self.zero = None; self.arm.send("arm/connect", json!({"kind": "none"})); }
                ui.separator();
                for (k, n) in [("mock", "模擬の腕"), ("fake", "模擬サーボ")] { if ui.add_enabled(free, egui::Button::new(n)).clicked() { self.zero = None; self.arm.send("arm/connect", json!({"kind": k})); } }
            });
            if servo { ui.horizontal_wrapped(|ui| { ui.label(format!("つないでいる先: {}", l.port)); let (n, c) = match l.cal.as_str() { "ok" => ("原点合わせ: 済み(サーボの値と一致)".to_string(), GREEN), _ => (format!("原点合わせ: {}", l.cal_msg), RED) }; ui.colored_label(c, n); });
                if l.torque && st.state == "OFF" { ui.colored_label(RED, "前回のトルクが入ったままです。腕を支えて「操作」の画面の「脱力」を押してください"); }
                let v: Vec<String> = st.joints.iter().enumerate().filter_map(|(i, j)| { let x = j.voltage?; let (a, b) = (*l.volt_min.get(i)?, *l.volt_max.get(i)?); (x < a || x > b).then(|| format!("{} {x:.1} V", NAMES[i])) }).collect(); if !v.is_empty() { ui.colored_label(RED, format!("電圧が範囲の外: {}", v.join("、"))); }
                let e: Vec<&str> = st.joints.iter().enumerate().filter(|(_, j)| j.status.map_or(false, |x| x != 0.0)).map(|(i, _)| NAMES[i]).collect(); if !e.is_empty() { ui.colored_label(RED, format!("サーボが異常を知らせている: {}", e.join("、"))); } }
        });
        if !servo { return; }
        ui.group(|ui| { ui.set_width(ui.available_width()); ui.heading("2 原点合わせ");
            ui.label("腕ごとに 1 回。組み直したときや、上に「違う」と出たときにやり直します。"); if !hm.message.is_empty() { ui.strong(&hm.message); }
            match hm.phase.as_str() {
                "middle" => {
                    ui.label(RichText::new("手で動かして、全部の関節を、動く範囲のまん中に置いてください。支えたまま「まん中に置いた」を押します。").size(17.0));
                    ui.colored_label(AMBER, "手首の回転は、この姿勢がそのまま 0° になります。ハンドの向きを正しくそろえてください。");
                    ui.horizontal(|ui| { if ui.add_enabled(off, egui::Button::new("まん中に置いた").min_size(sz)).clicked() { self.arm.send("homing/middle", json!({})); } if ui.button("やめる").clicked() { self.arm.send("homing/cancel", json!({})); } if st.backend == "fake" { ui.label("(模擬サーボは、そのまま押してよい)"); } });
                }
                "range" => {
                    ui.label(RichText::new("手首の回転のほかを、1 つずつ、端から端までゆっくり動かしてください。全部「○」になったら「終わる」。").size(17.0));
                    if st.backend == "fake" { ui.horizontal(|ui| { if ui.button("(模擬)手で動かす").clicked() { self.arm.send("mock", json!({"hand": true})); } if ui.button("(模擬)止める").clicked() { self.arm.send("mock", json!({"hand": false})); } }); }
                    let mut all = true;
                    egui::Grid::new("hm").num_columns(6).spacing([22.0, 5.0]).striped(true).show(ui, |ui| {
                        for s in ["関節", "最小", "今", "最大", "動かした範囲", "目安"] { ui.strong(s); } ui.end_row(); let f = |x: Option<f32>| x.map_or("—".into(), |v| format!("{v:.0}"));
                        for (j, n) in hm.joints.iter().zip(NAMES) { ui.label(n); for x in [j.min, j.now, j.max] { ui.label(f(x)); }
                            if j.skip { ui.label("測らない"); ui.label("—"); } else { let ok = j.deg.map_or(false, |d| d >= j.expect * 0.7) && !j.wrap; all &= ok; let near = j.deg.map_or(false, |d| (d - j.expect).abs() <= 10.0);
                                ui.colored_label(if j.wrap || !ok { RED } else if near { GREEN } else { AMBER }, if j.wrap { "境目をまたいだ。やり直し".into() } else { format!("{} {:.0}°", if ok { "○" } else { "×" }, j.deg.unwrap_or(0.0)) }); ui.label(format!("{:.0}°", j.expect)); } ui.end_row(); }
                    });
                    ui.label(RichText::new("黄色は、目安と 10° 以上違う印です。端まで動かしきれていないと、角度がずれます。").small());
                    ui.horizontal(|ui| { if ui.add_enabled(all && off, egui::Button::new("終わる(サーボに書く)").min_size(sz)).clicked() { self.arm.send("homing/finish", json!({})); } if ui.button("やめる(元に戻す)").clicked() { self.arm.send("homing/cancel", json!({})); } });
                }
                _ => { if ui.add_enabled(off, egui::Button::new("原点合わせを始める").min_size(sz)).on_disabled_hover_text("脱力しているときだけ").clicked() { self.ask = Some(("homing/start", "原点合わせを始めますか", "終わると、サーボの中の原点の値が変わります。前の値は控えを残します。")); } }
            }
        });
        if l.cal == "ok" && matches!(hm.phase.as_str(), "idle" | "") { ui.group(|ui| { ui.set_width(ui.available_width()); ui.heading("3 シミュレーションの角度に合わせる");
            ui.label("腕を、向きと角度が分かる姿勢に手で置き、「今の角度」と見比べます。反対に動くなら向きを変え、ずれがあればその分を足します。");
            let (sg, of) = self.zero.get_or_insert_with(|| (l.sign.clone(), l.offset.clone())); let mut hit = false;
            if sg.len() == 5 && of.len() == 5 {
                egui::Grid::new("z").num_columns(4).spacing([22.0, 5.0]).striped(true).show(ui, |ui| { for s in ["関節", "今の角度", "向き", "足す角度"] { ui.strong(s); } ui.end_row();
                    for i in 0..5 { ui.label(NAMES[i]); ui.label(st.joints.get(i).and_then(|j| j.present).map_or("—".into(), |x| format!("{x:.1}°"))); let mut r = sg[i] < 0; if ui.checkbox(&mut r, "逆").changed() { sg[i] = if r { -1 } else { 1 }; } ui.add(egui::DragValue::new(&mut of[i]).clamp_range(-30.0..=30.0).speed(0.1).fixed_decimals(1).suffix("°")); ui.end_row(); } });
                let dirty = *sg != l.sign || *of != l.offset;
                ui.horizontal(|ui| { if ui.add_enabled(off && dirty, egui::Button::new("この値を使う").min_size(sz)).clicked() { hit = true; } if dirty { ui.colored_label(AMBER, "まだ使われていません"); } });
                if hit { let b = json!({"sign": sg, "offset": of}); self.arm.send("homing/zero", b); }
            }
        }); }
        });
    }
    /// --fig: 開いてから 3 秒待って 1 枚撮り、閉じる
    fn do_fig(&mut self, ctx: &egui::Context) {
        let Some((f, t, asked)) = &mut self.fig else { return };
        if !*asked && t.elapsed().as_secs_f32() > 3.0 { *asked = true; ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot); }
        let img = ctx.input(|i| i.events.iter().find_map(|e| if let egui::Event::Screenshot { image, .. } = e { Some(image.clone()) } else { None }));
        if let Some(i) = img { let _ = image::save_buffer(&*f, &i.pixels.iter().flat_map(|c| c.to_array()).collect::<Vec<u8>>(), i.size[0] as u32, i.size[1] as u32, image::ColorType::Rgba8); ctx.send_viewport_cmd(egui::ViewportCommand::Close); }
        ctx.request_repaint();
    }
    fn do_shots(&mut self, ctx: &egui::Context) {
        let mut done = false; let Some((dir, t, n, asked)) = &mut self.shots else { return };
        if !*asked && t.elapsed().as_secs_f32() > 3.0 { *asked = true; ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot); }
        let img = ctx.input(|i| i.events.iter().find_map(|e| if let egui::Event::Screenshot { image, .. } = e { Some(image.clone()) } else { None }));
        if let Some(i) = img { let _ = image::save_buffer(dir.join(format!("shot{n}.png")), &i.pixels.iter().flat_map(|c| c.to_array()).collect::<Vec<u8>>(), i.size[0] as u32, i.size[1] as u32, image::ColorType::Rgba8); *n += 1; *asked = false; *t = Instant::now(); if *n < TABS.len() { self.tab = TABS[*n].0; } }
        if *n == TABS.len() { *asked = true; if t.elapsed().as_secs_f32() > 1.0 { done = true; } }
        if done { ctx.send_viewport_cmd(egui::ViewportCommand::Close); }
    }
}
impl eframe::App for App {
    fn raw_input_hook(&mut self, _: &egui::Context, r: &mut egui::RawInput) {
        if let Some((_, t, n, _)) = &self.shots { if *n == TABS.len() && t.elapsed().as_millis() < 700 { r.events.push(egui::Event::Key { key: egui::Key::Space, physical_key: None, pressed: true, repeat: false, modifiers: Default::default() }); } }
    }
    fn update(&mut self, ctx: &egui::Context, _: &mut eframe::Frame) {
        // スペースと Esc は、どの画面でも停止。ほかの部品(選ばれているボタンなど)に渡さない
        let stop = ctx.input_mut(|i| {
            let hit = |e: &egui::Event| matches!(e, egui::Event::Key { key: egui::Key::Space | egui::Key::Escape, pressed: true, .. }) || matches!(e, egui::Event::Text(t) if t == " " || t == "　");
            let s = i.events.iter().any(hit); i.events.retain(|e| !hit(e) && !matches!(e, egui::Event::Key { key: egui::Key::Space | egui::Key::Escape, .. })); s });
        if stop { self.stop(); }
        self.arm.s.lock().unwrap().ui_t = Some(Instant::now());      // 画面が動いている印。途切れると、モデルの実行中なら制御サーバーが止める
        self.do_shots(ctx); self.do_fig(ctx); self.textures(ctx);
        let alive = self.arm.alive(); let (st, msg, stop_err) = { let s = self.arm.s.lock().unwrap(); (s.st.clone().unwrap_or_default(), if s.msg_t.map_or(false, |t| t.elapsed().as_secs() < 6) { s.msg.clone() } else { String::new() }, s.stop_err.clone()) };
        if alive { if let Some(n) = st.data_dir.rsplit(['/', '\\']).next().filter(|n| !n.is_empty()) { let d = config::kit_dir().join("data").join(n); let mut g = cam::SESSION.lock().unwrap(); if g.as_ref() != Some(&d) { *g = Some(d.clone()); let mut r = self.rec.lock().unwrap(); if r.is_some() { *r = Some(d); } } } }
        if self.det_t.elapsed().as_millis() > 500 { self.det_t = Instant::now(); let d: Vec<_> = self.cams.iter().flat_map(|c| c.s.lock().unwrap().det.clone()).collect(); if !d.is_empty() && alive { self.arm.send("detections", json!({"items": d})); } }
        egui::TopBottomPanel::bottom("stop").exact_height(64.0).show(ctx, |ui| ui.horizontal_centered(|ui| { let full = ui.available_size(); let w = 190.0; let b = egui::Button::new(RichText::new("停止(スペースキー)").size(26.0).color(Color32::WHITE).strong()).fill(RED); let r = ui.add_sized(Vec2::new(full.x - w - 16.0, full.y), b); ui.add_space(8.0);
            // 押した瞬間に止める。速いクリックでも、上に別の窓があっても取りこぼさないように、赤い範囲での「押した」を直接見る
            if r.clicked() || ctx.input(|i| i.events.iter().any(|e| matches!(e, egui::Event::PointerButton { pos, pressed: true, .. } if r.rect.contains(*pos)) || matches!(e, egui::Event::Touch { pos, phase: egui::TouchPhase::Start, .. } if r.rect.contains(*pos)))) { self.stop(); }
            // 停止しても握ったままなので、指を挟んだときはこれで開く。停止中でも 1 回押せば効く
            let o = ui.add_enabled(alive && st.state != "OFF", egui::Button::new(RichText::new("ハンドを開く\n(コマは落ちます)").size(16.0).strong()).min_size(Vec2::new(w, full.y))).on_hover_text("腕を止めて、ハンドだけ 30° 開きます。足りなければ、もう一度押してください");
            if o.clicked() { self.arm.open_hand(); } }));
        egui::TopBottomPanel::top("top").show(ctx, |ui| { ui.add_space(4.0); ui.horizontal(|ui| {
            for (t, n) in TABS { if ui.selectable_label(self.tab == t, RichText::new(n).size(17.0)).clicked() { self.tab = t; } } ui.separator();
            let (n, c) = if !alive { ("制御サーバーとつながっていません", RED) } else { match st.state.as_str() { "OFF" => ("脱力", Color32::DARK_GRAY), "HOLD" => ("止まって保持", GREEN), "MOVING" => ("動いています", AMBER), _ => ("停止中", RED) } };
            ui.label(RichText::new(n).color(c).strong().size(17.0)); if alive && !st.reason.is_empty() { ui.colored_label(RED, format!("理由: {}", st.reason)); }
            if alive && st.link.comm_down { ui.colored_label(RED, RichText::new("腕への通信が切れました").strong()); if ui.add(egui::Button::new(RichText::new("つなぎ直す").strong())).on_hover_text("ケーブル(USB)を確かめてから押します。つないだあとは脱力の状態で、トルクは自分で入れ直します").clicked() { self.arm.reconnect(); } }
            if alive && !st.update.pending.is_empty() { if ui.add(egui::Label::new(RichText::new(format!("更新があります({})", st.update.pending.len())).color(AMBER).strong()).sense(egui::Sense::click())).clicked() { self.tab = Tab::Update; } }
            if alive { ui.label(match st.backend.as_str() { "mock" => RichText::new("模擬の腕"), "fake" => RichText::new("模擬サーボ"), "none" => RichText::new("腕は未接続").color(RED), _ => RichText::new("実機").color(RED).strong() }); } if self.rec.lock().unwrap().is_some() { ui.colored_label(RED, "● 映像を記録中"); }
        });
        for e in [&stop_err, &msg, if alive { &st.error } else { &stop_err }, &st.log_error] { if !e.is_empty() { ui.colored_label(RED, RichText::new(e).strong()); } } ui.add_space(4.0); });
        egui::CentralPanel::default().show(ctx, |ui| match self.tab { Tab::Arm => self.arm_tab(ui, &st, alive), Tab::Motor => self.motor_tab(ui), Tab::Cam => self.cam_tab(ui), Tab::Model => self.model_tab(ui, &st, alive), Tab::Three => self.three_tab(ui, &st, alive), Tab::Calib => self.calib.show(ui, &self.arm, &st, alive), Tab::Update => self.upd.show(ui, &self.arm, &st, alive), Tab::Link => self.link_tab(ui, &st, alive) });
        if self.arm.s.lock().unwrap().ask_ref { egui::Window::new("台座の基準を取りますか").collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO).show(ctx, |ui| { ui.label("今の cam2 の映像で、台座の正しい位置を覚え直します。\n3 つの台座を正しい位置に置き、腕やコマが台座を隠していないことを確かめてから押してください。\n前の基準は上書きされます。"); ui.horizontal(|ui| { if ui.button("基準を取る").clicked() { self.arm.stand_ref(); self.arm.s.lock().unwrap().ask_ref = false; } if ui.button("やめる").clicked() { self.arm.s.lock().unwrap().ask_ref = false; } }); }); }
        if self.ask_off { egui::Window::new("脱力しますか").collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO).show(ctx, |ui| { ui.label("力が抜けて、腕が落ちます。手で支えてから押してください。"); ui.horizontal(|ui| { if ui.button(RichText::new("脱力する").color(RED)).clicked() { self.arm.send("torque", json!({"on": false})); self.ask_off = false; } if ui.button("やめる").clicked() { self.ask_off = false; } }); }); }
        if let Some((path, t, m)) = self.ask { egui::Window::new(t).collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO).show(ctx, |ui| { ui.label(m); ui.horizontal(|ui| { if ui.button("始める").clicked() { self.zero = None; self.arm.send(path, json!({})); self.ask = None; } if ui.button("やめる").clicked() { self.ask = None; } }); }); }
        ctx.request_repaint_after(std::time::Duration::from_millis(33));
    }
}
