//! (T24)「較正」の画面。姿勢へ移動・細かい合わせ・土台の零点の確かめと保存。腕の操作は、制御サーバーの /v1/pose・/v1/jog・/v1/calib/pan_zero を使う
use crate::arm::{Arm, Status, NAMES};
use eframe::egui::{self, Color32, RichText, Vec2};
const RED: Color32 = Color32::from_rgb(198, 40, 40); const GREEN: Color32 = Color32::from_rgb(46, 125, 50); const AMBER: Color32 = Color32::from_rgb(178, 106, 0);
/// 土台の零点の補正の案[度]。diff_mm = 実物の差 − モデルの差(腕から見て右が +、棒の所の mm)。実物が右へずれているなら、実際の土台の角度を左(−)へ戻す。制御サーバーの pan_zero_proposal と同じ式
pub fn proposal(real_mm: f32, model_mm: f32, mm_per_deg: f32) -> f32 { -(real_mm - model_mm) / mm_per_deg }
pub fn parse_mm(s: &str) -> Option<f32> { s.trim().replace('＋', "+").replace('−', "-").parse::<f32>().ok().filter(|x| x.is_finite()) }
/// (T28)零点が、保存した値と違うときの説明。近づけている / 次の脱力(か、動作が終わって止まったとき)で効く。違わなければ None
pub fn zero_note(st: &Status) -> Option<String> {
    let c = &st.calib; if !c.pending { return None; }
    let rate = if c.pan_zero_rate > 0.0 { c.pan_zero_rate } else { 0.5 };
    Some(if c.pan_zero_ramping { format!("→ 保存した値 {:+.3}° へ近づけています(毎秒 {rate:.1}° まで。土台がゆっくり動きます)", c.pan_zero_target) }
         else if st.state == "OFF" { "→ 使っている値と違います(まもなく効きます)".to_string() }
         else { format!("→ 保存した値 {:+.3}° は、次の脱力で効きます(トルクが入って止まっていれば、ゆっくり近づけます。動作中・停止中は待ちます)", c.pan_zero_target) })
}
pub struct CalibUi { sel: usize, real: String, model: String, edit: String, ask_save: Option<f32> }
impl Default for CalibUi { fn default() -> Self { CalibUi { sel: 0, real: String::new(), model: String::new(), edit: String::new(), ask_save: None } } }
impl CalibUi {
    pub fn show(&mut self, ui: &mut egui::Ui, arm: &Arm, st: &Status, alive: bool) {
        let busy = st.pose.phase == "moving" || st.model.phase == "running";
        let hold = alive && st.state == "HOLD" && !busy;      // トルクが入って止まっている(動かしていない)
        let mpd = if st.calib.mm_per_deg > 0.0 { st.calib.mm_per_deg } else { 4.887 };
        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.heading("1. 姿勢へ移動");
            ui.label("選んだ姿勢へ、制御サーバーがゆっくり(各関節 20°/秒 以下)動かします。順番は 手先を上げる → 土台を回す → 下ろす。着いたらその姿勢で止まります。停止ボタン(スペースキー)ですぐ止まります。画面が 1 秒応答しなくなっても止まります。手のずらしが残っているとき(方策を止めた後など)は断られます。脱力してから使ってください。");
            ui.horizontal(|ui| {
                if self.sel >= st.calib.poses.len() { self.sel = 0; }
                let cur = st.calib.poses.get(self.sel).map_or("(姿勢の一覧が読めません)".to_string(), |p| p.name.clone());
                ui.label("姿勢"); egui::ComboBox::from_id_source("pose").width(240.0).selected_text(cur).show_ui(ui, |ui| for (i, p) in st.calib.poses.iter().enumerate() { ui.selectable_value(&mut self.sel, i, &p.name); });
                let ok = hold && !st.calib.poses.is_empty();
                if ui.add_enabled(ok, egui::Button::new(RichText::new("移動").size(18.0)).min_size(Vec2::new(120.0, 32.0))).on_disabled_hover_text("トルクを入れて止まっている状態(「止まって保持」)で、モデルの実行中でないときに使えます").clicked() { if let Some(p) = st.calib.poses.get(self.sel) { arm.pose_go(&p.name); } }
            });
            if let Some(p) = st.calib.poses.get(self.sel) { ui.label(RichText::new(NAMES.iter().zip(&p.deg).map(|(n, d)| format!("{n} {d:.1}°")).collect::<Vec<_>>().join("  ")).small()); }
            ui.horizontal(|ui| {
                let p = &st.pose;
                match p.phase.as_str() {
                    "moving" => { ui.add(egui::ProgressBar::new(p.progress.clamp(0.0, 1.0)).desired_width(260.0).text(format!("{:.0} %", p.progress * 100.0))); ui.colored_label(AMBER, format!("移動中: 「{}」へ  {}({}/{})  全体で約 {:.0} 秒", p.name, p.stage, p.stage_i + 1, p.n, p.total_s)); }
                    "arrived" => { ui.colored_label(GREEN, RichText::new(format!("着いた: 「{}」(目標との差 最大 {:.1}°)。この姿勢で保持しています", p.name, p.err_deg.unwrap_or(0.0))).strong()); }
                    "stopped" => { ui.colored_label(RED, format!("止まりました: 「{}」へ移動の途中で。{}", p.name, p.msg)); }
                    "error" => { ui.colored_label(RED, format!("移動できませんでした: {}", p.msg)); }
                    _ => { ui.label("移動していません"); }
                }
            });
            ui.separator();
            ui.heading("2. 細かい合わせ");
            ui.label("1 回押すと、その量だけ 1 回動きます(指令を足して、止まって保持)。土台は ±0.1° と ±0.5°、ほかの関節は ±0.5°。");
            egui::Grid::new("nudge").num_columns(8).spacing([12.0, 4.0]).striped(true).show(ui, |ui| {
                for h in ["関節", "指令(度)", "実際(度)", "", "", "", "", ""] { ui.label(RichText::new(h).strong()); } ui.end_row();
                for (i, n) in NAMES.iter().enumerate() {
                    let j = st.joints.get(i).cloned().unwrap_or_default(); ui.label(*n);
                    ui.label(j.cmd.map_or("—".into(), |v| format!("{v:.2}"))); ui.label(j.present.map_or("—".into(), |v| format!("{v:.2}")));
                    let steps: &[f32] = if i == 0 { &[-0.5, -0.1, 0.1, 0.5] } else { &[-0.5, 0.5] };
                    for k in 0..4 { if i != 0 && (k == 1 || k == 2) { ui.label(""); continue; } let d = if i == 0 { steps[k] } else { if k == 0 { -0.5 } else { 0.5 } };
                        if ui.add_enabled(hold, egui::Button::new(format!("{d:+.1}°")).min_size(Vec2::new(64.0, 24.0))).clicked() { arm.nudge(i, d); } }
                    ui.end_row();
                }
            });
            ui.separator();
            ui.heading("3. 原点(土台の零点)の確かめと補正");
            ui.colored_label(AMBER, "原点合わせ(「接続」タブ)をやり直したら、土台の零点を 0 に戻してから測り直してください。原点合わせの零点と、この零点は別のものです。二重に直してしまいます。");
            ui.label(format!("実際の土台の角度 = 見かけの角度 + 零点。上限は ±{:.0}°。腕から見て右が +(土台の角度が増える向き)。土台 1° は棒の所で約 {:.2} mm。", if st.calib.max_deg > 0.0 { st.calib.max_deg } else { 5.0 }, mpd));
            ui.horizontal(|ui| { ui.label("今、制御サーバーが使っている零点"); ui.label(RichText::new(format!("{:+.3}°", st.calib.pan_zero_deg)).strong()); ui.separator(); ui.label("local.toml に保存してある値"); ui.label(RichText::new(format!("{:+.3}°", st.calib.pan_zero_saved)).strong());
                if let Some(m) = zero_note(st) { ui.colored_label(AMBER, m); } });
            egui::Grid::new("zero").num_columns(3).spacing([12.0, 6.0]).show(ui, |ui| {
                ui.label("写真で読んだ「指先と棒の横の差」(mm、右 +)"); ui.add(egui::TextEdit::singleline(&mut self.real).desired_width(80.0)); ui.label("実物"); ui.end_row();
                ui.label("モデルの「指先と棒の横の差」(mm、右 +)"); ui.add(egui::TextEdit::singleline(&mut self.model).desired_width(80.0)); ui.label("モデル"); ui.end_row();
            });
            let both = parse_mm(&self.real).zip(parse_mm(&self.model));
            let prop = both.map(|(r, m)| (r - m, proposal(r, m, mpd)));
            ui.horizontal(|ui| match prop {
                Some((d, p)) => { ui.label(format!("差 = 実物 − モデル = {d:+.1} mm  →  零点の補正の案 = −差 ÷ {mpd:.2} = ")); ui.label(RichText::new(format!("{p:+.3}°")).strong().size(18.0));
                    if p.abs() > st.calib.max_deg.max(5.0) { ui.colored_label(RED, "上限を越えています(土台の取り付けの位置を疑ってください)"); }
                    if ui.button("この案を入れる").clicked() { self.edit = format!("{p:.3}"); } }
                None => { ui.label("2 つの差を入れると、案が出ます(数字だけ。例 +2.5、−3)"); }
            });
            ui.label(RichText::new("案は、今の零点からの補正量です(測った差は、今の零点のもとでの差)。今の零点が 0 のときは、案がそのまま新しい零点。0 でないときは「案 + 今の零点」を保存します。").small());
            ui.horizontal(|ui| { if let Some((_, p)) = prop { if ui.button("案 + 今の零点を入れる").clicked() { self.edit = format!("{:.3}", p + st.calib.pan_zero_deg); } } });
            let quiet = alive && matches!(st.state.as_str(), "OFF" | "HOLD" | "STOPPED") && !busy;
            ui.horizontal(|ui| {
                ui.label("保存する零点(度)"); ui.add(egui::TextEdit::singleline(&mut self.edit).desired_width(90.0));
                let v = parse_mm(&self.edit); let lim = if st.calib.max_deg > 0.0 { st.calib.max_deg } else { 5.0 }; let okv = v.map_or(false, |x| x.abs() <= lim);
                if ui.add_enabled(quiet && okv, egui::Button::new("保存")).on_disabled_hover_text("脱力中か、止まっているとき(動かしていない)だけ。値は ±5° 以内の数").clicked() { self.ask_save = v; }
                if ui.add_enabled(quiet, egui::Button::new("0 に戻す")).on_disabled_hover_text("脱力中か、止まっているときだけ").clicked() { self.edit = "0".into(); self.ask_save = Some(0.0); }
                if !okv && !self.edit.trim().is_empty() { ui.colored_label(RED, "±5° 以内の数を入れてください"); }
            });
            if !quiet { ui.colored_label(AMBER, "保存は、脱力中か止まっているときだけできます(動いている間は使えません)"); }
            if !st.calib.backup.is_empty() { ui.label(RichText::new(format!("直前の保存の写し: config/{}", st.calib.backup)).small()); }
        });
        if let Some(v) = self.ask_save {
            egui::Window::new("零点を保存しますか").collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO).show(ui.ctx(), |ui| {
                ui.label(format!("土台の零点を {v:+.3}° として local.toml に書きます。書く前に local.toml.bak_日時 へ写しを取ります。\n反映は、脱力中ならすぐ、トルクが入って止まっているなら毎秒 0.5° 以下でゆっくり、です(動作中・停止中は待ちます。起動し直しは要りません)。"));
                ui.horizontal(|ui| { if ui.button("保存する").clicked() { arm.save_pan_zero(v); self.ask_save = None; } if ui.button("やめる").clicked() { self.ask_save = None; } });
            });
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 補正の案の符号と大きさ() {
        let k = 0.28_f32 * std::f32::consts::PI / 180.0 * 1000.0; assert!((k - 4.887).abs() < 0.01);
        assert!((proposal(2.0, 0.0, k) + 0.409).abs() < 0.001);      // 実物がモデルより 2 mm 右 → 零点は負(左へ戻す)
        assert!((proposal(-3.0, 0.0, k) - 0.614).abs() < 0.001);     // 実物が左 → 正
        assert!((proposal(5.0, 3.0, k) - proposal(2.0, 0.0, k)).abs() < 1e-6);      // 差 = 実物 − モデル だけで決まる
        assert_eq!(proposal(1.5, 1.5, k), 0.0);
        // 補正後に実物の手が棒へ近づく: 実際の土台 = 見かけ + 零点 なので、手は 零点 × k mm だけ右へ動く。それが −差 になる
        let diff = 4.0_f32; let p = proposal(diff, 0.0, k); assert!((diff + p * k).abs() < 1e-5);
    }
    #[test]
    fn 数の読み取り() { assert_eq!(parse_mm(" +2.5 "), Some(2.5)); assert_eq!(parse_mm("−3"), Some(-3.0)); assert_eq!(parse_mm("a"), None); assert_eq!(parse_mm("nan"), None); assert_eq!(parse_mm(""), None); }
    #[test]
    fn 零点の説明() {
        let mk = |state: &str, ramp: bool, pending: bool| -> Status { serde_json::from_str(&format!(r#"{{"state":"{state}","calib":{{"pan_zero_deg":0.5,"pan_zero_target":2.0,"pan_zero_ramping":{ramp},"pan_zero_rate":0.5,"pan_zero_saved":2.0,"pending":{pending}}}}}"#)).unwrap() };
        assert!(zero_note(&mk("HOLD", false, false)).is_none());
        assert!(zero_note(&mk("HOLD", true, true)).unwrap().contains("近づけています"));
        assert!(zero_note(&mk("MOVING", false, true)).unwrap().contains("次の脱力で効きます"));
        assert!(zero_note(&mk("STOPPED", false, true)).unwrap().contains("次の脱力で効きます"));
        assert!(zero_note(&mk("OFF", false, true)).unwrap().contains("まもなく"));
        let s: Status = serde_json::from_str(r#"{"state":"HOLD","calib":{"pan_zero_deg":0.0,"pending":true}}"#).unwrap(); assert!(zero_note(&s).is_some());      // 古い制御サーバー(新しい欄なし)でも読める
    }
    #[test]
    fn 状態の読み込み() {
        let j = r#"{"state":"HOLD","pose":{"phase":"moving","name":"零(土台 0°)","stage":"回す","stage_i":1,"n":3,"progress":0.5,"total_s":9.5},"calib":{"pan_zero_deg":0.0,"pan_zero_saved":-1.2,"pending":true,"mm_per_deg":4.887,"poses":[{"name":"零(土台 0°)","deg":[0,19.6,51.1,-65.5,93.4,30]}]},"joints":[]}"#;
        let s: Status = serde_json::from_str(j).unwrap(); assert_eq!(s.pose.phase, "moving"); assert_eq!(s.calib.poses.len(), 1); assert!(s.calib.pending); assert_eq!(s.calib.poses[0].deg.len(), 6);
        let s: Status = serde_json::from_str(r#"{"state":"OFF"}"#).unwrap(); assert!(s.calib.poses.is_empty());      // 古い制御サーバーでも読める
    }
}
