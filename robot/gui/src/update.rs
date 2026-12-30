//! (T25)「更新」の画面。ほかの PC から送り込まれた更新は、制御サーバーが「置いておく」だけ。ここで中身を見て、人が「入れる」を押したときだけ入る。入れた更新は「元へ戻す」で戻せる
use crate::arm::{Arm, DiffItem, Status};
use eframe::egui::{self, Color32, RichText, Vec2};
const RED: Color32 = Color32::from_rgb(198, 40, 40); const GREEN: Color32 = Color32::from_rgb(46, 125, 50); const AMBER: Color32 = Color32::from_rgb(178, 106, 0);
pub fn show_val(v: &serde_json::Value) -> String { if v.is_null() { "(なし)".into() } else { v.to_string() } }
/// 設定の変更 1 行: 「キー: 前の値 → 新しい値」
pub fn diff_line(d: &DiffItem) -> String { format!("{}: {} → {}{}", d.key, show_val(&d.before), show_val(&d.after), if d.restart { "   ※起動し直すと効く" } else { "" }) }
/// 入れてよい状態か(動いている間は不可)。サーバーも同じ決まりで断る
pub fn can_apply(st: &Status) -> bool { matches!(st.state.as_str(), "OFF" | "HOLD" | "STOPPED") && st.model.phase != "running" && st.pose.phase != "moving" }
#[derive(Default)]
pub struct UpdateUi { ask: Option<(&'static str, String)> }
impl UpdateUi {
    pub fn show(&mut self, ui: &mut egui::Ui, arm: &Arm, st: &Status, alive: bool) {
        let u = &st.update; let ok = alive && can_apply(st);
        ui.heading("更新(ほかの PC から送り込まれたもの)");
        ui.label(format!("今の版: {}   受け取る口: {}", if st.built.is_empty() { "(不明)" } else { st.built.as_str() }, if u.open { "開いている" } else { "閉じている(local.toml に [update] key が無い)" }));
        ui.label("送り込まれた更新は、ここに置かれるだけです。中身を見て、「入れる」を押したときだけ入ります。腕が脱力か止まっているとき(動かしていない)だけ入れられます。");
        if u.restart.iter().any(|x| x == "code") { ui.colored_label(RED, RichText::new("プログラムを入れました。制御サーバーと画面を起動し直すまで、トルクを入れる・モデルの準備と開始・姿勢への移動はできません(古いプログラムと新しいファイルが混ざらないため)").strong()); }
        if !u.restart.is_empty() { ui.colored_label(AMBER, format!("起動し直すと効くもの: {}。制御サーバーと画面を起動し直してください(start.bat)", u.restart.join("、"))); }
        if !u.msg.is_empty() { ui.label(RichText::new(format!("直前の結果: {}", u.msg)).small()); }
        ui.separator();
        egui::ScrollArea::vertical().show(ui, |ui| {
            if u.pending.is_empty() { ui.label("置いてある更新はありません"); }
            for p in &u.pending {
                ui.group(|ui| {
                    ui.colored_label(AMBER, RichText::new(format!("更新があります: {}  ({})", if p.kind == "config" { "設定の変更" } else if p.kind == "code" { "プログラムの更新" } else { "読めない包み" }, p.id)).strong());
                    if !p.note.is_empty() { ui.label(format!("メモ: {}", p.note)); }
                    if p.kind == "config" { for d in &p.diff { ui.label(diff_line(d)); } }
                    else if p.kind == "code" {
                        ui.label(format!("版: 今 {} → {}(包みが入れてよい前の版: {})", p.now, p.to, p.from_built.join("、")));
                        ui.label(format!("変わるファイル {} 個、消すファイル {} 個", p.files.len(), p.delete.len()));
                        egui::CollapsingHeader::new("ファイルの一覧").id_source(&p.id).show(ui, |ui| { for f in &p.files { ui.label(format!("変わる  {f}")); } for f in &p.delete { ui.label(format!("消す  {f}")); } });
                        if !p.from_built.contains(&p.now) { ui.colored_label(RED, "今の版が、入れてよい前の版に入っていません。入れられません"); }
                    }
                    ui.horizontal(|ui| {
                        if ui.add_enabled(ok, egui::Button::new(RichText::new("入れる").strong()).min_size(Vec2::new(120.0, 28.0))).on_disabled_hover_text("腕が脱力か止まっているとき(動かしていない)だけ").clicked() { self.ask = Some(("apply", p.id.clone())); }
                        if ui.add_enabled(alive, egui::Button::new("捨てる")).clicked() { self.ask = Some(("discard", p.id.clone())); }
                    });
                });
            }
            ui.separator(); ui.heading("入れた更新");
            if u.applied.is_empty() { ui.label("まだありません"); }
            for a in u.applied.iter().rev() {
                ui.group(|ui| {
                    ui.label(format!("{}  {}  ({})", a.at, if a.kind == "config" { "設定の変更" } else { "プログラムの更新" }, a.id));
                    if a.kind == "config" { for d in &a.diff { ui.label(diff_line(d)); } } else { ui.label(format!("ファイル {} 個 → 版 {}", a.files, a.to)); if !a.staged.is_empty() { ui.colored_label(AMBER, format!("使われていて置き換えられなかった {} 個は、起動し直すときに置き換わります", a.staged.len())); } }
                    if !a.undone.is_empty() { ui.colored_label(GREEN, format!("元へ戻した: {}", a.undone)); if a.can_reapply && ui.add_enabled(alive, egui::Button::new("もう一度入れる")).on_hover_text("この更新を、置いてある更新に戻します。内容を見て、「入れる」を押したときに入ります").clicked() { self.ask = Some(("reapply", a.id.clone())); } }
                    else if ui.add_enabled(ok, egui::Button::new("元へ戻す")).on_disabled_hover_text("腕が脱力か止まっているときだけ").clicked() { self.ask = Some(("undo", a.id.clone())); }
                });
            }
        });
        if let Some((path, id)) = self.ask.clone() {
            let (t, m) = match path { "apply" => ("更新を入れますか", "入れる前に、変わるファイル(または local.toml)の写しを取ります。入れた後は「元へ戻す」で戻せます。プログラムの更新は、入れた後に制御サーバーと画面の起動し直しが要ります。"), "undo" => ("元へ戻しますか", "入れる前の状態へ戻します。"), "reapply" => ("もう一度置きますか", "戻した更新を、置いてある更新に戻します。まだ入りません。内容を見て、「入れる」を押したときに入ります(ハッシュ・前の版・値の範囲の確かめは、今までと同じ)。"), _ => ("捨てますか", "この更新を、入れずに捨てます。") };
            egui::Window::new(t).collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO).show(ui.ctx(), |ui| {
                ui.label(m); ui.horizontal(|ui| { if ui.button("はい").clicked() { arm.update_do(path, &id); self.ask = None; } if ui.button("やめる").clicked() { self.ask = None; } });
            });
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 状態の読み込みと表示() {
        let j = r#"{"state":"HOLD","built":"2026-12-14 15:16","update":{"open":true,"pending":[{"id":"20261215_100000_abcdef01","kind":"config","note":"試し","diff":[{"key":"place.z_lift_mm","before":5.0,"after":9.0,"restart":true},{"key":"place.shift_mm","before":null,"after":{"ring_l":1.0},"restart":false}]},{"id":"x","kind":"code","from_built":["a"],"to":"b","now":"a","files":["app/server/a.py"],"delete":[]}],"applied":[{"id":"y","kind":"code","can_reapply":true,"at":"t","undone":"x","files":3,"staged":[]}],"restart":["code"],"msg":"m"}}"#;
        let s: Status = serde_json::from_str(j).unwrap(); assert!(s.update.open); assert_eq!(s.update.pending.len(), 2); assert_eq!(s.update.applied[0].files, 3); assert!(s.update.applied[0].can_reapply);
        assert_eq!(diff_line(&s.update.pending[0].diff[0]), "place.z_lift_mm: 5.0 → 9.0   ※起動し直すと効く"); assert_eq!(diff_line(&s.update.pending[0].diff[1]), "place.shift_mm: (なし) → {\"ring_l\":1.0}");
        assert!(can_apply(&s)); let s2: Status = serde_json::from_str(r#"{"state":"MOVING"}"#).unwrap(); assert!(!can_apply(&s2));
        let s3: Status = serde_json::from_str(r#"{"state":"HOLD","pose":{"phase":"moving"}}"#).unwrap(); assert!(!can_apply(&s3)); let s4: Status = serde_json::from_str(r#"{"state":"HOLD","model":{"phase":"running"}}"#).unwrap(); assert!(!can_apply(&s4));
        let old: Status = serde_json::from_str(r#"{"state":"OFF"}"#).unwrap(); assert!(!old.update.open && old.update.pending.is_empty());      // 古い制御サーバー
    }
}
