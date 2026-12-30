#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]
#![allow(dead_code)]
mod arm; mod calib; mod cam; mod config;
// 元の表示ソフト(security_camera_viewer)から写した部品。中身は変えていない
mod metrics; mod motion_detector; mod protocol; mod serial; mod tcp_connection;
mod overlay; mod ui; mod update; mod view;
fn main() -> eframe::Result<()> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    let o = eframe::NativeOptions { viewport: eframe::egui::ViewportBuilder::default().with_inner_size([1240.0, 860.0]).with_min_inner_size([900.0, 640.0]), ..Default::default() };
    eframe::run_native("SO-101 操作", o, Box::new(|cc| Box::new(ui::App::new(cc))))
}
