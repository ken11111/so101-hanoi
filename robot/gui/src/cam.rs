//! カメラの受信。カメラごとに別のスレッドで動かし、最新の 1 枚だけを画面に渡す
use crate::{config::{kit_dir, CamCfg}, metrics::{SpresenseCameraFpsCalculator, SpresenseFpsCalculator}, motion_detector::{MotionDetectionConfig, MotionDetector}, protocol::*, serial::SerialConnection, tcp_connection::TcpConnection};
use image::RgbaImage;
use std::{fs, io::Write, path::PathBuf, sync::{atomic::{AtomicBool, Ordering::Relaxed}, mpsc, Arc, Mutex}, time::{Duration, Instant, SystemTime, UNIX_EPOCH}};
pub fn unix() -> f64 { SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_secs_f64() }
/// 検出の結果の形(検出のプログラムは後で入れる。今は模擬だけ)
#[derive(Clone, serde::Serialize)]
pub struct Detection { pub camera: String, pub unix: f64, pub piece: String, pub color: String, pub pos_mm: Option<[f32; 3]>, pub tilt_deg: Option<f32>, pub confidence: f32, pub bbox: [f32; 4] }
#[derive(Default, Clone)]
pub struct Stats { pub frames: u64, pub errors: u32, pub fps: f32, pub sp_fps: Option<f32>, pub decode_ms: f32, pub read_ms: Option<f32>, pub jpeg_kb: Option<f32>, pub cam_fps: Option<f32>, pub m: Option<MetricsPacket>, pub motion: bool, pub motion_rate: f32, pub saved: u64, pub save_drop: u64 }
#[derive(Default)]
pub struct Shared { pub img: Option<RgbaImage>, pub new: bool, pub t: Option<Instant>, pub status: String, pub st: Stats, pub tex_ms: f32, pub det: Vec<Detection> }
pub struct Cam { pub cfg: CamCfg, pub s: Arc<Mutex<Shared>>, pub freeze: Arc<AtomicBool>, pub motion: Arc<AtomicBool>, pub detect: Arc<AtomicBool>, pub rec: Arc<Mutex<Option<PathBuf>>>, stop: Arc<AtomicBool>,
    /// (2026-12-13)台座の案内の間、映像の記録をしていなくても、1 秒ごとに加工前の 1 枚を data/stand_live_<id>.jpg に置く(制御サーバーが読む)
    pub live: Arc<AtomicBool> }
impl Drop for Cam { fn drop(&mut self) { self.stop.store(true, Relaxed); } }
struct Sink { live: Arc<AtomicBool>, live_t: Option<Instant>, cfg: CamCfg, s: Arc<Mutex<Shared>>, stop: Arc<AtomicBool>, motion: Arc<AtomicBool>, detect: Arc<AtomicBool>, rec: Arc<Mutex<Option<PathBuf>>>, md: MotionDetector, w: mpsc::SyncSender<(PathBuf, Vec<u8>)>, seq: SpresenseFpsCalculator, cfps: SpresenseCameraFpsCalculator }
impl Cam {
    pub fn start(cfg: CamCfg, rec: Arc<Mutex<Option<PathBuf>>>, ctx: eframe::egui::Context) -> Cam {
        let c = Cam { cfg: cfg.clone(), s: Default::default(), freeze: Default::default(), motion: Default::default(), detect: Default::default(), rec, stop: Default::default(), live: Default::default() };
        let (w, r) = mpsc::sync_channel::<(PathBuf, Vec<u8>)>(60); let s2 = c.s.clone();
        std::thread::spawn(move || for (p, b) in r { let ok = p.parent().map_or(false, |d| fs::create_dir_all(d).is_ok()) && fs::write(&p, &b).is_ok(); let mut s = s2.lock().unwrap(); if ok { s.st.saved += 1 } else { s.st.save_drop += 1 } });
        let k = Sink { live: c.live.clone(), live_t: None, cfg: cfg.clone(), s: c.s.clone(), stop: c.stop.clone(), motion: c.motion.clone(), detect: c.detect.clone(), rec: c.rec.clone(), md: MotionDetector::new(MotionDetectionConfig { enabled: true, ..Default::default() }), w, seq: SpresenseFpsCalculator::new(30), cfps: SpresenseCameraFpsCalculator::new() };
        let fz = c.freeze.clone();
        std::thread::spawn(move || { let mut k = k; match cfg.kind.as_str() { "mock" => mock(&mut k, fz), "webcam" => webcam_loop(&mut k), "spresense_usb" | "spresense_wifi" => spresense(&mut k), _ => k.status("使わない設定です") } });
        // 1 秒ごとに fps を数え、メトリクスの CSV に残す
        let (s, stop, cfg) = (c.s.clone(), c.stop.clone(), c.cfg.clone()); let mut last = 0u64;
        std::thread::spawn(move || while !stop.load(Relaxed) {
            std::thread::sleep(Duration::from_secs(1)); let mut g = s.lock().unwrap(); g.st.fps = (g.st.frames - last) as f32; last = g.st.frames;
            let (st, tex, age) = (g.st.clone(), g.tex_ms, g.t.map(|t| t.elapsed().as_secs_f32())); drop(g); log_metrics(&cfg, &st, tex, age); ctx.request_repaint();
        });
        c
    }
    pub fn age(&self) -> Option<f32> { self.s.lock().unwrap().t.map(|t| t.elapsed().as_secs_f32()) }
}
/// 今の記録のフォルダ(制御サーバーが作ったもの)。画面が設定する
pub static SESSION: Mutex<Option<PathBuf>> = Mutex::new(None);
const HEAD: &str = "timestamp,pc_fps,spresense_fps,frame_count,error_count,decode_time_ms,serial_read_time_ms,texture_upload_time_ms,jpeg_size_kb,spresense_camera_frames,spresense_camera_fps,spresense_usb_packets,action_q_depth,spresense_errors,tcp_avg_send_ms,tcp_max_send_ms,dropped_frames,drop_events,tcp_health_moving_avg_ms,tcp_health_total_spikes";
fn log_metrics(c: &CamCfg, s: &Stats, tex: f32, age: Option<f32>) {
    let Some(d) = SESSION.lock().unwrap().clone() else { return }; if c.kind == "off" { return; }
    let f = |x: Option<f32>| x.map(|v| format!("{v:.2}")).unwrap_or_default(); let u = |g: fn(&MetricsPacket) -> u32| s.m.as_ref().map(|m| g(m).to_string()).unwrap_or_default();
    let wifi = c.kind == "spresense_wifi"; let w = |x: String| if wifi { x } else { String::new() };
    let row = [format!("{:.3}", unix()), f(Some(s.fps)), f(s.sp_fps), s.frames.to_string(), s.errors.to_string(), f(Some(s.decode_ms)), f(s.read_ms), f(Some(tex)), f(s.jpeg_kb), u(|m| m.camera_frames), f(s.cam_fps), u(|m| m.usb_packets), u(|m| m.action_q_depth), u(|m| m.errors),
        w(f(s.m.as_ref().map(|m| m.tcp_avg_send_us as f32 / 1000.0))), w(f(s.m.as_ref().map(|m| m.tcp_max_send_us as f32 / 1000.0))), u(|m| m.dropped_frames), u(|m| m.drop_events), w(u(|m| m.tcp_health_moving_avg_ms)), w(u(|m| m.tcp_health_total_spikes))].join(",");
    let _ = fs::create_dir_all(&d);
    for (n, h, r) in [(format!("metrics_{}.csv", c.id), HEAD.to_string(), row), (format!("age_{}.csv", c.id), "timestamp,age_s,kind".into(), format!("{:.3},{},{}", unix(), f(age), c.kind))] {
        let p = d.join(n); let new = !p.exists();
        if let Ok(mut o) = fs::OpenOptions::new().create(true).append(true).open(p) { if new { let _ = writeln!(o, "{h}"); } let _ = writeln!(o, "{r}"); }
    }
}
impl Sink {
    fn run(&self) -> bool { !self.stop.load(Relaxed) }
    fn status(&self, m: &str) { self.s.lock().unwrap().status = m.into(); }
    fn err(&self, m: &str) { let mut s = self.s.lock().unwrap(); s.st.errors += 1; s.status = m.into(); }
    fn wait(&self, sec: f32) { let t = Instant::now(); while self.run() && t.elapsed().as_secs_f32() < sec { std::thread::sleep(Duration::from_millis(50)); } }
    fn jpeg(&mut self, b: Vec<u8>, seq: Option<u32>, read_ms: Option<f32>) {
        let t = Instant::now();
        let img = match image::load_from_memory_with_format(&b, image::ImageFormat::Jpeg) { Ok(i) => i.to_rgba8(), Err(_) => return self.err("画像が壊れています") };
        let fps = seq.map(|q| self.seq.update(q)); let ms = t.elapsed().as_secs_f32() * 1e3;
        { let mut s = self.s.lock().unwrap(); s.st.decode_ms = ms; s.st.jpeg_kb = Some(b.len() as f32 / 1024.0); s.st.read_ms = read_ms; s.st.sp_fps = fps.or(s.st.sp_fps); }
        self.frame(img, Some(b));
    }
    fn frame(&mut self, img: RgbaImage, jpeg: Option<Vec<u8>>) {
        // 加工前の画像を残す
        let live = self.live.load(Relaxed) && self.live_t.map_or(true, |t| t.elapsed() >= Duration::from_secs(1));
        let rec = self.rec.lock().unwrap().clone();
        if rec.is_some() || live {
            let b = jpeg.or_else(|| { let mut v = std::io::Cursor::new(vec![]); let rgb = image::DynamicImage::ImageRgba8(img.clone()).to_rgb8(); rgb.write_to(&mut v, image::ImageOutputFormat::Jpeg(90)).ok().map(|_| v.into_inner()) });
            if let (true, Some(b)) = (live, b.as_ref()) {      // 書きかけを読まれないように、別の名前で書いてから名前を変える
                self.live_t = Some(Instant::now()); let d = crate::config::kit_dir().join("data"); let f = d.join(format!("stand_live_{}.jpg", self.cfg.id)); let t = f.with_extension("part");
                let _ = fs::create_dir_all(&d).and_then(|_| fs::write(&t, b)).and_then(|_| fs::rename(&t, &f));
            }
            if let (Some(d), Some(b)) = (rec, b) { if self.w.try_send((d.join(&self.cfg.id).join(format!("{:.0}.jpg", unix() * 1e3)), b)).is_err() { self.s.lock().unwrap().st.save_drop += 1; } }
        }
        let mo = if self.motion.load(Relaxed) { Some((self.md.detect(&img), self.md.stats().detection_rate)) } else { None };
        let mut img = match self.cfg.rotate { 90 => image::imageops::rotate90(&img), 180 => image::imageops::rotate180(&img), 270 => image::imageops::rotate270(&img), _ => img };
        if self.cfg.flip_h { image::imageops::flip_horizontal_in_place(&mut img); } if self.cfg.flip_v { image::imageops::flip_vertical_in_place(&mut img); }
        // 検出の差し込み口(今は模擬)
        let det = if self.detect.load(Relaxed) { let x = (unix() % 6.0 / 6.0) as f32 * 0.6; vec![Detection { camera: self.cfg.id.clone(), unix: unix(), piece: "小".into(), color: "模擬".into(), pos_mm: None, tilt_deg: Some(1.2), confidence: 0.9, bbox: [x, 0.5, 0.15, 0.2] }] } else { vec![] };
        let mut s = self.s.lock().unwrap(); if let Some((a, r)) = mo { s.st.motion = a; s.st.motion_rate = r; }
        s.img = Some(img); s.new = true; s.t = Some(Instant::now()); s.st.frames += 1; s.status.clear(); s.det = det;
    }
}
fn mock(k: &mut Sink, freeze: Arc<AtomicBool>) {
    let hand = k.cfg.id == "cam1"; let dt = if hand { 200 } else { 33 }; let mut n = 0u32; let mut t = Instant::now();
    if !hand { if let Some(b) = std::env::var_os("SO101_MOCK_CAM2").and_then(|p| fs::read(p).ok()) {      // (T91)試し用: 模擬の cam2 を、この 1 枚(jpg)の繰り返しにする
        while k.run() { k.jpeg(b.clone(), None, None); t += Duration::from_millis(dt); std::thread::sleep(t.saturating_duration_since(Instant::now())); } return; } }
    while k.run() {
        if freeze.load(Relaxed) { k.status("模擬の映像を止めています"); std::thread::sleep(Duration::from_millis(50)); t = Instant::now(); continue; }
        let (w, h) = (640u32, 480u32); let bx = (n * if hand { 20 } else { 4 }) % w;
        let img = RgbaImage::from_fn(w, h, |x, y| { let g = if (x / 40 + y / 40) % 2 == 0 { 70 } else { 90 }; if x.abs_diff(bx) < 6 { image::Rgba([240, 180, 40, 255]) } else if hand { image::Rgba([g, g, g + 30, 255]) } else { image::Rgba([g, g + 25, g, 255]) } });
        let mut v = std::io::Cursor::new(vec![]); let _ = image::DynamicImage::ImageRgba8(img).to_rgb8().write_to(&mut v, image::ImageOutputFormat::Jpeg(85));
        k.jpeg(v.into_inner(), None, None); n += 1; t += Duration::from_millis(dt); std::thread::sleep(t.saturating_duration_since(Instant::now()));
    }
}
enum Conn { Usb(SerialConnection), Wifi(TcpConnection, Vec<u8>) }
impl Conn {
    fn read(&mut self) -> std::io::Result<Packet> {
        match self {
            Conn::Usb(c) => c.read_packet(),
            Conn::Wifi(c, b) => { let n = c.read_packet(b)?; let d = &b[..n]; match u32::from_le_bytes([d[0], d[1], d[2], d[3]]) { SYNC_WORD => MjpegPacket::parse(d).map(Packet::Mjpeg), MJPEG_BATCH_SYNC_WORD => BatchPacket::parse(d).map(Packet::Batch), _ => MetricsPacket::parse(d).map(Packet::Metrics) } }
        }
    }
}
fn spresense(k: &mut Sink) {
    while k.run() {
        k.status("接続中"); let a = k.cfg.address.trim().to_string();
        let c = if k.cfg.kind == "spresense_usb" { (if a.is_empty() { SerialConnection::auto_detect() } else { SerialConnection::open(&a, 115200) }).map(Conn::Usb) }
            else if a.is_empty() { k.status("カメラのタブで、Spresense の IP アドレスを入れてください"); k.wait(2.0); continue } else { TcpConnection::new(&a, 8888).map(|c| Conn::Wifi(c, vec![0; 400_000])) };
        let mut c = match c { Ok(c) => c, Err(e) => { k.err(&format!("つながりません: {e}")); k.wait(3.0); continue } };
        let mut bad = 0;
        while k.run() {
            let t = Instant::now();
            match c.read() {
                Ok(p) => { bad = 0; let ms = t.elapsed().as_secs_f32() * 1e3; match p {
                    Packet::Mjpeg(p) => k.jpeg(p.jpeg_data, Some(p.header.sequence), Some(ms)),
                    Packet::Batch(b) => for f in b.frames { k.jpeg(f.jpeg_data, Some(f.metadata.frame_sequence), Some(ms)) },
                    Packet::Metrics(m) => { let f = k.cfps.update(m.timestamp_ms, m.camera_frames); let mut s = k.s.lock().unwrap(); s.st.cam_fps = Some(f); s.st.m = Some(m); }
                } }
                Err(e) if matches!(e.kind(), std::io::ErrorKind::InvalidData) && bad < 200 => { bad += 1; k.s.lock().unwrap().st.errors += 1; }
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut && bad < 10 => { bad += 1; k.status("映像を待っています"); }
                Err(e) => { k.err(&format!("切れました: {e}")); break }
            }
        }
        k.wait(2.0);
    }
}
#[cfg(windows)]
pub fn list_webcams() -> Vec<String> { nokhwa::query(nokhwa::utils::ApiBackend::MediaFoundation).map(|v| v.iter().map(|c| format!("{}: {}", c.index(), c.human_name())).collect()).unwrap_or_default() }
#[cfg(not(windows))]
pub fn list_webcams() -> Vec<String> { vec![] }
#[cfg(not(windows))]
fn webcam_loop(k: &mut Sink) { k.status("Web カメラは Windows 版で使えます"); }
#[cfg(windows)]
fn webcam_loop(k: &mut Sink) {
    use nokhwa::{pixel_format::RgbFormat, utils::{CameraIndex, FrameFormat, RequestedFormat, RequestedFormatType, Resolution, CameraFormat}, Camera};
    while k.run() {
        k.status("接続中"); let i: u32 = k.cfg.address.split(':').next().and_then(|s| s.trim().parse().ok()).unwrap_or(0);
        let r = (|| { let want = RequestedFormat::new::<RgbFormat>(RequestedFormatType::Closest(CameraFormat::new(Resolution::new(1280, 720), FrameFormat::MJPEG, 30))); let mut c = Camera::new(CameraIndex::Index(i), want).or_else(|_| Camera::new(CameraIndex::Index(i), RequestedFormat::new::<RgbFormat>(RequestedFormatType::AbsoluteHighestFrameRate)))?; c.open_stream()?; Ok::<_, nokhwa::NokhwaError>(c) })();
        let mut c = match r { Ok(c) => c, Err(e) => { k.err(&format!("Web カメラが開けません: {e}")); k.wait(3.0); continue } };
        let mut bad = 0;
        while k.run() && bad < 30 {
            let b = match c.frame() { Ok(b) => b, Err(e) => { bad += 1; k.err(&format!("読めません: {e}")); std::thread::sleep(Duration::from_millis(30)); continue } };
            if b.source_frame_format() == FrameFormat::MJPEG { bad = 0; k.jpeg(b.buffer().to_vec(), None, None); continue }
            let t = Instant::now();
            match b.decode_image::<RgbFormat>() {
                Ok(i) => { bad = 0; let (w, h) = (i.width(), i.height()); let mut v = Vec::with_capacity((w * h * 4) as usize); for p in i.into_raw().chunks_exact(3) { v.extend_from_slice(&[p[0], p[1], p[2], 255]); } k.s.lock().unwrap().st.decode_ms = t.elapsed().as_secs_f32() * 1e3; if let Some(im) = RgbaImage::from_raw(w, h, v) { k.frame(im, None); } }
                Err(e) => { bad += 1; k.err(&format!("読めません: {e}")); }
            }
        }
        k.wait(2.0);
    }
}
pub fn rec_root() -> PathBuf { SESSION.lock().unwrap().clone().unwrap_or_else(|| kit_dir().join("data").join("no_session")) }
