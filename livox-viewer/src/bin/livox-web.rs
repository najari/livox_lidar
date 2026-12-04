//! livox-web: serves the browser viewer and bridges the lidar's UDP packets to it.
//!
//! Browsers cannot open UDP sockets, so this program receives the Mid-360's point (56301),
//! IMU (56401) and state push (56201) packets and forwards them unchanged over a
//! WebSocket (`/ws`, framing in `wire`). It also serves the wasm build (web/dist), the
//! LVX2 recordings and samples (`/files/NAME`) and `/api/info`.
//!
//!   livox-web [--sim] [--lidar-ip IP] [--host-ip IP] [--port 8080] [--lan] [--no-open]
//!
//! Default address 127.0.0.1 (this PC only); `--lan` listens on all interfaces so other
//! computers on the network can watch. Uses the same UDP ports as the desktop viewer and
//! Livox Viewer 2, so only one of them can run at a time.

use std::io::{Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use crossbeam_channel::{bounded, unbounded, Receiver, Sender, TrySendError};
use livox_viewer::config::{self, Config};
use livox_viewer::device::{ControlClient, STATUS_KEYS};
use livox_viewer::protocol as p;
use livox_viewer::sim::FakeLidar;
use livox_viewer::source::{bind_error, udp_socket};
use livox_viewer::wire::{self, BridgeInfo, FileEntry, Notice};
use tungstenite::Message;

struct Args {
    sim: bool,
    lidar_ip: Ipv4Addr,
    host_ip: Ipv4Addr,
    port: u16,
    lan: bool,
    open: bool,
    dist: PathBuf,
    record_dir: PathBuf,
}

fn parse_args() -> Args {
    let cfg = Config::load(&config::default_path());
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let mut a = Args {
        sim: false,
        lidar_ip: cfg.lidar_ip,
        host_ip: cfg.host_ip,
        port: 8080,
        lan: false,
        open: true,
        dist: root.join("web").join("dist"),
        record_dir: if cfg.record_dir.is_empty() { root.join("recordings") } else { PathBuf::from(&cfg.record_dir) },
    };
    let mut it = std::env::args().skip(1);
    while let Some(k) = it.next() {
        let mut val = || it.next().unwrap_or_else(|| usage(&format!("{k}에 값이 필요합니다")));
        match k.as_str() {
            "--sim" => a.sim = true,
            "--lidar-ip" => a.lidar_ip = val().parse().unwrap_or_else(|_| usage("라이다 IP 형식 오류")),
            "--host-ip" => a.host_ip = val().parse().unwrap_or_else(|_| usage("PC IP 형식 오류")),
            "--port" => a.port = val().parse().unwrap_or_else(|_| usage("포트 형식 오류")),
            "--dist" => a.dist = PathBuf::from(val()),
            "--lan" => a.lan = true,
            "--no-open" => a.open = false,
            "-h" | "--help" => usage(""),
            other => usage(&format!("알 수 없는 옵션: {other}")),
        }
    }
    if a.sim {
        a.lidar_ip = Ipv4Addr::LOCALHOST;
        a.host_ip = Ipv4Addr::LOCALHOST;
    }
    a
}

fn usage(err: &str) -> ! {
    if !err.is_empty() {
        eprintln!("{err}");
    }
    eprintln!("사용법: livox-web [--sim] [--lidar-ip IP] [--host-ip IP] [--port 8080] [--lan] [--no-open] [--dist DIR]");
    std::process::exit(2)
}

/// Everything the HTTP threads need.
struct Hub {
    clients: Mutex<Vec<Sender<Arc<Vec<u8>>>>>,
    info: BridgeInfo,
    dist: PathBuf,
    file_dirs: Vec<(String, PathBuf)>,
    errors: Mutex<Vec<String>>,
    sent_bytes: AtomicU64,
}

fn main() {
    let args = parse_args();
    let _sim = args.sim.then(|| FakeLidar::start().unwrap_or_else(|e| fail(&format!("가상 라이다 시작 실패: {e}"))));

    // UDP receive -> one channel -> batched WebSocket messages
    let push_bind = if args.sim { Ipv4Addr::LOCALHOST } else { Ipv4Addr::UNSPECIFIED };
    let point = udp_socket(args.host_ip, p::HOST_POINT_PORT, false).unwrap_or_else(|e| fail(&bind_error(args.host_ip, p::HOST_POINT_PORT, e).0));
    let imu = udp_socket(args.host_ip, p::HOST_IMU_PORT, false).unwrap_or_else(|e| fail(&bind_error(args.host_ip, p::HOST_IMU_PORT, e).0));
    let push = udp_socket(push_bind, p::HOST_PUSH_PORT, true).ok();
    let (tx, rx) = unbounded::<(u8, Vec<u8>)>();
    let stop = Arc::new(AtomicBool::new(false));
    for (sock, kind) in [(Some(point), wire::KIND_POINT), (Some(imu), wire::KIND_IMU), (push, wire::KIND_PUSH)] {
        let Some(sock) = sock else { continue };
        let (tx, stop, lidar) = (tx.clone(), stop.clone(), args.lidar_ip);
        std::thread::spawn(move || {
            let mut buf = [0u8; 2048];
            while !stop.load(Ordering::Relaxed) {
                let Ok(n) = sock.recv(&mut buf) else { continue };
                if kind == wire::KIND_PUSH && !push_from(&buf[..n], lidar) {
                    continue; // another lidar on the network
                }
                let _ = tx.send((kind, buf[..n].to_vec()));
            }
        });
    }
    // The real lidar pushes state by broadcast once a second; also ask it now and then,
    // so the page shows serial number and firmware right away.
    {
        let (tx, lidar, host) = (tx.clone(), args.lidar_ip, args.host_ip);
        std::thread::spawn(move || {
            let Ok(ctl) = ControlClient::new(lidar, host) else { return };
            let mut seq = 1u32;
            loop {
                if let Ok(kv) = ctl.query(STATUS_KEYS) {
                    seq = seq.wrapping_add(1);
                    let _ = tx.send((wire::KIND_PUSH, p::build_frame(p::CMD_PUSH, &p::encode_kv(&kv), seq, 0, 0)));
                }
                std::thread::sleep(Duration::from_secs(10));
            }
        });
    }

    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let file_dirs = vec![("recordings".to_string(), args.record_dir.clone()), ("samples".to_string(), root.join("..").join("samples"))];
    let hub = Arc::new(Hub {
        clients: Mutex::new(Vec::new()),
        info: BridgeInfo { lidar_ip: args.lidar_ip.to_string(), host_ip: args.host_ip.to_string(), sim: args.sim, files: Vec::new() },
        dist: args.dist.clone(),
        file_dirs,
        errors: Mutex::new(Vec::new()),
        sent_bytes: AtomicU64::new(0),
    });
    {
        let hub = hub.clone();
        std::thread::spawn(move || fan_out(rx, hub));
    }

    let bind = if args.lan { Ipv4Addr::UNSPECIFIED } else { Ipv4Addr::LOCALHOST };
    let listener = TcpListener::bind((bind, args.port)).unwrap_or_else(|e| fail(&format!("{bind}:{} 를 열 수 없습니다 ({e}). --port 로 다른 포트를 고르세요.", args.port)));
    let url = format!("http://127.0.0.1:{}/", args.port);
    if !args.dist.join("index.html").exists() {
        eprintln!("경고: {} 에 웹 빌드가 없습니다. web\\build.ps1 을 먼저 실행하세요.", args.dist.display());
    }
    println!("Livox 웹 뷰어 브리지");
    println!("  라이다 {} → PC {}{}", args.lidar_ip, args.host_ip, if args.sim { " (가상 라이다)" } else { "" });
    println!("  브라우저에서 {url} 을 여세요{}", if args.lan { " (같은 네트워크의 다른 PC는 이 PC의 IP로 접속)" } else { "" });
    println!("  끝내려면 이 창을 닫으세요.");
    if args.open {
        let _ = std::process::Command::new("cmd").args(["/C", "start", "", &url]).spawn();
    }
    {
        let hub = hub.clone();
        std::thread::spawn(move || {
            let mut last = 0;
            loop {
                std::thread::sleep(Duration::from_secs(5));
                let n = hub.clients.lock().unwrap().len();
                let b = hub.sent_bytes.load(Ordering::Relaxed);
                if n > 0 {
                    println!("  브라우저 {n}개 연결 · {:.1} MB/s", (b - last) as f64 / 5.0 / 1e6);
                }
                last = b;
            }
        });
    }
    for stream in listener.incoming().flatten() {
        let hub = hub.clone();
        std::thread::spawn(move || {
            if let Err(e) = handle(stream, &hub) {
                hub.errors.lock().unwrap().push(e.to_string());
            }
        });
    }
}

fn fail(msg: &str) -> ! {
    eprintln!("오류: {msg}");
    // keep a double-clicked console window open long enough to read
    std::thread::sleep(Duration::from_secs(15));
    std::process::exit(1)
}

fn push_from(pkt: &[u8], lidar: Ipv4Addr) -> bool {
    let Ok(f) = p::parse_frame(pkt, true) else { return false };
    if f.cmd_id != p::CMD_PUSH {
        return false;
    }
    let Ok(kv) = p::decode_push(&f.data) else { return false };
    match p::kv_get(&kv, p::KEY_LIDAR_IPCFG).and_then(p::LidarIpCfg::decode) {
        Some(cfg) => cfg.ip == lidar,
        None => true,
    }
}

/// Batch packets into one message every ~16 ms and hand it to every client.
/// A client that falls behind loses messages instead of growing a queue.
fn fan_out(rx: Receiver<(u8, Vec<u8>)>, hub: Arc<Hub>) {
    let mut buf = Vec::with_capacity(64 << 10);
    let mut last = Instant::now();
    loop {
        match rx.recv_timeout(Duration::from_millis(16)) {
            Ok((kind, pkt)) => wire::push_record(&mut buf, kind, &pkt),
            Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
            Err(_) => return,
        }
        if !buf.is_empty() && last.elapsed() >= Duration::from_millis(16) {
            let msg = Arc::new(std::mem::take(&mut buf));
            let mut clients = hub.clients.lock().unwrap();
            clients.retain(|c| !matches!(c.try_send(msg.clone()), Err(TrySendError::Disconnected(_))));
            last = Instant::now();
        }
    }
}

fn handle(mut stream: TcpStream, hub: &Hub) -> std::io::Result<()> {
    stream.set_read_timeout(Some(Duration::from_secs(10)))?;
    // Look at the request head without consuming it: a WebSocket upgrade is handed to
    // tungstenite as is, anything else is answered here.
    let mut head = vec![0u8; 8192];
    let mut n;
    let started = Instant::now();
    loop {
        n = stream.peek(&mut head)?;
        if n == 0 {
            return Ok(());
        }
        if head[..n].windows(4).any(|w| w == b"\r\n\r\n") || n == head.len() || started.elapsed() > Duration::from_secs(5) {
            break;
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    let text = String::from_utf8_lossy(&head[..n]).into_owned();
    let first = text.lines().next().unwrap_or("");
    let mut parts = first.split_whitespace();
    let (method, target) = (parts.next().unwrap_or(""), parts.next().unwrap_or("/"));
    let path = target.split('?').next().unwrap_or("/");
    let upgrade = text.lines().any(|l| l.to_ascii_lowercase().starts_with("upgrade:") && l.to_ascii_lowercase().contains("websocket"));
    if path == "/ws" && upgrade {
        return serve_ws(stream, hub);
    }
    // consume the head we answered
    let end = text.find("\r\n\r\n").map(|i| i + 4).unwrap_or(n);
    let mut sink = vec![0u8; end];
    stream.read_exact(&mut sink)?;
    if method != "GET" && method != "HEAD" {
        return respond(&mut stream, "405 Method Not Allowed", "text/plain", b"GET only");
    }
    match path {
        "/api/info" => {
            let mut info = hub.info.clone();
            info.files = list_files(&hub.file_dirs);
            respond(&mut stream, "200 OK", "application/json", serde_json::to_string(&info).unwrap().as_bytes())
        }
        p if p.starts_with("/files/") => {
            let name = percent_decode(&p["/files/".len()..]);
            match find_file(&hub.file_dirs, &name) {
                Some(f) => send_file(&mut stream, &f, "application/octet-stream", method == "HEAD"),
                None => respond(&mut stream, "404 Not Found", "text/plain", "파일 없음".as_bytes()),
            }
        }
        p => {
            let rel = if p == "/" { "index.html" } else { p.trim_start_matches('/') };
            if rel.contains("..") || rel.contains('\\') || rel.contains(':') {
                return respond(&mut stream, "400 Bad Request", "text/plain", b"bad path");
            }
            let f = hub.dist.join(rel);
            if f.is_file() {
                send_file(&mut stream, &f, content_type(&f), method == "HEAD")
            } else {
                respond(&mut stream, "404 Not Found", "text/plain", b"not found")
            }
        }
    }
}

fn serve_ws(stream: TcpStream, hub: &Hub) -> std::io::Result<()> {
    stream.set_read_timeout(None)?;
    stream.set_nodelay(true)?;
    let mut ws = tungstenite::accept(stream).map_err(|e| std::io::Error::other(e.to_string()))?;
    let hello = Notice::Hello { lidar_ip: hub.info.lidar_ip.clone(), host_ip: hub.info.host_ip.clone(), sim: hub.info.sim };
    let send = |ws: &mut tungstenite::WebSocket<TcpStream>, m: Message| ws.send(m).map_err(|e| std::io::Error::other(e.to_string()));
    send(&mut ws, Message::Text(serde_json::to_string(&hello).unwrap().into()))?;
    let (tx, rx) = bounded::<Arc<Vec<u8>>>(64); // ~1 s of messages
    hub.clients.lock().unwrap().push(tx);
    // Writing fails once the browser goes away; that ends this thread and drops the receiver.
    while let Ok(msg) = rx.recv() {
        hub.sent_bytes.fetch_add(msg.len() as u64, Ordering::Relaxed);
        send(&mut ws, Message::Binary(msg.as_ref().clone().into()))?;
    }
    Ok(())
}

fn respond(s: &mut TcpStream, status: &str, ctype: &str, body: &[u8]) -> std::io::Result<()> {
    write!(s, "HTTP/1.1 {status}\r\nContent-Type: {ctype}\r\nContent-Length: {}\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n", body.len())?;
    s.write_all(body)
}

fn send_file(s: &mut TcpStream, f: &Path, ctype: &str, head_only: bool) -> std::io::Result<()> {
    let mut file = std::fs::File::open(f)?;
    let len = file.metadata()?.len();
    write!(s, "HTTP/1.1 200 OK\r\nContent-Type: {ctype}\r\nContent-Length: {len}\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n")?;
    if !head_only {
        std::io::copy(&mut file, s)?;
    }
    Ok(())
}

fn content_type(f: &Path) -> &'static str {
    match f.extension().and_then(|e| e.to_str()).unwrap_or("") {
        "html" => "text/html; charset=utf-8",
        "js" => "text/javascript; charset=utf-8",
        "wasm" => "application/wasm",
        "css" => "text/css",
        "png" => "image/png",
        "ico" => "image/x-icon",
        "txt" => "text/plain; charset=utf-8",
        _ => "application/octet-stream",
    }
}

fn list_files(dirs: &[(String, PathBuf)]) -> Vec<FileEntry> {
    let mut out = Vec::new();
    for (folder, dir) in dirs {
        let Ok(rd) = std::fs::read_dir(dir) else { continue };
        let mut v: Vec<FileEntry> = rd
            .flatten()
            .filter(|e| e.path().extension().is_some_and(|x| x.eq_ignore_ascii_case("lvx2")))
            .map(|e| FileEntry { name: e.file_name().to_string_lossy().into_owned(), size: e.metadata().map(|m| m.len()).unwrap_or(0), folder: folder.clone() })
            .collect();
        v.sort_by(|a, b| b.name.cmp(&a.name)); // newest recording first
        out.extend(v);
    }
    out
}

fn find_file(dirs: &[(String, PathBuf)], name: &str) -> Option<PathBuf> {
    if name.is_empty() || name.contains(['/', '\\', ':']) || name.contains("..") {
        return None;
    }
    dirs.iter().map(|(_, d)| d.join(name)).find(|f| f.is_file())
}

fn percent_decode(s: &str) -> String {
    let b = s.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%' && i + 3 <= b.len() {
            if let Some(v) = std::str::from_utf8(&b[i + 1..i + 3]).ok().and_then(|h| u8::from_str_radix(h, 16).ok()) {
                out.push(v);
                i += 3;
                continue;
            }
        }
        out.push(b[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}
