//! Serial link to the ESP32-S3 running `main_pi.py` (two servos).
//!
//! The ESP does all motion itself (ramp, backlash, hold); the bridge only
//! forwards orders. Protocol: 115200 8N1, one ASCII line per order and one
//! line per reply, both ending with `\n`. Unexpected lines (boot logs,
//! `pret servo-esp 1`) are ignored.
//!
//! One exchange at a time: the link is behind a mutex held for a single
//! order/reply pair. Any I/O error or a reply timeout closes the port; the
//! next request searches for the ESP again, so unplugging or resetting the
//! board never needs a bridge restart.
use serde_json::{json, Map, Value};
use std::{
    collections::HashSet,
    env, fmt, fs,
    io::{self, Read, Write},
    path::{Path, PathBuf},
    sync::{Mutex, MutexGuard},
    thread,
    time::{Duration, Instant},
};

pub const BAUD_RATE: u32 = 115_200;
/// Stable udev link (see docs/DEPLOIEMENT.md).
pub const UDEV_LINK: &str = "/dev/esp32";
const BY_ID: &str = "/dev/serial/by-id";
/// The TurtleBot3 OpenCR board: never opened by this module.
const DEFAULT_OPENCR_PORT: &str = "/dev/ttyACM0";
const OPENCR_NAMES: [&str; 2] = ["ROBOTIS", "OpenCR"];
const ESP_NAMES: [&str; 4] = ["MicroPython", "Espressif", "1a86", "Adafruit"];
const PONG: &str = "pong servo-esp";
const PING_TRIES: usize = 2;
const MAX_LINE: usize = 512;

#[derive(Clone, Copy, Debug)]
pub struct Timing {
    /// Maximum wait for one reply.
    pub reply: Duration,
    /// Interval between `etat` polls while waiting for arrival.
    pub poll: Duration,
    /// Maximum wait for both servos to arrive.
    pub max_wait: Duration,
    /// Pause before probing again after a candidate failed to answer.
    pub backoff: Duration,
}

impl Default for Timing {
    fn default() -> Self {
        Self {
            reply: Duration::from_secs(1),
            poll: Duration::from_millis(50),
            max_wait: Duration::from_secs(15),
            backoff: Duration::from_secs(2),
        }
    }
}

/// Line-oriented serial port (real port or test double).
pub trait Transport: Send {
    fn clear_input(&mut self) -> io::Result<()>;
    fn write_line(&mut self, line: &str) -> io::Result<()>;
    /// Next non-empty line without its terminator, or `None` once `deadline` is reached.
    fn read_line(&mut self, deadline: Instant) -> io::Result<Option<String>>;
}

/// Finds and opens candidate ports.
pub trait Connector: Send + Sync {
    /// Candidate paths in search order, OpenCR already excluded.
    fn candidates(&self) -> Vec<String>;
    fn exists(&self, path: &str) -> bool;
    fn open(&self, path: &str) -> io::Result<Box<dyn Transport>>;
    fn describe(&self) -> String;
}

#[derive(Debug, PartialEq)]
pub enum ServoError {
    /// No ESP, port lost or silent: HTTP 503.
    Unavailable(String),
    /// The ESP answered `err …`: HTTP 502.
    Rejected(String),
    /// The servos did not arrive in time: HTTP 504, with the last state.
    Timeout(String, Value),
}

impl ServoError {
    pub fn code(&self) -> u16 {
        match self {
            Self::Unavailable(_) => 503,
            Self::Rejected(_) => 502,
            Self::Timeout(..) => 504,
        }
    }
}

impl fmt::Display for ServoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Unavailable(message) | Self::Rejected(message) | Self::Timeout(message, _) => {
                f.write_str(message)
            }
        }
    }
}

/// Reply expected for an order.
#[derive(Clone, Copy)]
enum Expect {
    Pong,
    State,
    Ok,
}

enum Reply {
    Line(String),
    Error(String),
}

fn classify(expect: Expect, line: &str) -> Option<Reply> {
    if line == "err" || line.starts_with("err ") {
        return Some(Reply::Error(line.to_string()));
    }
    let matches = match expect {
        Expect::Pong => line.starts_with(PONG),
        Expect::Ok => line == "ok",
        Expect::State => parse_state(line).is_some(),
    };
    matches.then(|| Reply::Line(line.to_string()))
}

fn parse_state(line: &str) -> Option<Map<String, Value>> {
    if !line.starts_with('{') {
        return None;
    }
    let value: Value = serde_json::from_str(line).ok()?;
    let object = value.as_object()?;
    (object.get("a")?.is_object() && object.get("b")?.is_object()).then(|| object.clone())
}

/// True when both servos report `ok: true` (arrived and still).
pub fn arrived(state: &Value) -> bool {
    ["a", "b"]
        .iter()
        .all(|key| state[*key]["ok"].as_bool() == Some(true))
}

struct Link {
    open: Option<(String, Box<dyn Transport>)>,
    retry_at: Option<Instant>,
    last_error: String,
}

pub struct Esp {
    connector: Box<dyn Connector>,
    timing: Timing,
    link: Mutex<Link>,
}

impl Esp {
    pub fn new(connector: Box<dyn Connector>, timing: Timing) -> Self {
        Self {
            connector,
            timing,
            link: Mutex::new(Link {
                open: None,
                retry_at: None,
                last_error: String::new(),
            }),
        }
    }

    /// `ESP_SERVO_PORT` (optional) and `OPENCR_PORT` from robot.env / ~/.bashrc.
    pub fn from_env() -> Self {
        let configured = env::var("ESP_SERVO_PORT")
            .ok()
            .map(|path| path.trim().to_string())
            .filter(|path| !path.is_empty());
        let opencr = env::var("OPENCR_PORT")
            .ok()
            .map(|path| path.trim().to_string())
            .filter(|path| !path.is_empty())
            .unwrap_or_else(|| DEFAULT_OPENCR_PORT.into());
        Self::new(Box::new(SerialConnector { configured, opencr }), Timing::default())
    }

    pub fn describe(&self) -> String {
        self.connector.describe()
    }

    fn lock(&self) -> MutexGuard<'_, Link> {
        self.link.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// Currently open port, without probing.
    #[cfg(test)]
    pub fn port(&self) -> Option<String> {
        self.lock().open.as_ref().map(|(path, _)| path.clone())
    }

    /// One order and its reply, connecting first if needed. Returns (reply, port).
    fn exchange(&self, order: &str, expect: Expect) -> Result<(String, String), ServoError> {
        let mut link = self.lock();
        self.connect(&mut link)?;
        let (path, transport) = link.open.as_mut().expect("connected");
        let path = path.clone();
        let result = if self.connector.exists(&path) {
            transact(transport.as_mut(), order, expect, self.timing.reply)
        } else {
            Err(io::Error::new(io::ErrorKind::NotFound, "port disappeared"))
        };
        match result {
            Ok(Reply::Line(line)) => Ok((line, path)),
            Ok(Reply::Error(line)) => Err(ServoError::Rejected(format!(
                "ESP rejected '{order}': {line}"
            ))),
            Err(error) => {
                link.open = None;
                eprintln!("Servo ESP lost on {path} ({error}); will search again on next request");
                Err(ServoError::Unavailable(format!(
                    "ESP servo connection lost on {path} ({error}); retry to reconnect"
                )))
            }
        }
    }

    fn connect(&self, link: &mut Link) -> Result<(), ServoError> {
        if link.open.is_some() {
            return Ok(());
        }
        if let Some(retry_at) = link.retry_at {
            if Instant::now() < retry_at {
                return Err(ServoError::Unavailable(link.last_error.clone()));
            }
        }
        let candidates = self.connector.candidates();
        if candidates.is_empty() {
            link.retry_at = None;
            return Err(ServoError::Unavailable(format!(
                "ESP servo not connected: no serial port found ({})",
                self.connector.describe()
            )));
        }
        let mut failures = Vec::new();
        for path in candidates {
            match self.probe(&path) {
                Ok(transport) => {
                    eprintln!("Servo ESP connected on {path}");
                    link.open = Some((path, transport));
                    link.retry_at = None;
                    return Ok(());
                }
                Err(error) => failures.push(format!("{path}: {error}")),
            }
        }
        link.last_error = format!("ESP servo not connected ({})", failures.join("; "));
        link.retry_at = Some(Instant::now() + self.timing.backoff);
        Err(ServoError::Unavailable(link.last_error.clone()))
    }

    /// Open a candidate and check that it answers `ping` like the servo ESP.
    fn probe(&self, path: &str) -> io::Result<Box<dyn Transport>> {
        let mut transport = self.connector.open(path)?;
        for _ in 0..PING_TRIES {
            match transact(transport.as_mut(), "ping", Expect::Pong, self.timing.reply)? {
                Reply::Line(_) => return Ok(transport),
                Reply::Error(_) => {}
            }
        }
        Err(io::Error::new(io::ErrorKind::InvalidData, "not a servo ESP"))
    }

    /// `etat` JSON plus `connecte` and `port`.
    pub fn status(&self) -> Result<Value, ServoError> {
        let (line, path) = self.exchange("etat", Expect::State)?;
        let mut state = parse_state(&line).unwrap_or_default();
        state.insert("connecte".into(), json!(true));
        state.insert("port".into(), json!(path));
        Ok(Value::Object(state))
    }

    /// Send an order answered by `ok` (`a 90`, `ab 10 20`, `init`, `init save`).
    pub fn order(&self, order: &str) -> Result<String, ServoError> {
        self.exchange(order, Expect::Ok).map(|(_, path)| path)
    }

    /// Poll `etat` until both servos are arrived, at most `timing.max_wait`.
    pub fn wait_arrived(&self) -> Result<Value, ServoError> {
        let deadline = Instant::now() + self.timing.max_wait;
        loop {
            let state = self.status()?;
            if arrived(&state) {
                return Ok(state);
            }
            if Instant::now() >= deadline {
                return Err(ServoError::Timeout(
                    format!(
                        "Servos did not arrive within {} s",
                        self.timing.max_wait.as_secs_f64()
                    ),
                    state,
                ));
            }
            thread::sleep(self.timing.poll);
        }
    }
}

fn transact(
    transport: &mut dyn Transport,
    order: &str,
    expect: Expect,
    timeout: Duration,
) -> io::Result<Reply> {
    transport.clear_input()?;
    transport.write_line(order)?;
    let deadline = Instant::now() + timeout;
    while let Some(line) = transport.read_line(deadline)? {
        if let Some(reply) = classify(expect, &line) {
            return Ok(reply);
        }
    }
    Err(io::Error::new(
        io::ErrorKind::TimedOut,
        format!("no reply to '{order}' within {} ms", timeout.as_millis()),
    ))
}

/// Search order, without the OpenCR: configured path, `/dev/esp32`, then
/// `/dev/serial/by-id` entries whose name looks like an ESP. The automatic
/// by-id step skips `/dev/ttyUSB*`: the LiDAR adapter (often a CH340, also
/// VID 1a86) lives there, and probing would change its baud rate. Both ESP
/// boards are USB CDC devices (`/dev/ttyACM*`). Each entry is
/// `(path, canonical device)`; a missing canonical device means the path does not exist.
pub fn select_candidates(
    configured: Option<(&str, Option<PathBuf>)>,
    udev_link: Option<PathBuf>,
    by_id: &[(String, Option<PathBuf>)],
    opencr: Option<PathBuf>,
) -> Vec<String> {
    let mut forbidden: HashSet<PathBuf> = opencr.into_iter().collect();
    for (path, device) in by_id {
        if OPENCR_NAMES.iter().any(|name| path.contains(name)) {
            forbidden.extend(device.clone());
        }
    }
    let mut ordered: Vec<(String, Option<PathBuf>)> = Vec::new();
    if let Some((path, device)) = configured {
        ordered.push((path.to_string(), device));
    }
    ordered.push((UDEV_LINK.to_string(), udev_link));
    for (path, device) in by_id {
        let name = Path::new(path)
            .file_name()
            .map(|name| name.to_string_lossy().into_owned())
            .unwrap_or_default();
        if OPENCR_NAMES.iter().any(|forbidden| name.contains(forbidden)) {
            continue;
        }
        let usb_uart = device
            .as_ref()
            .and_then(|device| device.file_name())
            .is_some_and(|device| device.to_string_lossy().starts_with("ttyUSB"));
        if !usb_uart && ESP_NAMES.iter().any(|wanted| name.contains(wanted)) {
            ordered.push((path.clone(), device.clone()));
        }
    }
    let mut seen = HashSet::new();
    let mut result = Vec::new();
    for (path, device) in ordered {
        let Some(device) = device else { continue };
        if forbidden.contains(&device) {
            eprintln!("Servo ESP: {path} is the OpenCR ({}), skipped", device.display());
            continue;
        }
        if seen.insert(device) {
            result.push(path);
        }
    }
    result
}

/// Real serial ports, found without libudev.
struct SerialConnector {
    configured: Option<String>,
    opencr: String,
}

fn canonical(path: &str) -> Option<PathBuf> {
    fs::canonicalize(path).ok()
}

impl Connector for SerialConnector {
    fn candidates(&self) -> Vec<String> {
        let mut by_id: Vec<(String, Option<PathBuf>)> = fs::read_dir(BY_ID)
            .map(|entries| {
                entries
                    .flatten()
                    .map(|entry| {
                        let path = entry.path().to_string_lossy().into_owned();
                        let device = canonical(&path);
                        (path, device)
                    })
                    .collect()
            })
            .unwrap_or_default();
        by_id.sort();
        let configured = self
            .configured
            .as_deref()
            .map(|path| (path, canonical(path)));
        select_candidates(configured, canonical(UDEV_LINK), &by_id, canonical(&self.opencr))
    }

    fn exists(&self, path: &str) -> bool {
        Path::new(path).exists()
    }

    fn open(&self, path: &str) -> io::Result<Box<dyn Transport>> {
        Ok(Box::new(SerialTransport::open(path)?))
    }

    fn describe(&self) -> String {
        let configured = match &self.configured {
            Some(path) => format!("ESP_SERVO_PORT={path}, then "),
            None => String::new(),
        };
        format!(
            "search: {configured}{UDEV_LINK}, then {BY_ID}/*{{{}}}; OpenCR {} never opened",
            ESP_NAMES.join(","),
            self.opencr
        )
    }
}

struct SerialTransport {
    port: Box<dyn serialport::SerialPort>,
    buffer: Vec<u8>,
}

impl SerialTransport {
    fn open(path: &str) -> io::Result<Self> {
        let port = serialport::new(path, BAUD_RATE)
            .data_bits(serialport::DataBits::Eight)
            .parity(serialport::Parity::None)
            .stop_bits(serialport::StopBits::One)
            .flow_control(serialport::FlowControl::None)
            .timeout(Duration::from_millis(50))
            .open()
            .map_err(|error| {
                let error = io::Error::from(error);
                if error.kind() == io::ErrorKind::PermissionDenied {
                    io::Error::new(
                        error.kind(),
                        format!("{error} (is the bridge user in the dialout group?)"),
                    )
                } else {
                    error
                }
            })?;
        let mut transport = Self {
            port,
            buffer: Vec::new(),
        };
        // Linux raises DTR and RTS on open. On the CH343 auto-reset circuit,
        // RTS high with DTR low pulls EN low: drop RTS first, then DTR.
        // Best effort, like serialport's own dtr_on_open (fails on pseudo-terminals).
        if let Err(error) = transport.port.write_request_to_send(false) {
            eprintln!("Servo ESP: cannot clear RTS on {path}: {error}");
        }
        if let Err(error) = transport.port.write_data_terminal_ready(false) {
            eprintln!("Servo ESP: cannot clear DTR on {path}: {error}");
        }
        Ok(transport)
    }

    fn take_line(&mut self) -> Option<String> {
        while let Some(end) = self.buffer.iter().position(|&byte| byte == b'\n') {
            let line: Vec<u8> = self.buffer.drain(..=end).collect();
            let text = String::from_utf8_lossy(&line).trim().to_string();
            if !text.is_empty() {
                return Some(text);
            }
        }
        None
    }
}

impl Transport for SerialTransport {
    fn clear_input(&mut self) -> io::Result<()> {
        self.buffer.clear();
        self.port.clear(serialport::ClearBuffer::Input)?;
        Ok(())
    }

    fn write_line(&mut self, line: &str) -> io::Result<()> {
        self.port.write_all(format!("{line}\n").as_bytes())?;
        self.port.flush()
    }

    fn read_line(&mut self, deadline: Instant) -> io::Result<Option<String>> {
        let mut chunk = [0u8; 128];
        loop {
            if let Some(line) = self.take_line() {
                return Ok(Some(line));
            }
            if Instant::now() >= deadline {
                return Ok(None);
            }
            match self.port.read(&mut chunk) {
                Ok(0) => {
                    return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "port closed"))
                }
                Ok(count) => {
                    self.buffer.extend_from_slice(&chunk[..count]);
                    if self.buffer.len() > MAX_LINE && !self.buffer.contains(&b'\n') {
                        self.buffer.clear();
                    }
                }
                Err(error)
                    if matches!(
                        error.kind(),
                        io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
                    ) => {}
                Err(error) => return Err(error),
            }
        }
    }
}

#[cfg(test)]
pub(crate) mod fake {
    //! Fake ESP implementing the `main_pi.py` protocol, without hardware.
    use super::*;
    use std::{
        collections::VecDeque,
        sync::{Arc, Mutex},
    };

    #[derive(Default)]
    pub struct Board {
        pub present: bool,
        pub target: [i64; 2],
        pub init: [i64; 2],
        /// Number of `etat` replies with `ok: false` after each move.
        pub moving_polls: usize,
        pub remaining: usize,
        /// Never answer (e.g. wrong firmware).
        pub silent: bool,
        /// Next I/O fails once (unplugged during an exchange).
        pub fail_next: bool,
        pub opened: usize,
        pub orders: Vec<String>,
        pub noise: Vec<String>,
        output: VecDeque<String>,
    }

    impl Board {
        fn state(&mut self) -> String {
            let ok = self.remaining == 0;
            self.remaining = self.remaining.saturating_sub(1);
            format!(
                r#"{{"a":{{"c":{},"p":{}.00,"ok":{ok}}},"b":{{"c":{},"p":{}.00,"ok":{ok}}},"init":[{},{}]}}"#,
                self.target[0], self.target[0], self.target[1], self.target[1], self.init[0], self.init[1]
            )
        }

        pub fn execute(&mut self, line: &str) -> String {
            let words: Vec<&str> = line.split_whitespace().collect();
            let angle = |text: &str| text.parse::<i64>().ok().filter(|v| (0..=180).contains(v));
            let moved = |board: &mut Board, a: Option<i64>, b: Option<i64>| {
                if let Some(a) = a {
                    board.target[0] = a;
                }
                if let Some(b) = b {
                    board.target[1] = b;
                }
                board.remaining = board.moving_polls;
                "ok".to_string()
            };
            match words.as_slice() {
                ["ping"] => format!("{PONG} 1"),
                ["etat"] => self.state(),
                ["a", v] => match angle(v) {
                    Some(v) => moved(self, Some(v), None),
                    None => "err angle entier 0-180".into(),
                },
                ["b", v] => match angle(v) {
                    Some(v) => moved(self, None, Some(v)),
                    None => "err angle entier 0-180".into(),
                },
                ["ab", a, b] => match (angle(a), angle(b)) {
                    (Some(a), Some(b)) => moved(self, Some(a), Some(b)),
                    _ => "err angle entier 0-180".into(),
                },
                ["init"] => {
                    let [a, b] = self.init;
                    moved(self, Some(a), Some(b))
                }
                ["init", "save"] => {
                    self.init = self.target;
                    "ok".into()
                }
                _ => "err commande inconnue".into(),
            }
        }
    }

    pub type Shared = Arc<Mutex<Board>>;

    pub fn board() -> Shared {
        Arc::new(Mutex::new(Board {
            present: true,
            target: [90, 90],
            init: [90, 90],
            ..Board::default()
        }))
    }

    struct Port(Shared);

    impl Transport for Port {
        fn clear_input(&mut self) -> io::Result<()> {
            self.0.lock().unwrap().output.clear();
            Ok(())
        }

        fn write_line(&mut self, line: &str) -> io::Result<()> {
            let mut board = self.0.lock().unwrap();
            if board.fail_next || !board.present {
                board.fail_next = false;
                return Err(io::Error::new(io::ErrorKind::BrokenPipe, "device unplugged"));
            }
            board.orders.push(line.to_string());
            if !board.silent {
                let noise = std::mem::take(&mut board.noise);
                board.output.extend(noise);
                let reply = board.execute(line);
                board.output.push_back(reply);
            }
            Ok(())
        }

        fn read_line(&mut self, _deadline: Instant) -> io::Result<Option<String>> {
            // An empty queue stands for the deadline being reached.
            Ok(self.0.lock().unwrap().output.pop_front())
        }
    }

    pub struct Connector(pub Shared);

    impl super::Connector for Connector {
        fn candidates(&self) -> Vec<String> {
            if self.0.lock().unwrap().present {
                vec![UDEV_LINK.into()]
            } else {
                Vec::new()
            }
        }

        fn exists(&self, _path: &str) -> bool {
            self.0.lock().unwrap().present
        }

        fn open(&self, _path: &str) -> io::Result<Box<dyn Transport>> {
            let mut board = self.0.lock().unwrap();
            if !board.present {
                return Err(io::Error::new(io::ErrorKind::NotFound, "no device"));
            }
            board.opened += 1;
            Ok(Box::new(Port(self.0.clone())))
        }

        fn describe(&self) -> String {
            "fake ESP".into()
        }
    }

    pub fn fast() -> Timing {
        Timing {
            reply: Duration::from_millis(20),
            poll: Duration::from_millis(1),
            max_wait: Duration::from_millis(30),
            backoff: Duration::from_millis(200),
        }
    }

    /// Real serial I/O needs more than the in-memory fake.
    #[cfg(target_os = "linux")]
    pub fn fast_serial() -> Timing {
        Timing {
            reply: Duration::from_millis(500),
            ..fast()
        }
    }

    pub fn esp(board: &Shared) -> Esp {
        Esp::new(Box::new(Connector(board.clone())), fast())
    }
}

#[cfg(test)]
mod tests {
    use super::fake;
    use super::*;

    #[test]
    fn status_reports_state_port_and_connection() {
        let board = fake::board();
        board.lock().unwrap().noise = vec!["pret servo-esp 1".into(), "PSRAM ok".into()];
        let esp = fake::esp(&board);
        let state = esp.status().unwrap();
        assert_eq!(state["connecte"], true);
        assert_eq!(state["port"], UDEV_LINK);
        assert_eq!(state["a"]["c"], 90);
        assert_eq!(state["init"], json!([90, 90]));
        assert_eq!(board.lock().unwrap().orders, ["ping", "etat"]);
    }

    #[test]
    fn missing_esp_is_unavailable() {
        let board = fake::board();
        board.lock().unwrap().present = false;
        let error = fake::esp(&board).status().unwrap_err();
        assert_eq!(error.code(), 503);
        assert!(error.to_string().contains("not connected"));
    }

    #[test]
    fn silent_device_is_rejected_then_retried_after_backoff() {
        let board = fake::board();
        board.lock().unwrap().silent = true;
        let esp = fake::esp(&board);
        assert_eq!(esp.status().unwrap_err().code(), 503);
        // Within the backoff: no new probe.
        assert_eq!(esp.status().unwrap_err().code(), 503);
        assert_eq!(board.lock().unwrap().opened, 1);
        board.lock().unwrap().silent = false;
        thread::sleep(fake::fast().backoff * 2);
        assert!(esp.status().is_ok());
        assert_eq!(board.lock().unwrap().opened, 2);
    }

    #[test]
    fn io_error_closes_the_port_and_next_request_reconnects() {
        let board = fake::board();
        let esp = fake::esp(&board);
        esp.order("a 10").unwrap();
        board.lock().unwrap().fail_next = true;
        assert_eq!(esp.order("a 20").unwrap_err().code(), 503);
        assert_eq!(esp.port(), None);
        esp.order("a 30").unwrap();
        let board = board.lock().unwrap();
        assert_eq!(board.opened, 2);
        assert_eq!(board.target[0], 30);
    }

    #[test]
    fn unplugged_port_is_closed_and_found_again() {
        let board = fake::board();
        let esp = fake::esp(&board);
        esp.status().unwrap();
        board.lock().unwrap().present = false;
        assert_eq!(esp.status().unwrap_err().code(), 503);
        assert_eq!(esp.status().unwrap_err().code(), 503);
        board.lock().unwrap().present = true;
        assert!(esp.status().is_ok());
        assert_eq!(board.lock().unwrap().opened, 2);
    }

    #[test]
    fn reply_timeout_closes_the_port() {
        let board = fake::board();
        let esp = fake::esp(&board);
        esp.status().unwrap();
        board.lock().unwrap().silent = true;
        let error = esp.order("a 10").unwrap_err();
        assert_eq!(error.code(), 503);
        assert!(error.to_string().contains("no reply"));
        assert_eq!(esp.port(), None);
    }

    #[test]
    fn esp_error_is_rejected_and_keeps_the_port() {
        let board = fake::board();
        let esp = fake::esp(&board);
        let error = esp.order("a 999").unwrap_err();
        assert_eq!(error.code(), 502);
        assert!(esp.port().is_some());
    }

    #[test]
    fn waiting_polls_until_both_servos_are_ok() {
        let board = fake::board();
        board.lock().unwrap().moving_polls = 3;
        let esp = fake::esp(&board);
        esp.order("ab 120 45").unwrap();
        let state = esp.wait_arrived().unwrap();
        assert!(arrived(&state));
        assert_eq!(state["a"]["c"], 120);
        let etat = board.lock().unwrap().orders.iter().filter(|o| *o == "etat").count();
        assert_eq!(etat, 4);
    }

    #[test]
    fn waiting_times_out() {
        let board = fake::board();
        board.lock().unwrap().moving_polls = usize::MAX;
        let esp = fake::esp(&board);
        esp.order("a 0").unwrap();
        match esp.wait_arrived().unwrap_err() {
            ServoError::Timeout(_, state) => assert_eq!(state["a"]["ok"], false),
            other => panic!("expected a timeout, got {other:?}"),
        }
    }

    #[test]
    fn opencr_is_never_a_candidate() {
        let acm0 = Some(PathBuf::from("/dev/ttyACM0"));
        let acm1 = Some(PathBuf::from("/dev/ttyACM1"));
        let by_id = vec![
            ("/dev/serial/by-id/usb-ROBOTIS_OpenCR_Virtual_ComPort".to_string(), acm0.clone()),
            ("/dev/serial/by-id/usb-1a86_USB_Single_Serial_5D4D-if00".to_string(), acm1.clone()),
            ("/dev/serial/by-id/usb-FTDI_lidar-if00".to_string(), Some("/dev/ttyUSB0".into())),
        ];
        // Configured path and udev link pointing at the OpenCR are refused.
        let found = select_candidates(Some(("/dev/ttyACM0", acm0.clone())), acm0.clone(), &by_id, None);
        assert_eq!(found, ["/dev/serial/by-id/usb-1a86_USB_Single_Serial_5D4D-if00"]);
        // OPENCR_PORT is refused even without a ROBOTIS by-id entry.
        let esp_only = vec![by_id[1].clone()];
        let found = select_candidates(None, acm1.clone(), &esp_only, acm1.clone());
        assert!(found.is_empty());
    }

    #[test]
    fn candidates_follow_the_search_order_without_duplicates() {
        let acm1 = Some(PathBuf::from("/dev/ttyACM1"));
        let acm2 = Some(PathBuf::from("/dev/ttyACM2"));
        let by_id = vec![
            ("/dev/serial/by-id/usb-Espressif_x-if00".to_string(), acm2.clone()),
            ("/dev/serial/by-id/usb-MicroPython_y-if00".to_string(), acm1.clone()),
        ];
        let found = select_candidates(
            Some(("/dev/ttyACM2", acm2.clone())),
            acm1.clone(),
            &by_id,
            Some("/dev/ttyACM0".into()),
        );
        assert_eq!(found, ["/dev/ttyACM2", UDEV_LINK]);
        // A ttyUSB device (LiDAR adapter) is only used when named explicitly.
        let lidar = Some(PathBuf::from("/dev/ttyUSB0"));
        let ch340 = vec![("/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0".to_string(), lidar.clone())];
        assert!(select_candidates(None, None, &ch340, None).is_empty());
        let found = select_candidates(Some(("/dev/ttyUSB0", lidar.clone())), None, &ch340, None);
        assert_eq!(found, ["/dev/ttyUSB0"]);
        // Missing paths are skipped.
        let found = select_candidates(Some(("/dev/nothing", None)), None, &[], None);
        assert!(found.is_empty());
    }

    /// Real `SerialTransport` against a fake ESP on a pseudo-terminal (Linux only:
    /// macOS refuses serial settings on ptys).
    #[cfg(target_os = "linux")]
    #[test]
    fn real_serial_transport_on_a_pty() {
        use serialport::SerialPort;
        use std::sync::{
            atomic::{AtomicBool, Ordering},
            Arc,
        };

        struct Pty(String);
        impl Connector for Pty {
            fn candidates(&self) -> Vec<String> {
                vec![self.0.clone()]
            }
            fn exists(&self, path: &str) -> bool {
                Path::new(path).exists()
            }
            fn open(&self, path: &str) -> io::Result<Box<dyn Transport>> {
                Ok(Box::new(SerialTransport::open(path)?))
            }
            fn describe(&self) -> String {
                "pty".into()
            }
        }

        let (mut master, slave) = serialport::TTYPort::pair().expect("pty pair");
        let path = slave.name().expect("pty name");
        drop(slave);
        master.set_timeout(Duration::from_millis(20)).unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_esp = stop.clone();
        let esp_thread = thread::spawn(move || {
            let board = fake::board();
            let mut pending = Vec::new();
            let mut chunk = [0u8; 64];
            master.write_all(b"pret servo-esp 1\r\n").ok();
            while !stop_esp.load(Ordering::SeqCst) {
                let count = match master.read(&mut chunk) {
                    Ok(count) => count,
                    Err(_) => continue,
                };
                pending.extend_from_slice(&chunk[..count]);
                while let Some(end) = pending.iter().position(|&byte| byte == b'\n') {
                    let line: Vec<u8> = pending.drain(..=end).collect();
                    let line = String::from_utf8_lossy(&line).trim().to_string();
                    let reply = board.lock().unwrap().execute(&line);
                    master.write_all(format!("boot noise\n{reply}\n").as_bytes()).ok();
                }
            }
            drop(master);
        });

        let esp = Esp::new(Box::new(Pty(path.clone())), fake::fast_serial());
        let state = esp.status().expect("status over the pty");
        assert_eq!(state["port"], path.as_str());
        esp.order("ab 120 45").unwrap();
        assert_eq!(esp.status().unwrap()["a"]["c"], 120);
        assert_eq!(esp.order("a 999").unwrap_err().code(), 502);
        // The ESP disappears: the port is closed, then the search fails cleanly.
        stop.store(true, Ordering::SeqCst);
        esp_thread.join().unwrap();
        assert_eq!(esp.status().unwrap_err().code(), 503);
        assert_eq!(esp.port(), None);
    }
}
