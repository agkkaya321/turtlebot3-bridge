//! HTTP routes of the servo ESP.
//!
//! The body is parsed and validated on the HTTP reader (400 before any serial
//! access); the serial exchange then runs in its own thread, so a 15 s
//! `attendre` never occupies a reader used by driving or the UI.
use super::esp::{Esp, ServoError};
use crate::http::{body, respond};
use serde::Deserialize;
use serde_json::{json, Value};
use std::{
    sync::{
        atomic::{AtomicUsize, Ordering},
        Arc,
    },
    thread,
};
use tiny_http::{Method, Request};

pub const ROUTES: &str = "GET /servo ; POST /servo /servo/init /servo/init/save";
/// Servo requests in progress at the same time (each one waits for the mutex).
const MAX_JOBS: usize = 4;
static JOBS: AtomicUsize = AtomicUsize::new(0);

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MoveRequest {
    a: Option<i64>,
    b: Option<i64>,
    #[serde(default)]
    attendre: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct InitRequest {
    #[serde(default)]
    attendre: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Empty {}

#[derive(Debug, PartialEq)]
pub enum Job {
    Status,
    Order { order: String, attendre: bool },
}

fn angle(name: &str, value: Option<i64>) -> Result<Option<i64>, String> {
    match value {
        Some(value) if !(0..=180).contains(&value) => {
            Err(format!("Servo {name} must be an integer between 0 and 180"))
        }
        value => Ok(value),
    }
}

/// `ab`, `a` or `b` order for the requested angles.
pub fn move_order(a: Option<i64>, b: Option<i64>) -> Result<String, String> {
    match (angle("a", a)?, angle("b", b)?) {
        (Some(a), Some(b)) => Ok(format!("ab {a} {b}")),
        (Some(a), None) => Ok(format!("a {a}")),
        (None, Some(b)) => Ok(format!("b {b}")),
        (None, None) => Err("Expected at least one of \"a\" and \"b\" (0..180)".into()),
    }
}

fn error_body(error: &ServoError) -> Value {
    match error {
        ServoError::Timeout(message, state) => json!({"error": message, "etat": state}),
        ServoError::Unavailable(message) => {
            json!({"error": message, "connecte": false, "port": null})
        }
        ServoError::Rejected(message) => json!({ "error": message }),
    }
}

/// Run a job against the ESP: (HTTP status, JSON body). Blocks on serial I/O.
pub fn run(esp: &Esp, job: &Job) -> (u16, Value) {
    let result = match job {
        Job::Status => esp.status(),
        Job::Order { order, attendre } => esp.order(order).and_then(|port| {
            let mut answer = if *attendre {
                esp.wait_arrived()?
            } else {
                json!({"connecte": true, "port": port})
            };
            answer["ok"] = json!(true);
            answer["ordre"] = json!(order);
            Ok(answer)
        }),
    };
    match result {
        Ok(body) => (200, body),
        Err(error) => (error.code(), error_body(&error)),
    }
}

/// Parse and validate a /servo request; `Err` is the response to send at once.
fn parse(request: &mut Request, path: &str) -> Result<Job, (u16, Value)> {
    let bad = |expected: &str, error: String| (400, json!({"error": format!("{expected} ({error})")}));
    let method = request.method().clone();
    match (&method, path) {
        (Method::Get, "/servo") => Ok(Job::Status),
        (Method::Post, "/servo") => {
            const EXPECTED: &str = "Expected: {\"a\": 0..180, \"b\": 0..180, \"attendre\": true|false}";
            let input = body::<MoveRequest>(request).map_err(|error| bad(EXPECTED, error))?;
            let order = move_order(input.a, input.b).map_err(|error| (400, json!({ "error": error })))?;
            Ok(Job::Order {
                order,
                attendre: input.attendre,
            })
        }
        (Method::Post, "/servo/init") => {
            let input = body::<InitRequest>(request)
                .map_err(|error| bad("Expected: {\"attendre\": true|false}", error))?;
            Ok(Job::Order {
                order: "init".into(),
                attendre: input.attendre,
            })
        }
        (Method::Post, "/servo/init/save") => {
            body::<Empty>(request).map_err(|error| bad("Expected an empty body", error))?;
            Ok(Job::Order {
                order: "init save".into(),
                attendre: false,
            })
        }
        (_, "/servo" | "/servo/init" | "/servo/init/save") => {
            Err((405, json!({ "error": ROUTES })))
        }
        _ => Err((404, json!({ "error": ROUTES }))),
    }
}

/// Handle a /servo route.
pub fn handle(mut request: Request, path: &str, esp: &Arc<Esp>) {
    let job = match parse(&mut request, path) {
        Ok(job) => job,
        Err((code, body)) => {
            respond(request, code, body);
            return;
        }
    };
    if JOBS.fetch_add(1, Ordering::SeqCst) >= MAX_JOBS {
        JOBS.fetch_sub(1, Ordering::SeqCst);
        respond(request, 503, json!({"error": "Too many simultaneous servo requests"}));
        return;
    }
    let esp = esp.clone();
    let spawned = thread::Builder::new()
        .name("servo".into())
        .spawn(move || {
            let (code, body) = run(&esp, &job);
            respond(request, code, body);
            JOBS.fetch_sub(1, Ordering::SeqCst);
        });
    if let Err(error) = spawned {
        JOBS.fetch_sub(1, Ordering::SeqCst);
        // The request moved into the closure: it is dropped without a reply.
        eprintln!("Servo thread unavailable: {error}");
    }
}

#[cfg(test)]
mod tests {
    use super::super::esp::fake;
    use super::*;

    #[test]
    fn angles_are_validated() {
        assert_eq!(move_order(Some(120), Some(45)).unwrap(), "ab 120 45");
        assert_eq!(move_order(Some(0), None).unwrap(), "a 0");
        assert_eq!(move_order(None, Some(180)).unwrap(), "b 180");
        assert!(move_order(None, None).is_err());
        assert!(move_order(Some(181), None).is_err());
        assert!(move_order(None, Some(-1)).is_err());
    }

    #[test]
    fn json_types_are_strict() {
        let parse = |text: &str| serde_json::from_str::<MoveRequest>(text);
        assert!(parse(r#"{"a": 120.5}"#).is_err());
        assert!(parse(r#"{"a": "90"}"#).is_err());
        assert!(parse(r#"{"a": 90, "c": 1}"#).is_err());
        assert!(parse(r#"{"a": 90, "attendre": 1}"#).is_err());
        let input = parse(r#"{"b": 45, "attendre": true}"#).unwrap();
        assert_eq!((input.a, input.b, input.attendre), (None, Some(45), true));
    }

    #[test]
    fn no_esp_answers_503_with_connection_fields() {
        let board = fake::board();
        board.lock().unwrap().present = false;
        let esp = fake::esp(&board);
        for job in [
            Job::Status,
            Job::Order { order: "a 90".into(), attendre: true },
            Job::Order { order: "init save".into(), attendre: false },
        ] {
            let (code, body) = run(&esp, &job);
            assert_eq!(code, 503);
            assert_eq!(body["connecte"], false);
            assert!(body["port"].is_null());
            assert!(body["error"].is_string());
        }
    }

    #[test]
    fn move_with_wait_returns_the_final_state() {
        let board = fake::board();
        board.lock().unwrap().moving_polls = 2;
        let esp = fake::esp(&board);
        let job = Job::Order { order: "ab 120 45".into(), attendre: true };
        let (code, body) = run(&esp, &job);
        assert_eq!(code, 200);
        assert_eq!(body["ok"], true);
        assert_eq!(body["a"]["ok"], true);
        assert_eq!(body["b"]["c"], 45);
        assert_eq!(body["connecte"], true);
    }

    #[test]
    fn move_without_wait_does_not_poll() {
        let board = fake::board();
        let esp = fake::esp(&board);
        let (code, body) = run(&esp, &Job::Order { order: "a 10".into(), attendre: false });
        assert_eq!(code, 200);
        assert_eq!(body["ordre"], "a 10");
        assert_eq!(board.lock().unwrap().orders, ["ping", "a 10"]);
    }

    #[test]
    fn wait_timeout_is_504_with_last_state() {
        let board = fake::board();
        board.lock().unwrap().moving_polls = usize::MAX;
        let esp = fake::esp(&board);
        let (code, body) = run(&esp, &Job::Order { order: "init".into(), attendre: true });
        assert_eq!(code, 504);
        assert_eq!(body["etat"]["a"]["ok"], false);
    }

    #[test]
    fn init_save_stores_the_target() {
        let board = fake::board();
        let esp = fake::esp(&board);
        run(&esp, &Job::Order { order: "ab 10 20".into(), attendre: false });
        let (code, _) = run(&esp, &Job::Order { order: "init save".into(), attendre: false });
        assert_eq!(code, 200);
        assert_eq!(board.lock().unwrap().init, [10, 20]);
    }
}
