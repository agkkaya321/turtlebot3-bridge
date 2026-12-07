//! Two servos driven by an ESP32-S3 over USB serial, independent of ROS:
//!
//! | File      | Role                                                           |
//! |-----------|----------------------------------------------------------------|
//! | `esp.rs`  | port search (OpenCR excluded), protocol, reconnection, waiting |
//! | `http.rs` | `GET /servo`, `POST /servo`, `/servo/init`, `/servo/init/save` |
//!
//! The bridge starts and drives normally without the ESP: the servo routes
//! then answer 503 until the board is plugged in.
mod esp;
pub mod http;

pub use esp::Esp;
