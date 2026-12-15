//! MCP server (stdio) for tuning robot_manipulation's planners with an AI
//! agent. Register it with an MCP client, e.g. for Claude Code:
//!
//! ```text
//! cargo build --release --features mcp
//! claude mcp add robot-manipulation -- target/release/robot-manipulation-mcp
//! ```
//!
//! `--log FILE` appends every trial to FILE as JSON lines.

use std::io::{BufRead, Write};

use robot_manipulation::mcp::McpServer;
use serde_json::{json, Value};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let mut log = args
        .iter()
        .position(|a| a == "--log")
        .and_then(|i| args.get(i + 1))
        .map(|p| {
            std::fs::OpenOptions::new()
                .create(true)
                .append(true)
                .open(p)
                .expect("--log FILE")
        });
    let mut server = McpServer::new();
    let stdout = std::io::stdout();
    for line in std::io::stdin().lock().lines() {
        let Ok(line) = line else { break };
        if line.trim().is_empty() {
            continue;
        }
        let logged = server.history.len();
        let reply = match serde_json::from_str::<Value>(&line) {
            Ok(msg) => server.handle(&msg),
            Err(e) => Some(json!({
                "jsonrpc": "2.0", "id": null,
                "error": {"code": -32700, "message": format!("parse error: {e}")},
            })),
        };
        if let Some(f) = log.as_mut() {
            for t in &server.history[logged..] {
                let row = json!({"id": t.id, "suite": t.suite.name(), "split": t.split,
                                 "size": t.size, "params": t.params, "metrics": t.metrics});
                let _ = writeln!(f, "{row}");
            }
        }
        if let Some(r) = reply {
            let mut out = stdout.lock();
            let _ = writeln!(out, "{r}");
            let _ = out.flush();
        }
    }
}
