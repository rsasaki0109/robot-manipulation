//! A Model Context Protocol server over [`crate::tuning`]: tools with which
//! an AI agent reads the suites' parameters, changes them within their
//! bounds, runs the benchmarks and compares trials. Transport is JSON-RPC,
//! one message per line (MCP stdio); see the `robot-manipulation-mcp`
//! binary.

use std::collections::BTreeMap;

use serde_json::{json, Value};

use crate::tuning::{Metrics, Split, Suite};

/// Protocol version answered when the client asks for none.
pub const PROTOCOL_VERSION: &str = "2025-06-18";

const INSTRUCTIONS: &str = "Tune robot_manipulation's motion planning and reactive grasping. \
Call list_suites, then get_parameters for a suite. Change parameters with set_parameters \
(bounded; unknown names and out-of-range values are refused) and score them with evaluate on \
the train split. Compare against the defaults, keep what helps, and confirm the final setting \
on the test split before reporting it. Safety metrics (colliding_paths) must stay at 0. \
Evaluations are deterministic apart from timings, which vary by a few percent.";

/// One scored evaluation.
#[derive(Clone, Debug)]
pub struct Trial {
    /// Sequence number.
    pub id: usize,
    /// Suite.
    pub suite: Suite,
    /// Split.
    pub split: Split,
    /// Queries per scene or episodes.
    pub size: usize,
    /// Every parameter's value.
    pub params: BTreeMap<String, f64>,
    /// Scores.
    pub metrics: Metrics,
}

impl Trial {
    fn to_json(&self) -> Value {
        json!({
            "id": self.id,
            "suite": self.suite.name(),
            "split": self.split,
            "size": self.size,
            "params": self.params,
            "metrics": self.metrics,
        })
    }
}

/// Server state: current parameters per suite and every trial.
#[derive(Debug, Default)]
pub struct McpServer {
    params: BTreeMap<&'static str, BTreeMap<String, f64>>,
    /// Every evaluation so far.
    pub history: Vec<Trial>,
}

fn tool(name: &str, description: &str, properties: Value, required: &[&str]) -> Value {
    json!({
        "name": name,
        "description": description,
        "inputSchema": {"type": "object", "properties": properties, "required": required},
    })
}

fn suite_arg() -> Value {
    json!({"type": "string", "enum": Suite::ALL.iter().map(|s| s.name()).collect::<Vec<_>>()})
}

fn tools() -> Value {
    json!([
        tool("list_suites", "The tunable benchmark suites, what they measure and which way each metric should go.", json!({}), &[]),
        tool("get_parameters", "A suite's parameters: bounds, defaults, current values and what each trades.", json!({"suite": suite_arg()}), &["suite"]),
        tool("set_parameters", "Set some of a suite's parameters (the others keep their current values). Refused as a whole if any name is unknown or any value is out of bounds.", json!({"suite": suite_arg(), "values": {"type": "object", "additionalProperties": {"type": "number"}}}), &["suite", "values"]),
        tool("reset_parameters", "Back to the defaults.", json!({"suite": suite_arg()}), &["suite"]),
        tool("evaluate", "Score the current parameters. split: train (for tuning, default) or test (held out). size: queries per scene for panda_planning (default 20) or episodes for conveyor (default 20), at most 200. Returns the metrics and a trial id.", json!({"suite": suite_arg(), "split": {"type": "string", "enum": ["train", "test"]}, "size": {"type": "integer", "minimum": 1, "maximum": 200}}), &["suite"]),
        tool("get_history", "Every trial so far (parameters and metrics), optionally of one suite.", json!({"suite": suite_arg()}), &[]),
    ])
}

fn text_result(value: &Value, is_error: bool) -> Value {
    json!({
        "content": [{"type": "text", "text": serde_json::to_string_pretty(value).unwrap_or_default()}],
        "structuredContent": value,
        "isError": is_error,
    })
}

impl McpServer {
    /// A server with every suite at its defaults.
    #[must_use]
    pub fn new() -> Self {
        Self {
            params: Suite::ALL
                .iter()
                .map(|s| (s.name(), s.defaults()))
                .collect(),
            history: Vec::new(),
        }
    }

    /// The current parameters of `suite`.
    #[must_use]
    pub fn current(&self, suite: Suite) -> &BTreeMap<String, f64> {
        &self.params[suite.name()]
    }

    /// Handles one JSON-RPC message; `None` for notifications.
    pub fn handle(&mut self, msg: &Value) -> Option<Value> {
        let id = msg.get("id").cloned()?;
        let method = msg.get("method").and_then(Value::as_str).unwrap_or("");
        let params = msg.get("params").cloned().unwrap_or(json!({}));
        let result = match method {
            "initialize" => Ok(json!({
                "protocolVersion": params.get("protocolVersion").and_then(Value::as_str).unwrap_or(PROTOCOL_VERSION),
                "capabilities": {"tools": {}},
                "serverInfo": {"name": "robot-manipulation", "version": env!("CARGO_PKG_VERSION")},
                "instructions": INSTRUCTIONS,
            })),
            "ping" => Ok(json!({})),
            "tools/list" => Ok(json!({"tools": tools()})),
            "tools/call" => {
                let name = params.get("name").and_then(Value::as_str).unwrap_or("");
                let args = params.get("arguments").cloned().unwrap_or(json!({}));
                Ok(match self.call(name, &args) {
                    Ok(v) => text_result(&v, false),
                    Err(e) => text_result(&json!({"error": e}), true),
                })
            }
            _ => Err(json!({"code": -32601, "message": format!("method not found: {method}")})),
        };
        Some(match result {
            Ok(r) => json!({"jsonrpc": "2.0", "id": id, "result": r}),
            Err(e) => json!({"jsonrpc": "2.0", "id": id, "error": e}),
        })
    }

    /// Runs tool `name` with `args`.
    ///
    /// # Errors
    ///
    /// A message for the agent: unknown tool or suite, bad arguments.
    pub fn call(&mut self, name: &str, args: &Value) -> Result<Value, String> {
        let suite = || -> Result<Suite, String> {
            let s = args
                .get("suite")
                .and_then(Value::as_str)
                .ok_or("missing `suite`")?;
            Suite::from_name(s).ok_or_else(|| format!("unknown suite `{s}`"))
        };
        match name {
            "list_suites" => Ok(json!(Suite::ALL
                .iter()
                .map(|s| json!({"name": s.name(), "description": s.description()}))
                .collect::<Vec<_>>())),
            "get_parameters" => {
                let s = suite()?;
                let cur = self.current(s);
                Ok(json!(s
                    .parameters()
                    .into_iter()
                    .map(|p| json!({
                        "name": p.name, "description": p.description, "min": p.min, "max": p.max,
                        "integer": p.integer, "default": p.default, "current": cur[&p.name],
                    }))
                    .collect::<Vec<_>>()))
            }
            "set_parameters" => {
                let s = suite()?;
                let values: BTreeMap<String, f64> = args
                    .get("values")
                    .and_then(Value::as_object)
                    .ok_or("missing `values` object")?
                    .iter()
                    .map(|(k, v)| {
                        v.as_f64()
                            .map(|x| (k.clone(), x))
                            .ok_or_else(|| format!("`{k}` is not a number"))
                    })
                    .collect::<Result<_, _>>()?;
                let checked = s.validate(&values)?;
                let cur = self.params.get_mut(s.name()).expect("every suite");
                cur.extend(checked);
                Ok(json!({"current": cur}))
            }
            "reset_parameters" => {
                let s = suite()?;
                self.params.insert(s.name(), s.defaults());
                Ok(json!({"current": self.current(s)}))
            }
            "evaluate" => {
                let s = suite()?;
                let split = match args.get("split").and_then(Value::as_str).unwrap_or("train") {
                    "train" => Split::Train,
                    "test" => Split::Test,
                    other => return Err(format!("split must be train or test, not `{other}`")),
                };
                let size = args.get("size").and_then(Value::as_u64).unwrap_or(20);
                if !(1..=200).contains(&size) {
                    return Err("size must be in 1..=200".into());
                }
                let params = self.current(s).clone();
                let metrics = s.evaluate(&params, split, size as usize)?;
                let trial = Trial {
                    id: self.history.len() + 1,
                    suite: s,
                    split,
                    size: size as usize,
                    params,
                    metrics,
                };
                let out = trial.to_json();
                self.history.push(trial);
                Ok(out)
            }
            "get_history" => {
                let only = args.get("suite").and_then(Value::as_str);
                Ok(json!(self
                    .history
                    .iter()
                    .filter(|t| only.is_none_or(|n| t.suite.name() == n))
                    .map(Trial::to_json)
                    .collect::<Vec<_>>()))
            }
            _ => Err(format!("unknown tool `{name}`")),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rpc(server: &mut McpServer, id: u64, method: &str, params: Value) -> Value {
        server
            .handle(&json!({"jsonrpc": "2.0", "id": id, "method": method, "params": params}))
            .expect("a response")
    }

    #[test]
    fn speaks_mcp() {
        let mut s = McpServer::new();
        let init = rpc(
            &mut s,
            1,
            "initialize",
            json!({"protocolVersion": "2025-03-26"}),
        );
        assert_eq!(init["result"]["protocolVersion"], "2025-03-26");
        assert!(s
            .handle(&json!({"jsonrpc": "2.0", "method": "notifications/initialized"}))
            .is_none());
        let tools = rpc(&mut s, 2, "tools/list", json!({}));
        assert_eq!(tools["result"]["tools"].as_array().unwrap().len(), 6);
        let missing = rpc(&mut s, 3, "nope", json!({}));
        assert_eq!(missing["error"]["code"], -32601);
    }

    #[test]
    fn tunes_within_bounds_and_records_trials() {
        let mut s = McpServer::new();
        let call = |s: &mut McpServer, name: &str, args: Value| {
            rpc(s, 9, "tools/call", json!({"name": name, "arguments": args}))["result"].clone()
        };
        let bad = call(
            &mut s,
            "set_parameters",
            json!({"suite": "panda_planning", "values": {"rrt.step_rad": 5.0}}),
        );
        assert_eq!(bad["isError"], true);
        let ok = call(
            &mut s,
            "set_parameters",
            json!({"suite": "panda_planning", "values": {"rrt.step_rad": 0.5}}),
        );
        assert_eq!(ok["isError"], false);
        assert_eq!(s.current(Suite::PandaPlanning)["rrt.step_rad"], 0.5);
        let e = call(
            &mut s,
            "evaluate",
            json!({"suite": "panda_planning", "size": 2}),
        );
        assert_eq!(e["structuredContent"]["params"]["rrt.step_rad"], 0.5);
        assert_eq!(e["structuredContent"]["metrics"]["queries"], 6.0);
        let h = call(&mut s, "get_history", json!({}));
        assert_eq!(h["structuredContent"].as_array().unwrap().len(), 1);
        call(
            &mut s,
            "reset_parameters",
            json!({"suite": "panda_planning"}),
        );
        assert_eq!(s.current(Suite::PandaPlanning)["rrt.step_rad"], 0.3);
    }
}
