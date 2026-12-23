use crate::msg::{Cmd, GripState};
use anyhow::{ensure, Context, Result};
use serde::{Deserialize, Serialize};
use std::path::Path;

/// Saved steps. Arm moves will become one more kind of step once the arm runs.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Task { pub name: String, #[serde(default = "one")] pub repeat: u32, pub step: Vec<Step> }
fn one() -> u32 { 1 }

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Step { Hand(Cmd), Flow(Flow) }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "do", rename_all = "snake_case", deny_unknown_fields)]
pub enum Flow {
    /// wait, and fail if the grip state changes from `expect` meanwhile
    Wait { s: f64, #[serde(default)] expect: Option<GripState> },
    /// fail the task unless the grip ends in this state
    Expect { grip: GripState, #[serde(default = "five")] within_s: f64 },
    /// wait for Enter: for placing objects or moving the hand by hand
    Ask { text: String },
}
fn five() -> f64 { 5.0 }

impl Task {
    pub fn load(p: &Path) -> Result<Self> {
        let t: Task = toml::from_str(&std::fs::read_to_string(p).with_context(|| format!("cannot read {}", p.display()))?).with_context(|| format!("{} has a mistake", p.display()))?;
        ensure!(!t.step.is_empty() && t.repeat > 0, "the task has no steps");
        for s in &t.step { if let Step::Flow(Flow::Wait { s, .. } | Flow::Expect { within_s: s, .. }) = s { ensure!(s.is_finite() && *s >= 0.0 && *s <= 3600.0, "a step has a bad time: {s}"); } }
        Ok(t)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test] fn shipped_tasks_load() { for f in ["grip_and_release", "grip_auto"] { let t = Task::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../tasks/{f}.toml"))).unwrap(); assert!(matches!(t.step[0], Step::Hand(Cmd::Enable {}))); } }
}
