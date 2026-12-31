// SPDX-License-Identifier: Apache-2.0
//! What a tool reports when it cannot do what was asked.

use serde_json::{json, Value};

/// A reportable error: a stable code, a message and what to do about it.
pub struct Fail {
    pub code: &'static str,
    pub message: String,
    pub hint: Option<String>,
    pub details: Option<Value>,
}

impl Fail {
    pub fn new(code: &'static str, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
            hint: None,
            details: None,
        }
    }
    pub fn hint(mut self, hint: impl Into<String>) -> Self {
        self.hint = Some(hint.into());
        self
    }
    pub fn details(mut self, details: Value) -> Self {
        self.details = Some(details);
        self
    }
    pub fn json(&self) -> Value {
        let mut e = json!({"code":self.code,"message":self.message});
        if let Some(hint) = &self.hint {
            e["hint"] = json!(hint);
        }
        if let Some(details) = &self.details {
            e["details"] = details.clone();
        }
        e
    }
}

pub type Answer<T = Value> = Result<T, Fail>;

pub fn invalid(message: impl Into<String>) -> Fail {
    Fail::new("invalid_argument", message)
}
