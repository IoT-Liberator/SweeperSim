// SPDX-License-Identifier: Apache-2.0
//! How a session's errors, states and events are worded for the server.

use super::*;

fn reason_text(e: &SessionError) -> String {
    match e {
        SessionError::InvalidState { detail, .. } => detail.clone(),
        SessionError::InvalidArgument { detail } => detail.clone(),
        SessionError::Refused { detail, .. } => detail.clone(),
        SessionError::Unsupported { detail, .. } => detail.clone(),
        SessionError::NotAnswering { detail } | SessionError::BackendFailure { detail, .. } => {
            detail.clone()
        }
    }
}

pub(super) fn code_of(e: &SessionError) -> &'static str {
    match e {
        SessionError::InvalidState { .. } => "invalid_state",
        SessionError::InvalidArgument { .. } => "invalid_argument",
        SessionError::Refused { code, .. } => code,
        SessionError::Unsupported { .. } => "unsupported",
        SessionError::NotAnswering { .. } => "firmware_hung",
        SessionError::BackendFailure { .. } => "firmware_error",
    }
}

pub(super) fn failure(e: &SessionError) -> Value {
    json!({"code":code_of(e),"message":reason_text(e)})
}

pub(super) fn state_name(state: SessionState) -> &'static str {
    host_json::state(state)
}

/// Events worth keeping: contacts, keys, inputs, bytes on buses, console
/// lines and faults. Periodic samples travel in the chunk's sample row.
pub(super) fn keep(entry: &EventEntry, tickets: &[(String, InjectionTicket)]) -> Option<Value> {
    let t = entry.stamp.time.0;
    let mut v = match &entry.event {
        Event::Sensor(s) => {
            let id = s.sensor.0.as_str();
            let (SensorValue::Bumper(active) | SensorValue::Cliff(active)) = s.value else {
                return None;
            };
            // A floor sensor's signal is its name with `.drop`.
            let (kind, which) = match id.strip_suffix(".drop") {
                Some(sensor) => ("cliff", sensor),
                None => id.split_once('.')?,
            };
            json!({"kind":kind,"which":which,"active":active})
        }
        Event::Channel {
            id,
            value: ChannelValue::Digital(level),
        } if id.0.starts_with("panel.key.") => {
            json!({"kind":"key","which":id.0.trim_start_matches("panel.key."),"active":level})
        }
        Event::Channel {
            id,
            value: ChannelValue::Bytes(bytes),
        } => json!({"kind":"uart","channel":id.0,
            "hex":bytes.iter().map(|b| format!("{b:02x}")).collect::<String>()}),
        Event::Channel { .. } => {
            let mut all: Value =
                serde_json::from_str(&host_json::event(entry, entry.cursor.next)).ok()?;
            let object = all.as_object_mut()?;
            for k in ["record", "seq", "t_ns", "type"] {
                object.remove(k);
            }
            all["kind"] = json!("bus");
            all
        }
        Event::ConsoleLine { channel, bytes } => json!({"kind":"console","channel":channel.0,
            "text":String::from_utf8_lossy(bytes)}),
        Event::InjectionApplied(id) => {
            let name = tickets
                .iter()
                .find(|(_, t)| t.id == *id)
                .map(|(n, _)| n.as_str());
            json!({"kind":"input_applied","input":name})
        }
        Event::Fault { slot, detail, .. } => {
            json!({"kind":"fault","slot":slot.as_ref().map(|s| &s.0),"text":detail})
        }
        // A board logs its rays and poses; the poses reach the samples instead.
        Event::Log(text) if text.starts_with("SCAN_RAYS") || text.starts_with("POSE ") => {
            return None
        }
        Event::Log(text) if text.starts_with("LINK ") => {
            let mut frame: Value = serde_json::from_str(&text["LINK ".len()..]).ok()?;
            frame["kind"] = json!("link");
            frame
        }
        Event::Log(text) => match text.strip_prefix("DISTURBANCE ") {
            Some(what) => {
                let mut words = what.split(' ');
                let (kind, target, state) = (words.next(), words.next(), words.next());
                json!({"kind":"disturbance","fault":kind,"target":target,"active":state == Some("on"),"text":what})
            }
            None => json!({"kind":"log","text":text}),
        },
        Event::Host(text) => json!({"kind":"log","text":text}),
        Event::Loss { count, .. } => json!({"kind":"loss","count":count}),
        Event::Estimate(e) => {
            let map: Value = serde_json::from_str(&host_json::estimate(e)).ok()?;
            json!({"kind":"estimate","estimate":{"sampled_ns":map["sampled_ns"],"pose":map["pose"]}})
        }
        Event::Signal { .. } | Event::Contact(_) | Event::Truth(_) | Event::State(_) => {
            return None
        }
        // An agent asks for these itself.
        Event::Tracing(_) | Event::Key { .. } => return None,
    };
    v["t_ns"] = json!(t);
    Some(v)
}
