// SPDX-License-Identifier: Apache-2.0
//! What the commands do.
use crate::mcp::{Result, Server};
use crate::sim::{Session, Setup};
use serde_json::{json, Value};

/// The events the firmware printed, without pose and map lines.
fn events(s: &mut Session) -> Result<Vec<String>> {
    let mut lines = s.console("")?;
    lines.retain(|l| !l.starts_with("@pose") && !l.starts_with("@map"));
    Ok(lines)
}

/// The figures worth a line each.
pub fn summary(m: &Value) -> String {
    let n = |v: &Value| v.as_f64().unwrap_or(f64::NAN);
    format!(
        "{:.0} s virtual, {:.1} m driven, {:.0} % of the reachable floor covered, {} bumps, {} floor sensor events\n\
         pose error {:.0} mm rms; docked: {}, charging: {}, battery {:.0} %",
        n(&m["duration_s"]),
        n(&m["distance_m"]),
        100.0 * n(&m["coverage"]["fraction"]),
        m["collisions"]["count"],
        m["cliff_events"],
        1000.0 * n(&m["odometry"]["rms_m"]),
        m["battery"]["docked"],
        m["battery"]["charging"],
        100.0 * n(&m["battery"]["soc"]),
    )
}

/// Leave the dock, clean for a minute, go home, charge.
pub fn quickstart(server: &mut Server) -> Result<()> {
    let mut s = Session::create(server, &Setup::scene("dock_room"))?;
    s.press("start")?;
    println!("cleaning for 60 s of virtual time...");
    s.run(60_000)?;
    s.press("dock")?;
    let charging = s.run_until_charging(180_000)?;
    println!("{}", events(&mut s)?.join("\n"));
    println!("{}", summary(&s.metrics()?));
    s.picture("coverage", "out/quickstart.png")?;
    if !charging {
        return Err("the robot did not reach the charger".into());
    }
    Ok(())
}

/// One break: what to inject, for how long, and what the firmware must say.
struct Trial {
    name: &'static str,
    fault: &'static str,
    target: &'static str,
    lasts_ms: Option<u64>,
    says: &'static str,
    /// How long after the injection the robot must be standing.
    stops_within_ms: u64,
}

const TRIALS: [Trial; 7] = [
    Trial {
        name: "open motor winding",
        fault: "wheel_free",
        target: "wheel.left",
        lasts_ms: None,
        says: "motor_fault",
        stops_within_ms: 3000,
    },
    Trial {
        name: "lost encoder",
        fault: "encoder_disconnected",
        target: "wheel.right",
        lasts_ms: None,
        says: "motor_fault",
        stops_within_ms: 12000,
    },
    Trial {
        name: "blind lidar",
        fault: "sensor_blocked",
        target: "lidar",
        lasts_ms: Some(10000),
        says: "lidar_blind",
        stops_within_ms: 3000,
    },
    Trial {
        name: "stuck bumper",
        fault: "bumper_stuck",
        target: "bumper.left",
        lasts_ms: None,
        says: "bumper_stuck",
        stops_within_ms: 7000,
    },
    Trial {
        name: "cut link",
        fault: "link_silence",
        target: "link_both",
        lasts_ms: Some(5000),
        says: "link_lost",
        stops_within_ms: 1000,
    },
    Trial {
        name: "halted motor controller",
        fault: "processor_halt",
        target: "mcu",
        lasts_ms: Some(5000),
        says: "link_lost",
        stops_within_ms: 1000,
    },
    Trial {
        name: "halted application processor",
        fault: "processor_halt",
        target: "ap",
        lasts_ms: Some(5000),
        says: "",
        stops_within_ms: 1000,
    },
];

/// Break one thing after another and check that the robot stops; then lose a
/// tenth of all frames and check that it does not care.
pub fn tour(server: &mut Server) -> Result<()> {
    let mut failed = 0;
    for t in &TRIALS {
        let mut s = Session::create(server, &Setup::scene("bathroom"))?;
        s.press("start")?;
        s.run(10_000)?;
        s.fault(t.fault, t.target, t.lasts_ms, Value::Null)?;
        s.run(t.stops_within_ms)?;
        let stopped = s.stays_put(1500)?;
        let said = t.says.is_empty() || !s.console(t.says)?.is_empty();
        let ok = stopped && said;
        failed += u32::from(!ok);
        println!(
            "{}  {:30} robot stopped: {stopped}, firmware noticed: {said}",
            if ok { "ok  " } else { "FAIL" },
            t.name
        );
        s.close()?;
    }
    let mut s = Session::create(server, &Setup::scene("bathroom"))?;
    s.fault("link_drop", "link_both", None, json!({"probability": 0.1}))?;
    s.press("start")?;
    s.run(30_000)?;
    let driven = s.metrics()?["distance_m"].as_f64().unwrap_or(0.0);
    let ok = driven > 1.0 && s.console("link_lost")?.is_empty();
    failed += u32::from(!ok);
    println!("{}  {:30} drove {driven:.1} m in 30 s", if ok { "ok  " } else { "FAIL" }, "10 % of frames lost");
    s.close()?;
    if failed > 0 {
        return Err(format!("{failed} trials failed"));
    }
    Ok(())
}

/// A longer run with the figures and pictures at the end.
pub struct Run {
    pub setup: Setup,
    pub name: String,
    pub seconds: u64,
    pub dock_at: Option<u64>,
    /// Faults: when (s), fault, target, duration (s; 0 for good).
    pub faults: Vec<(u64, String, String, u64)>,
}

pub fn run(server: &mut Server, mut plan: Run) -> Result<()> {
    if let Some((path, ms)) = &mut plan.setup.record {
        (*path, *ms) = (format!("out/{}.rec", plan.name), (*ms).min(plan.seconds * 1000));
    }
    let mut s = Session::create(server, &plan.setup)?;
    s.press("start")?;
    plan.faults.sort_by_key(|f| f.0);
    let mut now = 0;
    let mut pending = plan.faults.into_iter().peekable();
    while now < plan.seconds {
        let mut next = (now + 120).min(plan.seconds);
        for at in [plan.dock_at, pending.peek().map(|f| f.0)].into_iter().flatten() {
            if at > now {
                next = next.min(at);
            }
        }
        while let Some((_, fault, target, lasts)) = pending.next_if(|f| f.0 <= now) {
            s.fault(&fault, &target, (lasts > 0).then_some(lasts * 1000), Value::Null)?;
        }
        if plan.dock_at == Some(now) {
            s.press("dock")?;
        }
        s.run((next - now) * 1000)?;
        now = next;
        println!("{now} s");
    }
    println!("{}", events(&mut s)?.join("\n"));
    println!("{}", summary(&s.metrics()?));
    for view in ["coverage", "map"] {
        s.picture(view, &format!("out/{}_{view}.png", plan.name))?;
    }
    Ok(())
}
