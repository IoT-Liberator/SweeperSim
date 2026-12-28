// SPDX-License-Identifier: Apache-2.0
use std::process::ExitCode;
use sweep_client::demos::{self, Run};
use sweep_client::sim::Setup;
use sweep_client::Paths;

const USAGE: &str = "usage: sweep-client [--server FILE] [--library FILE] [--workspace DIR] COMMAND
  quickstart   leave the dock, clean for a minute, return and charge
  tour         break things one at a time and check that the robot stops
  run          a longer run with figures and pictures:
                 --scene ID (house_dock)  --pose X,Y,YAW  --for SECONDS (600)
                 --soc 0..1  --dock-at SECONDS  --name TEXT (run)
                 --fault AT_S,FAULT,TARGET[,FOR_S]  (repeatable)
                 --record SECONDS   write an input recording of the first SECONDS";

fn parse<T: std::str::FromStr>(text: &str) -> Result<T, String> {
    text.parse().map_err(|_| format!("not a number: {text}"))
}

fn main() -> ExitCode {
    match cli() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

fn cli() -> Result<(), String> {
    let exe = std::env::current_exe().map_err(|e| e.to_string())?;
    let mut paths = Paths::beside(exe.parent().ok_or("no directory")?);
    let mut plan =
        Run { setup: Setup::scene("house_dock"), name: "run".into(), seconds: 600, dock_at: None, faults: Vec::new() };
    let mut command = None;
    let mut pose = None;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        if !arg.starts_with("--") {
            command = Some(arg);
            continue;
        }
        let value = args.next().ok_or(USAGE)?;
        match arg.as_str() {
            "--server" => paths.sweepersim = value.into(),
            "--library" => paths.library = value.into(),
            "--workspace" => paths.workspace = value.into(),
            "--scene" => plan.setup.scene = value,
            "--pose" => {
                let v: Vec<f64> = value.split(',').map(parse).collect::<Result<_, _>>()?;
                pose = Some(<[f64; 3]>::try_from(v).map_err(|_| "--pose takes X,Y,YAW")?);
            }
            "--for" => plan.seconds = parse(&value)?,
            "--soc" => plan.setup.battery_soc = Some(parse(&value)?),
            "--dock-at" => plan.dock_at = Some(parse(&value)?),
            "--name" => plan.name = value,
            "--record" => plan.setup.record = Some((String::new(), parse::<u64>(&value)? * 1000)),
            "--fault" => {
                let p: Vec<&str> = value.split(',').collect();
                if !(3..=4).contains(&p.len()) {
                    return Err("--fault takes AT_S,FAULT,TARGET[,FOR_S]".into());
                }
                let lasts = p.get(3).map_or(Ok(0), |t| parse(t))?;
                plan.faults.push((parse(p[0])?, p[1].into(), p[2].into(), lasts));
            }
            _ => return Err(USAGE.into()),
        }
    }
    // The default house's station pose, seated: its own start pose stands with
    // the back to the station.
    plan.setup.start_pose = pose.or((plan.setup.scene == "house_dock").then_some([11.39, 3.333, -1.5708]));
    let command = command.ok_or(USAGE)?;
    if !["quickstart", "tour", "run"].contains(&command.as_str()) {
        return Err(USAGE.into());
    }
    let mut server = paths.server()?;
    match command.as_str() {
        "quickstart" => demos::quickstart(&mut server)?,
        "tour" => demos::tour(&mut server)?,
        _ => demos::run(&mut server, plan)?,
    }
    println!("pictures and recordings are under {}", paths.workspace.join("out").display());
    Ok(())
}
