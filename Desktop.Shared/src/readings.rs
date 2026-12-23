// SPDX-License-Identifier: Apache-2.0
use crate::{Live, Session, HZ};
pub const SENSORS: [&str; 11] = [
    "Cliff front-left",
    "Dock IR ×3",
    "Bumper",
    "Cliff side-left",
    "IMU BMI160",
    "Left wheel",
    "Cliff front-right",
    "Cliff side-right",
    "Wall follow",
    "LiDAR",
    "Right wheel",
];
pub fn readings(r: Live) -> [String; 11] {
    let Some(s) = r.signals() else {
        return std::array::from_fn(|_| "No signal".into());
    };
    let cliff = |i: usize| match s.cliff[i] {
        0 => "Not fitted".into(),
        1 => "No signal".into(),
        3 => "Drop".into(),
        _ if s.cliff_adc != 0 => format!("ADC {}", [r.fl, r.fr, r.sl, r.sr][i]),
        _ => "Floor".into(),
    };
    let [left, top, right] = s.masks;
    [
        cliff(0),
        if s.ir != 0 {
            format!("{left:X} · {top:X} · {right:X}")
        } else {
            "No signal".into()
        },
        if s.bumper != [0, 0] {
            "Contact".into()
        } else {
            "Clear".into()
        },
        cliff(2),
        if s.imu != 0 {
            format!("{:.2} rad/s", s.gyro[2])
        } else {
            "No signal".into()
        },
        format!("{:.1} %", 100. * r.duty_l),
        cliff(1),
        cliff(3),
        match s.wall {
            0 => "Not fitted".into(),
            2 => format!("ADC {}", r.wall),
            _ => "No signal".into(),
        },
        if s.lidar != 0 {
            format!("{:.0} rpm", r.rpm)
        } else {
            "No signal".into()
        },
        format!("{:.1} %", 100. * r.duty_r),
    ]
}
impl Session {
    pub fn report(&self, tab: u32, tick: u64) -> String {
        let r = self.live;
        let p = self.view.cursor(tick);
        let t = self.view.truth;
        match tab{
        0=>format!("T+{:.4} s  ·  {} samples   {} lost\n\nPitch       {:8.3}°\nRoll        {:8.3}°\nYaw rate    {:8.3} rad/s\nBumper      {:8.3} mm\nScanner cap {:8.3} mm\nCaster      {:8.3}°\nRoller      {:8.3}°\nLiDAR       {:8.3} rpm\n\n                 Left     Right\nAngle °     {:9.2} {:9.2}\nSpeed rad/s {:9.2} {:9.2}\nLoad N      {:9.3} {:9.3}\nSprings mm  {:9.3} {:9.3}",
        p.ticks as f64/HZ,self.view.stats.count,self.view.stats.dropped,p.pitch.to_degrees(),p.roll.to_degrees(),p.yaw_rate,p.bumper*1e3,p.cap*1e3,p.swivel.to_degrees(),p.roller.to_degrees(),p.rpm,p.angle_l.to_degrees()%360.,p.angle_r.to_degrees()%360.,p.speed_l,p.speed_r,p.load_l,p.load_r,p.spring_l*1e3,p.spring_r*1e3),
        1=>format!("Position   {:.3}   {:.3} m\nHeading    {:.2}°\nVelocity   {:.1} mm/s\nYaw rate   {:.3} rad/s\nWheel PWM  {:.1} / {:.1} %\nRims       {:.3} / {:.3} m/s\nEncoders   {} / {}\nTravel     {:.3} m\nLiDAR      {:.1} rpm",r.x,r.y,r.yaw.to_degrees(),r.velocity*1000.,r.angular,r.duty_l*100.,r.duty_r*100.,r.rim_l,r.rim_r,r.left,r.right,r.travel,r.rpm),
        2=>format!("IMU {} Hz\nGyroscope   {} {} {}\nAcceleration {} {} {}\nBody        {:.2} {:.2} {:.2} m/s²\nLiDAR       {:.1} rpm · {} rays\nScan batches {}\nBearing     {:.2}°\nPlane       {:.4} m\nBin         {:.1} / {}",r.imu_hz,r.gx,r.gy,r.gz,r.ax,r.ay,r.az,p.ax,p.ay,p.az,r.rpm,r.rays,self.scans,(t.head+t.yaw).to_degrees(),t.scanner_z,t.bin,t.bins),
        3=>SENSORS.iter().zip(readings(r)).map(|(k,v)|format!("{k:20}  {v}\n")).collect(),
        4=>if self.config.bench(){self.register_dump()}else if self.core.is_empty(){"No R16 counters yet".into()}else{self.core.iter().map(|(k,v)|format!("{k:20}  {v}\n")).collect()},
        _=>{
          if !self.capture.power{return "Select a new recording and enable TLM2 in Session settings.".into()}
          let e=self.view.electrical;let v=e.values;
          let mut txt=format!("Epoch {} · {} samples · T+{:.3} s",e.epoch,e.count,e.tick as f64/HZ);
          if e.available&1!=0{
            txt+=&format!("\nWheel PWM   {:.1} / {:.1} %",v[0]*100.,v[1]*100.);
            if e.flags&1!=0{txt+=&format!("\nFan         {:.0} Hz",v[10]);}
            if e.flags&2!=0{txt+=&format!("\nMotor load  {:.3} A",v[11]);}
            if e.flags&8!=0{
                txt+=&format!("\nBattery     {:.2} V   {:.3} A   {:.1} %\nDock input  {:.2} V   {:.3} A\n",v[12],v[13],v[14]*100.,v[15],v[16]);
                for (i,key) in [(4,"Seat"),(5,"Rated"),(6,"Gate"),(7,"Pilot"),(9,"Cut")]{txt+=&format!("{key} {}  ",if e.flags&(1<<i)!=0{"on"}else{"off"});}
                if e.flags&256!=0{txt+=&format!("\nDetector    {:.2} V",v[17]);}
            }
          }
          for (i,m) in e.compass.iter().enumerate(){
            txt+=&format!("\n\nQMC {i}  ");
            if e.available&(2<<i)==0{txt+="No reads";continue}
            txt+=&format!("0x{:02X} · MCU {:.3} s · AP {:.3} s\n",m.addr,m.tick as f64/HZ,m.ap as f64/24e6);
            if m.meta&64!=0{txt+="Self-test"}else if m.meta&2!=0{txt+="Overflow"}else if m.meta&99==33{
                txt+=&format!("XYZ  {:.2}  {:.2}  {:.2} µT",m.x as f64/m.gain,m.y as f64/m.gain,m.z as f64/m.gain);
            }else{txt+="No fresh field"}
            txt+=&format!("\nRaw  {}  {}  {}",m.x,m.y,m.z);
          }
          txt
        }
    }
    }
    pub fn csv(&self, rays: bool, mcu: bool, linux: bool, tick: u64) -> String {
        if rays {
            if let Some(bench) = &self.bench_view {
                return bench.csv();
            }
            let mut s = String::from("bin,tick,start_x_m,start_y_m,end_x_m,end_y_m,range_m\n");
            for r in self.rays.values() {
                let [a, b, c, d, e] = r.points;
                s += &format!("{},{},{a},{b},{c},{d},{e}\n", r.bin, r.tick);
            }
            s
        } else {
            crate::trace::csv(
                self.events
                    .iter()
                    .filter(|e| e.0 <= tick && if e.1 >= 10 { linux } else { mcu }),
            )
        }
    }
    pub fn place(&mut self, x: f64, y: f64, yaw: f64) {
        if self.paused && self.config.bench() {
            let mut words: Vec<_> = self
                .scene_command
                .split_whitespace()
                .map(str::to_owned)
                .collect();
            if words.len() >= 7 {
                words[4] = x.to_string();
                words[5] = y.to_string();
                words[6] = yaw.to_string();
                self.send(&words.join(" "));
                self.trail.clear();
                self.view.clear_coverage();
            }
        }
    }
}
impl Session {
    pub fn active_rays(&self) -> impl Iterator<Item = &crate::Ray> {
        self.rays.values().filter(move |ray| {
            self.live
                .ticks
                .checked_sub(ray.tick)
                .is_some_and(|age| age <= crate::HZ as u64 / 2)
        })
    }
    pub fn scope_summary(&self, laser: bool) -> String {
        if laser {
            return format!(
                "{:.1} rpm   ·   {} current rays   ·   {} scan batches",
                self.live.rpm,
                self.active_rays().count(),
                self.scans
            );
        }
        let m = self.view.map;
        if self.view.grid.is_empty() {
            return "Waiting for SLAM map".into();
        }
        format!(
            "{} × {}   ·   {} poses   ·   {}",
            m.width,
            m.height,
            m.pairs,
            if m.flags & 4 != 0 {
                format!("RMS {:.2} cm    Peak {:.2} cm", m.rms * 100., m.peak * 100.)
            } else {
                "Waiting for alignment".into()
            }
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn measured_pending_absent_and_unknown_are_distinct() {
        assert_eq!(size_of::<crate::Signals>(), 208);
        assert_eq!(size_of::<Live>(), 184);
        let mut row = Live {
            abi: 1,
            size: 184,
            sequence: 1,
            flags: 1 << 8,
            ..Live::default()
        };
        assert_eq!(readings(row)[0], "No signal");
        assert_eq!(readings(row)[6], "Not fitted");
        assert_eq!(row.signals().unwrap().dock, [0; 4]);
        row.flags |= 1 << 6 | 1 << 4 | 1 << 13 | 1 << 14 | 1 << 29 | 1 << 12 | 5 << 16;
        row.fl = 318;
        row.gz = 500;
        assert_eq!(row.signals().unwrap().dock, [2, 1, 1, 2]);
        assert_eq!(readings(row)[0], "ADC 318");
        assert_eq!(readings(row)[1], "5 · 0 · 0");
        assert!(readings(row)[4].ends_with("rad/s"));
        row.cliff = 1;
        assert_eq!(readings(row)[0], "Drop");
        row.size = 0;
        assert!(row.signals().is_none());
    }
}
