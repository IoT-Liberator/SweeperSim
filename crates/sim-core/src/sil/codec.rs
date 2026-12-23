// SPDX-License-Identifier: Apache-2.0
//! The structs of `sil.h` as canonical bytes (C layout, little-endian,
//! padding zero), with a name for every field so that a replay can say which
//! one differs. A struct's own memory is not used: its padding is not defined.
use sweepersim_sil::io::{Board, Outputs};
use sweepersim_sil::v2;
use sweepersim_sil::{Actuation, Sensors};

#[derive(Clone, Copy)]
pub(crate) enum Type {
    U,
    I,
    F,
}

#[derive(Default)]
pub(crate) struct Fields {
    pub bytes: Vec<u8>,
    /// Name, offset, length and type of every field, when asked for.
    pub names: Option<Vec<(String, usize, usize, Type)>>,
}

impl Fields {
    pub fn named() -> Self {
        Self { bytes: Vec::new(), names: Some(Vec::new()) }
    }

    fn put(&mut self, name: impl Fn() -> String, bytes: &[u8], kind: Type) {
        if let Some(names) = &mut self.names {
            names.push((name(), self.bytes.len(), bytes.len(), kind));
        }
        self.bytes.extend_from_slice(bytes);
    }

    fn u32(&mut self, name: &str, v: u32) {
        self.put(|| name.into(), &v.to_le_bytes(), Type::U);
    }
    fn u64(&mut self, name: &str, v: u64) {
        self.put(|| name.into(), &v.to_le_bytes(), Type::U);
    }
    fn f64(&mut self, name: &str, v: f64) {
        self.put(|| name.into(), &v.to_le_bytes(), Type::F);
    }
    fn f64s(&mut self, name: &str, v: &[f64]) {
        for (i, v) in v.iter().enumerate() {
            self.put(|| format!("{name}[{i}]"), &v.to_le_bytes(), Type::F);
        }
    }

    pub fn sensors(&mut self, s: &Sensors) {
        self.u32("abi", s.abi);
        self.u32("size", s.size);
        self.u64("tick", s.tick);
        self.f64("dt", s.dt);
        for (i, v) in s.pulses.iter().enumerate() {
            self.u64(&format!("pulses[{i}]"), *v);
        }
        self.f64s("wheels", &s.wheels);
        self.f64s("accel", &s.accel);
        self.f64s("gyro", &s.gyro);
        for (name, raw) in [("raw_gyro", &s.raw_gyro), ("raw_accel", &s.raw_accel)] {
            for (i, v) in raw.iter().enumerate() {
                self.put(|| format!("{name}[{i}]"), &v.to_le_bytes(), Type::I);
            }
        }
        for (name, v) in [
            ("bumper", s.bumper), ("cliff", s.cliff), ("keys", s.keys), ("lds_bumper", s.lds_bumper),
            ("ray_count", s.ray_count), ("reserved", s.reserved),
        ] {
            self.u32(name, v);
        }
        self.u32("padding", 0);
        for (i, r) in s.rays.iter().enumerate() {
            self.u64(&format!("rays[{i}].tick"), r.tick);
            self.u32(&format!("rays[{i}].bin"), r.bin);
            self.u32(&format!("rays[{i}].reserved"), r.reserved);
            self.f64(&format!("rays[{i}].metres"), r.metres);
            self.f64(&format!("rays[{i}].angle"), r.angle);
        }
    }

    pub fn actuation(&mut self, a: &Actuation) {
        self.u32("abi", a.abi);
        self.u32("size", a.size);
        self.u32("flags", a.flags);
        self.u32("reserved", a.reserved);
        self.f64s("duty", &a.duty);
        self.f64("linear", a.linear);
        self.f64("angular", a.angular);
    }

    pub fn board(&mut self, b: &Board) {
        self.u32("abi", b.abi);
        self.u32("size", b.size);
        self.u64("tick", b.tick);
        self.u32("flags", b.flags);
        self.u32("ir_levels", b.ir_levels);
        for v in b.cliff_adc.iter().chain([&b.wall_adc]).chain(&b.battery_adc) {
            self.put(|| "adc".into(), &v.to_le_bytes(), Type::U);
        }
        for (name, v) in [
            ("battery_v", b.battery_v), ("battery_a", b.battery_a), ("battery_c", b.battery_c),
            ("battery_soc", b.battery_soc), ("adapter_v", b.adapter_v), ("adapter_a", b.adapter_a),
        ] {
            self.f64(name, v);
        }
        self.f64s("wheel_current_a", &b.wheel_current_a);
        self.u32("fan_tach_hz", b.fan_tach_hz);
        self.u32("edge_count", b.edge_count);
        for e in &b.ir_edges {
            self.u64("ir_edges.tick", e.tick);
            self.u32("ir_edges.receiver", e.receiver);
            self.u32("ir_edges.level", e.level);
        }
    }

    pub fn outputs(&mut self, o: &Outputs) {
        self.u32("abi", o.abi);
        self.u32("size", o.size);
        self.u32("flags", o.flags);
        self.u32("reserved", o.reserved);
        self.f64("main_brush", o.main_brush);
        self.f64("side_brush", o.side_brush);
        self.f64("fan", o.fan);
        self.f64("scanner", o.scanner);
        self.f64("charge_current_a", o.charge_current_a);
        self.f64s("led", &o.led);
    }

    pub fn config(&mut self, c: &v2::Config) {
        // No padding, see the layout assertion in `v2`.
        // SAFETY: integers and floats only, every byte initialised.
        let bytes = unsafe {
            std::slice::from_raw_parts((c as *const v2::Config).cast::<u8>(), std::mem::size_of::<v2::Config>())
        };
        self.bytes.extend_from_slice(bytes);
    }

    /// Frames past `count` and data past a frame's length are zero.
    fn frames(&mut self, name: &str, frames: &[v2::Frame], count: usize) {
        for (i, f) in frames.iter().enumerate() {
            let f = if i < count { *f } else { v2::Frame::default() };
            self.u32(&format!("{name}[{i}].seq"), f.seq);
            self.put(|| format!("{name}[{i}].len"), &f.len.to_le_bytes(), Type::U);
            self.put(|| format!("{name}[{i}].flags"), &f.flags.to_le_bytes(), Type::U);
            self.u64(&format!("{name}[{i}].sent_tick"), f.sent_tick);
            for (j, byte) in f.data.iter().enumerate() {
                let byte = if j < usize::from(f.len) { *byte } else { 0 };
                self.put(|| format!("{name}[{i}].data[{j}]"), &[byte], Type::U);
            }
        }
    }

    pub fn input(&mut self, i: &v2::Input) {
        for (name, v) in [
            ("abi", i.abi), ("size", i.size), ("flags", i.flags), ("rx_count", i.rx_count), ("tx_free", i.tx_free),
            ("rx_waiting", i.rx_waiting),
        ] {
            self.u32(name, v);
        }
        self.sensors(&i.sensors);
        self.board(&i.board);
        self.actuation(&i.request);
        self.outputs(&i.requested);
        self.frames("rx", &i.rx, i.rx_count as usize);
    }

    pub fn output(&mut self, o: &v2::Output) {
        for (name, v) in [("abi", o.abi), ("size", o.size), ("tx_count", o.tx_count), ("reserved", o.reserved)] {
            self.u32(name, v);
        }
        self.actuation(&o.result);
        self.outputs(&o.outputs);
        self.frames("tx", &o.tx, o.tx_count as usize);
    }
}

/// A field's value as text, for a report.
pub(crate) fn show(bytes: &[u8], kind: Type) -> String {
    let mut wide = [0; 8];
    wide[..bytes.len().min(8)].copy_from_slice(&bytes[..bytes.len().min(8)]);
    match kind {
        Type::F => format!("{:?}", f64::from_le_bytes(wide)),
        Type::I => i16::from_le_bytes([wide[0], wide[1]]).to_string(),
        Type::U => u64::from_le_bytes(wide).to_string(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::size_of;

    // The canonical bytes keep the 64-bit layout everywhere; 32-bit x86 outside
    // Windows drops the structures' tail padding.
    #[test]
    #[cfg_attr(all(target_arch = "x86", not(windows)), ignore)]
    fn canonical_bytes_have_the_c_layout() {
        fn bytes(put: impl FnOnce(&mut Fields)) -> usize {
            let mut f = Fields::default();
            put(&mut f);
            f.bytes.len()
        }
        assert_eq!(bytes(|f| f.sensors(&Sensors::default())), size_of::<Sensors>());
        assert_eq!(bytes(|f| f.board(&Board::default())), size_of::<Board>());
        assert_eq!(bytes(|f| f.actuation(&Actuation::default())), size_of::<Actuation>());
        assert_eq!(bytes(|f| f.outputs(&Outputs::default())), size_of::<Outputs>());
        assert_eq!(bytes(|f| f.config(&v2::Config::default())), size_of::<v2::Config>());
        assert_eq!(bytes(|f| f.input(&v2::Input::default())), size_of::<v2::Input>());
        assert_eq!(bytes(|f| f.output(&v2::Output::default())), size_of::<v2::Output>());
    }
}
