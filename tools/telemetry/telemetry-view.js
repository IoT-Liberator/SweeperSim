// SPDX-License-Identifier: Apache-2.0
/* SweeperSim telemetry. A classic script so file:// works without a web server.
 * Parsing uses Blob slices. The catalog and reducers also run under Node. */
"use strict";
const Telemetry = (() => {
  const hz = 72000000;
  const streams = {
    1: {name: "sample", size: 560},
    2: {name: "imu", size: 12},
    3: {name: "digital", size: 8},
    4: {name: "reset", size: 0},
    5: {name: "power", size: 76, version: 2},
    6: {name: "qmc0", size: 24, version: 2},
    7: {name: "qmc1", size: 24, version: 2},
  };
  const channels = {};
  function add(id, kind, unit, read, options = {}) {
    channels[id] = {id, kind, unit, read, ...options};
  }

  // Offsets are relative to the payload, matching telemetry.py. Suppress
  // optional fields when their ABI validity flags are clear.
  function sample(name, at, unit, type = "Float64", valid = () => true) {
    add(name, 1, unit, (v, p) => valid(v, p) ? v["get" + type](p + at, true) : NaN);
  }
  function flag(at, mask) {
    return (v, p) => (v.getUint32(p + at, true) & mask) === mask;
  }
  function doubles(at, prefix, names, unit, valid) {
    for (const name of names.split(" ")) {
      sample(prefix + "." + name, at, unit, "Float64", valid);
      at += 8;
    }
  }
  doubles(32, "physics", "roll pitch", "rad");
  doubles(48, "physics", "accel_x accel_y accel_z", "m/s²");
  doubles(72, "physics", "yaw_rate", "rad/s");
  doubles(80, "physics", "suspension_l suspension_r compression_l compression_r", "m");
  doubles(112, "physics", "angle_l angle_r", "rad");
  doubles(128, "physics", "speed_l speed_r", "rad/s");
  doubles(144, "physics", "rim_l rim_r", "m/s");
  doubles(160, "physics", "load_l load_r", "N");
  doubles(176, "physics", "swivel", "rad");
  doubles(184, "physics", "roller", "rad", flag(224, 32));
  doubles(192, "physics", "bumper", "m");
  doubles(200, "physics", "cap", "m", flag(224, 16));
  doubles(208, "physics", "head", "rad", flag(224, 1));
  doubles(216, "physics", "rpm", "rpm", flag(224, 1));
  for (const [i, side] of ["l", "r"].entries()) {
    const slipping = flag(224, 4 << i);
    add("physics.slip_" + side, 1, "bit", (v, p) => +slipping(v, p));
  }
  doubles(264, "truth", "x y", "m");
  doubles(280, "truth", "yaw", "rad");
  doubles(288, "truth", "z", "m");
  doubles(296, "truth", "roll pitch", "rad");
  doubles(312, "truth", "scanner_x scanner_y", "m", flag(368, 1));
  doubles(328, "truth", "head", "rad", flag(368, 1));
  doubles(336, "truth", "rpm", "rpm", flag(368, 1));
  doubles(344, "truth", "bin", "bin", flag(368, 1));
  doubles(352, "truth", "scanner_z", "m", flag(368, 1));
  doubles(360, "truth", "floor_z", "m");
  doubles(408, "live", "forward", "m/s");
  doubles(416, "live", "yaw_rate", "rad/s");
  doubles(424, "live", "rim_l rim_r", "m/s");
  doubles(440, "live", "duty_l duty_r", "fraction");
  for (const [id, at] of [["pulses_l", 456], ["pulses_r", 464], ["rays", 552]]) {
    add("live." + id, 1, "count", (v, p) =>
      at === 552 && !(v.getUint32(p + 512, true) & 1) ? NaN : u64(v, p + at));
  }
  doubles(472, "live", "travel_mm", "mm");
  doubles(480, "live", "x y", "m");
  doubles(496, "live", "yaw", "rad");
  doubles(504, "live", "rpm", "rpm", flag(512, 1));
  sample("live.wall", 524, "ADC", "Uint32", flag(512, 12));
  const cliffs = ["cliff_fl", "cliff_fr", "cliff_sl", "cliff_sr"];
  for (const [i, name] of cliffs.entries()) {
    sample("live." + name, 528 + i * 2, "ADC", "Uint16", flag(512, 64 | (256 << i)));
  }
  sample("live.imu_hz", 548, "Hz", "Uint32", flag(512, 16));
  for (const [i, name] of ["gx", "gy", "gz", "ax", "ay", "az"].entries()) {
    const raw = (v, p) => v.getInt16(p + 2 * i, true);
    const scale = i < 3 ? 0.00106591091 : 9.80665 / 16384; // sensors/imu.rs
    add(name, 2, "counts", raw);
    add(name + (i < 3 ? "_rad_s" : "_m_s2"), 2, i < 3 ? "rad/s" : "m/s²",
        (v, p) => raw(v, p) * scale, {scale});
    sample("live.raw_" + name, 536 + i * 2, "counts", "Int16", flag(512, 16));
  }
  // Digital archive fields are states at changes. SIL has no encoder pins,
  // drop/bin switches or charging circuit. Dock masks are visible sectors.
  function digital(id, bit, width, valid) {
    const mask = (1 << width) - 1;
    add(id, 3, width === 1 ? "bit" : "mask",
        (levels, flags) => valid(flags) ? (levels >>> bit) & mask : NaN,
        {mask: mask << bit});
  }
  const names = ["key_a", "key_b", "key_c", "bumper_l", "bumper_r", "encoder_l", "encoder_r",
                 "drop_l", "drop_r", "cap", "bin_out", "seated", ...cliffs];
  names.forEach((name, i) => digital(name, i, 1, flags => {
    if (i >= 12) return !!(flags & (256 << (i - 12)));
    return i < 5 || i === 9 || (flags !== null && !(flags & 128));
  }));
  ["ir_l", "ir_t", "ir_r"].forEach((name, i) => {
    const dock = flags => !!(flags & 4096);
    digital(name, 16 + 4 * i, 4, dock);
    ["inner_l", "inner_r", "outer_l", "outer_r"].forEach((part, j) =>
      digital(name + "." + part, 16 + 4 * i + j, 1, dock));
  });

  // Power readings are synchronous with a board sample. Fields requiring
  // a missing source are gaps. Zero is a valid observation.
  const power = [
    ["pwm_l", "fraction", 0], ["pwm_r", "fraction", 0], ["fan_pwm", "fraction", 1],
    ["main_pwm", "fraction", 1], ["side_pwm", "fraction", 1], ["wheel_l_a", "A", 2],
    ["wheel_r_a", "A", 2], ["fan_a", "A", 2], ["main_a", "A", 2], ["side_a", "A", 2],
    ["fan_hz", "Hz", 1], ["rail_a", "A", 2], ["pack_v", "V", 8], ["cell_a", "A", 8],
    ["soc", "fraction", 8], ["adapter_v", "V", 8], ["adapter_a", "A", 8], ["detector_v", "V", 256],
  ];
  power.forEach(([name, unit, mask], i) => {
    const valid = flag(0, mask);
    add("power." + name, 5, unit, (v, p) => valid(v, p) ? v.getFloat32(p + 4 + 4*i, true) : NaN,
        {step: i < 5 || i === 10 || i >= 15});
  });
  ["feedback", "currents", "winding", "pack", "seated", "rated", "gate", "pilot", "detector", "cutoff"]
    .forEach((name, i) => {
      const read = flag(0, 1 << i), pack = flag(0, 8);
      add("power." + name, 5, "bit", (v, p) => i < 4 || pack(v, p) ? +read(v, p) : NaN);
    });

  // One stream per chip, at read completion. Keep all signed wire words
  // even when a stale, saturated or self-test read has no ambient field.
  for (const kind of [6, 7]) {
    const channel = (name, unit, read) => add(streams[kind].name + "." + name, kind, unit, read);
    const valid = (v, p) => (v.getUint8(p + 15) & 0x63) === 0x21;
    channel("ap_tick", "24 MHz", u64);
    channel("address", "I²C", (v, p) => v.getUint8(p + 14));
    channel("counts_per_ut", "count/µT", (v, p) => v.getFloat64(p + 16, true));
    for (const [name, shift, mask] of [["status",0,7], ["range_code",3,3], ["mode",5,3],
                                        ["ready",0,1], ["overflow",1,1], ["skipped",2,1], ["self_test",6,1]]) {
      channel(name, mask === 1 ? "bit" : "code", (v, p) => (v.getUint8(p + 15) >> shift) & mask);
    }
    channel("valid", "bit", (v, p) => +valid(v, p));
    ["x", "y", "z"].forEach((axis, i) => {
      const read = (v, p) => v.getInt16(p + 8 + 2*i, true);
      channel("raw_" + axis, "count", read);
      channel(axis + "_ut", "µT", (v, p) => valid(v, p) ? read(v, p) / v.getFloat64(p + 16, true) : NaN);
    });
  }

  function u64(v, at) {
    const n = v.getUint32(at, true) + 4294967296 * v.getUint32(at + 4, true);
    if (!Number.isSafeInteger(n)) throw Error("64-bit value outside browser precision. Use the Python reader.");
    return n;
  }
  const block = 4 * 1024 * 1024;
  async function read(file, start, end) {
    return new DataView(await file.slice(start, end).arrayBuffer());
  }

  // The byte offset always advances by whole records. A short last record
  // is recoverable only when the writer did not finish its footer.
  async function walk(log, offset, stop, visit, signal, progress) {
    const {file} = log;
    const end = log.index[indexAfter(log, stop - 1)]?.offset ?? log.end;
    let previous = -1;
    while (offset + 16 <= end) {
      const v = await read(file, offset, Math.min(end, offset + block));
      signal?.throwIfAborted();
      let p = 0;
      while (p + 16 <= v.byteLength) {
        const kind = v.getUint16(p, true);
        const length = v.getUint16(p + 2, true);
        const epoch = v.getUint32(p + 4, true);
        const tick = u64(v, p + 8);
        if (tick < previous || length !== (kind === 255 ? 0 : streams[kind]?.size) ||
            (kind !== 255 && !log.stats[kind])) {
          throw Error("Invalid or unsupported record at byte " + (offset + p));
        }
        if (kind === 255) {
          if (log.complete && offset + p + 16 !== end) throw Error("Invalid end offset");
          return;
        }
        if (tick >= stop) return;
        previous = tick;
        if (p + 16 + length > v.byteLength) break;
        visit(kind, tick, epoch, offset + p, v, p + 16);
        p += 16 + length;
      }
      if (!p) break;
      offset += p;
      progress?.(offset / end);
    }
    if (log.complete && end === log.end) throw Error("Missing end record");
  }

  async function scan(file, signal, progress) {
    const h = await read(file, 0, 16);
    const decode = new TextDecoder();
    const format = decode.decode(h.buffer.slice(0, 8));
    if (h.byteLength !== 16 || !["RSimTLM1", "RSimTLM2"].includes(format) ||
        h.getUint32(8, true) !== hz || h.getUint32(12, true) !== 60) throw Error("Expected an RSimTLM1 or RSimTLM2 capture");
    const tail = await read(file, file.size - 16, file.size);
    const complete = decode.decode(tail.buffer.slice(8)) === "RSimIDX1";
    const count = complete ? u64(tail, 0) : 0;
    const end = complete ? file.size - 16 * (1 + count) : file.size;
    if (complete && end < 32) throw Error("Invalid index length");
    const log = {file, format, complete, end, sections: [], index: [], stats: {}, first: null, last: null};
    for (const [k, s] of Object.entries(streams)) {
      if (s.version > Number(format.slice(-1))) continue;
      log.stats[k] = {name: s.name, first: null, last: null, count: 0, bytes: 0, rate: null};
    }
    let section, held = null, second = -1;
    await walk(log, 16, Infinity, (kind, tick, epoch, offset, v, p) => {
      if (!section || section.epoch !== epoch || kind === 4) {
        section = {epoch, reset: kind === 4, first: tick, offset, flags: null};
        log.sections.push(section);
        held = null;
      }
      section.last = tick;
      if (Math.floor(tick / hz) !== second) {
        second = Math.floor(tick / hz);
        // Keep only the last digital state entering each occupied second.
        log.index.push({tick, offset, held, section: log.sections.length - 1});
      }
      if (kind === 3) held = v.getUint32(p + 4, true);
      if (kind === 5) {
        for (let i = 0; i < power.length; i++) {
          if (!Number.isFinite(v.getFloat32(p + 4 + 4*i, true))) throw Error("Nonfinite power reading at byte " + offset);
        }
      }
      if (kind === 6 || kind === 7) {
        const address = v.getUint8(p + 14), gain = v.getFloat64(p + 16, true);
        if (!address || address >= 128 || v.getUint8(p + 15) >= 96 || !(gain > 0 && Number.isFinite(gain))) {
          throw Error("Invalid QMC source, mode or gain at byte " + offset);
        }
      }
      if (kind === 1) {
        for (const [at, size] of [[0, 232], [232, 144], [376, 184]]) {
          if (v.getUint32(p + at, true) !== 1 || v.getUint32(p + at + 4, true) !== size) {
            throw Error("Unexpected sample layout at byte " + offset);
          }
        }
        section.flags ??= v.getUint32(p + 512, true);
      }
      log.first ??= tick;
      log.last = tick;
      const stat = log.stats[kind];
      stat.first ??= tick;
      stat.last = tick;
      stat.count++;
      stat.bytes += 16 + streams[kind].size;
    }, signal, progress);
    if (complete) {
      if (count !== log.index.length) throw Error("Index count mismatch");
      const index = await read(file, end, file.size - 16);
      log.index.forEach(({tick, offset}, i) => {
        if (tick !== u64(index, i * 16) || offset !== u64(index, i * 16 + 8)) {
          throw Error("Incorrect index entry " + i);
        }
      });
    }
    for (const s of Object.values(log.stats)) {
      if (s.last > s.first) s.rate = (s.count - 1) * hz / (s.last - s.first);
    }
    return log;
  }

  function indexAfter(log, tick) {
    let lo = 0, hi = log.index.length;
    while (lo < hi) {
      const mid = Math.floor((lo + hi) / 2);
      if (log.index[mid].tick <= tick) lo = mid + 1;
      else hi = mid;
    }
    return lo;
  }

  // Keep the first/last values for continuity and both extrema for spikes.
  // Never connect a reset, a missing field or a break in analog sampling.
  async function reduce(log, ids, start, stop, width, signal) {
    const tracks = ids.map(id => ({channel: channels[id], bins: [], current: null,
                                  lo: Infinity, hi: -Infinity, count: 0}));
    if (!log.index.length) return tracks;
    const groups = {};
    for (const track of tracks) (groups[track.channel.kind] ??= []).push(track);
    const states = groups[3] || [];
    const entry = log.index[Math.max(0, indexAfter(log, start) - 1)];
    let {held, section} = entry;
    function put(track, tick, value, carried = false) {
      if (!Number.isFinite(value)) { track.current = null; return; }
      const x = Math.floor((tick - start) / (stop - start) * width);
      let bin = track.current;
      const connected = bin && (track.channel.kind === 3 || tick - bin.lastTick <= hz / 20);
      if (!connected || bin.x !== x) {
        bin = {x, firstTick: tick, first: value, lo: value, hi: value,
               count: 0, connected: !!connected, carried, section};
        track.bins.push(bin);
        track.current = bin;
      }
      bin.last = value;
      bin.lastTick = tick;
      bin.lo = Math.min(value, bin.lo);
      bin.hi = Math.max(value, bin.hi);
      track.lo = Math.min(value, track.lo);
      track.hi = Math.max(value, track.hi);
      if (!carried) { bin.count++; track.count++; }
    }
    function carry(until) {
      if (held !== null && until > start) {
        for (const t of states) put(t, start, t.channel.read(held, log.sections[section].flags), true);
      }
      held = null;
    }
    function finish(until) {
      carry(until);
      for (const t of states) if (t.current) t.current.until = until;
      for (const t of tracks) t.current = null;
    }
    await walk(log, entry.offset, stop, (kind, tick, epoch, offset, v, p) => {
      if (offset === log.sections[section + 1]?.offset) {
        finish(tick);
        section++;
      }
      if (tick < start) {
        if (kind === 3) held = v.getUint32(p + 4, true);
        return;
      }
      if (kind === 3) {
        carry(tick);
        const changed = v.getUint32(p, true), levels = v.getUint32(p + 4, true);
        for (const t of states) {
          if (!t.current || (t.channel.mask & changed)) {
            put(t, tick, t.channel.read(levels, log.sections[section].flags));
          }
        }
      } else if (groups[kind]) {
        for (const t of groups[kind]) put(t, tick, t.channel.read(v, p));
      }
    }, signal);
    finish(Math.min(stop, log.last + 1));
    return tracks;
  }
  return {hz, channels, scan, reduce};
})();
if (typeof module !== "undefined") module.exports = Telemetry;
