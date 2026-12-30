// SPDX-License-Identifier: Apache-2.0
/* Synthetic captures only. Run node --test tools/telemetry/test_telemetry_view.js. */
"use strict";
const assert = require("node:assert/strict");
const {scan, reduce, hz} = require("./telemetry-view.js");

function capture(rows, magic = "RSimTLM1") {
  const h = Buffer.alloc(16);
  h.write(magic);
  h.writeUInt32LE(72000000, 8);
  h.writeUInt32LE(60, 12);
  const parts = [h], index = new Map();
  let offset = 16, previous = 0;
  for (const [tick, kind, payload, epoch = 0] of rows) {
    const header = Buffer.alloc(16);
    header.writeUInt16LE(kind);
    header.writeUInt16LE(payload.length, 2);
    header.writeUInt32LE(epoch, 4);
    header.writeBigUInt64LE(BigInt(tick), 8);
    parts.push(header, payload);
    const second = Math.floor(tick / 72000000);
    if (!index.has(second)) {
      const pair = Buffer.alloc(16);
      pair.writeBigUInt64LE(BigInt(tick));
      pair.writeBigUInt64LE(BigInt(offset), 8);
      index.set(second, pair);
    }
    previous = tick;
    offset += 16 + payload.length;
  }
  const end = Buffer.alloc(16), footer = Buffer.alloc(16);
  end.writeUInt16LE(255);
  end.writeBigUInt64LE(BigInt(previous), 8);
  footer.writeBigUInt64LE(BigInt(index.size));
  footer.write("RSimIDX1", 8);
  return Buffer.concat([...parts, end, ...index.values(), footer]);
}

function sample(tick, flags = 0x1f51, epoch = 0) {
  const row = Buffer.alloc(560);
  for (const [at, size] of [[0, 232], [232, 144], [376, 184]]) {
    row.writeUInt32LE(1, at);
    row.writeUInt32LE(size, at + 4);
    row.writeUInt32LE(epoch, at + 12);
    row.writeBigUInt64LE(BigInt(tick), at + 24);
  }
  row.writeUInt32LE(flags, 512);
  return row;
}
function imu(z) {
  const row = Buffer.alloc(12);
  row.writeInt16LE(z, 4);
  row.writeInt16LE(16384, 10);
  return row;
}
function digital(levels, changed = 0x0fffffff) {
  const row = Buffer.alloc(8);
  row.writeUInt32LE(changed);
  row.writeUInt32LE(levels, 4);
  return row;
}
const reset = Buffer.alloc(0);
const blob = rows => new Blob([capture(rows)]);

// A reproducible offline smoke fixture with synthetic waveforms, a brief
// bumper press, one MCU reset, and one world epoch change.
function fixture() {
  const rows = [];
  let previous, pulses = [0, 0];
  for (let n = 0; n < 8000; n++) {
    const tick = n * 180000, epoch = +(n >= 5600);
    if (n === 3200) rows.push([tick, 4, reset]);
    const levels = ((n % 1000 < 350) << 11) | ((n === 2002) << 3) | ((n % 4 < 2) << 5);
    if (levels !== previous || n === 3200 || n === 5600) {
      rows.push([tick, 3, digital(levels, n && n !== 3200 && n !== 5600 ? levels ^ previous : undefined), epoch]);
      previous = levels;
    }
    if (n % 4 === 0) rows.push([tick, 2, imu(n === 2000 ? 15000 : Math.round(Math.sin(n / 170) * 965)), epoch]);
    if ([0, 7, 14].includes(n % 20)) {
      const row = sample(tick, 0x1f51, epoch);
      for (let i = 0; i < 2; i++) {
        const duty = 0.41 + 0.3 * Math.sin(n / 250 + i) * Math.cos(n / 1100);
        const speed = 0.37 * duty + 0.025 * Math.sin(n / 30);
        pulses[i] += Math.round(speed * 20);
        row.writeDoubleLE(duty, 440 + 8*i);
        row.writeDoubleLE(speed, 144 + 8*i);
        row.writeBigUInt64LE(BigInt(pulses[i]), 456 + 8*i);
      }
      rows.push([tick, 1, row, epoch]);
    }
  }
  return capture(rows);
}
if (process.argv[2] === "--fixture") {
  require("node:fs").writeFileSync(process.argv[3], fixture(), {flag:"wx"});
  process.exit(0);
}
const test = require("node:test");
test("QMC chips preserve distinct signed raw words, scales and gaps on invalid reads", async () => {
  function read(address, flags, gain) {
    const b = Buffer.alloc(24);
    b.writeBigUInt64LE(4294967395n, 0);
    b.writeInt16LE(-125, 8);
    b.writeInt16LE(500, 10);
    b.writeInt16LE(-32768, 12);
    b.writeUInt8(address, 14);
    b.writeUInt8(flags, 15);
    b.writeDoubleLE(gain, 16);
    return b;
  }
  const rows = [[0, 6, read(44, 45, 25)], [0, 7, read(45, 33, 100)],
                [1, 6, read(44, 32, 25)], [2, 6, read(44, 35, 25)], [3, 6, read(44, 65, 25)]];
  const log = await scan(new Blob([capture(rows, "RSimTLM2")]));
  assert.equal(log.stats[6].bytes, 160);
  const series = await reduce(log, ["qmc0.x_ut", "qmc1.x_ut", "qmc0.ap_tick", "qmc0.address", "qmc0.raw_z",
                                    "qmc0.skipped", "qmc0.self_test", "qmc0.valid"], 0, 4, 1);
  assert.deepEqual(series.map(t => t.hi), [-5, -1.25, 4294967395, 44, -32768, 1, 1, 1]);
  assert.deepEqual(series.map(t => t.count), [1, 1, 4, 4, 4, 4, 4, 4]);
  await assert.rejects(scan(blob(rows)));
  await assert.rejects(scan(new Blob([capture([[0, 6, read(44, 33, NaN)]], "RSimTLM2")])));
});

test("raw words, SI scales, ABI offsets, availability, sizes and rates", async () => {
  const row = sample(0, 128); // A library, no wall ADC, no loaded IMU word.
  row.writeDoubleLE(5.5, 160);
  row.writeDoubleLE(-1.25, 280);
  row.writeUInt32LE(4, 224);
  row.writeBigUInt64LE(123n, 464);
  const log = await scan(blob([[0, 1, row], [0, 2, imu(-1024)], [0, 3, digital(0)], [hz/100, 2, imu(300)]]));
  assert.equal(log.complete, true);
  assert.equal(log.stats[1].bytes, 576);
  assert.equal(log.stats[2].rate, 100);
  const ids = ["physics.load_l", "truth.yaw", "physics.slip_l", "live.pulses_r", "gz", "gz_rad_s",
               "az_m_s2", "live.raw_gz", "live.wall", "live.cliff_fl", "encoder_l", "ir_l"];
  const series = await reduce(log, ids, 0, hz/100, 1);
  assert.deepEqual(series.slice(0, 7).map(t => t.lo), [5.5, -1.25, 1, 123, -1024, -1024 * 0.00106591091, 9.80665]);
  assert.ok(series.slice(7).every(t => !t.bins.length));
});

test("one pixel preserves both extremes, repeated ticks and separate reset/epoch fragments", async () => {
  const log = await scan(blob([[0, 2, imu(0)], [1, 2, imu(800)], [1, 2, imu(-500)], [1, 4, reset],
                               [1, 2, imu(9)], [2, 2, imu(33), 1]]));
  assert.deepEqual(log.sections.map(s => s.reset), [false, true, false]);
  const [t] = await reduce(log, ["gz"], 0, 3, 1);
  assert.deepEqual(t.bins.map(b => [b.x, b.lo, b.hi, b.count, b.connected]),
                   [[0,-500,800,3,false],[0,9,9,1,false],[0,33,33,1,false]]);
});

test("indexed digital carry, instantaneous pulse, no stale hold after reset", async () => {
  const log = await scan(blob([[0, 1, sample(0)], [0, 3, digital(0x10000)],
                               [2*hz, 2, imu(1)], [3*hz, 3, digital(0x10008, 8)],
                               [3*hz, 3, digital(0x10000, 8)], [4*hz, 4, reset],
                               [5*hz, 1, sample(5*hz)]]));
  const reads = [], file = log.file;
  log.file = {slice(...args) { reads.push(args); return file.slice(...args); }};
  const [t, ir] = await reduce(log, ["bumper_l", "ir_l.inner_l"], 2*hz + 1, 5*hz, 1);
  assert.equal(reads[0][0], 16 + 576 + 24);
  assert.deepEqual([t.lo, t.hi, t.count, t.bins[0].until], [0, 1, 2, 4*hz]);
  assert.equal(ir.bins[0].carried, true);
  assert.equal(ir.bins[0].last, 1);
  const [after] = await reduce(log, ["bumper_l"], 4*hz, 5*hz, 1);
  assert.equal(after.bins.length, 0);
});

test("interrupted prefix, invalid index, malformed ABI, cancellable reading", async () => {
  const bytes = capture([[0, 2, imu(1)], [2, 2, imu(2)]]);
  const partial = await scan(new Blob([bytes.subarray(0, 16+28+17)]));
  assert.equal(partial.complete, false);
  assert.equal(partial.stats[2].count, 1);
  bytes.writeUInt32LE(1234, bytes.length-24);
  await assert.rejects(scan(new Blob([bytes])), /index entry/);
  await assert.rejects(scan(blob([[0, 1, Buffer.alloc(560)]])), /sample layout/);
  await assert.rejects(scan(blob([[0, 2, imu(2)]]), AbortSignal.abort()), /abort/i);
});

test("synthetic 20 second fixture", async () => {
  const log = await scan(new Blob([fixture()]));
  assert.deepEqual(Object.values(log.stats).map(s => s.count), [1200, 2000, 4001, 1]);
  const [t] = await reduce(log, ["gz"], 0, 20*hz, 500);
  assert.equal(t.hi, 15000);
  assert.ok(t.bins.length <= 502);
});

test("electrical stream requires TLM2, honors presence flags and keeps signed currents", async () => {
  const power = Buffer.alloc(76);
  power.writeUInt32LE(1+2+4+8+16+128+256);
  power.writeFloatLE(-0.75, 4);
  power.writeFloatLE(-0.125, 24);
  power.writeFloatLE(16, 52);
  power.writeFloatLE(4.2, 72);
  const rows = [[0, 5, Buffer.alloc(76)], [1, 5, power]];
  await assert.rejects(scan(blob(rows)), /unsupported record/);
  const archive = () => new Blob([capture(rows, "RSimTLM2")]);
  const log = await scan(archive());
  assert.equal(log.stats[5].bytes, 184);
  const traces = await reduce(log, ["power.pwm_l", "power.wheel_l_a", "power.pack_v", "power.seated",
    "power.pilot", "power.rated", "power.detector_v"], 0, 2, 1);
  assert.deepEqual(traces.map(t => t.lo), [-.75, -.125, 16, 1, 1, 0, Math.fround(4.2)]);
  assert.deepEqual(traces.map(t => t.count), [2, 1, 1, 1, 1, 1, 1]);
  power.writeFloatLE(NaN, 72);
  await assert.rejects(scan(archive()), /Nonfinite power/);
});

// Cut, flipped, overwritten and doubled, from a fixed seed: a capture is read
// or refused with the viewer's own sentence. SWEEPERSIM_FUZZ_SECONDS=N goes on
// for that long.
test("a changed capture is refused or read", async () => {
  const good = ["RSimTLM1", "RSimTLM2"].map(magic => capture(
    [[1, 2, imu(1)], [2, 3, digital(5)], [hz, 4, reset, 1], [3 * hz, 2, imu(2), 1], [3 * hz, 1, sample(3 * hz), 1]], magic));
  let state = 0x5eed;
  const below = limit => {
    state ^= state << 13; state ^= state >>> 17; state ^= state << 5;
    return (state >>> 0) % Math.max(limit, 1);
  };
  const seconds = Number(process.env.SWEEPERSIM_FUZZ_SECONDS || 0), begun = Date.now();
  for (let count = 0; seconds ? Date.now() - begun < 1000 * seconds : count < 1500; count++) {
    let data = Buffer.from(good[below(good.length)]);
    for (let changes = [1, 1, 2, 4][below(4)]; changes; changes--) {
      const at = below(data.length + 1), piece = [1, 2, 8, 16, 64][below(5)], kind = below(5);
      if (kind === 0) data = data.subarray(0, at);
      else if (kind === 1 && at < data.length) data[at] ^= 1 << below(8);
      else if (kind === 2) data.subarray(at, at + piece).fill([0, 1, 0x7f, 0xff][below(4)]);
      else if (kind === 3) data = Buffer.concat([data.subarray(0, at), data.subarray(at + piece)]);
      else data = Buffer.concat([data.subarray(0, at + piece), data.subarray(at)]);
    }
    try {
      const log = await scan(new Blob([data]));
      await reduce(log, ["gz", "bumper_l"], 0, 4 * hz, 8);
    } catch (fault) {
      assert.equal(fault.constructor, Error, `${fault.stack} on ${data.toString("base64")}`);
    }
  }
});
