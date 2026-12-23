# SPDX-License-Identifier: Apache-2.0
"""Verify TIM2 CH3 LED PWM telemetry via bench/line_protocol.rs --live --external stepping.
Sends state queries and 5-second equivalent steps, collects ledPwmPct values,
prints only aggregate duty counts. No commands to robot or network.
"""
import subprocess, json, sys, collections

bin_path = "target/release/sweepersim-bench"
proc = subprocess.Popen(
    [bin_path, "--live", "--external"],
    stdin=subprocess.PIPE,
    stdout=subprocess.PIPE,
)

def req(cmd):
    proc.stdin.write((cmd + "\n").encode())
    proc.stdin.flush()
    return json.loads(proc.stdout.readline())

# Boot the MCU
s = req("step 180000000")
assert s["error"] is None, s["error"]
assert s["ready"], "MCU not ready"

# Collect ledPwmPct over ~5 virtual seconds (10 steps of 0.5s each)
step_ticks = 36_000_000  # 0.5s per step
duties = []
for _ in range(10):
    s = req(f"step {step_ticks}")
    assert s["error"] is None, s["error"]
    p = s.get("ledPwmPct")
    if p is not None:
        duties.append(round(p, 1))

proc.stdin.close()
proc.wait()

if not duties:
    print("WARN: ledPwmPct never present in responses")
    sys.exit(1)

distinct = len(set(duties))
print(f"ledPwmPct samples={len(duties)} distinct={distinct} min={min(duties):.1f}% max={max(duties):.1f}%")
buckets = collections.Counter(int(d) // 10 for d in duties)
for b in sorted(buckets):
    print(f"  {b*10:3d}-{b*10+9:3d}%: {'#'*buckets[b]} ({buckets[b]})")
