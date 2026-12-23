# SPDX-License-Identifier: Apache-2.0
"""
tools/diag/check-threads.py
Launches target/release/sweepersim-bench --live as a child process, sends drive/step
commands, then uses read-only libproc proc_pidinfo to verify that both
sweepersim-stm32 and sweepersim-physics named threads exist and have consumed OS CPU time.

Requirements:
  - Both sweepersim-stm32 AND sweepersim-physics named threads must exist.
  - After a 'drive' command followed by >5 s virtual time (step 432000000 =
    6 s @ 72 MHz), both threads must show a positive CPU-time delta (actual
    motion work was done by both threads).
  - sweepersim-physics quiescent (zero delta) is a FAIL — it must have done real work
    during the 6 s motion step.

No debugging tools, no raw memory, no network, no other processes touched.
macOS / Darwin only.
"""
import ctypes
import ctypes.util
import json
import os
import subprocess
import sys
import time

# Darwin proc_pidinfo flavours (bsd/sys/proc_info.h)
PROC_PIDLISTTHREADS = 6   # list uint64 thread IDs
PROC_PIDTHREADINFO  = 5   # struct proc_threadinfo per thread

# struct proc_threadinfo (bsd/sys/proc_info.h) — 104 bytes on arm64/x86-64
class ProcThreadInfo(ctypes.Structure):
    _fields_ = [
        ("pth_user_time",   ctypes.c_uint64),   # user ns
        ("pth_system_time", ctypes.c_uint64),   # system ns
        ("pth_cpu_usage",   ctypes.c_int32),
        ("pth_policy",      ctypes.c_int32),
        ("pth_run_state",   ctypes.c_int32),
        ("pth_flags",       ctypes.c_int32),
        ("pth_sleep_time",  ctypes.c_int32),
        ("pth_curpri",      ctypes.c_int32),
        ("pth_priority",    ctypes.c_int32),
        ("pth_maxpriority", ctypes.c_int32),
        ("pth_name",        ctypes.c_char * 64),
    ]

def eprint(*args):
    print(*args, file=sys.stderr)

def read_json_line(proc):
    line = proc.stdout.readline()
    if not line:
        return None
    return json.loads(line.decode("utf-8", "replace"))

def send_line(proc, s):
    proc.stdin.write((s + "\n").encode())
    proc.stdin.flush()

def load_libproc():
    path = ctypes.util.find_library("proc")
    if not path:
        path = "/usr/lib/system/libproc.dylib"
    lib = ctypes.CDLL(path, use_errno=True)
    lib.proc_pidinfo.argtypes = [
        ctypes.c_int, ctypes.c_int, ctypes.c_uint64,
        ctypes.c_void_p, ctypes.c_int,
    ]
    lib.proc_pidinfo.restype = ctypes.c_int
    return lib

def list_thread_ids(libproc, pid):
    buf = (ctypes.c_uint64 * 128)()
    n = libproc.proc_pidinfo(pid, PROC_PIDLISTTHREADS, 0,
                             ctypes.byref(buf), ctypes.sizeof(buf))
    if n <= 0:
        return []
    count = n // ctypes.sizeof(ctypes.c_uint64)
    return [int(buf[i]) for i in range(count)]

def thread_info(libproc, pid, tid):
    info = ProcThreadInfo()
    n = libproc.proc_pidinfo(pid, PROC_PIDTHREADINFO, tid,
                             ctypes.byref(info), ctypes.sizeof(info))
    if n != ctypes.sizeof(info):
        return None
    name = bytes(info.pth_name).split(b"\x00", 1)[0].decode("utf-8", "replace")
    return {
        "user":      int(info.pth_user_time),
        "system":    int(info.pth_system_time),
        "name":      name,
        "cpu_usage": int(info.pth_cpu_usage),
        "run_state": int(info.pth_run_state),
    }

def main():
    if sys.platform != "darwin":
        eprint("darwin only")
        return 1

    libproc = load_libproc()

    exe = os.path.join("target", "release", "sweepersim-bench")
    if not os.path.exists(exe):
        eprint("missing executable:", exe)
        return 1

    proc = subprocess.Popen(
        [exe, "--live"],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        env=os.environ.copy(),
        close_fds=True,
    )

    try:
        # Send 'drive 200 200' to engage wheel motors — this causes sweepersim-physics
        # to actively simulate robot motion during subsequent step commands.
        send_line(proc, "drive 200 200")
        resp = read_json_line(proc)
        if not isinstance(resp, dict) or resp.get("error") is not None:
            eprint("drive failed:", resp)
            return 1
        last_ticks = int(resp["ticks"]) if resp.get("ticks") is not None else None

        # --- snapshot thread list and baseline CPU times after drive ---
        tids = list_thread_ids(libproc, proc.pid)
        if not tids:
            eprint("no threads visible for pid", proc.pid)
            return 1

        start_cpu = {}   # tid -> (user_ns, system_ns)
        found     = {}   # thread name -> tid
        for tid in tids:
            info = thread_info(libproc, proc.pid, tid)
            if info and info["name"]:
                found[info["name"]] = tid
                start_cpu[tid] = (info["user"], info["system"])

        required = {"sweepersim-stm32", "sweepersim-physics"}
        missing  = required - set(found.keys())
        if missing:
            eprint("named threads not found:", missing)
            eprint("threads visible:", sorted(found.keys()))
            return 1

        # --- advance 6 s of virtual time (432 000 000 ticks @ 72 MHz) ---
        # 6 s > 5 s minimum; with drive 200 200 active, sweepersim-physics must work.
        send_line(proc, "step 432000000")
        resp = read_json_line(proc)
        if not isinstance(resp, dict) or resp.get("error") is not None:
            eprint("step failed:", resp)
            return 1
        if resp.get("ticks") is not None:
            t = int(resp["ticks"])
            if last_ticks is not None and t <= last_ticks:
                eprint("ticks did not advance after step")
                return 1
            last_ticks = t

        # small real-time pause so OS accounting flushes
        time.sleep(0.3)

        # --- measure CPU delta for each required thread ---
        tids2    = list_thread_ids(libproc, proc.pid)
        tids2set = set(tids2)
        deltas   = {}
        for name in required:
            tid  = found[name]
            info = thread_info(libproc, proc.pid, tid)
            if info is None:
                if tid not in tids2set:
                    eprint(f"thread {name} (tid={tid}) vanished")
                    return 1
                deltas[name] = 0
                continue
            u0, s0 = start_cpu.get(tid, (info["user"], info["system"]))
            delta = (info["user"] - u0) + (info["system"] - s0)
            deltas[name] = delta

        stm32_delta   = deltas.get("sweepersim-stm32", 0)
        physics_delta = deltas.get("sweepersim-physics", 0)

        # Both threads must show positive CPU-time delta across the 6 s motion step.
        # sweepersim-stm32: drives virtual MCU ticks.
        # sweepersim-physics: must actively simulate robot dynamics with drive 200 200 set.
        if stm32_delta <= 0:
            eprint("FAIL: sweepersim-stm32 shows no CPU progress during 6s motion step")
            eprint("deltas:", deltas)
            return 1

        if physics_delta <= 0:
            eprint("FAIL: sweepersim-physics shows no CPU progress during 6s motion step "
                   "(thread quiescent — physics simulation did not run)")
            eprint("deltas:", deltas)
            return 1

        # --- clean shutdown ---
        send_line(proc, "quit")
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5)
            eprint("simulator did not exit after quit")
            return 1

        print("pass")
        print("ticks:", last_ticks)
        print("threads:", ",".join(sorted(required)))
        print("sweepersim-stm32 step_cpu_delta_ns:", stm32_delta)
        print("sweepersim-physics step_cpu_delta_ns:", physics_delta)
        return 0

    finally:
        if proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=2)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

if __name__ == "__main__":
    raise SystemExit(main())
