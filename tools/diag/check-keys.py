#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
check-keys.py — verify KeyA/KeyB/KeyC (Start/Home/Spot) panel button simulation
via the sweepersim-bench worker.

Usage: python3 -B tools/diag/check-keys.py

Hardware mapping:
  KeyA = Start  = PD7   (button 250 / key A 250)
  KeyB = Home   = PB4   (key B 250)
  KeyC = Spot   = PE14  (key C 250)

All three pins are released (held HIGH) from power-on before the boot step runs.
Then each key is pressed in turn with 250 ms pulses after the 5 s boot step.

UART2 frame format (channel 2 special logs):
  AA LENGTH EXTRA body...  (body = LENGTH+EXTRA bytes, escape-decoded)
  Special-log body: body[0] in 0xF7..0xFA → ASCII text in body[2:-1]
  Regular TLV key body: type(1) len(1) value(len) — nibble-encoded
    Key-down: high nibble 0x03, low nibble = key index (1-based)
    Key-up:   high nibble 0x04, low nibble = key index (1-based)
    RPT KEY:  type 0x0B, value = count

Fails:
  - boot_ok is False (firmware never signalled ready)
  - no key messages found in UART2 (neither TLV nibble nor special-log ASCII)
  - no button snapshots present
"""
import os, sys, json, subprocess, struct

BINARY = os.path.join("target", "release", "sweepersim-bench")
FIRMWARE = os.environ.get("SWEEPERSIM_FIRMWARE", "")
MS = 72_000  # ticks per ms at 72 MHz

# Key indices match button.rs KEY_PINS order: KeyA=Start/PD7, KeyB=Home/PB4, KeyC=Spot/PE14
KEY_NAMES = ["KeyA", "KeyB", "KeyC"]


def decode_uart2_bytes(events):
    """Extract channel-2 bytes from JSON events list."""
    raw = bytearray()
    for ev in events:
        try:
            if len(ev) >= 3 and ev[1] == 2:
                raw.append(ev[2] & 0xFF)
        except (IndexError, TypeError):
            pass
    return raw


def decode_tlv_frames(raw):
    """
    Parse UART2 frames: AA LENGTH EXTRA body...
    Body contains escape-decoded TLVs: type(1) len(1) value(len).
    Returns list of (type, bytes_value) tuples.
    """
    tlvs = []
    i = 0
    while i < len(raw):
        if raw[i] != 0xAA:
            i += 1
            continue
        if i + 2 >= len(raw):
            break
        length = raw[i + 1]
        extra = raw[i + 2]
        body_len = length + extra
        if i + 3 + body_len > len(raw):
            break
        body_raw = raw[i + 3: i + 3 + body_len]
        # Escape decode: 0xa9 0x00 -> 0xa9, 0xa9 0x01 -> 0xaa
        payload = []
        j = 0
        while j < len(body_raw):
            b = body_raw[j]
            if b == 0xA9 and j + 1 < len(body_raw):
                nxt = body_raw[j + 1]
                if nxt == 0:
                    payload.append(0xA9)
                elif nxt == 1:
                    payload.append(0xAA)
                else:
                    payload.append(b)
                    payload.append(nxt)
                j += 2
            else:
                payload.append(b)
                j += 1
        # Drop last byte (checksum) if present
        if payload:
            payload = payload[:-1]
        # Parse TLVs
        k = 0
        while k + 1 < len(payload):
            kind = payload[k]
            vlen = payload[k + 1]
            if k + 2 + vlen > len(payload):
                break
            tlvs.append((kind, bytes(payload[k + 2: k + 2 + vlen])))
            k += 2 + vlen
        i += 3 + body_len
    return tlvs


def label_key_tlv(kind, value):
    """
    Attempt to label key TLV events from channel-2 frames (nibble-encoded TLV).
    Key-down pattern -> KeyX-D; Key-up pattern -> KeyX-S.
    RPT KEY count reported for type 0x0B.
    Returns label string or None.
    """
    if len(value) == 1:
        v = value[0]
        # Key down: high nibble = 0x03, low nibble = key index (1-based)
        if (v >> 4) == 0x03:
            idx = (v & 0x0F) - 1
            if 0 <= idx < 3:
                return f"{KEY_NAMES[idx]}-D"
        # Key up: high nibble = 0x04, low nibble = key index (1-based)
        if (v >> 4) == 0x04:
            idx = (v & 0x0F) - 1
            if 0 <= idx < 3:
                return f"{KEY_NAMES[idx]}-S"
        # RPT KEY: type byte 0x0B, value = repeat count
        if kind == 0x0B:
            return f"RPT KEY {v}"
    if len(value) == 2 and kind == 0x0B:
        count = struct.unpack_from("<H", value)[0]
        return f"RPT KEY {count}"
    return None


def decode_special_log_labels(raw):
    """
    Scan UART2 raw bytes for special-log frames:
      AA LENGTH EXTRA body  (body = LENGTH+EXTRA bytes, escape-decoded)
      Special body: body[0] in 0xF7..0xFA → ASCII text = body[2:-1]
    Returns list of label strings found that match key name patterns
    (e.g. 'KeyA-D', 'KeyA-S', 'KeyB-D', etc.).
    """
    KEY_PATTERN_SUFFIXES = ["-D", "-S"]
    labels = []
    i = 0
    while i < len(raw):
        if raw[i] != 0xAA:
            i += 1
            continue
        if i + 2 >= len(raw):
            break
        length = raw[i + 1]
        extra  = raw[i + 2]
        body_len = length + extra
        if i + 3 + body_len > len(raw):
            break
        body_raw = raw[i + 3: i + 3 + body_len]
        # Escape decode
        payload = []
        j = 0
        while j < len(body_raw):
            b = body_raw[j]
            if b == 0xA9 and j + 1 < len(body_raw):
                nxt = body_raw[j + 1]
                if nxt == 0:
                    payload.append(0xA9)
                elif nxt == 1:
                    payload.append(0xAA)
                else:
                    payload.append(b)
                    payload.append(nxt)
                j += 2
            else:
                payload.append(b)
                j += 1
        # Special log: body[0] in 0xF7..0xFA, ASCII text in body[2:-1]
        if len(payload) >= 4 and 0xF7 <= payload[0] <= 0xFA:
            text = bytes(payload[2:-1]).decode("ascii", errors="replace").strip()
            # Scan text for key label tokens
            for token in text.split():
                for name in KEY_NAMES:
                    for suf in KEY_PATTERN_SUFFIXES:
                        if token == name + suf or token.startswith(name + suf):
                            labels.append(name + suf)
            # Also scan for RPT KEY pattern
            if "RPT" in text and "KEY" in text:
                labels.append(text.strip())
        i += 3 + body_len
    return labels


def run_test():
    if not FIRMWARE:
        print("SKIP: SWEEPERSIM_FIRMWARE not set", flush=True)
        return 0

    BOOT_TICKS   = 5 * 72_000_000   # 5 s at 72 MHz — must be >= 5 s virtual
    PRESS_TICKS  = 250 * MS          # 250 ms press window
    SETTLE_TICKS = 500 * MS          # 500 ms settle after release

    # Pin mapping: KeyA=Start/PD7, KeyB=Home/PB4, KeyC=Spot/PE14.
    # The simulator "button" / "key X" commands assert the corresponding GPIO
    # active-low pin; pins start released (HIGH) so the firmware sees them as
    # not-pressed at power-on.  We step 5 s to let the firmware boot fully,
    # then press each key in turn.
    cmds = [
        # Boot: run 5 s of virtual time first so firmware initialises
        f"step {BOOT_TICKS}",
        "state",
        # KeyA (Start / PD7) — 250 ms press
        "button 250",
        f"step {PRESS_TICKS}",
        f"step {SETTLE_TICKS}",
        "state",
        # KeyB (Home / PB4) — 250 ms press
        "key B 250",
        f"step {PRESS_TICKS}",
        f"step {SETTLE_TICKS}",
        "state",
        # KeyC (Spot / PE14) — 250 ms press
        "key C 250",
        f"step {PRESS_TICKS}",
        f"step {SETTLE_TICKS}",
        "state",
        "quit",
    ]
    input_bytes = ("\n".join(cmds) + "\n").encode()

    proc = subprocess.run(
        [BINARY, "--live", "--firmware", FIRMWARE],
        input=input_bytes,
        capture_output=True,
        timeout=120,
    )

    lines = proc.stdout.decode(errors="replace").splitlines()
    results = []
    for line in lines:
        line = line.strip()
        if not line:
            continue
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            continue
        results.append(obj)

    if not results:
        print("FAIL: no JSON output from worker", flush=True)
        return 1

    # ── boot check ──────────────────────────────────────────────────────────
    boot_ok = any(r.get("ready") for r in results)
    print(f"boot_ok={boot_ok}", flush=True)
    if not boot_ok:
        print("FAIL: firmware never signalled ready (boot_ok=False)", flush=True)
        return 1

    btn_fields = [r.get("button") for r in results if "button" in r]
    print(f"button_field_count={len(btn_fields)}", flush=True)

    # ── UART2 channel-2 raw byte collection ─────────────────────────────────
    all_raw = bytearray()
    for r in results:
        all_raw.extend(decode_uart2_bytes(r.get("events", [])))
    print(f"uart2_bytes={len(all_raw)}", flush=True)

    # ── TLV nibble-encoded key labels ────────────────────────────────────────
    tlvs = decode_tlv_frames(all_raw)
    print(f"tlv_count={len(tlvs)}", flush=True)

    seen_labels = []
    for kind, value in tlvs:
        lbl = label_key_tlv(kind, value)
        if lbl:
            if lbl not in seen_labels:
                seen_labels.append(lbl)
            print(f"  TLV type=0x{kind:02x} len={len(value)} label={lbl}", flush=True)

    # ── Special-log ASCII key labels (body[0] 0xF7-0xFA → body[2:-1]) ───────
    special_labels = decode_special_log_labels(all_raw)
    for lbl in special_labels:
        if lbl not in seen_labels:
            seen_labels.append(lbl)
        print(f"  SPECIAL_LOG label={lbl}", flush=True)

    all_key_labels = [l for l in seen_labels
                      if any(l.startswith(n) for n in KEY_NAMES)]
    print(f"key_labels_seen={all_key_labels}", flush=True)

    errors = 0

    # ── Require actual UART2 key messages ───────────────────────────────────
    if not all_key_labels:
        print("FAIL: no key labels found in UART2 channel-2 frames "
              "(no KeyA-D/KeyA-S/KeyB-D/KeyB-S/KeyC-D/KeyC-S detected)", flush=True)
        errors += 1
    else:
        print("UART2_KEY_MESSAGES_OK", flush=True)

    # ── Button snapshot checks ───────────────────────────────────────────────
    state_snaps = [r for r in results if "button" in r]
    if state_snaps:
        last = state_snaps[-1].get("button", {})
        kc = last.get("keyCount", 0)
        lk = last.get("lastKey")
        print(f"final keyCount={kc} lastKey={lk}", flush=True)
        if kc >= 3:
            print("KEY_COUNT_OK", flush=True)
        else:
            print(f"WARN: expected keyCount>=3 got {kc}", flush=True)
        if lk == "KeyC":
            print("LAST_KEY_OK", flush=True)
        else:
            print(f"WARN: expected lastKey=KeyC got {lk}", flush=True)
    else:
        print("FAIL: no button field in snapshots", flush=True)
        errors += 1

    ldb_snaps = [r for r in results if "ldsBumper" in r]
    print(f"ldsBumper_field_count={len(ldb_snaps)}", flush=True)
    if ldb_snaps:
        print("LDS_BUMPER_FIELD_OK", flush=True)

    if errors == 0:
        print("CHECK_KEYS_OK", flush=True)
    else:
        print(f"CHECK_KEYS_FAIL errors={errors}", flush=True)
    return errors


if __name__ == "__main__":
    sys.exit(run_test())
