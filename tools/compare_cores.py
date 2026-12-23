# SPDX-License-Identifier: Apache-2.0
"""Small independent Cortex-M3 register checks. No OEM image is read."""
import os
from pathlib import Path
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT / ".work"
sys.path.insert(0, str(WORK / "unicorn"))
import unicorn as uc
from unicorn import arm_const as arm

PC = 0x20002000
REGS = [getattr(arm, f"UC_ARM_REG_R{i}") for i in range(13)] + [
    arm.UC_ARM_REG_SP, arm.UC_ARM_REG_LR, arm.UC_ARM_REG_PC, arm.UC_ARM_REG_XPSR
]
INITIAL = [0] * 12 + [0x20001400, 0x2000FFF0, 0xFFFFFFFF, 0x01000000]
CASES = [
    ("ADD r4, PC at 2 mod 4", (0x2424, 0x447c, 0x3416), 3),
    ("MOVS.W r12, SP", (0xea5f, 0x0c0d), 1),
    ("MOVS.W SP, r12", (0xea5f, 0x0d0c), 1),
    ("MRS r0, MSP", (0xf3ef, 0x8008), 1),
    ("MSR PSP then MRS", (0xf38c, 0x8809, 0xf3ef, 0x8009), 2),
]


def reference(words, count):
    cpu = uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_THUMB)
    cpu.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_M3)
    assert cpu.ctl_get_cpu_model() == arm.UC_CPU_ARM_CORTEX_M3
    cpu.mem_map(0x20000000, 65536)
    cpu.mem_write(PC, struct.pack(f"<{len(words)}H", *words))
    for reg, value in zip(REGS, INITIAL[:15] + [PC | 1, INITIAL[15]]):
        cpu.reg_write(reg, value)
    cpu.emu_start(PC | 1, PC + 2 * len(words), count=count)
    return [cpu.reg_read(reg) for reg in REGS]


def main():
    inputs = WORK / "cpu-cases"
    outputs = WORK / "cpu-results"
    lines = []
    for _, words, steps in CASES:
        values = " ".join(f"{n:x}" for n in [*words, *INITIAL])
        lines.append(f"{len(words)} {values} 0 0 0 0 {steps}")
    inputs.write_text("\n".join(lines)+"\n")
    env = dict(os.environ, FUZZ_CASES=str(inputs), FUZZ_OUT=str(outputs))
    subprocess.run(["cargo", "test", "--release", "--locked", "-p", "cortexsim-core",
                    "--lib", "cpu::diffuzz::diffuzz_exec", "--", "--exact"], cwd=ROOT, env=env, check=True)
    records = outputs.read_text().splitlines()
    assert len(records) == len(CASES)
    print("Cortex-M3 | Rust vs Unicorn", uc.__version__)
    errors = 0
    for (name, words, steps), row in zip(CASES, records):
        fields = row.split()
        rust = [int(x, 16) for x in fields[:17]]
        rust[15] &= ~1  # Rust keeps Thumb state in the PC, Unicorn exposes even PC.
        other = reference(words, steps)
        diffs = [(i, hex(a), hex(b)) for i, (a, b) in enumerate(zip(rust, other)) if a != b]
        ok = fields[-1] == "0" and not diffs
        print(name, "OK" if ok else f"fault={fields[-1]} diff={diffs}")
        errors += not ok
    return int(errors != 0)


if __name__ == "__main__":
    sys.exit(main())
