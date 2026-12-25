#!/usr/bin/env python3
"""Run the ToyDAC FPGA self-checking testbenches.

Usage (from anywhere in the repo):
    python scripts/run_testbenches.py                 # current tbs, Icarus Verilog
    python scripts/run_testbenches.py --sim xsim      # same, Vivado xsim
    python scripts/run_testbenches.py --sim xsim --all   # also top-level tbs
    python scripts/run_testbenches.py input_rate_tb fifo_fullness_tb

A testbench passes when it prints PASS and nothing matching FAIL, ERROR
or Fatal. Simulations run with the RTL folder as the working directory
so $readmemh finds the .mem files.

Icarus Verilog (12+) cannot elaborate dac.v's array parameters, so the
top-level testbenches (marked xsim_only) need Vivado's xsim and the
UNISIM library for the MMCM. Run this from a Vivado shell, or with the
Vivado bin folder on PATH, for --sim xsim.

Testbenches in src/sim that are not listed here are exploratory (they
print measurements rather than PASS/FAIL) or stale against the current
RTL; see STALE below.
"""
import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(REPO, "fpga", "toy-dac", "src")
RTL = os.path.join(SRC, "rtl")
SIM = os.path.join(SRC, "sim")

ALL_RTL = None  # filled in on first use: every .v under rtl/

# name: (testbench file, RTL files, xsim_only)
TESTBENCHES = {
    "volume_control_tb":      ("volume_control_tb.v", ["volume_control.v"], False),
    "fifo_fullness_tb":       ("fifo_fullness_tb.v",
                               ["registers.v", "i2c_slave.v", "fractional_asrc.v"], False),
    "servo_regs_coherent_tb": ("servo_regs_coherent_tb.sv", ["registers.v", "i2c_slave.v"], False),
    "isi_regs_tb":            ("isi_regs_tb.sv", ["registers.v", "i2c_slave.v"], False),
    "input_rate_tb":          ("input_rate_tb.sv", ["registers.v", "i2c_slave.v"], False),
    "input_bits_i2s_tb":      ("input_bits_i2s_tb.sv",
                               ["registers.v", "i2c_slave.v", "i2s.v"], False),
    "input_attenuator_tb":    ("input_attenuator_tb.v", ["input_attenuator.v"], False),
    "mono_ff_quick_tb":       ("mono_ff_quick_tb.v", ["mono_ff.v"], False),
    "dds_frequency_tb":       ("dds_frequency_tb.sv", ["dds.v"], False),
    "frac_asrc_response_tb":  ("frac_asrc_response_tb.sv", ["fractional_asrc.v"], False),
    "fir_saturation_tb":      ("fir_saturation_tb.sv",
                               ["asrc.v", "fractional_asrc.v", "frac_servo.v", "halfband_up2.v"], False),
    # Icarus can't elaborate these; run them with --sim xsim --all.
    "halfband_up2_tb":        ("halfband_up2_tb.sv", ["halfband_up2.v"], True),
    "mode_ctrl_tb":           ("mode_ctrl_tb.sv", "ALL", True),
    "rz_output_tb":           ("rz_output_tb.sv", "ALL", True),
    "i2s_input_mute_tb":      ("i2s_input_mute_tb.sv", "ALL", True),
    "asrc_bypass_ctrl_tb":    ("asrc_bypass_ctrl_tb.sv", "ALL", True),
}

# Known not to pass against the current RTL (kept for reference).
STALE = {
    "frac_servo_tb": "check S3 fails; it predates the current servo gains",
    "fractional_asrc_tb": "times out; written for the 108 MHz design",
    "asrc_tb": "written for the 108 MHz design",
    "random_tb": "uses a WORDLENGTH parameter random.v no longer has",
    "fifo_tb": "the fifo module it tests was removed",
}

PASS_RE = re.compile(r"PASS")
FAIL_RE = re.compile(r"FAIL|ERROR|Fatal|Error:", re.IGNORECASE)


def rtl_files(spec):
    if spec == "ALL":
        return sorted(os.path.join(RTL, f) for f in os.listdir(RTL) if f.endswith(".v"))
    return [os.path.join(RTL, f) for f in spec]


def tool(name):
    path = shutil.which(name) or shutil.which(name + ".bat")
    if not path:
        sys.exit(f"{name} not found on PATH")
    return path


def run(cmd, timeout):
    p = subprocess.run(cmd, cwd=RTL, capture_output=True, text=True, timeout=timeout)
    return p.returncode, p.stdout + p.stderr


def run_iverilog(name, tb, files, work, timeout):
    out = os.path.join(work, name + ".vvp")
    rc, log = run([tool("iverilog"), "-g2012", "-I", RTL, "-s", name, "-o", out,
                   os.path.join(SIM, tb)] + files, timeout)
    if rc != 0:
        return False, log
    rc, log = run([tool("vvp"), "-n", out], timeout)
    return rc == 0, log


def run_xsim(name, tb, files, work, timeout, top_level):
    xvlog, xelab, xsim = tool("xvlog"), tool("xelab"), tool("xsim")
    cmd = [xvlog, "--sv", "-i", RTL, os.path.join(SIM, tb)] + files
    if top_level:
        glbl = os.path.join(os.environ.get("XILINX_VIVADO", ""), "data", "verilog", "src", "glbl.v")
        cmd.append(glbl)
    rc, log = run(cmd + ["--work", "work=" + os.path.join(work, "work")], timeout)
    if rc != 0:
        return False, log
    snap = name + "_snap"
    cmd = [xelab, "work." + name, "-s", snap, "-timescale", "1ns/1ps"]
    if top_level:
        cmd += ["work.glbl", "-L", "unisims_ver"]
    rc, log2 = run(cmd, timeout)
    if rc != 0:
        return False, log + log2
    rc, log3 = run([xsim, snap, "-R"], timeout)
    return rc == 0, log3


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*", help="testbenches to run (default: all current)")
    ap.add_argument("--sim", choices=["iverilog", "xsim"], default="iverilog")
    ap.add_argument("--all", action="store_true", help="include xsim-only top-level testbenches")
    ap.add_argument("--timeout", type=int, default=1800, help="seconds per step")
    ap.add_argument("-v", "--verbose", action="store_true", help="print full simulator output")
    args = ap.parse_args()

    names = args.names or [n for n, (_, _, xo) in TESTBENCHES.items()
                           if args.all or not xo]
    for n in names:
        if n not in TESTBENCHES:
            sys.exit(f"unknown testbench {n}" + (f" (stale: {STALE[n]})" if n in STALE else ""))

    failed = []
    with tempfile.TemporaryDirectory() as work:
        for n in names:
            tb, spec, xsim_only = TESTBENCHES[n]
            if xsim_only and args.sim != "xsim":
                print(f"SKIP {n} (needs --sim xsim)")
                continue
            files = rtl_files(spec)
            try:
                if args.sim == "iverilog":
                    ok, log = run_iverilog(n, tb, files, work, args.timeout)
                else:
                    ok, log = run_xsim(n, tb, files, work, args.timeout, spec == "ALL")
            except subprocess.TimeoutExpired:
                ok, log = False, "timeout"
            ok = ok and PASS_RE.search(log) is not None and FAIL_RE.search(log) is None
            print(("PASS " if ok else "FAIL ") + n)
            if args.verbose or not ok:
                print("    " + "\n    ".join(log.strip().splitlines()[-15:]))
            if not ok:
                failed.append(n)

    print(f"\n{len(names) - len(failed)} of {len(names)} passed" if not failed
          else f"\nFailed: {', '.join(failed)}")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
