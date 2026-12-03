"""vs_hardware: Xemu's M65-MCP unit (../mcp65_unit.c) alone, without Xemu,
against the M65-MCP's reference model and, clock by clock, against its
hardware (the VHDL, simulated).

    python3 targets/mega65/mcp65-model/vs_hardware.py /path/to/m65-mcp [--sim] [seed ...]

Always: random bus scripts (the M65-MCP's own generator, mcpgen: commands
by every path, programs, the vertex path, resets, the overrun and MPABORT
tests) through the unit, every read compared with the value the model
gives. Default seeds 1 2 3, 3,000 commands each (NCMD=n for more).

--sim (needs nvc): the same through the hardware's test bench
(src/mcp/sim/tb_mcp.vhdl over src/vhdl/mcp*.vhdl) too, and the clocks
compared:
  - programs: every command alone in a pass and four in a row (the list
    of the M65-MCP's demo/vtime), and mixes that wait for each other, for
    the divider, for MCOND, for stores, for MCP-4's memory and its cell
    unit: clocks a pass over 1,000 passes
  - idle: after each kind of command, the clock in which MSTATUS first
    says idle, probed at 24 delays
  - the random scripts: the clock at every wait's end, all the way

Needs a C compiler, and src/mcp/sim/fetch.sh run once in the M65-MCP's
repository (mcpgen is built on its SoftFloat).
"""
import os
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PASSES = 1000


def sh(*args, ok=False, cwd=None):
    """a command's output (ok: whatever its exit code)"""
    r = subprocess.run(list(args), capture_output=True, text=True, cwd=cwd)
    if r.returncode and not ok:
        sys.exit(f"{' '.join(args[:3])} ...: {r.stdout}{r.stderr}")
    return r.stdout + r.stderr


def reg(op, d, s):                      # the three forms, in the stream's format (for programs)
    return bytes((op, d << 4 | s))


def mem(mf, d, v):
    return bytes((0x80 + mf, d << 4)) + (struct.pack("<f", v) if isinstance(v, float) else struct.pack("<I", v))


def wide(op, d, s, t, u=0):             # (u: MCP-4's fourth field)
    return bytes((0x90, op, d << 4 | s, t << 4 | u))


def bus(stream):
    """the same commands as the writes that issue them by their own windows"""
    out, i = [], 0
    while i < len(stream):
        b = stream[i]
        if b == 0x90:
            out += [(0x200 + 2 * stream[i + 1], stream[i + 2]), (0x201 + 2 * stream[i + 1], stream[i + 3])]
            i += 4
        elif b >= 0x80:
            a = 0x400 + (b & 15) * 64 + (stream[i + 1] >> 4) * 4
            out += [(a + k, stream[i + 2 + k]) for k in range(4)]
            i += 6
        else:
            out.append((0x180 + b, stream[i + 1]))
            i += 2
    return out


class Script:
    def __init__(self):
        self.lines = []

    def w(self, a, v):
        self.lines.append(f"W {a:03X} {v & 255:02X}")

    def add(self, *lines):
        self.lines += lines

    def registers(self, vfmt=0x1F):
        """F0-F15 = 1.25 + i / 4, M the same, the vertex registers"""
        self.add("I")
        for i in range(16):
            v = struct.pack("<I", 0x3FA00000 + i * 0x40000)
            for k in range(4):
                self.w(0x400 + 4 * i + k, v[k])
        self.w(0x240, 0)
        self.w(0x241, 0)                # MLOAD
        self.add("I")
        for a, v in ((0x008, vfmt), (0x009, 0), (0x006, 0), (0x007, 0), (0x00C, 0), (0x00D, 0)):
            self.w(a, v)

    def program(self, entry, stream):
        self.w(0x12C, 0)
        self.w(0x10C, entry & 255)
        self.w(0x10D, entry >> 8)
        for b in stream:
            self.w(0x128, b)

    def save(self, path):
        open(path, "w").write("\n".join(self.lines) + "\n")
        return path


def marks(out):
    return [int(line.split("T ")[-1]) for line in out.splitlines() if line.startswith("T ") or ": T " in line]


LIMIT = "never went idle"       # (a wait of more than 1,000,000 polls: the bench gives up, and so does unit_script)


def verdict(out):
    if LIMIT in out:
        return "stopped at a wait longer than the bench allows (a program of about a million commands)"
    return next((line.split(": ", 1)[-1] if "ps+" in line else line for line in out.splitlines()
                 if "PASS" in line or "FAIL" in line), "no verdict")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    sim = "--sim" in sys.argv
    if not args or set(a for a in sys.argv[1:] if a.startswith("--")) - {"--sim"}:
        sys.exit(__doc__)
    mcp = os.path.abspath(args[0])
    seeds = args[1:] or ["1", "2", "3"]
    ncmd = os.environ.get("NCMD", "3000")
    src, sf = os.path.join(mcp, "src"), os.path.join(mcp, "src", "mcp", "ext", "berkeley-softfloat-3")
    lib = os.path.join(sf, "build", "Linux-ARM-VFPv2-GCC", "softfloat.a")
    if not os.path.exists(lib):
        sys.exit(f"no {lib}: run src/mcp/sim/fetch.sh in the M65-MCP's repository first")
    tmp = tempfile.mkdtemp(prefix="mcp65-")
    unit, gen = os.path.join(tmp, "unit_script"), os.path.join(tmp, "mcpgen")
    up = os.path.join(HERE, "..")
    sh("cc", "-std=gnu11", "-O2", "-Wall", "-o", unit, os.path.join(HERE, "unit_script.c"),
       *[os.path.join(up, f) for f in ("mcp65_unit.c", "mcp65_model.c", "mcp65_softfloat.c")])
    model = os.path.join(src, "mcp", "model")
    sh("cc", "-std=gnu99", "-O2", "-I", os.path.join(sf, "source", "include"), "-I", model, "-o", gen,
       os.path.join(model, "mcpgen.c"), os.path.join(model, "mcp_model.c"), lib)

    def hardware(script):
        d = os.path.join(tmp, "sim")
        os.makedirs(d, exist_ok=True)
        vhdl = os.path.join(src, "vhdl")
        for step in (("-a", *[os.path.join(vhdl, f) for f in ("mcp_ram.vhdl", "mcp_sram.vhdl", "mcp_cell.vhdl", "mcp_fpu.vhdl", "mcp.vhdl")],
                      os.path.join(src, "mcp", "sim", "tb_mcp.vhdl")),
                     ("-e", "tb_mcp", f"-gSCRIPT={script}", "-gFASTBUS=1")):
            sh("nvc", "--std=2008", *step, cwd=d)
        return sh("nvc", "--std=2008", "-r", "tb_mcp", "--exit-severity=failure", "--ieee-warnings=off", cwd=d, ok=True)

    failed = False

    if sim:
        # ---- programs: clocks a pass
        sys.path.insert(0, os.path.join(src, "mcp", "demo", "vtime"))
        import vtime                                        # (its list of every command)
        progs = [("PEND alone", 0x1F, b"")]
        for t in vtime.TESTS:
            vf = t[2] if len(t) > 2 else 0x1F
            progs += [(t[0], vf, t[1]), (t[0] + ", four in a row", vf, t[1] * 4)]
        r, m, w = reg, mem, wide
        progs += [(n, 0x1F, p) for n, p in (
            ("four FADD3 on different registers", w(0, 1, 2, 3) + w(0, 4, 5, 6) + w(0, 7, 8, 9) + w(0, 10, 11, 12)),
            ("four FDIV on different registers", r(5, 1, 2) + r(5, 3, 4) + r(5, 5, 6) + r(5, 7, 8)),
            ("FDIV, four FADD3 elsewhere", r(5, 1, 2) + w(0, 3, 4, 5) + w(0, 6, 7, 8) + w(0, 9, 10, 11) + w(0, 12, 13, 14)),
            ("FTOI, FTOI", r(0x10, 0, 1) + r(0x10, 0, 2)),
            ("FCMP, FCMP", r(7, 1, 2) + r(7, 3, 4)),
            ("FCMP, PSKIP taken over 2", r(7, 1, 2) + w(0x28, 0, 7, 2) + r(1, 3, 4) + r(1, 5, 6)),
            ("FCMP, PSKIP not taken", r(7, 1, 2) + w(0x28, 0, 8, 2) + r(1, 3, 4) + r(1, 5, 6)),
            ("FADD, FMUL on it, FSQRT on it", r(1, 1, 2) + r(4, 3, 1) + r(0x0A, 4, 3)),
            ("FDIV, VCLIP V0", r(5, 1, 2) + r(0x1C, 0, 0)),
            ("FADD F1, MLOAD", r(1, 1, 2) + w(0x20, 0, 0, 0)),
            ("FADD F1, MSTORE, FADD F1", r(1, 1, 2) + w(0x21, 0, 0, 0) + r(1, 1, 2)),
            ("VOUT, SETFLAGS", w(0x26, 2, 1, 0) + r(0x17, 0, 0)),
            ("VOUT three times, VEND", w(0x26, 2, 1, 0) + w(0x26, 2, 2, 1) + w(0x26, 3, 3, 2) + r(0x1E, 0, 0)),
            ("FDIV F1, VNORM3 V2", r(5, 1, 2) + w(0x18, 2, 2, 0)),
            ("MXV V0, VDOT3 F5, V0, V2", w(0x22, 0, 1, 0) + w(0x15, 5, 0, 2)),
            ("FMUL F4, MXV V1", r(4, 4, 2) + w(0x22, 1, 1, 0)),
            ("FXCHG F1, F2, FADD F1", r(0x14, 1, 2) + r(1, 1, 3)),
            ("FDIV by 0", m(5, 1, 0)),
            ("FDIV by 0, FDIV F3, F4", m(5, 1, 0) + r(5, 3, 4)),
            ("FSQRT of -1", m(10, 1, -1.0)),
            ("FSQRT of 0, four in a row", m(10, 1, 0) * 4),
            ("FRECIP of infinity", m(11, 1, 0x7F800000)),
            ("FRINT of 2^24", m(0, 1, 16777216.0) + r(0x0D, 1, 1)),
            ("FRINT of 1.5", m(0, 1, 1.5) + r(0x0D, 2, 1)),
            ("FTOI of 0", m(0, 1, 0) + r(0x10, 0, 1)),
            ("FTOI of a NaN", m(0, 1, 0x7FC00000) + r(0x10, 0, 1)),
            ("FTOI of infinity", m(0, 1, 0x7F800000) + r(0x10, 0, 1)),
            ("FILD of 0", m(12, 1, 0)),
            ("FXLD of 0, four in a row", m(13, 1, 0) * 4),
            ("VNORM3 of a zero vector", m(0, 4, 0) + m(0, 5, 0) + m(0, 6, 0) + w(0x18, 1, 1, 0)),
            ("VNORM3 of an infinite vector", m(0, 4, 0x7F800000) + w(0x18, 1, 1, 0)),
            ("VNORM3 of a subnormal vector", m(0, 4, 0x00000100) + m(0, 5, 0) + m(0, 6, 0) + w(0x18, 1, 1, 0)),
            ("FDIVR, 0 over F1", m(6, 1, 0)),
            ("FDIV, a subnormal by 3", m(0, 1, 0x00000100) + m(5, 1, 3.0)),
            ("FDIV F1, F3, VNORM3 V2 (the divider taken)", r(5, 1, 3) + w(0x18, 2, 2, 2)),
            ("FDIV F1, F3, FMOVE, VNORM3 V2", r(5, 1, 3) + r(0, 5, 6) + w(0x18, 2, 2, 2)),
            ("FDIV F1, F3, 2 FMOVE, VNORM3 V2", r(5, 1, 3) + r(0, 5, 6) * 2 + w(0x18, 2, 2, 2)),
            ("FDIV F1, F3, 3 FMOVE, VNORM3 V2", r(5, 1, 3) + r(0, 5, 6) * 3 + w(0x18, 2, 2, 2)),
            ("FTOI F3, VNORM3 V2", r(0x10, 0, 3) + w(0x18, 2, 2, 2)),
            ("FDIV F1, F3, VNORM3 of a zero vector", m(0, 8, 0) + m(0, 9, 0) + m(0, 10, 0) + r(5, 1, 3) + w(0x18, 2, 2, 2)),
        )]
        # MCP-4: the state memory, pointers, loops (EIN $29, PGET $2A, PIDX $2B, VINW $2C, EOUT $2D,
        # PCNT $2E, PLOOP $2F, PJUMP $30; PSET memory form 15). The entries are where s.program(0, ..) puts them.
        ps = lambda mask, v: m(15, mask, v)
        progs += [(n, 0x1F, p) for n, p in (
            ("EIN F1", w(0x29, 1, 0, 0, 0)),
            ("EIN F1, four in a row", w(0x29, 1, 0, 0, 0) * 4),
            ("EIN into four registers", w(0x29, 1, 0, 0, 0) + w(0x29, 2, 0, 1, 1) + w(0x29, 3, 0, 2, 9) + w(0x29, 4, 1, 0, 14)),
            ("EIN F1, FADD on it", w(0x29, 1, 0, 0, 0) + r(1, 2, 1)),
            ("EIN F1, MLOAD", w(0x29, 1, 0, 0, 0) + w(0x20, 0, 0, 0)),
            ("EIN F1, VCLIP V0", w(0x29, 1, 0, 0, 0) + r(0x1C, 0, 0)),
            ("EOUT F1", w(0x2D, 1, 0, 0, 0)),
            ("EOUT, four in a row", w(0x2D, 1, 0, 0, 0) + w(0x2D, 2, 0, 1, 5) + w(0x2D, 3, 0, 2, 10) + w(0x2D, 4, 0, 3, 15)),
            ("EOUT, EIN (a load after a store)", w(0x2D, 1, 0, 0, 0) + w(0x29, 2, 0, 0, 0)),
            ("EOUT, FMOVE, EIN", w(0x2D, 1, 0, 0, 0) + r(0, 5, 6) + w(0x29, 2, 0, 0, 0)),
            ("EOUT, 2 FMOVE, EIN", w(0x2D, 1, 0, 0, 0) + r(0, 5, 6) * 2 + w(0x29, 2, 0, 0, 0)),
            ("EOUT, 3 FMOVE, EIN", w(0x2D, 1, 0, 0, 0) + r(0, 5, 6) * 3 + w(0x29, 2, 0, 0, 0)),
            ("FADD F1, EOUT F1", r(1, 1, 2) + w(0x2D, 1, 0, 0, 0)),
            ("VOUT through P2", w(0x26, 0, 1, 2, 2)),
            ("VOUT through P2, EIN", w(0x26, 0, 1, 2, 2) + w(0x29, 3, 0, 1, 1)),
            ("VOUTC through P3, EIN", w(0x27, 0, 1, 0, 3) + w(0x29, 3, 0, 0, 2)),
            ("VCLIP, EIN", r(0x1C, 0, 1) + w(0x29, 3, 0, 0, 0)),
            ("PSET P1", ps(1, 5)),
            ("PSET P1 moved on, four in a row", ps(1, 0x80000002) * 4),
            ("PSET P1-P4 moved on, EIN through P3", ps(15, 0x80000001) + w(0x29, 1, 0, 0, 2)),
            ("PSET P2 from P1, EOUT through P2", ps(2, 0x01000004) + w(0x2D, 1, 0, 0, 1)),
            ("PSET, a reserved one", ps(1, 0x40000000)),
            ("the list set", ps(0, 0x00030010)),
            ("the list moved on, VINW", ps(0, 0x80000004) + w(0x2C, 1, 0, 1)),
            ("PGET P1", w(0x2A, 1, 0, 0)),
            ("PGET P1, EIN through it", w(0x2A, 1, 0, 0) + w(0x29, 2, 0, 0, 0)),
            ("PGET P1, EOUT through it", w(0x2A, 1, 0, 1) + w(0x2D, 2, 0, 0, 0)),
            ("PGET P1, PSET P1 moved on", w(0x2A, 1, 0, 0) + ps(1, 0x80000001)),
            ("PGET P1, PGET P2, EIN, EIN", w(0x2A, 1, 0, 0) + w(0x2A, 2, 0, 1) + w(0x29, 3, 0, 0, 0) + w(0x29, 4, 0, 0, 1)),
            ("PGET P1, PSET P2 from P1", w(0x2A, 1, 0, 0) + ps(2, 0x01000000)),
            ("PIDX P2 from P1 and F3", w(0x2B, 2, 1, 3)),
            ("PIDX P2, EIN through it", w(0x2B, 2, 0, 3) + w(0x29, 1, 0, 0, 1)),
            ("FADD F3, PIDX on it, EIN", r(1, 3, 4) + w(0x2B, 2, 1, 3) + w(0x29, 1, 0, 0, 1)),
            ("PIDX P2, VOUT through it", w(0x2B, 2, 0, 3) + w(0x26, 0, 1, 0, 2)),
            ("PIDX of a NaN", m(0, 3, 0x7FC00000) + w(0x2B, 2, 0, 3)),
            ("VINW F1", w(0x2C, 1, 0, 0)),
            ("VINW F1, FADD on it", w(0x2C, 1, 0, 2) + r(1, 2, 1)),
            ("VINW, four in a row", w(0x2C, 1, 0, 0) + w(0x2C, 2, 0, 1) + w(0x2C, 3, 0, 2) + w(0x2C, 4, 0, 3)),
            ("VINW F1, MSTORE", w(0x2C, 1, 0, 0) + w(0x21, 0, 0, 0)),
            ("PCNT", w(0x2E, 0, 0, 0, 3)),
            ("PCNT 3, FADD, PLOOP back to it", w(0x2E, 0, 0, 0, 3) + r(1, 1, 2) + w(0x2F, 0, 0, 0, 1)),
            ("PCNT 2, PCNT 3, two loops, one in the other",
             w(0x2E, 0, 0, 0, 3) + w(0x2E, 1, 0, 0, 2) + r(1, 1, 2) + w(0x2F, 0, 0, 0, 2) + r(1, 3, 4) + w(0x2F, 1, 0, 0, 2)),
            ("PLOOP, a reserved one", w(0x2F, 5, 0, 0, 0)),
            ("FCMP, PJUMP taken over 2", r(7, 1, 2) + w(0x30, 7, 0, 0, 4) + r(1, 3, 4) + r(1, 5, 6)),
            ("FCMP, PJUMP not taken", r(7, 1, 2) + w(0x30, 8, 0, 0, 4) + r(1, 3, 4) + r(1, 5, 6)),
            ("PJUMP always", w(0x30, 0, 0, 0, 2) + r(1, 3, 4)),
            ("FDIV, FCMP on it, PJUMP", r(5, 1, 2) + r(7, 1, 3) + w(0x30, 7, 0, 0, 4) + r(1, 3, 4)),
        )]
        # MCP-4's cell unit (CSTEP $31, CSET $32, CIN $33, COUT $34), on a region of 3 words by 2 pairs of
        # lines: a step is 4 x 3 x 2 + 17 clocks there, one with the other cut 4 x 3 x 1 + 17.
        cs = lambda p=1, n=1, s=0: w(0x31, p, s, n >> 4 & 15, n & 15)
        ci = lambda d=1, t=0, part=0, p=1: w(0x33, d, p, t, part)
        co = lambda d=1, t=0, part=0, p=1: w(0x34, d, p, t, part)
        progs += [(n, 0x1F, p) for n, p in (
            ("CSTEP", cs()),
            ("CSTEP, two steps", cs(1, 2)),
            ("CSTEP, three steps from the other cut, through P3", cs(3, 3, 1)),
            ("CSTEP with the flag", cs(1, 1, 2)),
            ("CSTEP, four in a row", cs() * 4),
            ("CSTEP, a reserved pointer", cs(0)),
            ("CSTEP, a reserved bit", cs(1, 1, 4)),
            ("CSET, one pair of lines, CSTEP with nothing to do, CSET back", w(0x32, 1, 0, 0, 1) + cs(1, 1, 1) + w(0x32, 1, 0, 0, 2)),
            ("CSET", w(0x32, 3, 0, 1, 0)),
            ("CSET, four in a row", w(0x32, 3, 0, 1, 0) * 4),
            ("CSET, a reserved one", w(0x32, 5, 0, 0, 1)),
            ("EOUT, CSTEP (a step after a store)", w(0x2D, 1, 0, 0, 0) + cs()),
            ("FDIV, CSTEP (it waits for everything)", r(5, 1, 2) + cs()),
            ("FADD, CSTEP", r(1, 1, 2) + cs()),
            ("PSET P1 moved on, CSTEP through it", ps(1, 0x80000002) + cs()),
            ("PIDX P2, CSTEP through it", w(0x2B, 2, 0, 3) + cs(2)),
            ("CSTEP, EIN", cs() + w(0x29, 2, 0, 0, 0)),
            ("CSTEP, EOUT", cs() + w(0x2D, 1, 0, 0, 0)),
            ("CSTEP, FADD", cs() + r(1, 1, 2)),
            ("CSTEP, PJUMP on its MCOND, taken", cs() + w(0x30, 2, 0, 0, 3) + r(1, 3, 4) + r(1, 5, 6)),
            ("CSTEP, PJUMP on its MCOND, not taken", cs() + w(0x30, 4, 0, 0, 3) + r(1, 3, 4) + r(1, 5, 6)),
            ("CSTEP, CIN", cs() + ci()),
            ("CSTEP, COUT", cs() + co()),
            ("CIN, the material", ci()),
            ("CIN, the byte", ci(1, 0, 1)),
            ("CIN, the five bits", ci(1, 0, 2)),
            ("CIN, four in a row", ci() * 4),
            ("CIN into four registers", ci(1, 0, 0) + ci(2, 0, 1) + ci(3, 0, 2, 2) + ci(4, 5, 1, 3)),
            ("CIN, FADD on it", ci() + r(1, 2, 1)),
            ("FADD F3, CIN of the cell there", r(1, 3, 4) + ci(1, 3)),
            ("CIN, EIN", ci() + w(0x29, 2, 0, 0, 0)),
            ("CIN, FMOVE, EIN", ci() + r(0, 5, 6) + w(0x29, 2, 0, 0, 0)),
            ("CIN, 2 FMOVE, EIN", ci() + r(0, 5, 6) * 2 + w(0x29, 2, 0, 0, 0)),
            ("CIN, 3 FMOVE, EIN", ci() + r(0, 5, 6) * 3 + w(0x29, 2, 0, 0, 0)),
            ("CIN, VINW", ci() + w(0x2C, 2, 0, 0)),
            ("CIN, FMOVE, VINW", ci() + r(0, 5, 6) + w(0x2C, 2, 0, 0)),
            ("CIN, MLOAD", ci() + w(0x20, 0, 0, 0)),
            ("CIN, MSTORE", ci() + w(0x21, 0, 0, 0)),
            ("EIN, CIN", w(0x29, 2, 0, 0, 0) + ci()),
            ("EOUT, CIN (a load after a store)", w(0x2D, 1, 0, 0, 0) + ci(2)),
            ("EOUT, FMOVE, CIN", w(0x2D, 1, 0, 0, 0) + r(0, 5, 6) + ci(2)),
            ("EOUT, 2 FMOVE, CIN", w(0x2D, 1, 0, 0, 0) + r(0, 5, 6) * 2 + ci(2)),
            ("EOUT, 3 FMOVE, CIN", w(0x2D, 1, 0, 0, 0) + r(0, 5, 6) * 3 + ci(2)),
            ("PSET P1 moved on, CIN through it", ps(1, 0x80000001) + ci()),
            ("PGET P1, CIN through it", w(0x2A, 1, 0, 0) + ci(2)),
            ("CIN of a NaN's cell", m(0, 3, 0x7FC00000) + ci(1, 3)),
            ("CIN, a reserved pointer", ci(1, 0, 0, 0)),
            ("CIN, a reserved part", ci(1, 0, 3)),
            ("COUT, the material", co()),
            ("COUT, the byte", co(1, 0, 1)),
            ("COUT, the five bits", co(1, 0, 2)),
            ("COUT, the material, four in a row", co() * 4),
            ("COUT, the byte, four in a row", co(1, 0, 1) * 4),
            ("COUT, each part", co(1, 0, 0) + co(2, 3, 1) + co(3, 5, 2, 2)),
            ("FADD F1, COUT F1", r(1, 1, 2) + co()),
            ("FDIV F3, COUT of the cell there", r(5, 3, 4) + co(1, 3)),
            ("COUT, FADD", co() + r(1, 1, 2)),
            ("COUT, CIN of it", co() + ci(2)),
            ("COUT, the byte, CIN of it", co(1, 0, 1) + ci(2, 0, 1)),
            ("COUT, FMOVE, CIN", co() + r(0, 5, 6) + ci(2)),
            ("COUT, 2 FMOVE, CIN", co() + r(0, 5, 6) * 2 + ci(2)),
            ("COUT, the byte, EIN", co(1, 0, 1) + w(0x29, 2, 0, 0, 0)),
            ("COUT, the byte, FMOVE, EIN", co(1, 0, 1) + r(0, 5, 6) + w(0x29, 2, 0, 0, 0)),
            ("COUT, the byte, 2 FMOVE, EIN", co(1, 0, 1) + r(0, 5, 6) * 2 + w(0x29, 2, 0, 0, 0)),
            ("COUT, EOUT", co() + w(0x2D, 1, 0, 0, 0)),
            ("EOUT, COUT", w(0x2D, 1, 0, 0, 0) + co()),
            ("EOUT, COUT, the byte", w(0x2D, 1, 0, 0, 0) + co(1, 0, 1)),
            ("COUT, CSTEP", co() + cs()),
            ("COUT, the byte, CSTEP", co(1, 0, 1) + cs()),
            ("COUT, VINW", co() + w(0x2C, 2, 0, 0)),
            ("COUT, VOUT through P2", co() + w(0x26, 0, 1, 2, 2)),
            ("VOUT through P2, COUT", w(0x26, 0, 1, 2, 2) + co()),
            ("CIN, COUT of it elsewhere", ci(2, 0, 1) + co(2, 3, 1)),
            ("CIN, FADD on it, COUT", ci(2) + r(1, 2, 1) + co(2)),
            ("COUT of a NaN", m(0, 3, 0x7FC00000) + co(3)),
            ("COUT of 1,000 (held to what fits)", m(0, 3, 1000.0) + co(3, 0, 2)),
            ("COUT, a reserved pointer", co(1, 0, 0, 0)),
            ("COUT, a reserved part", co(1, 0, 3)),
        )]
        region = bus(w(0x32, 0, 0, 0, 3) + w(0x32, 1, 0, 0, 2) + w(0x32, 2, 0, 0, 8))
        s = Script()
        s.w(0x107, 0)
        for a, v in region:
            s.w(a, v)
        for name, vfmt, p in progs:
            s.registers(vfmt)
            s.program(0, p + b"\x19\x00")
            s.add("I")
            for k in range(4):
                s.w(0x780 + k, (PASSES << 16) >> (8 * k))
            s.add("T", "I", "T")
        script = s.save(os.path.join(tmp, "programs.txt"))
        hw, un = marks(hardware(script)), marks(sh(unit, script, ok=True))
        assert len(hw) == len(un) == 2 * len(progs), (len(hw), len(un))
        bad = 0
        for k, (name, _, _) in enumerate(progs):
            h, u = (hw[2 * k + 1] - hw[2 * k]) / PASSES, (un[2 * k + 1] - un[2 * k]) / PASSES
            if abs(h - u) > 0.0101:     # (a poll of MSTATUS is three clocks: 0.003 a pass)
                print(f"  {name}: the hardware {h:.2f} clocks a pass, the unit {u:.2f}")
                bad += 1
        print(f"programs: {len(progs) - bad} of {len(progs)} take the hardware's clocks a pass")
        failed |= bad > 0

        # ---- idle: the clock MSTATUS first says so in
        cmds = [(t[0], bus(t[1]), t[2] if len(t) > 2 else 0x1F) for t in vtime.TESTS]
        cmds += [(n, ws, 0x1F) for n, ws in (
            ("a reserved register form", bus(r(0x1D, 0, 0))),
            ("VPASS without attribute words", [(0x008, 0x07)] + bus(r(0x1B, 0, 0))),
            ("PRUN, 1 pass of PEND", bus(m(14, 0, 1 << 16 | 100))),
            ("PRUN, 3 passes of PEND", bus(m(14, 0, 3 << 16 | 100))),
            ("PRUN, 2 passes of FADD, PEND", bus(m(14, 0, 2 << 16 | 110))),
            ("PRUN past the last entry", bus(m(14, 0, 1 << 16 | 510))),
            ("VOUT, SETFLAGS", bus(w(0x26, 2, 1, 0) + r(0x17, 0, 0))),
            ("VCLIP, SETFLAGS", bus(r(0x1C, 0, 1) + r(0x17, 0, 0))),
            ("FDIV, FADD elsewhere", bus(r(5, 1, 2) + r(1, 3, 4))),
            ("FADD, FADD on it", bus(r(1, 1, 2) * 2)),
            ("FADD by the stream", [(0x120, b) for b in r(1, 1, 2)]),
            ("VPASS by the stream", [(0x120, b) for b in r(0x1B, 0, 0)]),
            ("VOUTC by the stream", [(0x120, b) for b in w(0x27, 0, 1, 0)]),
            ("VCLIP, FTOI16, FXCHG", bus(r(0x1C, 6, 8) + r(0x12, 12, 7) + r(0x14, 3, 14))),
            ("VOUTC, MPABORT with no program", bus(w(0x27, 14, 0, 0)) + [(0x12D, 0)]),
            ("EIN", bus(w(0x29, 1, 0, 0, 0))),
            ("EIN, an integer format", bus(w(0x29, 1, 0, 3, 9))),
            ("EOUT", bus(w(0x2D, 1, 0, 0, 0))),
            ("EOUT, EIN", bus(w(0x2D, 1, 0, 0, 0) + w(0x29, 2, 0, 0, 0))),
            ("VOUT through P2", bus(w(0x26, 0, 1, 2, 2))),
            ("PSET", bus(m(15, 3, 7))),
            ("the list set", bus(m(15, 0, 0x00030010))),
            ("PGET", bus(w(0x2A, 1, 0, 0))),
            ("PGET, EIN through it", bus(w(0x2A, 1, 0, 0) + w(0x29, 2, 0, 0, 0))),
            ("PIDX", bus(w(0x2B, 2, 1, 3))),
            ("VINW", bus(w(0x2C, 1, 0, 0))),
            ("PCNT", bus(w(0x2E, 0, 0, 0, 3))),
            ("PLOOP outside a program", bus(w(0x2F, 0, 0, 0, 0))),
            ("PRUN, PCNT 3 and a loop of FADD", bus(m(14, 0, 1 << 16 | 120))),
            ("CSTEP", bus(cs())),
            ("CSTEP, 256 steps", bus(cs(1, 0))),
            ("CSTEP from the other cut, with the flag", bus(cs(2, 5, 3))),
            ("CSTEP, a reserved one", bus(cs(0))),
            ("CSET", bus(w(0x32, 3, 0, 1, 0))),
            ("CSET, one pair of lines, CSTEP with nothing to do, CSET back", bus(w(0x32, 1, 0, 0, 1) + cs(1, 1, 1) + w(0x32, 1, 0, 0, 2))),
            ("EOUT, CSTEP", bus(w(0x2D, 1, 0, 0, 0) + cs())),
            ("FDIV, CSTEP", bus(r(5, 1, 2) + cs())),
            ("CSTEP, EIN", bus(cs() + w(0x29, 2, 0, 0, 0))),
            ("CSTEP, FDIV", bus(cs() + r(5, 1, 2))),
            ("CSTEP, MPABORT with no program", bus(cs()) + [(0x12D, 0)]),
            ("CIN, the material", bus(ci())),
            ("CIN, the byte", bus(ci(1, 0, 1))),
            ("CIN, the five bits", bus(ci(1, 0, 2))),
            ("CIN, EIN", bus(ci() + w(0x29, 2, 0, 0, 0))),
            ("CIN, a reserved part", bus(ci(1, 0, 3))),
            ("COUT, the material", bus(co())),
            ("COUT, the byte", bus(co(1, 0, 1))),
            ("COUT, the five bits", bus(co(1, 0, 2))),
            ("COUT, CIN of it", bus(co() + ci(2))),
            ("COUT, the byte, EIN", bus(co(1, 0, 1) + w(0x29, 2, 0, 0, 0))),
            ("COUT, CSTEP", bus(co() + cs())),
            ("COUT, a reserved pointer", bus(co(1, 0, 0, 0))),
            ("PRUN, CSTEP, CIN and COUT in a loop", bus(m(14, 0, 2 << 16 | 130))),
        )]
        delays = [0] + list(range(2, 16)) + [20, 24, 30, 40, 60, 66, 70, 75, 80]
        s = Script()
        s.w(0x107, 0)
        s.program(100, r(0x19, 0, 0))
        s.program(110, r(1, 1, 2) + r(0x19, 0, 0))
        s.program(510, r(1, 1, 2) + r(1, 3, 4))
        s.program(120, w(0x2E, 0, 0, 0, 3) + r(1, 1, 2) + w(0x2F, 0, 0, 7, 9) + r(0x19, 0, 0))    # (PLOOP to entry 121)
        s.program(130, w(0x2E, 0, 0, 0, 2) + cs() + ci(2) + co(2, 3, 1) + w(0x2F, 0, 0, 8, 3) + r(0x19, 0, 0))   # (to 131)
        for name, ws, vfmt in cmds:
            for dl in delays:
                s.registers(vfmt)
                for a, v in region:                     # (after its "I"; the tests' MRESETs put the registers back)
                    s.w(a, v)
                s.add("I", "T")
                for a, v in ws:
                    s.w(a, v)
                nr = dl % 2                             # accesses that do nothing: a read is 3 clocks, a write 2
                s.add(*["R 300 00"] * nr)
                for _ in range((dl - 3 * nr) // 2):
                    s.w(0x300, 0)
                s.add("I", "T")
        script = s.save(os.path.join(tmp, "idle.txt"))
        hw, un = marks(hardware(script)), marks(sh(unit, script, ok=True))
        assert len(hw) == len(un) == 2 * len(cmds) * len(delays), (len(hw), len(un))
        bad = 0
        for i, (name, _, _) in enumerate(cmds):
            at = [2 * (i * len(delays) + j) for j in range(len(delays))]
            diff = [f"{delays[j]}: {(un[a + 1] - un[a]) - (hw[a + 1] - hw[a]):+d}" for j, a in enumerate(at)
                    if un[a + 1] - un[a] != hw[a + 1] - hw[a]]
            if diff:
                print(f"  {name}: idle not in the hardware's clock (delay: clocks apart) {', '.join(diff)}")
                bad += 1
        print(f"idle: after {len(cmds) - bad} of {len(cmds)} commands MSTATUS says so in the hardware's clock, "
              f"at each of {len(delays)} delays")
        failed |= bad > 0

    # ---- random scripts: every read, and (--sim) the clock at every wait's end
    for seed in seeds:
        body = sh(gen, seed, ncmd, "7", ok=True).splitlines()
        body = [line for line in body if line and line[0] in "WRIOA"]
        lines = ["T"]
        for line in body:
            lines.append(line)
            if line == "I":
                lines.append("T")
        script = os.path.join(tmp, f"random{seed}.txt")
        open(script, "w").write("\n".join(lines) + "\nT\n")
        u = sh(unit, script, ok=True)
        text = f"random script, seed {seed}, {ncmd} commands: the unit: {verdict(u)}"
        failed |= "PASS" not in u and LIMIT not in u
        if sim:
            h = hardware(script)
            hw, un = marks(h), marks(u)
            same = sum(1 for a, b in zip(hw, un) if a - hw[0] == b - un[0])
            text += (f"; the hardware: {verdict(h)}; {same} of {len(hw)} waits end in the same clock "
                     f"({hw[-1] - hw[0]} clocks in all, the unit {un[-1] - un[0]})")
            failed |= same != len(hw) or len(hw) != len(un) or ("PASS" not in h and LIMIT not in h) or (LIMIT in h) != (LIMIT in u)
        print(text)
    print("FAIL" if failed else "PASS")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
