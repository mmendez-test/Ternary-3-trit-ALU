# SPDX-FileCopyrightText: © 2026 Miguel Angel Mendez Mendez
# SPDX-License-Identifier: Apache-2.0
"""cocotb test for tt_um_ternary_alu3 (purely combinational ternary ALU).

Trit encoding: 00=0, 01=+1, 10=-1, 11=illegal.  Word v = t0 + 3*t1 + 9*t2.
  ui_in[5:0]  = A, ui_in[7:6]  = op[1:0]
  uio_in[5:0] = B, uio_in[7:6] = op[3:2]
  uo_out[5:0] = R, uo_out[7:6] = status (0 non-zero, 1 zero, 2 saturated, 3 invalid)
The DUT is combinational: outputs are read one clock cycle after driving pins.
"""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


# --------------------------------------------------------------- golden model
def dec_trit(c):
    return {0: (0, True), 1: (1, True), 2: (-1, True)}.get(c, (0, False))


def dec_word(code):
    t0, v0 = dec_trit(code & 3)
    t1, v1 = dec_trit((code >> 2) & 3)
    t2, v2 = dec_trit((code >> 4) & 3)
    return t0 + 3 * t1 + 9 * t2, (v0 and v1 and v2)


def enc_trit(t):
    return {0: 0, 1: 1, -1: 2}[t]


def trits(code):
    """Three signed trit values, low-to-high."""
    return [dec_trit((code >> (2 * i)) & 3)[0] for i in range(3)]


def enc_word(v):
    """Balanced-ternary encode of -13..+13 into a 6-bit code."""
    assert -13 <= v <= 13, v
    digits = []
    x = v
    for _ in range(3):
        r = x % 3
        if r == 2:
            r = -1
        digits.append(r)
        x = (x - r) // 3
    assert x == 0
    return enc_trit(digits[0]) | (enc_trit(digits[1]) << 2) | (enc_trit(digits[2]) << 4)


def alu(ui, uio):
    """Return the expected 8-bit uo_out = {status[1:0], result[5:0]}."""
    op = (((uio >> 6) & 3) << 2) | ((ui >> 6) & 3)
    a, va = dec_word(ui & 0x3F)
    b, vb = dec_word(uio & 0x3F)
    valid = va and vb
    sat = False

    if op == 0:                       # ADD, saturating
        r = a + b
        if r > 13:
            r, sat = 13, True
        elif r < -13:
            r, sat = -13, True
    elif op == 1:                     # SUB, saturating
        r = a - b
        if r > 13:
            r, sat = 13, True
        elif r < -13:
            r, sat = -13, True
    elif op == 2:                     # NEG
        r = -a
    elif op == 3:                     # MIN
        r = min(a, b)
    elif op == 4:                     # MAX
        r = max(a, b)
    elif op == 5:                     # CMP (result code handled below)
        r = 0
    elif op == 6:                     # MUL mod 27 (balanced residue)
        r = (a * b) % 27
        if r > 13:
            r -= 27
    elif op == 7:                     # ABS
        r = abs(a)
    elif op == 8:                     # ADDMOD: one balanced fold
        r = a + b
        if r > 13:
            r -= 27
        elif r < -13:
            r += 27
    elif op == 9:                     # DOT: one-trit correlation
        at, bt = trits(ui & 0x3F), trits(uio & 0x3F)
        r = sum(x * y for x, y in zip(at, bt))
    elif op == 10:                    # DIST2: per-trit squared distance
        at, bt = trits(ui & 0x3F), trits(uio & 0x3F)
        r = sum((x - y) ** 2 for x, y in zip(at, bt))
    elif op == 11:                    # ROTB: r_i = a_{(i-k) mod 3}, k = b0 mod 3
        at = trits(ui & 0x3F)
        k = trits(uio & 0x3F)[0] % 3
        r = sum(at[(i - k) % 3] * (3 ** i) for i in range(3))
    elif op == 12:                    # TMIN: per-trit min
        at, bt = trits(ui & 0x3F), trits(uio & 0x3F)
        r = sum(min(x, y) * (3 ** i) for i, (x, y) in enumerate(zip(at, bt)))
    elif op == 13:                    # TMAX: per-trit max
        at, bt = trits(ui & 0x3F), trits(uio & 0x3F)
        r = sum(max(x, y) * (3 ** i) for i, (x, y) in enumerate(zip(at, bt)))
    elif op == 14:                    # 1110: pass-through A
        r = a
    else:                             # 1111: pass-through B
        r = b

    if op == 5:
        rcode = 0 if a == b else (1 if a > b else 2)   # sign trit in r0
    else:
        rcode = enc_word(r)

    if not valid:
        rcode, st = 0, 3
    elif sat:
        st = 2
    elif rcode == 0:
        st = 1
    else:
        st = 0
    return (st << 6) | rcode


# ------------------------------------------------------------------- vectors
def pack(op, acode, bcode):
    return (((op & 3) << 6) | (acode & 0x3F), (((op >> 2) & 3) << 6) | (bcode & 0x3F))


def build_vectors():
    vecs = []

    # 1) every opcode x all 27 legal A values x 5 B values (incl. equal / extremes)
    b_codes = [enc_word(v) for v in (-13, -1, 0, 1, 13)]
    for op in range(16):
        for a in range(-13, 14):
            acode = enc_word(a)
            for bcode in b_codes:
                vecs.append(pack(op, acode, bcode))

    # 2) illegal trit code on A, on B, and on both, for every opcode
    for op in range(16):
        for pos in range(3):
            bad = 3 << (2 * pos)
            vecs.append(pack(op, bad, 0))
            vecs.append(pack(op, 0, bad))
            vecs.append(pack(op, bad, bad))

    # 3) fixed-seed random input bytes (self-checking, deterministic)
    rng = random.Random(1234)
    for _ in range(400):
        vecs.append((rng.randrange(256), rng.randrange(256)))

    return vecs


@cocotb.test()
async def test_ternary_alu(dut):
    dut._log.info("Start")

    # 10 us clock (the DUT is combinational; the clock only paces the testbench)
    clock = Clock(dut.clk, 10, unit="us")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.rst_n.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    await ClockCycles(dut.clk, 2)

    vecs = build_vectors()
    errors = 0
    for ui, uio in vecs:
        dut.ui_in.value = ui
        dut.uio_in.value = uio
        await ClockCycles(dut.clk, 1)
        got = int(dut.uo_out.value)
        exp = alu(ui, uio)
        if got != exp:
            errors += 1
            if errors <= 10:
                dut._log.error("ui=%02x uio=%02x exp=%02x got=%02x", ui, uio, exp, got)

    dut._log.info("Checked %d vectors, %d errors", len(vecs), errors)
    assert errors == 0, f"{errors} mismatches out of {len(vecs)} vectors"

    # uio_out and uio_oe are hard-wired to 0; tolerate X/Z from gate-level tie cells
    try:
        assert int(dut.uio_out.value) == 0
        assert int(dut.uio_oe.value) == 0
    except ValueError:
        dut._log.warning("uio_out/uio_oe read as X/Z in this simulator; check skipped")
