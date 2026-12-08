A 3-trit balanced-ternary ALU for Tiny Tapeout (GF180MCU, 1×1 tile).

This design does arithmetic on **balanced ternary** words instead of binary:
each operand is three trits, each trit is one of {−1, 0, +1}, and the word
value is `t0 + 3*t1 + 9*t2`, i.e. −13…+13. Fourteen defined opcodes cover the
usual ALU operations, ternary-specific products and distances, trit rotation
and per-trit logic; the remaining two echo an operand (`1110` → A, `1111` → B).

## How it works

Each trit is carried on two pins, encoded `00` = 0, `01` = +1, `10` = −1 and
`11` = illegal (this follows the GF26a balanced-ternary multiplier, project
#578). Each trit takes two adjacent pins: trit 0 in bits 1:0, trit 1 in bits 3:2,
trit 2 in bits 5:4. Operand A is on `ui_in[5:0]`, operand B on `uio_in[5:0]`,
the result on `uo_out[5:0]`, and the opcode is split across the remaining
two-bit fields of the input ports: `op = {uio_in[7:6], ui_in[7:6]}`.

Inside, the trits are decoded to integers, the operation is executed in plain
signed arithmetic with one extra bit of headroom, and the result is re-encoded
to trits. Addition and subtraction **saturate** at ±13 (saturation is reported
in the status field); negation and absolute value are exact for every input,
because the value range is symmetric, and min/max never overflow.
Multiplication is done modulo 27 in balanced form and therefore never
overflows; `ADDMOD` applies the same idea to the sum, folding |A + B| ≤ 26
once by ∓27 into −13…+13. `DOT` sums the three trit products (each trit used
with weight 1, so the result is −3…+3), and `DIST2` sums the three per-trit
squared differences (0…12). Comparison returns only the sign of A − B in
trit 0. `ROTB` rotates the three trits cyclically by k = B mod 3 = b0, with
−1 → 2. `TMIN` and `TMAX` are the per-trit minimum and maximum under
−1 < 0 < +1 — the ternary equivalents of AND and OR. Status `10`
(saturated) is reported only by `ADD` and `SUB`; every other opcode is
closed over its range.

### Opcode map

| op | mnemonic | operation |
|---|---|---|
| `0000` | ADD | A + B, saturating at ±13 |
| `0001` | SUB | A − B, saturating at ±13 |
| `0010` | NEG | −A |
| `0011` | MIN | min(A, B) |
| `0100` | MAX | max(A, B) |
| `0101` | CMP | sign(A − B) in trit 0, trits 1–2 = 0 |
| `0110` | MULMOD | balanced residue of A × B mod 27 |
| `0111` | ABS | \|A\| |
| `1000` | ADDMOD | A + B, folded once by ∓27 into −13…+13 |
| `1001` | DOT | Σ aᵢbᵢ with weight-1 trits: −3…+3 |
| `1010` | DIST2 | Σ (aᵢ − bᵢ)²: 0…12 |
| `1011` | ROTB | cyclic trit rotation by k = B mod 3 = b0 |
| `1100` | TMIN | per-trit minimum (−1 < 0 < +1) = ternary AND |
| `1101` | TMAX | per-trit maximum (−1 < 0 < +1) = ternary OR |
| `1110` | — | pass-through A: result = A, B ignored |
| `1111` | — | pass-through B: result = B, A ignored |

`uo_out[7:6]` reports status: `00` legal non-zero result, `01` legal zero,
`10` saturated, `11` invalid input (some trit was `11`). When the input is
invalid the result is forced to zero, and invalid outranks saturated, which
outranks zero.

The design is purely combinational — no clock, no reset, no registers. All
eight `uio` pins are inputs, so `uio_out` and `uio_oe` are driven to zero.

## How to test

Drive `ui_in` and `uio_in` with any combination; `uo_out` follows
combinationally. A few examples:

| A | B | op | result | status |
|---|---|---|---|---|
| +13 (`010101` on trit pins) | +1 | `0000` ADD | +13, saturated | `10` |
| 0 | +5 | `0001` SUB | −5 | `00` |
| −13 | — | `0111` ABS | +13 | `00` |
| 0 | +1 | `0101` CMP | −1 (`00000010`), i.e. A < B | `00` |
| +4 | +4 | `0011` MIN | +4 | `00` |
| +13 | +13 | `1000` ADDMOD | −1 | `00` |
| +13 | +13 | `1001` DOT | +3 | `00` |
| +13 | −13 | `1010` DIST2 | +12 | `00` |
| +2 (`[−1,+1,0]`) | +1 | `1011` ROTB | +6 (`[0,−1,+1]`) | `00` |
| +13 | −13 | `1110` | +13 (A) | `00` |
| +13 | −13 | `1111` | −13 (B) | `00` |
| `11` in any trit | — | any | 0 | `11` |

The repository's `test/test.py` checks 2672 vectors against a cocotb golden
model: every opcode with all 27 legal A values and five B values (including
the extremes and A = B), the illegal-trit cases, and 400 fixed-seed random
inputs. It runs both on the RTL (`test` workflow) and on the gate-level
netlist (`gl_test` job of the `gds` workflow). The same model was used offline
for an exhaustive 65536-vector simulation, a miter against an independent
reference RTL, and a Yosys formal equivalence proof.

## External hardware

None required. To watch it work on a demo board, wire eight switches to the
inputs and eight LEDs to `uo_out` through the Tiny Tapeout demo PCB; the seven
pin pairs (A, B, op, result, status) make a complete manual test bench.
