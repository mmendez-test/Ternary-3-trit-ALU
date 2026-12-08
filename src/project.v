/*
 * Copyright (c) 2026 Miguel Angel Mendez Mendez, Universidad Anahuac
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// =============================================================================
// tt_um_ternary_alu3 -- TinyTapeout TTGF26c tile (1x1):
// 3-trit balanced-ternary ALU, purely combinational (no clock, no reset,
// no registers, no state).
//
// Word value: v = t0 + 3*t1 + 9*t2   -> 27 values, -13 .. +13
// Trit encoding (same convention as TTGF26a project #578), 2 pins per trit:
//   2'b00 = 0   2'b01 = +1   2'b10 = -1   2'b11 = illegal
//
// Pin map (one trit = two adjacent pins, code bit 0 first):
//   ui_in[1:0]  a0  A trit 0 (weight 1)     uo_out[1:0]  r0  R trit 0
//   ui_in[3:2]  a1  A trit 1 (weight 3)     uo_out[3:2]  r1  R trit 1
//   ui_in[5:4]  a2  A trit 2 (weight 9)     uo_out[5:4]  r2  R trit 2
//   ui_in[7:6]  op[1:0]                     uo_out[7:6]  st[1:0]
//   uio_in[1:0] b0  B trit 0                uio_out     8'b0
//   uio_in[3:2] b1  B trit 1                uio_oe      8'b0 (all inputs)
//   uio_in[5:4] b2  B trit 2
//   uio_in[7:6] op[3:2]      full opcode: op = {op[3:2], op[1:0]}
//
// Opcodes:
//   0000 ADD     A + B, saturating to +/-13
//   0001 SUB     A - B, saturating to +/-13
//   0010 NEG     -A  (exact for all inputs, never saturates)
//   0011 MIN     min(A, B)
//   0100 MAX     max(A, B)
//   0101 CMP     trit0 = sign(A - B), trits 1-2 = 0
//   0110 MULMOD  balanced residue of A*B mod 27 (never saturates)
//   0111 ABS     |A| (exact; A = -13 -> +13)
//   1000 ADDMOD  one balanced fold of A + B into -13..+13
//   1001 DOT     trit-wise correlation sum(a_i*b_i), -3..+3
//   1010 DIST2   trit-wise squared distance sum((a_i-b_i)^2), 0..12
//   1011 ROTB    cyclic rotation by k = B mod 3 = b0 (r_i = a_(i-k))
//   1100 TMIN    per-trit minimum, order -1 < 0 < +1
//   1101 TMAX    per-trit maximum, order -1 < 0 < +1
//   1110        pass-through A, status legal (00 or 01)
//   1111        pass-through B, status legal (00 or 01)
//
// DOT and DIST2 treat each trit as an independent one-trit number (weight 1);
// they are not numeral products.  ROTB, TMIN and TMAX act directly on the
// 2-bit trit codes and therefore bypass the value encoder.
//
// Status uo_out[7:6]:
//   00 legal, result non-zero
//   01 legal, result zero
//   10 saturated at +/-13
//   11 invalid input (illegal trit code on A or B) -> result forced to 0
// Priority: invalid > saturated > zero.
//
// Verification (see README.md): exhaustive 65,536-vector simulation,
// exhaustive miter against an independent reference RTL, Yosys formal
// equivalence proof, Verilator 5 -Wall clean, Yosys synth = 687 cells.
// =============================================================================

module tt_um_ternary_alu3 (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

  // ---------------------------------------------------------------- decode
  wire [5:0] a_c = {ui_in[5:4], ui_in[3:2], ui_in[1:0]};
  wire [5:0] b_c = {uio_in[5:4], uio_in[3:2], uio_in[1:0]};
  wire [3:0] op  = {uio_in[7:6], ui_in[7:6]};

  wire illegal = (a_c[1:0] == 2'b11) | (a_c[3:2] == 2'b11) | (a_c[5:4] == 2'b11) |
                 (b_c[1:0] == 2'b11) | (b_c[3:2] == 2'b11) | (b_c[5:4] == 2'b11);

  // 2-bit code -> signed trit value (illegal maps to 0; flagged separately)
  function automatic signed [5:0] tval(input [1:0] c);
    case (c)
      2'b00:   tval =  6'sd0;
      2'b01:   tval =  6'sd1;
      2'b10:   tval = -6'sd1;
      default: tval =  6'sd0;
    endcase
  endfunction

  // signed trit value -> 2-bit code
  function automatic [1:0] tcode(input signed [5:0] t);
    case (t)
       6'sd0:   tcode = 2'b00;
       6'sd1:   tcode = 2'b01;
      -6'sd1:   tcode = 2'b10;
      default:  tcode = 2'b00;
    endcase
  endfunction

  // Balanced residue of x mod 3, x in [-13,+13]: digit in {-1,0,+1}
  function automatic signed [5:0] bmod3(input signed [5:0] x);
    case (x)
      -6'sd13: bmod3 = -6'sd1;
      -6'sd12: bmod3 =  6'sd0;
      -6'sd11: bmod3 =  6'sd1;
      -6'sd10: bmod3 = -6'sd1;
       -6'sd9: bmod3 =  6'sd0;
       -6'sd8: bmod3 =  6'sd1;
       -6'sd7: bmod3 = -6'sd1;
       -6'sd6: bmod3 =  6'sd0;
       -6'sd5: bmod3 =  6'sd1;
       -6'sd4: bmod3 = -6'sd1;
       -6'sd3: bmod3 =  6'sd0;
       -6'sd2: bmod3 =  6'sd1;
       -6'sd1: bmod3 = -6'sd1;
        6'sd0: bmod3 =  6'sd0;
        6'sd1: bmod3 =  6'sd1;
        6'sd2: bmod3 = -6'sd1;
        6'sd3: bmod3 =  6'sd0;
        6'sd4: bmod3 =  6'sd1;
        6'sd5: bmod3 = -6'sd1;
        6'sd6: bmod3 =  6'sd0;
        6'sd7: bmod3 =  6'sd1;
        6'sd8: bmod3 = -6'sd1;
        6'sd9: bmod3 =  6'sd0;
       6'sd10: bmod3 =  6'sd1;
       6'sd11: bmod3 = -6'sd1;
       6'sd12: bmod3 =  6'sd0;
       6'sd13: bmod3 =  6'sd1;
      default: bmod3 =  6'sd0;
    endcase
  endfunction

  // Carry of the balanced division by 3: (x - bmod3(x)) / 3
  // Reaches +/-4 for |x| >= 11, hence the signed [5:0] return width.
  function automatic signed [5:0] bdiv3(input signed [5:0] x);
    case (x)
      -6'sd13: bdiv3 = -6'sd4;
      -6'sd12: bdiv3 = -6'sd4;
      -6'sd11: bdiv3 = -6'sd4;
      -6'sd10: bdiv3 = -6'sd3;
       -6'sd9: bdiv3 = -6'sd3;
       -6'sd8: bdiv3 = -6'sd3;
       -6'sd7: bdiv3 = -6'sd2;
       -6'sd6: bdiv3 = -6'sd2;
       -6'sd5: bdiv3 = -6'sd2;
       -6'sd4: bdiv3 = -6'sd1;
       -6'sd3: bdiv3 = -6'sd1;
       -6'sd2: bdiv3 = -6'sd1;
       -6'sd1: bdiv3 =  6'sd0;
        6'sd0: bdiv3 =  6'sd0;
        6'sd1: bdiv3 =  6'sd0;
        6'sd2: bdiv3 =  6'sd1;
        6'sd3: bdiv3 =  6'sd1;
        6'sd4: bdiv3 =  6'sd1;
        6'sd5: bdiv3 =  6'sd2;
        6'sd6: bdiv3 =  6'sd2;
        6'sd7: bdiv3 =  6'sd2;
        6'sd8: bdiv3 =  6'sd3;
        6'sd9: bdiv3 =  6'sd3;
       6'sd10: bdiv3 =  6'sd3;
       6'sd11: bdiv3 =  6'sd4;
       6'sd12: bdiv3 =  6'sd4;
       6'sd13: bdiv3 =  6'sd4;
      default: bdiv3 =  6'sd0;
    endcase
  endfunction

  wire signed [5:0] a0 = tval(a_c[1:0]);
  wire signed [5:0] a1 = tval(a_c[3:2]);
  wire signed [5:0] a2 = tval(a_c[5:4]);
  wire signed [5:0] b0 = tval(b_c[1:0]);
  wire signed [5:0] b1 = tval(b_c[3:2]);
  wire signed [5:0] b2 = tval(b_c[5:4]);

  wire signed [5:0] A = a0 + 6'sd3 * a1 + 6'sd9 * a2;
  wire signed [5:0] B = b0 + 6'sd3 * b1 + 6'sd9 * b2;

  // ------------------------------------------------------------ add / sub
  wire signed [5:0] sum6 = (op == 4'd1) ? (A - B) : (A + B);

  wire sat_flag = ((op == 4'd0) || (op == 4'd1)) &&
                  ((sum6 > 6'sd13) || (sum6 < -6'sd13));

  wire signed [5:0] sum_sat = (sum6 > 6'sd13)  ?  6'sd13 :
                              (sum6 < -6'sd13) ? -6'sd13 : sum6;

  // ------------------------------------------------------------ mul mod 27
  // Product mod 27 depends only on convolution terms with i+j < 3
  // (3^3 = 27, so higher trit positions vanish modulo 27).
  wire signed [5:0] q0 = a0 * b0;
  wire signed [5:0] q1 = a0 * b1 + a1 * b0;
  wire signed [5:0] q2 = a0 * b2 + a1 * b1 + a2 * b0;

  wire signed [5:0] m0 = bmod3(q0);
  wire signed [5:0] c0 = bdiv3(q0);
  wire signed [5:0] s1 = q1 + c0;
  wire signed [5:0] m1 = bmod3(s1);
  wire signed [5:0] c1 = bdiv3(s1);
  wire signed [5:0] s2 = q2 + c1;
  wire signed [5:0] m2 = bmod3(s2);

  wire signed [5:0] mulval = m0 + 6'sd3 * m1 + 6'sd9 * m2;

  // ------------------------------------------------ trit-space operations
  // DOT: each trit is used as an independent one-trit number (weight 1), so
  // this is the trit correlation of A and B, NOT the numeral product (MULmod).
  // q0 = a0*b0 already exists for MULmod.
  wire signed [5:0] dotval = q0 + a1 * b1 + a2 * b2;          // -3 .. +3

  // DIST2: squared distance in trit space, 0..12.  The reference model uses
  // the equivalent identity nz(A) + nz(B) - 2*DOT as a cross-check.
  function automatic signed [5:0] sqdiff(input signed [5:0] d);
    case (d)
      6'sd0:   sqdiff =  6'sd0;
      6'sd1:   sqdiff =  6'sd1;
      -6'sd1:  sqdiff =  6'sd1;
      6'sd2:   sqdiff =  6'sd4;
      -6'sd2:  sqdiff =  6'sd4;
      default: sqdiff =  6'sd0;
    endcase
  endfunction

  wire signed [5:0] dist2val = sqdiff(a0 - b0) + sqdiff(a1 - b1) + sqdiff(a2 - b2);

  // ADDMOD: one balanced fold of A+B (|A+B| <= 26) back into -13..+13.
  wire signed [5:0] summod = (sum6 > 6'sd13)  ? (sum6 - 6'sd27) :
                             (sum6 < -6'sd13) ? (sum6 + 6'sd27) : sum6;

  // ------------------------------------------------ code-space operations
  // ROTB rotates the three trit positions cyclically by k = B mod 3 = b0
  // (3*b1 and 9*b2 vanish modulo 3), so k in {0,1,2} with -1 -> 2.
  // TMIN/TMAX are the per-trit (componentwise) min/max with the trit order
  // -1 < 0 < +1.  Both ops act on the 2-bit codes and bypass the encoder.
  wire [1:0] rotk = (b0 < 6'sd0) ? 2'd2 : ((b0 == 6'sd0) ? 2'd0 : 2'd1);

  wire [5:0] rot_code = (rotk == 2'd0) ? a_c :
                        (rotk == 2'd1) ? {a_c[3:2], a_c[1:0], a_c[5:4]} :
                                         {a_c[1:0], a_c[5:4], a_c[3:2]};

  function automatic [1:0] tmin2(input [1:0] p, input [1:0] q);
    tmin2 = ((p == 2'b10) || (q == 2'b10)) ? 2'b10 :
            (((p == 2'b00) || (q == 2'b00)) ? 2'b00 : 2'b01);
  endfunction

  function automatic [1:0] tmax2(input [1:0] p, input [1:0] q);
    tmax2 = ((p == 2'b01) || (q == 2'b01)) ? 2'b01 :
            (((p == 2'b00) || (q == 2'b00)) ? 2'b00 : 2'b10);
  endfunction

  wire [5:0] tmin_code = {tmin2(a_c[5:4], b_c[5:4]),
                          tmin2(a_c[3:2], b_c[3:2]),
                          tmin2(a_c[1:0], b_c[1:0])};
  wire [5:0] tmax_code = {tmax2(a_c[5:4], b_c[5:4]),
                          tmax2(a_c[3:2], b_c[3:2]),
                          tmax2(a_c[1:0], b_c[1:0])};

  // -------------------------------------------------------------- compare
  wire signed [5:0] diff6   = A - B;
  wire [1:0]        cmpcode = (diff6 < 6'sd0)  ? 2'b10 :
                              (diff6 == 6'sd0) ? 2'b00 : 2'b01;

  wire signed [5:0] vmin = (A < B) ? A : B;
  wire signed [5:0] vmax = (A > B) ? A : B;

  // --------------------------------------------------------- result select
  reg signed [5:0] rval;
  always @* begin
    case (op)
      4'd0:    rval = sum_sat;                 // ADD
      4'd1:    rval = sum_sat;                 // SUB
      4'd2:    rval = -A;                      // NEG
      4'd3:    rval = vmin;                    // MIN
      4'd4:    rval = vmax;                    // MAX
      4'd5:    rval = 6'sd0;                   // CMP (encoded below)
      4'd6:    rval = mulval;                  // MUL mod 27
      4'd7:    rval = (A < 0) ? -A : A;        // ABS
      4'd8:    rval = summod;                  // ADDMOD
      4'd9:    rval = dotval;                  // DOT (trit correlation)
      4'd10:   rval = dist2val;                // DIST2 (trit-space, 0..12)
      4'd11:   rval = A;                       // ROTB  (code path below)
      4'd12:   rval = A;                       // TMIN  (code path below)
      4'd13:   rval = A;                       // TMAX  (code path below)
      4'd14:   rval = A;                       // 1110: pass-through A
      default: rval = B;                       // 1111: pass-through B
    endcase
  end

  // ---------------------------------------------------------------- encode
  wire signed [5:0] e0 = bmod3(rval);
  wire signed [5:0] e1 = bmod3(bdiv3(rval));
  wire signed [5:0] e2 = bmod3(bdiv3(bdiv3(rval)));
  wire [5:0] rcode_val = {tcode(e2), tcode(e1), tcode(e0)};

  wire [5:0] rcode = (op == 4'd5)  ? {4'b0000, cmpcode} :
                     (op == 4'd11) ? rot_code :
                     (op == 4'd12) ? tmin_code :
                     (op == 4'd13) ? tmax_code : rcode_val;

  // ---------------------------------------------------------------- status
  wire [5:0] rcode_final = illegal ? 6'b000000 : rcode;
  wire [1:0] st = illegal ? 2'b11 :
                  sat_flag ? 2'b10 :
                  (rcode_final == 6'b000000) ? 2'b01 : 2'b00;

  assign uo_out  = {st, rcode_final};
  assign uio_out = 8'b00000000;
  assign uio_oe  = 8'b00000000;

  wire _unused = &{1'b0, ena, clk, rst_n};
endmodule
