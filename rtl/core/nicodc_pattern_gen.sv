// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc CRTC test pattern generator (1-cycle pipeline when ce=1).
// Supports Solid (0), ColorBars (1), Checker (2), and Ramp (3).
// - Solid:     divider-free bit-replicated BG_COLOR.
// - ColorBars: divider-free 7-comparator exact equivalent of min(7, (x * 8) / width).
// - Checker:   divider-free raster-order incremental tile counters (expects raster scan
//              x=0..width-1 per line, y=0..height-1 per frame on ce && in_valid).
// - Ramp:      divider-free bit-exact incremental Bresenham quotient/remainder
//              equivalent of (x * 4095) / (width - 1), (y * 4095) / (height - 1),
//              b = (r + g) >> 1 (expects raster scan x=0..width-1, y=0..height-1).
//              Uses a 512x21-bit synchronous ROM (D < 512) + 8-threshold shift-add
//              path (D >= 512) registered on clk so zero combinational dividers exist.
// Bit-exact match to generate_pattern_pixel() in model/src/pipeline.cpp.

module nicodc_pattern_gen (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        ce,
  input  logic        in_valid,
  input  logic [1:0]  pattern_mode,
  input  logic [15:0] pattern_param,
  input  logic [15:0] width,
  input  logic [15:0] height,
  input  logic [15:0] x,
  input  logic [15:0] y,
  input  logic [9:0]  bg_r10,
  input  logic [9:0]  bg_g10,
  input  logic [9:0]  bg_b10,
  output logic        out_valid,
  output logic [11:0] out_r,
  output logic [11:0] out_g,
  output logic [11:0] out_b,
  output logic [7:0]  out_a
);

  import nicodc_pkg::*;

  // Divider-free ColorBars threshold comparators: (x * 8) vs k * width
  logic [18:0] x8;
  logic [18:0] w1, w2, w3, w4, w5, w6, w7;
  logic [2:0]  bar_idx;
  logic [11:0] bar_r, bar_g, bar_b;

  always_comb begin
    x8 = {x, 3'b000};
    w1 = {3'd0, width};
    w2 = {2'd0, width, 1'b0};
    w3 = w2 + w1;
    w4 = {1'd0, width, 2'b00};
    w5 = w4 + w1;
    w6 = w4 + w2;
    w7 = {width, 3'b000} - w1;

    if (width == 16'd0)      bar_idx = 3'd0;
    else if (x8 < w1)        bar_idx = 3'd0;
    else if (x8 < w2)        bar_idx = 3'd1;
    else if (x8 < w3)        bar_idx = 3'd2;
    else if (x8 < w4)        bar_idx = 3'd3;
    else if (x8 < w5)        bar_idx = 3'd4;
    else if (x8 < w6)        bar_idx = 3'd5;
    else if (x8 < w7)        bar_idx = 3'd6;
    else                     bar_idx = 3'd7;

    case (bar_idx)
      3'd0: begin bar_r = 12'd4095; bar_g = 12'd4095; bar_b = 12'd4095; end // White
      3'd1: begin bar_r = 12'd4095; bar_g = 12'd4095; bar_b = 12'd0;    end // Yellow
      3'd2: begin bar_r = 12'd0;    bar_g = 12'd4095; bar_b = 12'd4095; end // Cyan
      3'd3: begin bar_r = 12'd0;    bar_g = 12'd4095; bar_b = 12'd0;    end // Green
      3'd4: begin bar_r = 12'd4095; bar_g = 12'd0;    bar_b = 12'd4095; end // Magenta
      3'd5: begin bar_r = 12'd4095; bar_g = 12'd0;    bar_b = 12'd0;    end // Red
      3'd6: begin bar_r = 12'd0;    bar_g = 12'd0;    bar_b = 12'd4095; end // Blue
      3'd7: begin bar_r = 12'd0;    bar_g = 12'd0;    bar_b = 12'd0;    end // Black
    endcase
  end

  // Divider-free raster-order incremental Checker tile counters
  logic [15:0] chk_sz;
  logic [15:0] reg_cx_mod, reg_cy_mod, prev_y;
  logic        reg_cx_par, reg_cy_par;
  logic [15:0] cur_cx_mod, cur_cy_mod;
  logic        cur_cx_par, cur_cy_par;
  logic        chk_white;
  logic [11:0] chk_val;

  always_comb begin
    chk_sz = (pattern_param > 16'd0) ? pattern_param : 16'd16;

    if (x == 16'd0) begin
      cur_cx_mod = 16'd0;
      cur_cx_par = 1'b0;
    end else if (reg_cx_mod + 16'd1 >= chk_sz) begin
      cur_cx_mod = 16'd0;
      cur_cx_par = ~reg_cx_par;
    end else begin
      cur_cx_mod = reg_cx_mod + 16'd1;
      cur_cx_par = reg_cx_par;
    end

    if (y == 16'd0) begin
      cur_cy_mod = 16'd0;
      cur_cy_par = 1'b0;
    end else if (y == prev_y) begin
      cur_cy_mod = reg_cy_mod;
      cur_cy_par = reg_cy_par;
    end else if (reg_cy_mod + 16'd1 >= chk_sz) begin
      cur_cy_mod = 16'd0;
      cur_cy_par = ~reg_cy_par;
    end else begin
      cur_cy_mod = reg_cy_mod + 16'd1;
      cur_cy_par = reg_cy_par;
    end

    chk_white = ~(cur_cx_par ^ cur_cy_par);
    chk_val   = chk_white ? 12'd4095 : 12'd0;
  end

  // Divider-free bit-exact incremental Bresenham Ramp calculation:
  // Computes exact q(x) = floor(x * 4095 / den_x) and q(y) = floor(y * 4095 / den_y)
  // using step_q = floor(4095 / den), step_r = 4095 % den precomputed into registers
  // on every clock edge (ready by x=1 / y=1 right after x=0 / y=0).
  logic [15:0] den_x_in, den_y_in;
  assign den_x_in = (width  > 16'd1) ? (width  - 16'd1) : 16'd1;
  assign den_y_in = (height > 16'd1) ? (height - 16'd1) : 16'd1;

  // 512x21-bit synthesizable case ROM function for D in [1..511]: {step_q[11:0], step_r[8:0]}
  function automatic logic [20:0] ramp_lut_rom(input logic [8:0] d);
    case (d)
      9'd0:   return 21'h000000;
      9'd1  : return 21'h1FFE00;
      9'd2  : return 21'h0FFE01;
      9'd3  : return 21'h0AAA00;
      9'd4  : return 21'h07FE03;
      9'd5  : return 21'h066600;
      9'd6  : return 21'h055403;
      9'd7  : return 21'h049200;
      9'd8  : return 21'h03FE07;
      9'd9  : return 21'h038E00;
      9'd10 : return 21'h033205;
      9'd11 : return 21'h02E803;
      9'd12 : return 21'h02AA03;
      9'd13 : return 21'h027600;
      9'd14 : return 21'h024807;
      9'd15 : return 21'h022200;
      9'd16 : return 21'h01FE0F;
      9'd17 : return 21'h01E00F;
      9'd18 : return 21'h01C609;
      9'd19 : return 21'h01AE0A;
      9'd20 : return 21'h01980F;
      9'd21 : return 21'h018600;
      9'd22 : return 21'h017403;
      9'd23 : return 21'h016401;
      9'd24 : return 21'h01540F;
      9'd25 : return 21'h014614;
      9'd26 : return 21'h013A0D;
      9'd27 : return 21'h012E12;
      9'd28 : return 21'h012407;
      9'd29 : return 21'h011A06;
      9'd30 : return 21'h01100F;
      9'd31 : return 21'h010803;
      9'd32 : return 21'h00FE1F;
      9'd33 : return 21'h00F803;
      9'd34 : return 21'h00F00F;
      9'd35 : return 21'h00EA00;
      9'd36 : return 21'h00E21B;
      9'd37 : return 21'h00DC19;
      9'd38 : return 21'h00D61D;
      9'd39 : return 21'h00D200;
      9'd40 : return 21'h00CC0F;
      9'd41 : return 21'h00C624;
      9'd42 : return 21'h00C215;
      9'd43 : return 21'h00BE0A;
      9'd44 : return 21'h00BA03;
      9'd45 : return 21'h00B600;
      9'd46 : return 21'h00B201;
      9'd47 : return 21'h00AE06;
      9'd48 : return 21'h00AA0F;
      9'd49 : return 21'h00A61C;
      9'd50 : return 21'h00A22D;
      9'd51 : return 21'h00A00F;
      9'd52 : return 21'h009C27;
      9'd53 : return 21'h009A0E;
      9'd54 : return 21'h00962D;
      9'd55 : return 21'h009419;
      9'd56 : return 21'h009207;
      9'd57 : return 21'h008E30;
      9'd58 : return 21'h008C23;
      9'd59 : return 21'h008A18;
      9'd60 : return 21'h00880F;
      9'd61 : return 21'h008608;
      9'd62 : return 21'h008403;
      9'd63 : return 21'h008200;
      9'd64 : return 21'h007E3F;
      9'd65 : return 21'h007E00;
      9'd66 : return 21'h007C03;
      9'd67 : return 21'h007A08;
      9'd68 : return 21'h00780F;
      9'd69 : return 21'h007618;
      9'd70 : return 21'h007423;
      9'd71 : return 21'h007230;
      9'd72 : return 21'h00703F;
      9'd73 : return 21'h007007;
      9'd74 : return 21'h006E19;
      9'd75 : return 21'h006C2D;
      9'd76 : return 21'h006A43;
      9'd77 : return 21'h006A0E;
      9'd78 : return 21'h006827;
      9'd79 : return 21'h006642;
      9'd80 : return 21'h00660F;
      9'd81 : return 21'h00642D;
      9'd82 : return 21'h00624D;
      9'd83 : return 21'h00621C;
      9'd84 : return 21'h00603F;
      9'd85 : return 21'h00600F;
      9'd86 : return 21'h005E35;
      9'd87 : return 21'h005E06;
      9'd88 : return 21'h005C2F;
      9'd89 : return 21'h005C01;
      9'd90 : return 21'h005A2D;
      9'd91 : return 21'h005A00;
      9'd92 : return 21'h00582F;
      9'd93 : return 21'h005803;
      9'd94 : return 21'h005635;
      9'd95 : return 21'h00560A;
      9'd96 : return 21'h00543F;
      9'd97 : return 21'h005415;
      9'd98 : return 21'h00524D;
      9'd99 : return 21'h005224;
      9'd100: return 21'h00505F;
      9'd101: return 21'h005037;
      9'd102: return 21'h00500F;
      9'd103: return 21'h004E4E;
      9'd104: return 21'h004E27;
      9'd105: return 21'h004E00;
      9'd106: return 21'h004C43;
      9'd107: return 21'h004C1D;
      9'd108: return 21'h004A63;
      9'd109: return 21'h004A3E;
      9'd110: return 21'h004A19;
      9'd111: return 21'h004863;
      9'd112: return 21'h00483F;
      9'd113: return 21'h00481B;
      9'd114: return 21'h004669;
      9'd115: return 21'h004646;
      9'd116: return 21'h004623;
      9'd117: return 21'h004600;
      9'd118: return 21'h004453;
      9'd119: return 21'h004431;
      9'd120: return 21'h00440F;
      9'd121: return 21'h004266;
      9'd122: return 21'h004245;
      9'd123: return 21'h004224;
      9'd124: return 21'h004203;
      9'd125: return 21'h00405F;
      9'd126: return 21'h00403F;
      9'd127: return 21'h00401F;
      9'd128: return 21'h003E7F;
      9'd129: return 21'h003E60;
      9'd130: return 21'h003E41;
      9'd131: return 21'h003E22;
      9'd132: return 21'h003E03;
      9'd133: return 21'h003C69;
      9'd134: return 21'h003C4B;
      9'd135: return 21'h003C2D;
      9'd136: return 21'h003C0F;
      9'd137: return 21'h003A7A;
      9'd138: return 21'h003A5D;
      9'd139: return 21'h003A40;
      9'd140: return 21'h003A23;
      9'd141: return 21'h003A06;
      9'd142: return 21'h003877;
      9'd143: return 21'h00385B;
      9'd144: return 21'h00383F;
      9'd145: return 21'h003823;
      9'd146: return 21'h003807;
      9'd147: return 21'h00367E;
      9'd148: return 21'h003663;
      9'd149: return 21'h003648;
      9'd150: return 21'h00362D;
      9'd151: return 21'h003612;
      9'd152: return 21'h00348F;
      9'd153: return 21'h003475;
      9'd154: return 21'h00345B;
      9'd155: return 21'h003441;
      9'd156: return 21'h003427;
      9'd157: return 21'h00340D;
      9'd158: return 21'h003291;
      9'd159: return 21'h003278;
      9'd160: return 21'h00325F;
      9'd161: return 21'h003246;
      9'd162: return 21'h00322D;
      9'd163: return 21'h003214;
      9'd164: return 21'h00309F;
      9'd165: return 21'h003087;
      9'd166: return 21'h00306F;
      9'd167: return 21'h003057;
      9'd168: return 21'h00303F;
      9'd169: return 21'h003027;
      9'd170: return 21'h00300F;
      9'd171: return 21'h002EA2;
      9'd172: return 21'h002E8B;
      9'd173: return 21'h002E74;
      9'd174: return 21'h002E5D;
      9'd175: return 21'h002E46;
      9'd176: return 21'h002E2F;
      9'd177: return 21'h002E18;
      9'd178: return 21'h002E01;
      9'd179: return 21'h002C9D;
      9'd180: return 21'h002C87;
      9'd181: return 21'h002C71;
      9'd182: return 21'h002C5B;
      9'd183: return 21'h002C45;
      9'd184: return 21'h002C2F;
      9'd185: return 21'h002C19;
      9'd186: return 21'h002C03;
      9'd187: return 21'h002AA8;
      9'd188: return 21'h002A93;
      9'd189: return 21'h002A7E;
      9'd190: return 21'h002A69;
      9'd191: return 21'h002A54;
      9'd192: return 21'h002A3F;
      9'd193: return 21'h002A2A;
      9'd194: return 21'h002A15;
      9'd195: return 21'h002A00;
      9'd196: return 21'h0028AF;
      9'd197: return 21'h00289B;
      9'd198: return 21'h002887;
      9'd199: return 21'h002873;
      9'd200: return 21'h00285F;
      9'd201: return 21'h00284B;
      9'd202: return 21'h002837;
      9'd203: return 21'h002823;
      9'd204: return 21'h00280F;
      9'd205: return 21'h0026C8;
      9'd206: return 21'h0026B5;
      9'd207: return 21'h0026A2;
      9'd208: return 21'h00268F;
      9'd209: return 21'h00267C;
      9'd210: return 21'h002669;
      9'd211: return 21'h002656;
      9'd212: return 21'h002643;
      9'd213: return 21'h002630;
      9'd214: return 21'h00261D;
      9'd215: return 21'h00260A;
      9'd216: return 21'h0024CF;
      9'd217: return 21'h0024BD;
      9'd218: return 21'h0024AB;
      9'd219: return 21'h002499;
      9'd220: return 21'h002487;
      9'd221: return 21'h002475;
      9'd222: return 21'h002463;
      9'd223: return 21'h002451;
      9'd224: return 21'h00243F;
      9'd225: return 21'h00242D;
      9'd226: return 21'h00241B;
      9'd227: return 21'h002409;
      9'd228: return 21'h0022DB;
      9'd229: return 21'h0022CA;
      9'd230: return 21'h0022B9;
      9'd231: return 21'h0022A8;
      9'd232: return 21'h002297;
      9'd233: return 21'h002286;
      9'd234: return 21'h002275;
      9'd235: return 21'h002264;
      9'd236: return 21'h002253;
      9'd237: return 21'h002242;
      9'd238: return 21'h002231;
      9'd239: return 21'h002220;
      9'd240: return 21'h00220F;
      9'd241: return 21'h0020EF;
      9'd242: return 21'h0020DF;
      9'd243: return 21'h0020CF;
      9'd244: return 21'h0020BF;
      9'd245: return 21'h0020AF;
      9'd246: return 21'h00209F;
      9'd247: return 21'h00208F;
      9'd248: return 21'h00207F;
      9'd249: return 21'h00206F;
      9'd250: return 21'h00205F;
      9'd251: return 21'h00204F;
      9'd252: return 21'h00203F;
      9'd253: return 21'h00202F;
      9'd254: return 21'h00201F;
      9'd255: return 21'h00200F;
      9'd256: return 21'h001EFF;
      9'd257: return 21'h001EF0;
      9'd258: return 21'h001EE1;
      9'd259: return 21'h001ED2;
      9'd260: return 21'h001EC3;
      9'd261: return 21'h001EB4;
      9'd262: return 21'h001EA5;
      9'd263: return 21'h001E96;
      9'd264: return 21'h001E87;
      9'd265: return 21'h001E78;
      9'd266: return 21'h001E69;
      9'd267: return 21'h001E5A;
      9'd268: return 21'h001E4B;
      9'd269: return 21'h001E3C;
      9'd270: return 21'h001E2D;
      9'd271: return 21'h001E1E;
      9'd272: return 21'h001E0F;
      9'd273: return 21'h001E00;
      9'd274: return 21'h001D03;
      9'd275: return 21'h001CF5;
      9'd276: return 21'h001CE7;
      9'd277: return 21'h001CD9;
      9'd278: return 21'h001CCB;
      9'd279: return 21'h001CBD;
      9'd280: return 21'h001CAF;
      9'd281: return 21'h001CA1;
      9'd282: return 21'h001C93;
      9'd283: return 21'h001C85;
      9'd284: return 21'h001C77;
      9'd285: return 21'h001C69;
      9'd286: return 21'h001C5B;
      9'd287: return 21'h001C4D;
      9'd288: return 21'h001C3F;
      9'd289: return 21'h001C31;
      9'd290: return 21'h001C23;
      9'd291: return 21'h001C15;
      9'd292: return 21'h001C07;
      9'd293: return 21'h001B1E;
      9'd294: return 21'h001B11;
      9'd295: return 21'h001B04;
      9'd296: return 21'h001AF7;
      9'd297: return 21'h001AEA;
      9'd298: return 21'h001ADD;
      9'd299: return 21'h001AD0;
      9'd300: return 21'h001AC3;
      9'd301: return 21'h001AB6;
      9'd302: return 21'h001AA9;
      9'd303: return 21'h001A9C;
      9'd304: return 21'h001A8F;
      9'd305: return 21'h001A82;
      9'd306: return 21'h001A75;
      9'd307: return 21'h001A68;
      9'd308: return 21'h001A5B;
      9'd309: return 21'h001A4E;
      9'd310: return 21'h001A41;
      9'd311: return 21'h001A34;
      9'd312: return 21'h001A27;
      9'd313: return 21'h001A1A;
      9'd314: return 21'h001A0D;
      9'd315: return 21'h001A00;
      9'd316: return 21'h00192F;
      9'd317: return 21'h001923;
      9'd318: return 21'h001917;
      9'd319: return 21'h00190B;
      9'd320: return 21'h0018FF;
      9'd321: return 21'h0018F3;
      9'd322: return 21'h0018E7;
      9'd323: return 21'h0018DB;
      9'd324: return 21'h0018CF;
      9'd325: return 21'h0018C3;
      9'd326: return 21'h0018B7;
      9'd327: return 21'h0018AB;
      9'd328: return 21'h00189F;
      9'd329: return 21'h001893;
      9'd330: return 21'h001887;
      9'd331: return 21'h00187B;
      9'd332: return 21'h00186F;
      9'd333: return 21'h001863;
      9'd334: return 21'h001857;
      9'd335: return 21'h00184B;
      9'd336: return 21'h00183F;
      9'd337: return 21'h001833;
      9'd338: return 21'h001827;
      9'd339: return 21'h00181B;
      9'd340: return 21'h00180F;
      9'd341: return 21'h001803;
      9'd342: return 21'h00174D;
      9'd343: return 21'h001742;
      9'd344: return 21'h001737;
      9'd345: return 21'h00172C;
      9'd346: return 21'h001721;
      9'd347: return 21'h001716;
      9'd348: return 21'h00170B;
      9'd349: return 21'h001700;
      9'd350: return 21'h0016F5;
      9'd351: return 21'h0016EA;
      9'd352: return 21'h0016DF;
      9'd353: return 21'h0016D4;
      9'd354: return 21'h0016C9;
      9'd355: return 21'h0016BE;
      9'd356: return 21'h0016B3;
      9'd357: return 21'h0016A8;
      9'd358: return 21'h00169D;
      9'd359: return 21'h001692;
      9'd360: return 21'h001687;
      9'd361: return 21'h00167C;
      9'd362: return 21'h001671;
      9'd363: return 21'h001666;
      9'd364: return 21'h00165B;
      9'd365: return 21'h001650;
      9'd366: return 21'h001645;
      9'd367: return 21'h00163A;
      9'd368: return 21'h00162F;
      9'd369: return 21'h001624;
      9'd370: return 21'h001619;
      9'd371: return 21'h00160E;
      9'd372: return 21'h001603;
      9'd373: return 21'h00156D;
      9'd374: return 21'h001563;
      9'd375: return 21'h001559;
      9'd376: return 21'h00154F;
      9'd377: return 21'h001545;
      9'd378: return 21'h00153B;
      9'd379: return 21'h001531;
      9'd380: return 21'h001527;
      9'd381: return 21'h00151D;
      9'd382: return 21'h001513;
      9'd383: return 21'h001509;
      9'd384: return 21'h0014FF;
      9'd385: return 21'h0014F5;
      9'd386: return 21'h0014EB;
      9'd387: return 21'h0014E1;
      9'd388: return 21'h0014D7;
      9'd389: return 21'h0014CD;
      9'd390: return 21'h0014C3;
      9'd391: return 21'h0014B9;
      9'd392: return 21'h0014AF;
      9'd393: return 21'h0014A5;
      9'd394: return 21'h00149B;
      9'd395: return 21'h001491;
      9'd396: return 21'h001487;
      9'd397: return 21'h00147D;
      9'd398: return 21'h001473;
      9'd399: return 21'h001469;
      9'd400: return 21'h00145F;
      9'd401: return 21'h001455;
      9'd402: return 21'h00144B;
      9'd403: return 21'h001441;
      9'd404: return 21'h001437;
      9'd405: return 21'h00142D;
      9'd406: return 21'h001423;
      9'd407: return 21'h001419;
      9'd408: return 21'h00140F;
      9'd409: return 21'h001405;
      9'd410: return 21'h001395;
      9'd411: return 21'h00138C;
      9'd412: return 21'h001383;
      9'd413: return 21'h00137A;
      9'd414: return 21'h001371;
      9'd415: return 21'h001368;
      9'd416: return 21'h00135F;
      9'd417: return 21'h001356;
      9'd418: return 21'h00134D;
      9'd419: return 21'h001344;
      9'd420: return 21'h00133B;
      9'd421: return 21'h001332;
      9'd422: return 21'h001329;
      9'd423: return 21'h001320;
      9'd424: return 21'h001317;
      9'd425: return 21'h00130E;
      9'd426: return 21'h001305;
      9'd427: return 21'h0012FC;
      9'd428: return 21'h0012F3;
      9'd429: return 21'h0012EA;
      9'd430: return 21'h0012E1;
      9'd431: return 21'h0012D8;
      9'd432: return 21'h0012CF;
      9'd433: return 21'h0012C6;
      9'd434: return 21'h0012BD;
      9'd435: return 21'h0012B4;
      9'd436: return 21'h0012AB;
      9'd437: return 21'h0012A2;
      9'd438: return 21'h001299;
      9'd439: return 21'h001290;
      9'd440: return 21'h001287;
      9'd441: return 21'h00127E;
      9'd442: return 21'h001275;
      9'd443: return 21'h00126C;
      9'd444: return 21'h001263;
      9'd445: return 21'h00125A;
      9'd446: return 21'h001251;
      9'd447: return 21'h001248;
      9'd448: return 21'h00123F;
      9'd449: return 21'h001236;
      9'd450: return 21'h00122D;
      9'd451: return 21'h001224;
      9'd452: return 21'h00121B;
      9'd453: return 21'h001212;
      9'd454: return 21'h001209;
      9'd455: return 21'h001200;
      9'd456: return 21'h0011BF;
      9'd457: return 21'h0011B7;
      9'd458: return 21'h0011AF;
      9'd459: return 21'h0011A7;
      9'd460: return 21'h00119F;
      9'd461: return 21'h001197;
      9'd462: return 21'h00118F;
      9'd463: return 21'h001187;
      9'd464: return 21'h00117F;
      9'd465: return 21'h001177;
      9'd466: return 21'h00116F;
      9'd467: return 21'h001167;
      9'd468: return 21'h00115F;
      9'd469: return 21'h001157;
      9'd470: return 21'h00114F;
      9'd471: return 21'h001147;
      9'd472: return 21'h00113F;
      9'd473: return 21'h001137;
      9'd474: return 21'h00112F;
      9'd475: return 21'h001127;
      9'd476: return 21'h00111F;
      9'd477: return 21'h001117;
      9'd478: return 21'h00110F;
      9'd479: return 21'h001107;
      9'd480: return 21'h0010FF;
      9'd481: return 21'h0010F7;
      9'd482: return 21'h0010EF;
      9'd483: return 21'h0010E7;
      9'd484: return 21'h0010DF;
      9'd485: return 21'h0010D7;
      9'd486: return 21'h0010CF;
      9'd487: return 21'h0010C7;
      9'd488: return 21'h0010BF;
      9'd489: return 21'h0010B7;
      9'd490: return 21'h0010AF;
      9'd491: return 21'h0010A7;
      9'd492: return 21'h00109F;
      9'd493: return 21'h001097;
      9'd494: return 21'h00108F;
      9'd495: return 21'h001087;
      9'd496: return 21'h00107F;
      9'd497: return 21'h001077;
      9'd498: return 21'h00106F;
      9'd499: return 21'h001067;
      9'd500: return 21'h00105F;
      9'd501: return 21'h001057;
      9'd502: return 21'h00104F;
      9'd503: return 21'h001047;
      9'd504: return 21'h00103F;
      9'd505: return 21'h001037;
      9'd506: return 21'h00102F;
      9'd507: return 21'h001027;
      9'd508: return 21'h00101F;
      9'd509: return 21'h001017;
      9'd510: return 21'h00100F;
      9'd511: return 21'h001007;
    endcase
  endfunction

  function automatic void calc_big_step(
    input  logic [15:0] d,
    output logic [2:0]  sq,
    output logic [11:0] sr
  );
    logic [11:0] d12, d2, d3, d4, d5, d6, d7;
    begin
      d12 = d[11:0];
      d2  = {d12[10:0], 1'b0};
      d3  = d2 + d12;
      d4  = {d12[9:0], 2'b00};
      d5  = d4 + d12;
      d6  = d4 + d2;
      d7  = {d12[8:0], 3'b000} - d12;

      if (d >= 16'd4096) begin
        sq = 3'd0;
        sr = 12'd4095;
      end else if (d >= 16'd2048) begin
        sq = 3'd1;
        sr = 12'd4095 - d12;
      end else if (d >= 16'd1366) begin
        sq = 3'd2;
        sr = 12'd4095 - d2;
      end else if (d >= 16'd1024) begin
        sq = 3'd3;
        sr = 12'd4095 - d3;
      end else if (d >= 16'd820) begin
        sq = 3'd4;
        sr = 12'd4095 - d4;
      end else if (d >= 16'd683) begin
        sq = 3'd5;
        sr = 12'd4095 - d5;
      end else if (d >= 16'd586) begin
        sq = 3'd6;
        sr = 12'd4095 - d6;
      end else begin
        sq = 3'd7;
        sr = 12'd4095 - d7;
      end
    end
  endfunction

  logic [20:0] rom_out_x, rom_out_y;
  logic [2:0]  big_q_x_c, big_q_y_c;
  logic [11:0] big_r_x_c, big_r_y_c;
  logic [2:0]  big_q_x, big_q_y;
  logic [11:0] big_r_x, big_r_y;
  logic        is_small_x, is_small_y;
  logic [15:0] reg_den_x, reg_den_y;

  always_comb begin
    calc_big_step(den_x_in, big_q_x_c, big_r_x_c);
    calc_big_step(den_y_in, big_q_y_c, big_r_y_c);
  end

  // Registered ROM read (synthesizable case ROM -> FF, zero initial blocks)
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rom_out_x <= 21'd0;
      rom_out_y <= 21'd0;
    end else begin
      rom_out_x <= ramp_lut_rom(den_x_in[8:0]);
      rom_out_y <= ramp_lut_rom(den_y_in[8:0]);
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      big_q_x    <= 3'd0;
      big_r_x    <= 12'd0;
      big_q_y    <= 3'd0;
      big_r_y    <= 12'd0;
      is_small_x <= 1'b1;
      is_small_y <= 1'b1;
      reg_den_x  <= 16'd1;
      reg_den_y  <= 16'd1;
    end else begin
      big_q_x    <= big_q_x_c;
      big_r_x    <= big_r_x_c;
      big_q_y    <= big_q_y_c;
      big_r_y    <= big_r_y_c;
      is_small_x <= (den_x_in[15:9] == 7'd0);
      is_small_y <= (den_y_in[15:9] == 7'd0);
      reg_den_x  <= den_x_in;
      reg_den_y  <= den_y_in;
    end
  end

  logic [11:0] step_q_x, step_q_y;
  logic [11:0] step_r_x, step_r_y;
  logic [11:0] reg_rq_x, reg_rq_y;
  logic [15:0] reg_rr_x, reg_rr_y;
  logic [11:0] cur_rq_x, cur_rq_y;
  logic [15:0] cur_rr_x, cur_rr_y;
  logic [16:0] rem_sum_x, rem_sub_x;
  logic [16:0] rem_sum_y, rem_sub_y;
  logic        carry_x, carry_y;
  logic [11:0] ramp_r, ramp_g, ramp_b;

  always_comb begin
    step_q_x = is_small_x ? rom_out_x[20:9]       : {9'd0, big_q_x};
    step_r_x = is_small_x ? {3'd0, rom_out_x[8:0]} : big_r_x;
    step_q_y = is_small_y ? rom_out_y[20:9]       : {9'd0, big_q_y};
    step_r_y = is_small_y ? {3'd0, rom_out_y[8:0]} : big_r_y;

    rem_sum_x = {1'b0, reg_rr_x} + {5'd0, step_r_x};
    rem_sub_x = rem_sum_x - {1'b0, reg_den_x};
    carry_x   = ~rem_sub_x[16];

    if (width <= 16'd1 || x == 16'd0) begin
      cur_rq_x = 12'd0;
      cur_rr_x = 16'd0;
    end else begin
      cur_rq_x = reg_rq_x + step_q_x + {11'd0, carry_x};
      cur_rr_x = carry_x ? rem_sub_x[15:0] : rem_sum_x[15:0];
    end

    rem_sum_y = {1'b0, reg_rr_y} + {5'd0, step_r_y};
    rem_sub_y = rem_sum_y - {1'b0, reg_den_y};
    carry_y   = ~rem_sub_y[16];

    if (height <= 16'd1 || y == 16'd0) begin
      cur_rq_y = 12'd0;
      cur_rr_y = 16'd0;
    end else if (y == prev_y) begin
      cur_rq_y = reg_rq_y;
      cur_rr_y = reg_rr_y;
    end else begin
      cur_rq_y = reg_rq_y + step_q_y + {11'd0, carry_y};
      cur_rr_y = carry_y ? rem_sub_y[15:0] : rem_sum_y[15:0];
    end

    ramp_r = cur_rq_x;
    ramp_g = cur_rq_y;
    ramp_b = 12'(({1'b0, ramp_r} + {1'b0, ramp_g}) >> 1);
  end

  // Final mode mux
  logic [11:0] nxt_r, nxt_g, nxt_b;

  always_comb begin
    case (pattern_mode)
      NICODC_PAT_SOLID: begin
        nxt_r = expand_10_to_12(bg_r10);
        nxt_g = expand_10_to_12(bg_g10);
        nxt_b = expand_10_to_12(bg_b10);
      end
      NICODC_PAT_COLOR_BARS: begin
        nxt_r = bar_r;
        nxt_g = bar_g;
        nxt_b = bar_b;
      end
      NICODC_PAT_CHECKER: begin
        nxt_r = chk_val;
        nxt_g = chk_val;
        nxt_b = chk_val;
      end
      NICODC_PAT_RAMP: begin
        nxt_r = ramp_r;
        nxt_g = ramp_g;
        nxt_b = ramp_b;
      end
    endcase
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      reg_cx_mod <= 16'd0;
      reg_cy_mod <= 16'd0;
      reg_cx_par <= 1'b0;
      reg_cy_par <= 1'b0;
      reg_rq_x   <= 12'd0;
      reg_rr_x   <= 16'd0;
      reg_rq_y   <= 12'd0;
      reg_rr_y   <= 16'd0;
      prev_y     <= 16'd0;
      out_valid  <= 1'b0;
      out_r      <= 12'd0;
      out_g      <= 12'd0;
      out_b      <= 12'd0;
      out_a      <= 8'd255;
    end else if (ce) begin
      if (in_valid) begin
        reg_cx_mod <= cur_cx_mod;
        reg_cy_mod <= cur_cy_mod;
        reg_cx_par <= cur_cx_par;
        reg_cy_par <= cur_cy_par;
        reg_rq_x   <= cur_rq_x;
        reg_rr_x   <= cur_rr_x;
        reg_rq_y   <= cur_rq_y;
        reg_rr_y   <= cur_rr_y;
        prev_y     <= y;
      end
      out_valid <= in_valid;
      out_r     <= nxt_r;
      out_g     <= nxt_g;
      out_b     <= nxt_b;
      out_a     <= 8'd255;
    end
  end

endmodule
