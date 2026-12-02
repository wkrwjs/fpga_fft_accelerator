// ============================================================
//  256-Point DIF R2SDF FFT  (twiddle ROM = initial 직접대입)
//  8-stage: D=128->64->32->16->8->4->2->1, bit growth +8 (16->24bit)
//  sdf_stage.v 재사용. twiddle = gen_twiddle.m과 동일(FP=32767, MATLAB round):
//    W_M^k = round(32767*cos(2pi k/M)), round(-32767*sin(2pi k/M)), M=2D
//  -> $readmemh/.hex 불필요. 합성·시뮬 모두 안전. (검증된 hex와 동일 값)
// ============================================================
`timescale 1ns/1ps

module fft_256pt #(
    parameter DATA_W = 16,
    parameter TW_W   = 16
)(
    input  wire                       clk,
    input  wire                       rst_n,
    input  wire signed [DATA_W-1:0]   din_re,
    input  wire signed [DATA_W-1:0]   din_im,
    input  wire                       din_valid,
    output wire signed [DATA_W+7:0]   dout_re,
    output wire signed [DATA_W+7:0]   dout_im,
    output wire                       dout_valid
);

    // ====== Twiddle ROMs (initial 직접대입) ======
    reg signed [TW_W-1:0] tw1_rom_re [0:127];
    reg signed [TW_W-1:0] tw1_rom_im [0:127];
    reg signed [TW_W-1:0] tw2_rom_re [0:63];
    reg signed [TW_W-1:0] tw2_rom_im [0:63];
    reg signed [TW_W-1:0] tw3_rom_re [0:31];
    reg signed [TW_W-1:0] tw3_rom_im [0:31];
    reg signed [TW_W-1:0] tw4_rom_re [0:15];
    reg signed [TW_W-1:0] tw4_rom_im [0:15];
    reg signed [TW_W-1:0] tw5_rom_re [0:7];
    reg signed [TW_W-1:0] tw5_rom_im [0:7];
    reg signed [TW_W-1:0] tw6_rom_re [0:3];
    reg signed [TW_W-1:0] tw6_rom_im [0:3];
    reg signed [TW_W-1:0] tw7_rom_re [0:1];
    reg signed [TW_W-1:0] tw7_rom_im [0:1];
    wire signed [TW_W-1:0] tw8_re = 16'sd32767;
    wire signed [TW_W-1:0] tw8_im = 16'sd0;

    initial begin
        // Stage 1: D=128, W256^k
        tw1_rom_re[0]=16'sd32767; tw1_rom_im[0]=16'sd0;
        tw1_rom_re[1]=16'sd32757; tw1_rom_im[1]=-16'sd804;
        tw1_rom_re[2]=16'sd32728; tw1_rom_im[2]=-16'sd1608;
        tw1_rom_re[3]=16'sd32678; tw1_rom_im[3]=-16'sd2410;
        tw1_rom_re[4]=16'sd32609; tw1_rom_im[4]=-16'sd3212;
        tw1_rom_re[5]=16'sd32521; tw1_rom_im[5]=-16'sd4011;
        tw1_rom_re[6]=16'sd32412; tw1_rom_im[6]=-16'sd4808;
        tw1_rom_re[7]=16'sd32285; tw1_rom_im[7]=-16'sd5602;
        tw1_rom_re[8]=16'sd32137; tw1_rom_im[8]=-16'sd6393;
        tw1_rom_re[9]=16'sd31971; tw1_rom_im[9]=-16'sd7179;
        tw1_rom_re[10]=16'sd31785; tw1_rom_im[10]=-16'sd7962;
        tw1_rom_re[11]=16'sd31580; tw1_rom_im[11]=-16'sd8739;
        tw1_rom_re[12]=16'sd31356; tw1_rom_im[12]=-16'sd9512;
        tw1_rom_re[13]=16'sd31113; tw1_rom_im[13]=-16'sd10278;
        tw1_rom_re[14]=16'sd30852; tw1_rom_im[14]=-16'sd11039;
        tw1_rom_re[15]=16'sd30571; tw1_rom_im[15]=-16'sd11793;
        tw1_rom_re[16]=16'sd30273; tw1_rom_im[16]=-16'sd12539;
        tw1_rom_re[17]=16'sd29956; tw1_rom_im[17]=-16'sd13279;
        tw1_rom_re[18]=16'sd29621; tw1_rom_im[18]=-16'sd14010;
        tw1_rom_re[19]=16'sd29268; tw1_rom_im[19]=-16'sd14732;
        tw1_rom_re[20]=16'sd28898; tw1_rom_im[20]=-16'sd15446;
        tw1_rom_re[21]=16'sd28510; tw1_rom_im[21]=-16'sd16151;
        tw1_rom_re[22]=16'sd28105; tw1_rom_im[22]=-16'sd16846;
        tw1_rom_re[23]=16'sd27683; tw1_rom_im[23]=-16'sd17530;
        tw1_rom_re[24]=16'sd27245; tw1_rom_im[24]=-16'sd18204;
        tw1_rom_re[25]=16'sd26790; tw1_rom_im[25]=-16'sd18868;
        tw1_rom_re[26]=16'sd26319; tw1_rom_im[26]=-16'sd19519;
        tw1_rom_re[27]=16'sd25832; tw1_rom_im[27]=-16'sd20159;
        tw1_rom_re[28]=16'sd25329; tw1_rom_im[28]=-16'sd20787;
        tw1_rom_re[29]=16'sd24811; tw1_rom_im[29]=-16'sd21403;
        tw1_rom_re[30]=16'sd24279; tw1_rom_im[30]=-16'sd22005;
        tw1_rom_re[31]=16'sd23731; tw1_rom_im[31]=-16'sd22594;
        tw1_rom_re[32]=16'sd23170; tw1_rom_im[32]=-16'sd23170;
        tw1_rom_re[33]=16'sd22594; tw1_rom_im[33]=-16'sd23731;
        tw1_rom_re[34]=16'sd22005; tw1_rom_im[34]=-16'sd24279;
        tw1_rom_re[35]=16'sd21403; tw1_rom_im[35]=-16'sd24811;
        tw1_rom_re[36]=16'sd20787; tw1_rom_im[36]=-16'sd25329;
        tw1_rom_re[37]=16'sd20159; tw1_rom_im[37]=-16'sd25832;
        tw1_rom_re[38]=16'sd19519; tw1_rom_im[38]=-16'sd26319;
        tw1_rom_re[39]=16'sd18868; tw1_rom_im[39]=-16'sd26790;
        tw1_rom_re[40]=16'sd18204; tw1_rom_im[40]=-16'sd27245;
        tw1_rom_re[41]=16'sd17530; tw1_rom_im[41]=-16'sd27683;
        tw1_rom_re[42]=16'sd16846; tw1_rom_im[42]=-16'sd28105;
        tw1_rom_re[43]=16'sd16151; tw1_rom_im[43]=-16'sd28510;
        tw1_rom_re[44]=16'sd15446; tw1_rom_im[44]=-16'sd28898;
        tw1_rom_re[45]=16'sd14732; tw1_rom_im[45]=-16'sd29268;
        tw1_rom_re[46]=16'sd14010; tw1_rom_im[46]=-16'sd29621;
        tw1_rom_re[47]=16'sd13279; tw1_rom_im[47]=-16'sd29956;
        tw1_rom_re[48]=16'sd12539; tw1_rom_im[48]=-16'sd30273;
        tw1_rom_re[49]=16'sd11793; tw1_rom_im[49]=-16'sd30571;
        tw1_rom_re[50]=16'sd11039; tw1_rom_im[50]=-16'sd30852;
        tw1_rom_re[51]=16'sd10278; tw1_rom_im[51]=-16'sd31113;
        tw1_rom_re[52]=16'sd9512; tw1_rom_im[52]=-16'sd31356;
        tw1_rom_re[53]=16'sd8739; tw1_rom_im[53]=-16'sd31580;
        tw1_rom_re[54]=16'sd7962; tw1_rom_im[54]=-16'sd31785;
        tw1_rom_re[55]=16'sd7179; tw1_rom_im[55]=-16'sd31971;
        tw1_rom_re[56]=16'sd6393; tw1_rom_im[56]=-16'sd32137;
        tw1_rom_re[57]=16'sd5602; tw1_rom_im[57]=-16'sd32285;
        tw1_rom_re[58]=16'sd4808; tw1_rom_im[58]=-16'sd32412;
        tw1_rom_re[59]=16'sd4011; tw1_rom_im[59]=-16'sd32521;
        tw1_rom_re[60]=16'sd3212; tw1_rom_im[60]=-16'sd32609;
        tw1_rom_re[61]=16'sd2410; tw1_rom_im[61]=-16'sd32678;
        tw1_rom_re[62]=16'sd1608; tw1_rom_im[62]=-16'sd32728;
        tw1_rom_re[63]=16'sd804; tw1_rom_im[63]=-16'sd32757;
        tw1_rom_re[64]=16'sd0; tw1_rom_im[64]=-16'sd32767;
        tw1_rom_re[65]=-16'sd804; tw1_rom_im[65]=-16'sd32757;
        tw1_rom_re[66]=-16'sd1608; tw1_rom_im[66]=-16'sd32728;
        tw1_rom_re[67]=-16'sd2410; tw1_rom_im[67]=-16'sd32678;
        tw1_rom_re[68]=-16'sd3212; tw1_rom_im[68]=-16'sd32609;
        tw1_rom_re[69]=-16'sd4011; tw1_rom_im[69]=-16'sd32521;
        tw1_rom_re[70]=-16'sd4808; tw1_rom_im[70]=-16'sd32412;
        tw1_rom_re[71]=-16'sd5602; tw1_rom_im[71]=-16'sd32285;
        tw1_rom_re[72]=-16'sd6393; tw1_rom_im[72]=-16'sd32137;
        tw1_rom_re[73]=-16'sd7179; tw1_rom_im[73]=-16'sd31971;
        tw1_rom_re[74]=-16'sd7962; tw1_rom_im[74]=-16'sd31785;
        tw1_rom_re[75]=-16'sd8739; tw1_rom_im[75]=-16'sd31580;
        tw1_rom_re[76]=-16'sd9512; tw1_rom_im[76]=-16'sd31356;
        tw1_rom_re[77]=-16'sd10278; tw1_rom_im[77]=-16'sd31113;
        tw1_rom_re[78]=-16'sd11039; tw1_rom_im[78]=-16'sd30852;
        tw1_rom_re[79]=-16'sd11793; tw1_rom_im[79]=-16'sd30571;
        tw1_rom_re[80]=-16'sd12539; tw1_rom_im[80]=-16'sd30273;
        tw1_rom_re[81]=-16'sd13279; tw1_rom_im[81]=-16'sd29956;
        tw1_rom_re[82]=-16'sd14010; tw1_rom_im[82]=-16'sd29621;
        tw1_rom_re[83]=-16'sd14732; tw1_rom_im[83]=-16'sd29268;
        tw1_rom_re[84]=-16'sd15446; tw1_rom_im[84]=-16'sd28898;
        tw1_rom_re[85]=-16'sd16151; tw1_rom_im[85]=-16'sd28510;
        tw1_rom_re[86]=-16'sd16846; tw1_rom_im[86]=-16'sd28105;
        tw1_rom_re[87]=-16'sd17530; tw1_rom_im[87]=-16'sd27683;
        tw1_rom_re[88]=-16'sd18204; tw1_rom_im[88]=-16'sd27245;
        tw1_rom_re[89]=-16'sd18868; tw1_rom_im[89]=-16'sd26790;
        tw1_rom_re[90]=-16'sd19519; tw1_rom_im[90]=-16'sd26319;
        tw1_rom_re[91]=-16'sd20159; tw1_rom_im[91]=-16'sd25832;
        tw1_rom_re[92]=-16'sd20787; tw1_rom_im[92]=-16'sd25329;
        tw1_rom_re[93]=-16'sd21403; tw1_rom_im[93]=-16'sd24811;
        tw1_rom_re[94]=-16'sd22005; tw1_rom_im[94]=-16'sd24279;
        tw1_rom_re[95]=-16'sd22594; tw1_rom_im[95]=-16'sd23731;
        tw1_rom_re[96]=-16'sd23170; tw1_rom_im[96]=-16'sd23170;
        tw1_rom_re[97]=-16'sd23731; tw1_rom_im[97]=-16'sd22594;
        tw1_rom_re[98]=-16'sd24279; tw1_rom_im[98]=-16'sd22005;
        tw1_rom_re[99]=-16'sd24811; tw1_rom_im[99]=-16'sd21403;
        tw1_rom_re[100]=-16'sd25329; tw1_rom_im[100]=-16'sd20787;
        tw1_rom_re[101]=-16'sd25832; tw1_rom_im[101]=-16'sd20159;
        tw1_rom_re[102]=-16'sd26319; tw1_rom_im[102]=-16'sd19519;
        tw1_rom_re[103]=-16'sd26790; tw1_rom_im[103]=-16'sd18868;
        tw1_rom_re[104]=-16'sd27245; tw1_rom_im[104]=-16'sd18204;
        tw1_rom_re[105]=-16'sd27683; tw1_rom_im[105]=-16'sd17530;
        tw1_rom_re[106]=-16'sd28105; tw1_rom_im[106]=-16'sd16846;
        tw1_rom_re[107]=-16'sd28510; tw1_rom_im[107]=-16'sd16151;
        tw1_rom_re[108]=-16'sd28898; tw1_rom_im[108]=-16'sd15446;
        tw1_rom_re[109]=-16'sd29268; tw1_rom_im[109]=-16'sd14732;
        tw1_rom_re[110]=-16'sd29621; tw1_rom_im[110]=-16'sd14010;
        tw1_rom_re[111]=-16'sd29956; tw1_rom_im[111]=-16'sd13279;
        tw1_rom_re[112]=-16'sd30273; tw1_rom_im[112]=-16'sd12539;
        tw1_rom_re[113]=-16'sd30571; tw1_rom_im[113]=-16'sd11793;
        tw1_rom_re[114]=-16'sd30852; tw1_rom_im[114]=-16'sd11039;
        tw1_rom_re[115]=-16'sd31113; tw1_rom_im[115]=-16'sd10278;
        tw1_rom_re[116]=-16'sd31356; tw1_rom_im[116]=-16'sd9512;
        tw1_rom_re[117]=-16'sd31580; tw1_rom_im[117]=-16'sd8739;
        tw1_rom_re[118]=-16'sd31785; tw1_rom_im[118]=-16'sd7962;
        tw1_rom_re[119]=-16'sd31971; tw1_rom_im[119]=-16'sd7179;
        tw1_rom_re[120]=-16'sd32137; tw1_rom_im[120]=-16'sd6393;
        tw1_rom_re[121]=-16'sd32285; tw1_rom_im[121]=-16'sd5602;
        tw1_rom_re[122]=-16'sd32412; tw1_rom_im[122]=-16'sd4808;
        tw1_rom_re[123]=-16'sd32521; tw1_rom_im[123]=-16'sd4011;
        tw1_rom_re[124]=-16'sd32609; tw1_rom_im[124]=-16'sd3212;
        tw1_rom_re[125]=-16'sd32678; tw1_rom_im[125]=-16'sd2410;
        tw1_rom_re[126]=-16'sd32728; tw1_rom_im[126]=-16'sd1608;
        tw1_rom_re[127]=-16'sd32757; tw1_rom_im[127]=-16'sd804;
        // Stage 2: D=64, W128^k
        tw2_rom_re[0]=16'sd32767; tw2_rom_im[0]=16'sd0;
        tw2_rom_re[1]=16'sd32728; tw2_rom_im[1]=-16'sd1608;
        tw2_rom_re[2]=16'sd32609; tw2_rom_im[2]=-16'sd3212;
        tw2_rom_re[3]=16'sd32412; tw2_rom_im[3]=-16'sd4808;
        tw2_rom_re[4]=16'sd32137; tw2_rom_im[4]=-16'sd6393;
        tw2_rom_re[5]=16'sd31785; tw2_rom_im[5]=-16'sd7962;
        tw2_rom_re[6]=16'sd31356; tw2_rom_im[6]=-16'sd9512;
        tw2_rom_re[7]=16'sd30852; tw2_rom_im[7]=-16'sd11039;
        tw2_rom_re[8]=16'sd30273; tw2_rom_im[8]=-16'sd12539;
        tw2_rom_re[9]=16'sd29621; tw2_rom_im[9]=-16'sd14010;
        tw2_rom_re[10]=16'sd28898; tw2_rom_im[10]=-16'sd15446;
        tw2_rom_re[11]=16'sd28105; tw2_rom_im[11]=-16'sd16846;
        tw2_rom_re[12]=16'sd27245; tw2_rom_im[12]=-16'sd18204;
        tw2_rom_re[13]=16'sd26319; tw2_rom_im[13]=-16'sd19519;
        tw2_rom_re[14]=16'sd25329; tw2_rom_im[14]=-16'sd20787;
        tw2_rom_re[15]=16'sd24279; tw2_rom_im[15]=-16'sd22005;
        tw2_rom_re[16]=16'sd23170; tw2_rom_im[16]=-16'sd23170;
        tw2_rom_re[17]=16'sd22005; tw2_rom_im[17]=-16'sd24279;
        tw2_rom_re[18]=16'sd20787; tw2_rom_im[18]=-16'sd25329;
        tw2_rom_re[19]=16'sd19519; tw2_rom_im[19]=-16'sd26319;
        tw2_rom_re[20]=16'sd18204; tw2_rom_im[20]=-16'sd27245;
        tw2_rom_re[21]=16'sd16846; tw2_rom_im[21]=-16'sd28105;
        tw2_rom_re[22]=16'sd15446; tw2_rom_im[22]=-16'sd28898;
        tw2_rom_re[23]=16'sd14010; tw2_rom_im[23]=-16'sd29621;
        tw2_rom_re[24]=16'sd12539; tw2_rom_im[24]=-16'sd30273;
        tw2_rom_re[25]=16'sd11039; tw2_rom_im[25]=-16'sd30852;
        tw2_rom_re[26]=16'sd9512; tw2_rom_im[26]=-16'sd31356;
        tw2_rom_re[27]=16'sd7962; tw2_rom_im[27]=-16'sd31785;
        tw2_rom_re[28]=16'sd6393; tw2_rom_im[28]=-16'sd32137;
        tw2_rom_re[29]=16'sd4808; tw2_rom_im[29]=-16'sd32412;
        tw2_rom_re[30]=16'sd3212; tw2_rom_im[30]=-16'sd32609;
        tw2_rom_re[31]=16'sd1608; tw2_rom_im[31]=-16'sd32728;
        tw2_rom_re[32]=16'sd0; tw2_rom_im[32]=-16'sd32767;
        tw2_rom_re[33]=-16'sd1608; tw2_rom_im[33]=-16'sd32728;
        tw2_rom_re[34]=-16'sd3212; tw2_rom_im[34]=-16'sd32609;
        tw2_rom_re[35]=-16'sd4808; tw2_rom_im[35]=-16'sd32412;
        tw2_rom_re[36]=-16'sd6393; tw2_rom_im[36]=-16'sd32137;
        tw2_rom_re[37]=-16'sd7962; tw2_rom_im[37]=-16'sd31785;
        tw2_rom_re[38]=-16'sd9512; tw2_rom_im[38]=-16'sd31356;
        tw2_rom_re[39]=-16'sd11039; tw2_rom_im[39]=-16'sd30852;
        tw2_rom_re[40]=-16'sd12539; tw2_rom_im[40]=-16'sd30273;
        tw2_rom_re[41]=-16'sd14010; tw2_rom_im[41]=-16'sd29621;
        tw2_rom_re[42]=-16'sd15446; tw2_rom_im[42]=-16'sd28898;
        tw2_rom_re[43]=-16'sd16846; tw2_rom_im[43]=-16'sd28105;
        tw2_rom_re[44]=-16'sd18204; tw2_rom_im[44]=-16'sd27245;
        tw2_rom_re[45]=-16'sd19519; tw2_rom_im[45]=-16'sd26319;
        tw2_rom_re[46]=-16'sd20787; tw2_rom_im[46]=-16'sd25329;
        tw2_rom_re[47]=-16'sd22005; tw2_rom_im[47]=-16'sd24279;
        tw2_rom_re[48]=-16'sd23170; tw2_rom_im[48]=-16'sd23170;
        tw2_rom_re[49]=-16'sd24279; tw2_rom_im[49]=-16'sd22005;
        tw2_rom_re[50]=-16'sd25329; tw2_rom_im[50]=-16'sd20787;
        tw2_rom_re[51]=-16'sd26319; tw2_rom_im[51]=-16'sd19519;
        tw2_rom_re[52]=-16'sd27245; tw2_rom_im[52]=-16'sd18204;
        tw2_rom_re[53]=-16'sd28105; tw2_rom_im[53]=-16'sd16846;
        tw2_rom_re[54]=-16'sd28898; tw2_rom_im[54]=-16'sd15446;
        tw2_rom_re[55]=-16'sd29621; tw2_rom_im[55]=-16'sd14010;
        tw2_rom_re[56]=-16'sd30273; tw2_rom_im[56]=-16'sd12539;
        tw2_rom_re[57]=-16'sd30852; tw2_rom_im[57]=-16'sd11039;
        tw2_rom_re[58]=-16'sd31356; tw2_rom_im[58]=-16'sd9512;
        tw2_rom_re[59]=-16'sd31785; tw2_rom_im[59]=-16'sd7962;
        tw2_rom_re[60]=-16'sd32137; tw2_rom_im[60]=-16'sd6393;
        tw2_rom_re[61]=-16'sd32412; tw2_rom_im[61]=-16'sd4808;
        tw2_rom_re[62]=-16'sd32609; tw2_rom_im[62]=-16'sd3212;
        tw2_rom_re[63]=-16'sd32728; tw2_rom_im[63]=-16'sd1608;
        // Stage 3: D=32, W64^k
        tw3_rom_re[0]=16'sd32767; tw3_rom_im[0]=16'sd0;
        tw3_rom_re[1]=16'sd32609; tw3_rom_im[1]=-16'sd3212;
        tw3_rom_re[2]=16'sd32137; tw3_rom_im[2]=-16'sd6393;
        tw3_rom_re[3]=16'sd31356; tw3_rom_im[3]=-16'sd9512;
        tw3_rom_re[4]=16'sd30273; tw3_rom_im[4]=-16'sd12539;
        tw3_rom_re[5]=16'sd28898; tw3_rom_im[5]=-16'sd15446;
        tw3_rom_re[6]=16'sd27245; tw3_rom_im[6]=-16'sd18204;
        tw3_rom_re[7]=16'sd25329; tw3_rom_im[7]=-16'sd20787;
        tw3_rom_re[8]=16'sd23170; tw3_rom_im[8]=-16'sd23170;
        tw3_rom_re[9]=16'sd20787; tw3_rom_im[9]=-16'sd25329;
        tw3_rom_re[10]=16'sd18204; tw3_rom_im[10]=-16'sd27245;
        tw3_rom_re[11]=16'sd15446; tw3_rom_im[11]=-16'sd28898;
        tw3_rom_re[12]=16'sd12539; tw3_rom_im[12]=-16'sd30273;
        tw3_rom_re[13]=16'sd9512; tw3_rom_im[13]=-16'sd31356;
        tw3_rom_re[14]=16'sd6393; tw3_rom_im[14]=-16'sd32137;
        tw3_rom_re[15]=16'sd3212; tw3_rom_im[15]=-16'sd32609;
        tw3_rom_re[16]=16'sd0; tw3_rom_im[16]=-16'sd32767;
        tw3_rom_re[17]=-16'sd3212; tw3_rom_im[17]=-16'sd32609;
        tw3_rom_re[18]=-16'sd6393; tw3_rom_im[18]=-16'sd32137;
        tw3_rom_re[19]=-16'sd9512; tw3_rom_im[19]=-16'sd31356;
        tw3_rom_re[20]=-16'sd12539; tw3_rom_im[20]=-16'sd30273;
        tw3_rom_re[21]=-16'sd15446; tw3_rom_im[21]=-16'sd28898;
        tw3_rom_re[22]=-16'sd18204; tw3_rom_im[22]=-16'sd27245;
        tw3_rom_re[23]=-16'sd20787; tw3_rom_im[23]=-16'sd25329;
        tw3_rom_re[24]=-16'sd23170; tw3_rom_im[24]=-16'sd23170;
        tw3_rom_re[25]=-16'sd25329; tw3_rom_im[25]=-16'sd20787;
        tw3_rom_re[26]=-16'sd27245; tw3_rom_im[26]=-16'sd18204;
        tw3_rom_re[27]=-16'sd28898; tw3_rom_im[27]=-16'sd15446;
        tw3_rom_re[28]=-16'sd30273; tw3_rom_im[28]=-16'sd12539;
        tw3_rom_re[29]=-16'sd31356; tw3_rom_im[29]=-16'sd9512;
        tw3_rom_re[30]=-16'sd32137; tw3_rom_im[30]=-16'sd6393;
        tw3_rom_re[31]=-16'sd32609; tw3_rom_im[31]=-16'sd3212;
        // Stage 4: D=16, W32^k
        tw4_rom_re[0]=16'sd32767; tw4_rom_im[0]=16'sd0;
        tw4_rom_re[1]=16'sd32137; tw4_rom_im[1]=-16'sd6393;
        tw4_rom_re[2]=16'sd30273; tw4_rom_im[2]=-16'sd12539;
        tw4_rom_re[3]=16'sd27245; tw4_rom_im[3]=-16'sd18204;
        tw4_rom_re[4]=16'sd23170; tw4_rom_im[4]=-16'sd23170;
        tw4_rom_re[5]=16'sd18204; tw4_rom_im[5]=-16'sd27245;
        tw4_rom_re[6]=16'sd12539; tw4_rom_im[6]=-16'sd30273;
        tw4_rom_re[7]=16'sd6393; tw4_rom_im[7]=-16'sd32137;
        tw4_rom_re[8]=16'sd0; tw4_rom_im[8]=-16'sd32767;
        tw4_rom_re[9]=-16'sd6393; tw4_rom_im[9]=-16'sd32137;
        tw4_rom_re[10]=-16'sd12539; tw4_rom_im[10]=-16'sd30273;
        tw4_rom_re[11]=-16'sd18204; tw4_rom_im[11]=-16'sd27245;
        tw4_rom_re[12]=-16'sd23170; tw4_rom_im[12]=-16'sd23170;
        tw4_rom_re[13]=-16'sd27245; tw4_rom_im[13]=-16'sd18204;
        tw4_rom_re[14]=-16'sd30273; tw4_rom_im[14]=-16'sd12539;
        tw4_rom_re[15]=-16'sd32137; tw4_rom_im[15]=-16'sd6393;
        // Stage 5: D=8, W16^k
        tw5_rom_re[0]=16'sd32767; tw5_rom_im[0]=16'sd0;
        tw5_rom_re[1]=16'sd30273; tw5_rom_im[1]=-16'sd12539;
        tw5_rom_re[2]=16'sd23170; tw5_rom_im[2]=-16'sd23170;
        tw5_rom_re[3]=16'sd12539; tw5_rom_im[3]=-16'sd30273;
        tw5_rom_re[4]=16'sd0; tw5_rom_im[4]=-16'sd32767;
        tw5_rom_re[5]=-16'sd12539; tw5_rom_im[5]=-16'sd30273;
        tw5_rom_re[6]=-16'sd23170; tw5_rom_im[6]=-16'sd23170;
        tw5_rom_re[7]=-16'sd30273; tw5_rom_im[7]=-16'sd12539;
        // Stage 6: D=4, W8^k
        tw6_rom_re[0]=16'sd32767; tw6_rom_im[0]=16'sd0;
        tw6_rom_re[1]=16'sd23170; tw6_rom_im[1]=-16'sd23170;
        tw6_rom_re[2]=16'sd0; tw6_rom_im[2]=-16'sd32767;
        tw6_rom_re[3]=-16'sd23170; tw6_rom_im[3]=-16'sd23170;
        // Stage 7: D=2, W4^k
        tw7_rom_re[0]=16'sd32767; tw7_rom_im[0]=16'sd0;
        tw7_rom_re[1]=16'sd0; tw7_rom_im[1]=-16'sd32767;
    end

    // ====== inter-stage wires (bit growth +1/stage) ======
    wire signed [DATA_W  :0] s1_out_re, s1_out_im;  wire s1_out_valid;  wire [6:0] s1_tw_addr;
    wire signed [DATA_W+1:0] s2_out_re, s2_out_im;  wire s2_out_valid;  wire [5:0] s2_tw_addr;
    wire signed [DATA_W+2:0] s3_out_re, s3_out_im;  wire s3_out_valid;  wire [4:0] s3_tw_addr;
    wire signed [DATA_W+3:0] s4_out_re, s4_out_im;  wire s4_out_valid;  wire [3:0] s4_tw_addr;
    wire signed [DATA_W+4:0] s5_out_re, s5_out_im;  wire s5_out_valid;  wire [2:0] s5_tw_addr;
    wire signed [DATA_W+5:0] s6_out_re, s6_out_im;  wire s6_out_valid;  wire [1:0] s6_tw_addr;
    wire signed [DATA_W+6:0] s7_out_re, s7_out_im;  wire s7_out_valid;  wire [0:0] s7_tw_addr;
    wire [0:0] s8_tw_addr;

    // Stage 1: D=128
    sdf_stage #(.DATA_W(DATA_W), .TW_W(TW_W), .DELAY(128)) stage1 (
        .clk(clk), .rst_n(rst_n),
        .din_re(din_re), .din_im(din_im), .din_valid(din_valid),
        .tw_re(tw1_rom_re[s1_tw_addr]), .tw_im(tw1_rom_im[s1_tw_addr]),
        .tw_addr(s1_tw_addr),
        .dout_re(s1_out_re), .dout_im(s1_out_im), .dout_valid(s1_out_valid)
    );

    // Stage 2: D=64
    sdf_stage #(.DATA_W(DATA_W+1), .TW_W(TW_W), .DELAY(64)) stage2 (
        .clk(clk), .rst_n(rst_n),
        .din_re(s1_out_re), .din_im(s1_out_im), .din_valid(s1_out_valid),
        .tw_re(tw2_rom_re[s2_tw_addr]), .tw_im(tw2_rom_im[s2_tw_addr]),
        .tw_addr(s2_tw_addr),
        .dout_re(s2_out_re), .dout_im(s2_out_im), .dout_valid(s2_out_valid)
    );

    // Stage 3: D=32
    sdf_stage #(.DATA_W(DATA_W+2), .TW_W(TW_W), .DELAY(32)) stage3 (
        .clk(clk), .rst_n(rst_n),
        .din_re(s2_out_re), .din_im(s2_out_im), .din_valid(s2_out_valid),
        .tw_re(tw3_rom_re[s3_tw_addr]), .tw_im(tw3_rom_im[s3_tw_addr]),
        .tw_addr(s3_tw_addr),
        .dout_re(s3_out_re), .dout_im(s3_out_im), .dout_valid(s3_out_valid)
    );

    // Stage 4: D=16
    sdf_stage #(.DATA_W(DATA_W+3), .TW_W(TW_W), .DELAY(16)) stage4 (
        .clk(clk), .rst_n(rst_n),
        .din_re(s3_out_re), .din_im(s3_out_im), .din_valid(s3_out_valid),
        .tw_re(tw4_rom_re[s4_tw_addr]), .tw_im(tw4_rom_im[s4_tw_addr]),
        .tw_addr(s4_tw_addr),
        .dout_re(s4_out_re), .dout_im(s4_out_im), .dout_valid(s4_out_valid)
    );

    // Stage 5: D=8
    sdf_stage #(.DATA_W(DATA_W+4), .TW_W(TW_W), .DELAY(8)) stage5 (
        .clk(clk), .rst_n(rst_n),
        .din_re(s4_out_re), .din_im(s4_out_im), .din_valid(s4_out_valid),
        .tw_re(tw5_rom_re[s5_tw_addr]), .tw_im(tw5_rom_im[s5_tw_addr]),
        .tw_addr(s5_tw_addr),
        .dout_re(s5_out_re), .dout_im(s5_out_im), .dout_valid(s5_out_valid)
    );

    // Stage 6: D=4
    sdf_stage #(.DATA_W(DATA_W+5), .TW_W(TW_W), .DELAY(4)) stage6 (
        .clk(clk), .rst_n(rst_n),
        .din_re(s5_out_re), .din_im(s5_out_im), .din_valid(s5_out_valid),
        .tw_re(tw6_rom_re[s6_tw_addr]), .tw_im(tw6_rom_im[s6_tw_addr]),
        .tw_addr(s6_tw_addr),
        .dout_re(s6_out_re), .dout_im(s6_out_im), .dout_valid(s6_out_valid)
    );

    // Stage 7: D=2
    sdf_stage #(.DATA_W(DATA_W+6), .TW_W(TW_W), .DELAY(2)) stage7 (
        .clk(clk), .rst_n(rst_n),
        .din_re(s6_out_re), .din_im(s6_out_im), .din_valid(s6_out_valid),
        .tw_re(tw7_rom_re[s7_tw_addr]), .tw_im(tw7_rom_im[s7_tw_addr]),
        .tw_addr(s7_tw_addr),
        .dout_re(s7_out_re), .dout_im(s7_out_im), .dout_valid(s7_out_valid)
    );

    // Stage 8: D=1
    sdf_stage #(.DATA_W(DATA_W+7), .TW_W(TW_W), .DELAY(1)) stage8 (
        .clk(clk), .rst_n(rst_n),
        .din_re(s7_out_re), .din_im(s7_out_im), .din_valid(s7_out_valid),
        .tw_re(tw8_re), .tw_im(tw8_im),
        .tw_addr(s8_tw_addr),
        .dout_re(dout_re), .dout_im(dout_im), .dout_valid(dout_valid)
    );

endmodule