// ============================================================
//  R2SDF Stage Module
//  SoC설계 및 프로그래밍 텀프로젝트
//
//  하나의 SDF stage: Delay Buffer + DIF Butterfly + Twiddle Mult
//
//  Phase 0 (cnt < DELAY): 입력 → buffer 저장, buffer → 출력
//  Phase 1 (cnt >= DELAY): butterfly(buffer, input)
//                          sum → 출력, diff×W → buffer feedback
// ============================================================

module sdf_stage #(
    parameter DATA_W = 16,
    parameter TW_W   = 16,
    parameter DELAY  = 4,
    parameter ADDR_W = (DELAY <= 1) ? 1 : $clog2(DELAY)
)(
    input  wire                      clk,
    input  wire                      rst_n,

    input  wire signed [DATA_W-1:0]  din_re,
    input  wire signed [DATA_W-1:0]  din_im,
    input  wire                      din_valid,

    input  wire signed [TW_W-1:0]    tw_re,
    input  wire signed [TW_W-1:0]    tw_im,
    output wire [ADDR_W-1:0]         tw_addr,

    output reg  signed [DATA_W:0]    dout_re,
    output reg  signed [DATA_W:0]    dout_im,
    output reg                       dout_valid
);

    // ---- Counter ----
    localparam CNT_W = $clog2(2 * DELAY);
    reg [CNT_W-1:0] cnt;

    wire phase = (cnt >= DELAY);

    // ---- Buffer address = Twiddle ROM address ----
    generate
        if (DELAY == 1) begin : gen_d1
            assign tw_addr = 1'b0;
        end else begin : gen_dn
            assign tw_addr = cnt[$clog2(DELAY)-1:0];
        end
    endgenerate

    wire [ADDR_W-1:0] addr = tw_addr;

    // ---- Delay buffer ----
    (* ram_style = "distributed" *)
    reg signed [DATA_W-1:0] buf_re [0:DELAY-1];
    reg signed [DATA_W-1:0] buf_im [0:DELAY-1];

    integer i;
    initial for (i = 0; i < DELAY; i = i + 1) begin
        buf_re[i] = 0;
        buf_im[i] = 0;
    end

    wire signed [DATA_W-1:0] buf_rd_re = buf_re[addr];
    wire signed [DATA_W-1:0] buf_rd_im = buf_im[addr];

    // ---- DIF Butterfly (combinational) ----

    wire signed [DATA_W:0] a_re = {buf_rd_re[DATA_W-1], buf_rd_re};
    wire signed [DATA_W:0] a_im = {buf_rd_im[DATA_W-1], buf_rd_im};
    wire signed [DATA_W:0] b_re = {din_re[DATA_W-1], din_re};
    wire signed [DATA_W:0] b_im = {din_im[DATA_W-1], din_im};

    wire signed [DATA_W:0] sum_re = a_re + b_re;
    wire signed [DATA_W:0] sum_im = a_im + b_im;
    wire signed [DATA_W:0] sub_re = a_re - b_re;
    wire signed [DATA_W:0] sub_im = a_im - b_im;

    // Complex multiply: diff × W  (4 DSP48E1)
    localparam FRAC = TW_W - 1;

    wire signed [DATA_W+TW_W:0]   m_rr = sub_re * tw_re;
    wire signed [DATA_W+TW_W:0]   m_ii = sub_im * tw_im;
    wire signed [DATA_W+TW_W:0]   m_ri = sub_re * tw_im;
    wire signed [DATA_W+TW_W:0]   m_ir = sub_im * tw_re;

    wire signed [DATA_W+TW_W+1:0] p_re_full = m_rr - m_ii;
    wire signed [DATA_W+TW_W+1:0] p_im_full = m_ri + m_ir;

    wire signed [DATA_W:0] prod_re =
        (p_re_full + (1 <<< (FRAC - 1))) >>> FRAC;
    wire signed [DATA_W:0] prod_im =
        (p_im_full + (1 <<< (FRAC - 1))) >>> FRAC;

    // Buffer feedback: DATA_W+1 → DATA_W (saturation)
    // MSB와 MSB-1이 다르면 overflow 발생 → 최대/최소값으로 클램핑
    wire ovf_re = (prod_re[DATA_W] != prod_re[DATA_W-1]);
    wire ovf_im = (prod_im[DATA_W] != prod_im[DATA_W-1]);

    wire signed [DATA_W-1:0] fb_re = ovf_re ?
        (prod_re[DATA_W] ? {1'b1, {(DATA_W-1){1'b0}}} :    // 음수 overflow → 최소값
                           {1'b0, {(DATA_W-1){1'b1}}}) :    // 양수 overflow → 최대값
        prod_re[DATA_W-1:0];                                  // 정상 → 그대로

    wire signed [DATA_W-1:0] fb_im = ovf_im ?
        (prod_im[DATA_W] ? {1'b1, {(DATA_W-1){1'b0}}} :
                           {1'b0, {(DATA_W-1){1'b1}}}) :
        prod_im[DATA_W-1:0];

    // ---- Registered Output + Buffer Write ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt        <= 0;
            dout_re    <= 0;
            dout_im    <= 0;
            dout_valid <= 0;
        end
        else if (din_valid) begin
            cnt <= (cnt == 2 * DELAY - 1) ? 0 : cnt + 1;

            if (!phase) begin
                dout_re      <= {buf_rd_re[DATA_W-1], buf_rd_re};
                dout_im      <= {buf_rd_im[DATA_W-1], buf_rd_im};
                buf_re[addr] <= din_re;
                buf_im[addr] <= din_im;
            end
            else begin
                dout_re      <= sum_re;
                dout_im      <= sum_im;
                buf_re[addr] <= fb_re;
                buf_im[addr] <= fb_im;
            end

            dout_valid <= 1;
        end
        else begin
            dout_valid <= 0;
        end
    end

endmodule
