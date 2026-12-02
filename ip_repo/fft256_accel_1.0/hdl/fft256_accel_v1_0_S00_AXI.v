`timescale 1 ns / 1 ps

	module fft256_accel_v1_0_S00_AXI #
	(
		// Width of S_AXI data bus
		parameter integer C_S_AXI_DATA_WIDTH	= 32,
		// Width of S_AXI address bus
		//  256-point: 입력 0x1000~, 출력 0x2000~ 까지 쓰므로 16-bit(64KB) 필요
		parameter integer C_S_AXI_ADDR_WIDTH	= 16
	)
	(
		// Global Clock Signal
		input wire  S_AXI_ACLK,
		// Global Reset Signal. This Signal is Active LOW
		input wire  S_AXI_ARESETN,
		input wire [C_S_AXI_ADDR_WIDTH-1 : 0] S_AXI_AWADDR,
		input wire [2 : 0] S_AXI_AWPROT,
		input wire  S_AXI_AWVALID,
		output wire  S_AXI_AWREADY,
		input wire [C_S_AXI_DATA_WIDTH-1 : 0] S_AXI_WDATA,
		input wire [(C_S_AXI_DATA_WIDTH/8)-1 : 0] S_AXI_WSTRB,
		input wire  S_AXI_WVALID,
		output wire  S_AXI_WREADY,
		output wire [1 : 0] S_AXI_BRESP,
		output wire  S_AXI_BVALID,
		input wire  S_AXI_BREADY,
		input wire [C_S_AXI_ADDR_WIDTH-1 : 0] S_AXI_ARADDR,
		input wire [2 : 0] S_AXI_ARPROT,
		input wire  S_AXI_ARVALID,
		output wire  S_AXI_ARREADY,
		output wire [C_S_AXI_DATA_WIDTH-1 : 0] S_AXI_RDATA,
		output wire [1 : 0] S_AXI_RRESP,
		output wire  S_AXI_RVALID,
		input wire  S_AXI_RREADY
	);

	// AXI4LITE signals
	reg [C_S_AXI_ADDR_WIDTH-1 : 0] 	axi_awaddr;
	reg  	axi_awready;
	reg  	axi_wready;
	reg [1 : 0] 	axi_bresp;
	reg  	axi_bvalid;
	reg [C_S_AXI_ADDR_WIDTH-1 : 0] 	axi_araddr;
	reg  	axi_arready;
	reg [C_S_AXI_DATA_WIDTH-1 : 0] 	axi_rdata;
	reg [1 : 0] 	axi_rresp;
	reg  	axi_rvalid;

	//==============================================================
	// 256-point: 입출력 메모리 + FSM (16점 wrapper를 256으로 확장)
	//   in/out 배열 [0:255], 출력 24-bit(DATA_W+8)
	//   reorder는 SW(드라이버)에서 처리 -> 여기선 raw 순서로 저장만
	//==============================================================
	reg signed [15:0] in_re  [0:255];   // 0x1000~0x13FC : 입력 Re (write)
	reg signed [15:0] in_im  [0:255];   // 0x1400~0x17FC : 입력 Im (write)
	reg signed [31:0] out_re [0:255];   // 0x2000~0x23FC : 출력 Re (read)
	reg signed [31:0] out_im [0:255];   // 0x2400~0x27FC : 출력 Im (read)
	reg        [31:0] cycle_cnt;        // 0x0004        : PL 사이클 수 (read)

	// FFT FEED FSM
	localparam IDLE=3'd0, FEED1=3'd1, FEED2=3'd2, FLUSH=3'd3, DONE_S=3'd4;
	reg [2:0]          state;
	reg [8:0]          feed_cnt;        // 0..255 (9-bit)
	reg [9:0]          cap_cnt;         // 0..512 (10-bit)
	reg signed [15:0]  feed_re, feed_im;
	reg                feed_valid;
	wire signed [23:0] fft_re, fft_im;            // DATA_W(16)+8 = 24bit
	wire               fft_v;
	wire               done = (cap_cnt >= 10'd512); // 0x0000 status bit0
	wire               start_pulse;

	wire	 slv_reg_rden;
	wire	 slv_reg_wren;
	reg [C_S_AXI_DATA_WIDTH-1:0]	 reg_data_out;
	reg	 aw_en;

	assign S_AXI_AWREADY	= axi_awready;
	assign S_AXI_WREADY	= axi_wready;
	assign S_AXI_BRESP	= axi_bresp;
	assign S_AXI_BVALID	= axi_bvalid;
	assign S_AXI_ARREADY	= axi_arready;
	assign S_AXI_RDATA	= axi_rdata;
	assign S_AXI_RRESP	= axi_rresp;
	assign S_AXI_RVALID	= axi_rvalid;

	// ---- AXI write address handshaking ----
	always @( posedge S_AXI_ACLK )
	begin
	  if ( S_AXI_ARESETN == 1'b0 )
	    begin axi_awready <= 1'b0; aw_en <= 1'b1; end
	  else
	    begin
	      if (~axi_awready && S_AXI_AWVALID && S_AXI_WVALID && aw_en)
	        begin axi_awready <= 1'b1; aw_en <= 1'b0; end
	      else if (S_AXI_BREADY && axi_bvalid)
	        begin aw_en <= 1'b1; axi_awready <= 1'b0; end
	      else
	        begin axi_awready <= 1'b0; end
	    end
	end

	always @( posedge S_AXI_ACLK )
	begin
	  if ( S_AXI_ARESETN == 1'b0 )
	    axi_awaddr <= 0;
	  else if (~axi_awready && S_AXI_AWVALID && S_AXI_WVALID && aw_en)
	    axi_awaddr <= S_AXI_AWADDR;
	end

	always @( posedge S_AXI_ACLK )
	begin
	  if ( S_AXI_ARESETN == 1'b0 )
	    axi_wready <= 1'b0;
	  else if (~axi_wready && S_AXI_WVALID && S_AXI_AWVALID && aw_en )
	    axi_wready <= 1'b1;
	  else
	    axi_wready <= 1'b0;
	end

	assign slv_reg_wren = axi_wready && S_AXI_WVALID && axi_awready && S_AXI_AWVALID;

	//==============================================================
	// 쓰기: 입력 배열 + start 펄스
	//   0x0000 : control (bit0 = start)
	//   0x1000~0x13FC : in_re[0..255]   (awaddr[10]=0)
	//   0x1400~0x17FC : in_im[0..255]   (awaddr[10]=1)
	//==============================================================
	assign start_pulse = slv_reg_wren && (axi_awaddr[15:12]==4'd0)
	                                  && (axi_awaddr[2]==1'b0)
	                                  && S_AXI_WDATA[0];

	always @( posedge S_AXI_ACLK )
	begin
	  if (slv_reg_wren && axi_awaddr[15:12]==4'd1) begin            // 0x1xxx
	    if (axi_awaddr[10]==1'b0)
	      in_re[axi_awaddr[9:2]] <= S_AXI_WDATA[15:0];              // 0x1000~ : 입력 Re
	    else
	      in_im[axi_awaddr[9:2]] <= S_AXI_WDATA[15:0];              // 0x1400~ : 입력 Im
	  end
	end

	// ---- AXI write response ----
	always @( posedge S_AXI_ACLK )
	begin
	  if ( S_AXI_ARESETN == 1'b0 )
	    begin axi_bvalid <= 0; axi_bresp <= 2'b0; end
	  else
	    begin
	      if (axi_awready && S_AXI_AWVALID && ~axi_bvalid && axi_wready && S_AXI_WVALID)
	        begin axi_bvalid <= 1'b1; axi_bresp <= 2'b0; end
	      else if (S_AXI_BREADY && axi_bvalid)
	        axi_bvalid <= 1'b0;
	    end
	end

	// ---- AXI read address handshaking ----
	always @( posedge S_AXI_ACLK )
	begin
	  if ( S_AXI_ARESETN == 1'b0 )
	    begin axi_arready <= 1'b0; axi_araddr <= {C_S_AXI_ADDR_WIDTH{1'b0}}; end
	  else if (~axi_arready && S_AXI_ARVALID)
	    begin axi_arready <= 1'b1; axi_araddr <= S_AXI_ARADDR; end
	  else
	    axi_arready <= 1'b0;
	end

	always @( posedge S_AXI_ACLK )
	begin
	  if ( S_AXI_ARESETN == 1'b0 )
	    begin axi_rvalid <= 0; axi_rresp <= 0; end
	  else
	    begin
	      if (axi_arready && S_AXI_ARVALID && ~axi_rvalid)
	        begin axi_rvalid <= 1'b1; axi_rresp <= 2'b0; end
	      else if (axi_rvalid && S_AXI_RREADY)
	        axi_rvalid <= 1'b0;
	    end
	end

	assign slv_reg_rden = axi_arready & S_AXI_ARVALID & ~axi_rvalid;

	//==============================================================
	// 읽기: status / cycle / 출력 배열
	//   0x0000 : {31'b0, done}
	//   0x0004 : cycle_cnt
	//   0x2000~0x23FC : out_re[0..255]  (araddr[10]=0)
	//   0x2400~0x27FC : out_im[0..255]  (araddr[10]=1)
	//==============================================================
	always @(*)
	begin
	  case ( axi_araddr[15:12] )
	    4'd0   : reg_data_out = (axi_araddr[2]==1'b0) ? {31'b0, done}
	                                                  : cycle_cnt;
	    4'd2   : reg_data_out = (axi_araddr[10]==1'b0) ? out_re[axi_araddr[9:2]]
	                                                   : out_im[axi_araddr[9:2]];
	    default: reg_data_out = 32'b0;
	  endcase
	end

	// ---- read data output ----
	always @( posedge S_AXI_ACLK )
	begin
	  if ( S_AXI_ARESETN == 1'b0 )
	    axi_rdata <= 0;
	  else if (slv_reg_rden)
	    axi_rdata <= reg_data_out;
	end

	//==============================================================
	// FFT 인스턴스 + FEED FSM + 출력 캡쳐
	//==============================================================
	fft_256pt #(.DATA_W(16), .TW_W(16)) u_fft (
	  .clk(S_AXI_ACLK), .rst_n(S_AXI_ARESETN),
	  .din_re(feed_re), .din_im(feed_im), .din_valid(feed_valid),
	  .dout_re(fft_re), .dout_im(fft_im), .dout_valid(fft_v)
	);

	// FEED FSM: IDLE -> FEED1(256) -> FEED2(256) -> FLUSH(256, zero) -> DONE
	always @(posedge S_AXI_ACLK) begin
	  if (!S_AXI_ARESETN) begin
	    state <= IDLE; feed_valid <= 1'b0; feed_cnt <= 9'd0; cycle_cnt <= 32'd0;
	  end else begin
	    case (state)
	      IDLE: begin
	        feed_valid <= 1'b0;
	        if (start_pulse) begin state <= FEED1; feed_cnt <= 9'd0; cycle_cnt <= 32'd0; end
	      end
	      FEED1: begin
	        feed_valid <= 1'b1;
	        feed_re <= in_re[feed_cnt]; feed_im <= in_im[feed_cnt];
	        cycle_cnt <= cycle_cnt + 1'b1;
	        if (feed_cnt == 9'd255) begin feed_cnt <= 9'd0; state <= FEED2; end
	        else                         feed_cnt <= feed_cnt + 1'b1;
	      end
	      FEED2: begin
	        feed_valid <= 1'b1;
	        feed_re <= in_re[feed_cnt]; feed_im <= in_im[feed_cnt];
	        cycle_cnt <= cycle_cnt + 1'b1;
	        if (feed_cnt == 9'd255) begin feed_cnt <= 9'd0; state <= FLUSH; end
	        else                         feed_cnt <= feed_cnt + 1'b1;
	      end
	      FLUSH: begin
	        feed_valid <= 1'b1;
	        feed_re <= 16'sd0; feed_im <= 16'sd0;
	        cycle_cnt <= cycle_cnt + 1'b1;
	        if (feed_cnt == 9'd255) begin feed_cnt <= 9'd0; state <= DONE_S; end
	        else                         feed_cnt <= feed_cnt + 1'b1;
	      end
	      DONE_S: begin
	        feed_valid <= 1'b0;
	        state <= IDLE;
	      end
	      default: state <= IDLE;
	    endcase
	  end
	end

	// 출력 캡쳐: capture window [255,510] (시뮬에서 확인한 BASE=255)
	//   첫 255개 + flush 구간은 버리고, 가운데 256개를 raw 순서로 저장
	//   20bit가 아니라 24bit -> bit23 부호확장
	always @(posedge S_AXI_ACLK) begin
	  if (!S_AXI_ARESETN)   cap_cnt <= 10'd0;
	  else if (start_pulse) cap_cnt <= 10'd0;
	  else if (fft_v && cap_cnt < 10'd512) begin
	    if (cap_cnt >= 10'd255 && cap_cnt < 10'd511) begin       // [255,510] = 256개
	      out_re[cap_cnt - 10'd255] <= {{8{fft_re[23]}}, fft_re}; // 24bit -> 32bit 부호확장
	      out_im[cap_cnt - 10'd255] <= {{8{fft_im[23]}}, fft_im};
	    end
	    cap_cnt <= cap_cnt + 1'b1;
	  end
	end

	endmodule