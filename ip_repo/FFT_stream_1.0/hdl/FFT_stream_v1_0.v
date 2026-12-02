`timescale 1 ns / 1 ps
	module FFT_stream_v1_0 #
	(
		parameter integer C_S_AXIS_TDATA_WIDTH	= 32,
		parameter integer C_M_AXIS_TDATA_WIDTH	= 32,
		parameter integer C_M_AXIS_START_COUNT	= 32
	)
	(
		input wire  s_axis_aclk,
		input wire  s_axis_aresetn,
		output wire  s_axis_tready,
		input wire [C_S_AXIS_TDATA_WIDTH-1 : 0] s_axis_tdata,
		input wire [(C_S_AXIS_TDATA_WIDTH/8)-1 : 0] s_axis_tstrb,
		input wire  s_axis_tlast,
		input wire  s_axis_tvalid,
		input wire  m_axis_aclk,
		input wire  m_axis_aresetn,
		output wire  m_axis_tvalid,
		output wire [C_M_AXIS_TDATA_WIDTH-1 : 0] m_axis_tdata,
		output wire [(C_M_AXIS_TDATA_WIDTH/8)-1 : 0] m_axis_tstrb,
		output wire  m_axis_tlast,
		input wire  m_axis_tready
	);

	wire aclk    = s_axis_aclk;
	wire aresetn = s_axis_aresetn;

	reg signed [15:0] in_re  [0:255];
	reg signed [15:0] in_im  [0:255];
	reg signed [31:0] out_re [0:255];
	reg signed [31:0] out_im [0:255];

	localparam IDLE=3'd0, FEED1=3'd1, FEED2=3'd2, FLUSH=3'd3, DONE_S=3'd4;
	reg [2:0]          state;
	reg [8:0]          feed_cnt;
	reg [9:0]          cap_cnt;
	reg signed [15:0]  feed_re, feed_im;
	reg                feed_valid;
	wire signed [23:0] fft_re, fft_im;
	wire               fft_v;
	reg                start_pulse;

	wire core_done = (cap_cnt >= 10'd512);

	localparam S_LOAD=2'd0, S_COMP=2'd1, S_SEND=2'd2;
	reg [1:0]  top_state;
	reg [8:0]  load_cnt;
	reg [9:0]  send_cnt;
	reg [3:0]  comp_wait;     // NEW: wait for start_pulse to reset cap_cnt

	assign s_axis_tready = (top_state == S_LOAD);
	assign m_axis_tvalid = (top_state == S_SEND);
	assign m_axis_tlast  = (top_state == S_SEND) && (send_cnt == 10'd511);
	assign m_axis_tstrb  = {(C_M_AXIS_TDATA_WIDTH/8){1'b1}};
	assign m_axis_tdata  = (send_cnt < 10'd256)
	                       ? out_re[send_cnt[7:0]]
	                       : out_im[send_cnt[7:0]];

	always @(posedge aclk) begin
	  if (!aresetn) begin
	    top_state   <= S_LOAD;
	    load_cnt    <= 9'd0;
	    send_cnt    <= 10'd0;
	    start_pulse <= 1'b0;
	    comp_wait   <= 4'd0;
	  end else begin
	    start_pulse <= 1'b0;
	    case (top_state)
	      S_LOAD: begin
	        if (s_axis_tvalid && s_axis_tready) begin
	          in_re[load_cnt] <= s_axis_tdata[15:0];
	          in_im[load_cnt] <= s_axis_tdata[31:16];
	          if (load_cnt == 9'd255) begin
	            load_cnt    <= 9'd0;
	            start_pulse <= 1'b1;       // kick FEED FSM
	            comp_wait   <= 4'd0;       // reset wait counter
	            top_state   <= S_COMP;
	          end else load_cnt <= load_cnt + 1'b1;
	        end
	      end
	      S_COMP: begin
	        // wait a few cycles so start_pulse clears cap_cnt to 0 first,
	        // THEN wait for the new computation to finish (cap_cnt reaches 512)
	        if (comp_wait < 4'd8) begin
	          comp_wait <= comp_wait + 1'b1;
	        end else if (core_done) begin
	          send_cnt  <= 10'd0;
	          top_state <= S_SEND;
	        end
	      end
	      S_SEND: begin
	        if (m_axis_tvalid && m_axis_tready) begin
	          if (send_cnt == 10'd511) begin
	            send_cnt  <= 10'd0;
	            top_state <= S_LOAD;
	          end else send_cnt <= send_cnt + 1'b1;
	        end
	      end
	      default: top_state <= S_LOAD;
	    endcase
	  end
	end

	fft_256pt #(.DATA_W(16), .TW_W(16)) u_fft (
	  .clk(aclk), .rst_n(aresetn),
	  .din_re(feed_re), .din_im(feed_im), .din_valid(feed_valid),
	  .dout_re(fft_re), .dout_im(fft_im), .dout_valid(fft_v)
	);

	always @(posedge aclk) begin
	  if (!aresetn) begin
	    state <= IDLE; feed_valid <= 1'b0; feed_cnt <= 9'd0;
	  end else begin
	    case (state)
	      IDLE: begin
	        feed_valid <= 1'b0;
	        if (start_pulse) begin state <= FEED1; feed_cnt <= 9'd0; end
	      end
	      FEED1: begin
	        feed_valid <= 1'b1;
	        feed_re <= in_re[feed_cnt]; feed_im <= in_im[feed_cnt];
	        if (feed_cnt == 9'd255) begin feed_cnt <= 9'd0; state <= FEED2; end
	        else                         feed_cnt <= feed_cnt + 1'b1;
	      end
	      FEED2: begin
	        feed_valid <= 1'b1;
	        feed_re <= in_re[feed_cnt]; feed_im <= in_im[feed_cnt];
	        if (feed_cnt == 9'd255) begin feed_cnt <= 9'd0; state <= FLUSH; end
	        else                         feed_cnt <= feed_cnt + 1'b1;
	      end
	      FLUSH: begin
	        feed_valid <= 1'b1;
	        feed_re <= 16'sd0; feed_im <= 16'sd0;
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

	// output capture: window [255,510]. cap_cnt reset by start_pulse each frame.
	always @(posedge aclk) begin
	  if (!aresetn)          cap_cnt <= 10'd0;
	  else if (start_pulse)  cap_cnt <= 10'd0;
	  else if (fft_v && cap_cnt < 10'd512) begin
	    if (cap_cnt >= 10'd255 && cap_cnt < 10'd511) begin
	      out_re[cap_cnt - 10'd255] <= {{8{fft_re[23]}}, fft_re};
	      out_im[cap_cnt - 10'd255] <= {{8{fft_im[23]}}, fft_im};
	    end
	    cap_cnt <= cap_cnt + 1'b1;
	  end
	end

	endmodule