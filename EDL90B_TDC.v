module EDL90B_TDC (
	input	wire		i_clk,			// FPGA clock
	input	wire		i_rstn,			// FPGA global negative reset
	input	wire [2:0]	state,			// TOP state
	input	wire		hist_reset_pulse, // Histogram reset pulse from top FSM

	input	wire [8:0]	r_hist_mem_num,		// Target number of TDC histogram operation	
	input	wire [12:0]	r_accum_num,		// Target number of clock for accumulating
	//input	wire [4:0]	r_ro_col_finish_cnt,	// the number of readout finish ounting for all columns
	input   wire        r_ro_done,           // Readout finish signal from readout module

	output	reg			LSC,		
	output	reg			HSC,		
	output	reg			TX_TRIG,		// TX trigger signal generation
				
	output	reg			o_en_hist,		// Histogram signal
	output	reg			o_rstn_tdcfe,		// TDCFE reset signal
	output	reg			o_en_tg_cnt,	
	output	reg			o_en_tg_cpr,		// Comparator
	output	reg			o_en_accum,		

	output	reg			o_EXT_TRIG,		// External trigger signal
	output	reg			o_rstn_tdc,		// TDC reset signal
	output	reg			o_rstn_trig,		// Trigger reset signal	
	output	reg			o_rstn_accum,		// Accumulation reset signal
	//output	reg			o_clk_ro,
	//output	reg			o_rstn_ro,	

	output	reg			r_hist_done,		
	output	reg			r_accum_done        // Accumulation completion signal
);

//////////////////////////////////////////////////////////
//			State				//
//////////////////////////////////////////////////////////

localparam  S_IDLE          = 3'b000,   // 0 : scanchain operate / pixel driver IDLE
            S_PLL           = 3'b001,   // 1 : PLL initialization and locking
            S_RESET         = 3'b010,   // 2 : TDC,Readout,Pixel-driver reset before operation 
            S_PIXEL_SET     = 3'b011,   // 3 : pixel driver operation
            S_INTENSITY     = 3'b100,   // 4 : intensity detection mode
            S_HIST          = 3'b101,   // 5 : histogram
            S_READOUT       = 3'b110;   // 6 : TDC data readout to Lab-view
//////////////////////////////////////////////////////////

// State counters
reg	[12:0] 	state_hist_cnt;	// Histogram state counter
reg [12:0] accum_cnt; // Intensity/accumulation state counter
reg [8:0] intensity_mem_cnt;    // Intensity operation counter

// Measurement counter
reg	[8:0]	hist_mem_cnt;	// # of TDC histogram operation

reg [2:0] state_d1, state_d2;

// External trigger counter (limit to 5 triggers)
reg   [2:0]   ext_trig_cnt;   // Counter for external trigger (0~5)
reg           prev_o_EXT_TRIG; // Previous value of o_EXT_TRIG for edge detection

always @(posedge i_clk or negedge i_rstn) begin
	if (!i_rstn) begin
		state_d1 <= 0;
		state_d2 <= 0;
		o_rstn_trig <= 0;
		o_en_hist <= 0;
		o_en_tg_cnt <= 0;
		o_rstn_tdcfe <= 0;
		o_en_accum <= 0;
		o_rstn_tdc <= 0;
		o_rstn_accum <= 0;
		o_EXT_TRIG <= 0;
		o_en_tg_cpr <= 0;
		LSC <= 0;
		HSC <= 0;
		TX_TRIG <= 0;
		accum_cnt <= 0;
		intensity_mem_cnt <= 0;
		state_hist_cnt <= 0;
		hist_mem_cnt <= 0;
		r_hist_done <= 0;
		r_accum_done <= 0;
		ext_trig_cnt <= 3'd0;      // Reset external trigger counter
		prev_o_EXT_TRIG <= 1'b0;    // Reset previous o_EXT_TRIG value
	end else begin
		state_d1 <= state;
		state_d2 <= state_d1;

		case (state)
			default: begin
				o_rstn_trig <= 1;         // Trigger reset in idle/reset state
				o_en_hist <= 0;
				o_en_tg_cnt <= 0;
				o_rstn_tdcfe <= 1;        // Reset inactive (active low)
				o_en_accum <= 0;
				o_rstn_tdc <= 1;          // Reset inactive (active low)
				o_rstn_accum <= 1;        // Reset inactive (active low)
				o_EXT_TRIG <= 0;
				o_en_tg_cpr <= 0;
				LSC <= 0;
				HSC <= 0;
				TX_TRIG <= 0;
				state_hist_cnt <= 0;
				hist_mem_cnt <= 0;
				r_hist_done <= 0;
				r_accum_done <= 0; // Reset r_accum_done
			end

			S_PIXEL_SET: begin
				o_rstn_accum <= 1;    // Reset inactive (active low)
				o_rstn_tdc <= 1;      // Reset inactive (active low)
				o_en_tg_cnt <= 0; // Reset o_en_tg_cnt
				accum_cnt <= 0;
				intensity_mem_cnt <= 0;
				state_hist_cnt <= 0;
				hist_mem_cnt <= 0;
				r_hist_done <= 0;
				r_accum_done <= 0; // Reset r_accum_done
			end

			S_INTENSITY: begin
				if (intensity_mem_cnt == (r_hist_mem_num / 10)) begin
					o_rstn_trig     <= 0;      // Reset active (active low)
					o_en_hist       <= 0;
					o_en_tg_cnt     <= 0;
					o_en_tg_cpr     <= 0;
					o_rstn_tdcfe    <= 1;     // Reset inactive (active low)
					o_en_accum      <= 0;
					o_rstn_tdc      <= 1;     // Reset inactive (active low)
					o_rstn_accum    <= 1;     // Reset inactive (active low)
					o_EXT_TRIG      <= 0;
					r_accum_done    <= 1;
					LSC             <= 0;
					HSC             <= 0;
					TX_TRIG         <= 0;
					accum_cnt <= 0;
					state_hist_cnt <= 0;
					hist_mem_cnt <= 0;
					r_hist_done <= 0;
				end else begin
					r_accum_done    <= 0;
					o_en_accum <= 1;
					o_rstn_trig <= 1;         // Reset active (active low)
					o_rstn_tdcfe <= 1;        // Reset active (active low)
					o_rstn_tdc  <= 1;         // Reset active (active low)
					o_rstn_accum<= 1;         // Reset active (active low)
					o_en_tg_cnt <= 0; // Reset o_en_tg_cnt in S_INTENSITY
					accum_cnt <= accum_cnt + 1;
					r_hist_done <= 0;
					case (accum_cnt)
						1:  LSC <= 1;
						52: LSC <= 0;
						55: HSC <= 1;
						97: HSC <= 0;
						// Original code (commented out): o_EXT_TRIG 발생 10번 (intensity_mem_cnt: 0~9)
						103: o_EXT_TRIG <= 0;
						// Modified: 한 사이클에서 총 5번만 o_EXT_TRIG 발생하도록 제한
						// S_INTENSITY에서 발생하는 10번 중 처음 5번만 발생
						/*
						103: begin
							if (ext_trig_cnt < 3'd5) begin
								o_EXT_TRIG <= 1;
							end else begin
								o_EXT_TRIG <= 0;
							end
						end
						*/
						104: TX_TRIG <= 1;
						105: begin TX_TRIG <= 0; LSC <= 1; end
						106: o_EXT_TRIG <= 0;
						110: begin
								accum_cnt <= 0;
								intensity_mem_cnt <= intensity_mem_cnt + 1;
							end
						default: ;
					endcase
				end
			end

			S_HIST: begin
				if (state_d2 != S_HIST) begin
					// On entry to S_HIST, reset counters
					state_hist_cnt <= 0;
					hist_mem_cnt <= 0;
					r_hist_done <= 0;
					r_accum_done <= 0; // Reset r_accum_done
				end else if (hist_mem_cnt == r_hist_mem_num) begin
					// 1-clock pulse when histogram is done
					r_hist_done <= 1;
					o_en_tg_cnt <= 0; // Reset o_en_tg_cnt when histogram is done
				end else begin
					// Counter increment
					if (state_hist_cnt == 207) begin
						state_hist_cnt <= 103;
						hist_mem_cnt <= hist_mem_cnt + 1;
					end else begin
						state_hist_cnt <= state_hist_cnt + 1;
					end
					r_hist_done <= 0;
				end

				// Other control signals remain as before
				case (state_hist_cnt)
					0: begin
						o_rstn_trig <= 1;     // Reset inactive (active low)
						o_en_hist   <= 0;
						o_en_tg_cnt <= 0;
						o_rstn_tdcfe <= 1;    // Reset inactive (active low)
						o_en_accum  <= 0;
						o_rstn_tdc  <= 1;     // Reset inactive (active low)
						o_rstn_accum <= 1;    // Reset inactive (active low)
						o_EXT_TRIG  <= 0;
						o_en_tg_cpr <= 0;
						LSC         <= 0;
						HSC         <= 0;
						TX_TRIG     <= 0;
					end
					1:  LSC <= 1;
					52: LSC <= 0;
					55: HSC <= 1;
					97: HSC <= 0;
					103: o_en_tg_cnt <= 1;
					104: TX_TRIG <= 1;
					105: begin TX_TRIG <= 0; LSC <= 1; end
						// Original code (commented out): o_EXT_TRIG 발생 100번 (hist_mem_cnt: 0~99)
						// 106: o_EXT_TRIG <= 1;
						// Modified: 한 사이클에서 총 5번만 o_EXT_TRIG 발생하도록 제한
						// S_HIST에서 발생하는 100번은 모두 차단 (이미 S_INTENSITY에서 5번 발생했으므로)
						// 또는 S_INTENSITY에서 발생하지 않았다면 S_HIST에서 처음 5번만 발생
						106: begin
							if (ext_trig_cnt < 3'd5) begin
								o_EXT_TRIG <= 1;
							end else begin
								o_EXT_TRIG <= 0;
							end
						end
						107: o_EXT_TRIG <= 0;
					112: o_en_tg_cnt <= 0;
					113: begin
						o_en_hist <= 0;
						if (hist_mem_cnt == (r_hist_mem_num * 1/10) || 
							hist_mem_cnt == (r_hist_mem_num * 2/10) || 
							hist_mem_cnt == (r_hist_mem_num * 3/10) || 
							hist_mem_cnt == (r_hist_mem_num * 4/10) || 
							hist_mem_cnt == (r_hist_mem_num * 5/10) || 
							hist_mem_cnt == (r_hist_mem_num * 6/10) || 
							hist_mem_cnt == (r_hist_mem_num * 7/10) || 
							hist_mem_cnt == (r_hist_mem_num * 8/10) || 
							hist_mem_cnt == (r_hist_mem_num * 9/10)) begin
							o_en_tg_cpr <= 1;
						end
					end
					114: begin
						o_en_tg_cpr <= 0;
					end
					115: begin
						o_en_hist <= 1;
					end
					125: begin
						o_en_hist <= 0;
					end
					157: begin
						LSC <= 0;
					end
					160: begin
						HSC <= 1;
					end
					202: begin
							HSC <= 0;
						end
					default: ;
				endcase
			end

			S_READOUT: begin
				// Always reset o_en_tg_cnt when entering S_READOUT
				o_en_tg_cnt <= 0;
				r_accum_done <= 0; // Reset r_accum_done
				
				if (r_ro_done) begin
					o_rstn_trig    <= 1;      // Trigger reset when readout done
					o_en_hist      <= 0;
					// o_en_tg_cnt    <= 0;  // Already set above
					o_rstn_tdcfe   <= 1;      // Reset inactive (active low)
					o_en_accum     <= 0;
					o_rstn_tdc     <= 1;      // Reset inactive (active low)
					o_rstn_accum   <= 1;      // Reset inactive (active low)
					o_EXT_TRIG     <= 0;
					o_en_tg_cpr    <= 0;
				end
				r_hist_done <= 0;
			end

			S_RESET: begin
				accum_cnt <= 0;
				intensity_mem_cnt <= 0;
				state_hist_cnt <= 0;
				hist_mem_cnt <= 0;
				r_hist_done <= 0;
				r_accum_done <= 0; // Reset r_accum_done
			end
		endcase
		
		// External trigger counter: increment on rising edge of o_EXT_TRIG
		// Goal: 한 사이클(24,000개 데이터)에서 o_EXT_TRIG를 총 5번만 발생하도록 제한
		// 기존: S_INTENSITY에서 10번 + S_HIST에서 100번 = 총 110번 발생
		// 수정: 총 5번만 발생 (S_INTENSITY에서 처음 5번만 발생, S_HIST에서는 발생 안 함)
		if (o_EXT_TRIG && !prev_o_EXT_TRIG) begin
			// Rising edge detected - increment counter
			if (ext_trig_cnt < 3'd5) begin
				ext_trig_cnt <= ext_trig_cnt + 1;
			end
		end
		// Update previous value for next clock cycle
		prev_o_EXT_TRIG <= o_EXT_TRIG;
	end
end
endmodule
