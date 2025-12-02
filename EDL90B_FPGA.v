module EDL90B_FPGA(

////////////////////////FPGA///////////////////////////////
//   input      clk_fpga_25M, // FPGA clock input (25M)
//   input      clk_fpga, // FPGA clock input (125Mhz)
   input      rstn_fpga, // FPGA global reset
///////////////////////////////////////////////////////////
   output   wire  DI_RSTN,

/////////////////////Labview signal////////////////////////
   output   [31:0]   DIO, // Data I/O with Labview
   output   wire   RESERVED1,
   output   wire   RESERVED2,
   output   [4:0]   PFI,
   output   wire   STROBE_PFI_5,
   
///////////////////////////////////////////////////////////

////////////////////////OSC///////////////////////////////
   input              CLK_25MHZ_Y0, // 25MHz clock from external oscillator
   output   wire      REF_CLK_SEL_FPGA,
   output   wire      REF_CLK_SEL_SMA,
   //output   wire      FPGA_EXT_SC_CK,
   output   wire      FPGA_EXT_CLK_RO,
   output   wire      SW_PB1,
///////////////////////////////////////////////////////////

////////////////////////TRIG///////////////////////////////
   output   wire      FPGA_TX_TRIG, // TX trigger signal
   //output   wire      CLK_REF_FPGA,
   output   wire      EXT_TRIG_SEL_FPGA,
   output   wire      EXT_TRIG_FPGA,
   output   wire      FPGA_FX3_I2C_SCL,
   output   wire      FPGA_FX3_I2C_SDA,
///////////////////////////////////////////////////////////

//////////////////////VCSEL signal/////////////////////////
   output   wire   [12:0]   TX_CH_DEMUX_EN, // TX channel demux enable
   output   wire   [2:0]   TX_CH_DEMUX_SEL, // TX channel demux select
   output   wire   [2:0]   TX_MUX_SEL, // TX mux select
   //output   wire      FPGA_TX_TRIG, // TX trigger signal
   output   wire      FPGA_KETI_LD_TRIG, // TX trigger signal, LD_TRIG_INPUT
///////////////////////////////////////////////////////////

///////////////////////test_pin////////////////////////////
   output   wire      FPGA_IO0, // Test pin 0 (inout -> output)
   output   wire      FPGA_IO1, // Test pin 1 (inout -> output)
   output   wire      FPGA_IO2, // Test pin 2 (inout -> output)
   output   wire      FPGA_IO3, // Test pin 3 (inout -> output)
   output   wire      FPGA_IO4, // Test pin 4 (inout -> output)
   output   wire      FPGA_IO5, // Test pin 5 (inout -> output)
//////////////////////////////////////////////////////////

/////////////////////clock////////////////////////////////
   //output   wire      FPGA_PLL_CLK_25M,    // 25MHz clock output
   //output   wire      FPGA_PLL_CLK_125M,   // 125MHz clock output
   //output   wire      FPGA_EXT_CLK_SYSTEM, // External system clock output
//////////////////////////////////////////////////////////

////////////////////////pixel_driver/////////////////////////
   output   wire      DI_RSEL, // Pixel driver row select
//////////////////////////////////////////////////////////

////////////////////////pll/////////////////////////
   output   wire      DI_mclk_ref, // PLL reference clock
   output   wire      DI_pll_en, // PLL enable
   output   wire      DI_clkgen_rstb, // Clock generator reset
//////////////////////////////////////////////////////////

//////////////////////TDC input///////////////////////////
   output   wire      DI_en_hist, // Histogram enable
   output   wire      DI_rstn_tdcfe, // TDCFE reset
   output   wire      DI_en_tg_cnt, // TG counter enable
   output   wire      DI_en_tg_cpr, // TG comparator enable
   output   wire      DI_en_accum, // Accumulation enable

   output   wire      DI_EN_TRIG_ODD, // Odd/even TDC select
   output   wire      DI_EXT_TRIG, // External trigger signal
   output   wire      DI_rstn_tdc, // TDC reset
   output   wire      DI_rstn_trig, // Trigger reset
   output   wire      DI_rstn_accum, // Accumulation reset
// output   wire      DI_clk_ro,
// output   wire      DI_rstn_ro,

///////////////////////////////////////////////////////////

//////////////////////scan_chain//////////////////////////
   output   reg       DI_SC_UPDATE, // Scan chain update
   output   wire      DI_SC_IN, // Scan chain input
   output   wire      DI_SC_CLK, // Scan chain clock
   output   wire      DI_SC_RSTN, // Scan chain reset
//////////////////////////////////////////////////////////

///////////////////////Readout////////////////////////////
   output   wire  [4:0] DI_sel_row, // Readout row select
   output   wire      DI_rstn_ro, // Readout block reset
   output   wire      DI_clk_ro, // Column transition clock
   output   wire      DI_en_read, 
   //output   wire      DI_en_ro,    // Enable readout signal to sensor
///////////////////////////////////////////////////////////

/////////////////////////sensor chip input///////////////////////
   input   wire      DO_VANODE_mon,
   input   wire      DO_fb_clk_mon,
   input   wire      DO_SC_OUT,
   input   wire      DO_en_read, // Readout enable input from sensor chip
   input   wire   [23:0] DO_data, // TDC data input
   input   wire   [3:0]  DO_mon_data // Monitor data input
   
   //input   wire   [7:0]  DO_DOUT
);

//////////////////////////////////////////////////////////
//         state            //
//////////////////////////////////////////////////////////

localparam   S_IDLE          = 3'b000,   // 0 : scanchain operate / pixel driver IDLE
            S_PLL           = 3'b001,   // 1 : PLL initialization and locking
            S_RESET         = 3'b010,   // 2 : TDC,Readout,Pixel-driver reset before operation
            S_PIXEL_SET     = 3'b011,   // 3 : pixel driver operation
            S_INTENSITY     = 3'b100,   // 4 : intensity detection mode
            S_HIST          = 3'b101,   // 5 : histogram
            S_READOUT       = 3'b110;   // 6 : TDC data readout to Lab-view
   
//////////////////////////////////////////////////////////
//    wire    clk_fpga_125M;
    wire    locked;
    wire    clk_fpga; 
    wire    clk_62p5M;
    wire    clk_100M;
    wire    clk_25M;
    wire    clk_12p5M;
    wire    clk_6p25M;  // 6.25MHz clock from clk_wiz_0
    wire    clk_31p25M;  // 31.25MHz clock from clk_wiz_0
    
   reg   [2:0]   state;
   reg   [95:0]   SIG_CHAIN;   // Scan chain 96-bit with initial value
   
	wire		data_start; // for labview start signal (31.25MHz domain from EDL90B_readout)
	reg		data_valid; // Data valid signal in 31.25MHz domain (S_READOUT state indicator)
	reg		r_readout_ready; // Readout ready signal (similar to EDL90A_TOP.v r_readout_ready)
	reg		DI_en_read_d; // Delayed version of DI_en_read for r_readout_ready timing
	reg		[1:0] en_read_delay_cnt; // Counter for DI_en_read delay
	reg		[23:0]	DO_data_sync1; // First stage synchronizer for DO_data
	reg		[23:0]	DO_data_sync; // Second stage synchronizer for DO_data (for LabVIEW)
	reg		clk_labview;
	
   wire      SC_END;
   
   reg   [8:0]   r_row_num;      // the order of enable row number 
   reg      mem_initial;      // 0 : first measurement 
   
   reg   [8:0]   state1_cnt;

// connection
   wire      r_en_accum_read;   // only accumulation (intensity data) readout
   wire      r_hist_done;      // histogram finish signal
   wire      r_accum_done;      // accumulation finish signal  
   wire      r_pixel_done;      // pixel driver done signal
   
   wire   [8:0]   r_hist_mem_num;    // target number of TDC histogram operation
   wire   [12:0]   r_accum_num;      // target number of clock for accmumlating
   wire      r_ro_done;      // readout finish signal

   wire      DI_SC_END;      // scan chain update signal
   //wire   [4:0]   r_ro_col_finish_cnt;   // the number of readout finish counting for all columns
   wire      LSC;
   wire      HSC;

	wire		 r_row_sync;

   wire  [15:0]  in_VON;       // VON input (combinational)
   
// scan chain 96bit (valid 86bit)
   reg   [3:0]   von_cnt;      // Counter for VON control (0-15)
   reg      vdd_vco_mon_en;    // VCO monitoring enable
   reg      pll_ext_Vctrl_en;  // External VCO control enable
   reg   [3:0]   pll_res_sel;       // PLL resistor selection
   reg   [1:0]   pll_cp_ctrl;       // PLL charge pump control
   reg   [3:0]   pll_div_sel;       // PLL divider selection
   reg   [3:0]   SEL_IBIAS_PU_5U;   // 5uA bias current selection
   reg   [3:0]   SEL_IBIAS_PU_0P5U; // 0.5uA bias current selection
   reg      EN_IBIAS_PU_5U;    // 5uA bias current enable
   reg      EN_IBIAS_PU_0P5U;  // 0.5uA bias current enable
   reg      ENB_IBIAS2;        // Bias current 2 enable bar
   reg      EN_IBIAS2;         // Bias current 2 enable
   reg   [3:0]   SEL_IBIAS_PQ;      // PQ bias current selection
   reg   [3:0]   SELB_IBIAS_PQ;     // PQ bias current selection bar
   reg      EN_IBIAS_PQ;       // PQ bias current enable
   reg      EN_IBIAS;          // Bias current enable
   reg      ENB_IBIAS_PQ;      // PQ bias current enable bar
   reg      ENB_IBIAS;         // Bias current enable bar
   reg   [3:0]   i_sel_mon;         // Monitor selection
   reg   [4:0]   i_shift_win_ext2;  // External shift window2 input (5bit)
   reg   [4:0]   i_shift_win_ext1;  // External shift window1 input (5bit)
   reg      i_sel_win2;        // Selection: 0 -> internal logic, 1 -> external input
   reg      i_sel_win1;        // Selection: 0 -> internal logic, 1 -> external input
   reg   [1:0]   i_c_weight;        // External c_weight
   reg   [1:0]   i_b_weight;        // External b_weight
   reg   [1:0]   i_a_weight;        // External a_weight
   reg   [4:0]   i_num_bins;        // External NUM_BINS (5-bit, adjustable)
   reg   [6:0]   i_threshold_ext;   // External threshold input
   reg      i_sel_threshold;   // Selection signal: 0 -> use internal, 1 -> use external
   reg      EN_EXT_TRIG;       // External trigger enable
/////////////////////////////////////////////////
   reg      clk_in;
   reg      sc_fpga_clk;
   reg      clk_fpga_125M; 
   reg      clk_fpga_25M;    
   reg      clk_fpga_12p5M;
   reg      clk_fpga_3p125M;
   reg      clk_fpga_1M;
   reg      clk_fpga_100M;    // 100MHz clock for LabVIEW (125MHz / 1.25 - approximate)
   reg [2:0] clk_div_cnt;
   reg [1:0] clk_100M_div_cnt;  // Counter for 100MHz generation
   reg      mclk_ref_sel; // 0: use internal divider, 1: use external OSC (default: 0)

   reg hist_done_latched;
   reg [2:0] last_state;
   reg hist_reset_pulse;

   reg prev_SC_END;

   reg pll_first_cycle;

   wire [7:0] sc_cnt;
   wire o_SC_CLK;

   reg [1:0] sc_update_cnt;

   // Delay logic that can be added when needed (currently commented out)
   //reg [15:0] update_delay_cnt;  //  Uncomment this line
   //reg update_delay_en;           //  Uncomment this line

   //assign   FPGA_EXT_CLK_SYSTEM   = 0;      // 0: Internal clock ver.

/*
	assign	DIO[23:0] = DO_data[23:0];  
	assign	DIO[28] = 1;
	assign	DIO[29] = r_row_sync;
	assign	DIO[30] = clk_labview;
	assign	DIO[31] = 1;                
	assign	DIO[27:24] = 0;              
	assign	PFI[1] = data_start;         // LabVIEW trigger signal
	assign	STROBE_PFI_5 = clk_fpga;     // LabVIEW clock signal (125MHz)
*/

   // DO_data from sensor - same clock domain (31.25MHz), no synchronization needed
   // Use direct connection for correct timing (2-stage sync causes 2-clock delay)
   //assign	DIO[23:0] = DO_data[23:0]; // Direct connection (same 31.25MHz clock domain)
   //assign	DIO[23:0] = DO_data_sync[23:0]; // Synchronized data (2-clock delay - causes timing issues)
   
   // TEST: Explicit bit width to verify LabVIEW connection
   // Problem: Setting DIO[23:0] = 24'h000001 but LabVIEW reads all bits as 1
   // Possible causes:
   // 1. LabVIEW bit mapping is wrong (LSB/MSB swapped?)
   // 2. Timing issue - reading invalid data
   // 3. Hardware pull-up resistors
   // 4. Another signal overriding DIO
   
   // Test results:
   // - 24'h000000: All bits read as 0 ✓ (connection OK)
   // - 24'h000001: All bits read as 1 ✗ (timing issue with single bit)
   // - 24'hAAAAAA: Reads as 0xAAAAAA (11184810) ✓ (bit mapping OK)
   //
   // Conclusion: Connection and bit mapping are correct
   // The issue with 24'h000001 was likely a timing problem
   // Now use synchronized sensor data for reliable operation
   
   // Use direct sensor data connection (matches EDL90A_TOP.v - same clock domain)
   // ISSUE: 2-stage sync causes data gaps in LabVIEW (5 samples then zeros)
   // SOLUTION: Direct connection like EDL90A_TOP.v since sensor uses same clock
   assign	DIO[23:0] = DO_data[23:0]; // Direct connection (matches EDL90A_TOP.v)
   //assign	DIO[23:0] = DO_data_sync[23:0]; // 2-stage sync (causes data gaps)
   
   assign	DIO[27:24] = 4'b0000; // Explicit: All 4 bits = 0
	assign	DIO[28] = 1'b0;
	assign	DIO[29] = 1'b0;
	assign	DIO[30] = 1'b0;
	//assign	DIO[31] = clk_labview;
   assign	DIO[31] = 1'b0;        

   // PFI[1] trigger signal: Use r_readout_ready (similar to EDL90A_TOP.v)
   // EDL90A_TOP.v: PFI[1] = r_readout_ready (set to 1 when entering S_READOUT, 0 when readout done)
   // Original code (commented out):
   //assign	PFI[1] = data_start;         // LabVIEW trigger signal (1-clock pulse - too short, only 5 data points)
   //assign	PFI[1] = data_valid;         // LabVIEW trigger signal (active during entire S_READOUT - allows all 15 data points)
   // Modified: Use r_readout_ready to match EDL90A_TOP.v behavior
   assign	PFI[1] = r_readout_ready;     // LabVIEW trigger signal (matches EDL90A_TOP.v r_readout_ready)
	assign	STROBE_PFI_5 = clk_31p25M; // LabVIEW clock signal (31.25MHz)           
	           
	// Generate data_valid signal and handle DO_data synchronization
	// ISSUE: 2-stage synchronizer causes 2-clock delay, causing data gaps in LabVIEW
	// SOLUTION: Use direct connection like EDL90A_TOP.v for same clock domain
	always @(posedge clk_31p25M or negedge rstn_fpga) begin
		if (!rstn_fpga) begin
			DO_data_sync1 <= 24'd0;
			DO_data_sync <= 24'd0;
			data_valid <= 1'b0;
		end else begin
			// Direct connection (same clock domain as sensor) - matches EDL90A_TOP.v
			DO_data_sync1 <= DO_data;      // Keep for compatibility
			DO_data_sync <= DO_data;       // Direct connection (no 2-clock delay)
			// data_valid: High during entire S_READOUT state
			data_valid <= (state == S_READOUT) ? 1'b1 : 1'b0;
		end
	end
	
	// Assign r_row_sync signal
	assign r_row_sync = (state == S_PLL) ? 1'b1 : 1'b0;
	
	// Assign DI_en_ro signal (enable readout to sensor)
	//assign DI_en_ro = (state == S_READOUT) ? 1'b1 : 1'b0;

   // Assign DI_RSTN signal
   assign DI_RSTN = rstn_fpga;  // Connect to FPGA reset signal

   // ============================================================================
   // Debug: Monitor signals for cnt_mem1 test (Current active assignment)
   // ============================================================================
   //assign   FPGA_IO0   = DI_EXT_TRIG;        // External trigger signal
   //assign   FPGA_IO1   = DI_en_hist;         // Histogram enable
   //assign   FPGA_IO2   = DI_en_tg_cnt;       // TG counter enable
   //assign   FPGA_IO3   = DI_en_tg_cpr;       // Comparator enable
   //assign   FPGA_IO4   = DI_en_read;         // Read enable
   //assign   FPGA_IO5   = (state == S_READOUT) ? 1'b1 : 1'b0;  // S_READOUT state
   
   // ============================================================================
   // Additional debug signals (can be reassigned by uncommenting)
   // ============================================================================
   //assign   FPGA_IO0   = (state == S_HIST) ? 1'b1 : 1'b0;  // S_HIST state
   //assign   FPGA_IO1   = data_start;        // LabVIEW trigger signal
   //assign   FPGA_IO2   = r_hist_done;       // Histogram done signal
   //assign   FPGA_IO3   = r_ro_done;         // Readout done signal
   //assign   FPGA_IO4   = |DO_data[23:12];   // cnt_mem1 activity (any bit high)
   //assign   FPGA_IO5   = |DO_data[11:0];    // cnt_mem2 activity (any bit high)
   
   // ============================================================================
   // Scan chain debug signals (for scan chain debugging)
   // ============================================================================
   //assign   FPGA_IO0   = DO_SC_OUT;         // Scan chain output from sensor
   //assign   FPGA_IO1   = DI_SC_CLK;         // Scan chain clock
   //assign   FPGA_IO2   = DI_SC_UPDATE;      // Scan chain update signal
   //assign   FPGA_IO3   = DI_SC_END;         // Scan chain end signal
   //assign   FPGA_IO4   = DI_SC_IN;          // Scan chain input to sensor
   //assign   FPGA_IO5   = DI_SC_RSTN;        // Scan chain reset signal
   
   // ============================================================================
   // Sensor → FPGA signals (DO signals) - Monitor sensor outputs
   // ============================================================================
   // Basic DO signals
   //assign   FPGA_IO0   = DO_VANODE_mon;     // V anode monitor from sensor
   //assign   FPGA_IO1   = DO_fb_clk_mon;     // Feedback clock monitor from sensor
   //assign   FPGA_IO2   = DO_SC_OUT;         // Scan chain output from sensor
   // Note: DO_mon_data[3:0] is available on TP (test pin) on board, no need to assign to FPGA_IO
   // When i_sel_mon = 4'b0111: DO_mon_data = bgn[7:4]
   // When i_sel_mon = 4'b1000: DO_mon_data = bgn[3:0]
   
   // DO_data[23:0] activity monitoring
   //assign   FPGA_IO0   = |DO_data[23:12];   // cnt_mem1 activity (bits 23:12, any bit high)
   //assign   FPGA_IO1   = |DO_data[11:0];    // cnt_mem2 activity (bits 11:0, any bit high)
   //assign   FPGA_IO2   = |DO_data[23:16];   // DO_data upper byte activity
   //assign   FPGA_IO3   = |DO_data[15:8];    // DO_data middle byte activity
   //assign   FPGA_IO4   = |DO_data[7:0];     // DO_data lower byte activity
   //assign   FPGA_IO5   = |DO_data[23:0];    // Any DO_data activity (all bits OR)
   
   // DO_data monitoring (FPGA_IO0~5) - PFI[1] 트리거 타이밍 확인용 TP 할당
   // PFI[1] 트리거 타이밍 디버깅을 위한 신호 할당
   assign   FPGA_IO0   = PFI[1];            // TP0: LabVIEW trigger signal (PFI[1] = r_readout_ready)
   assign   FPGA_IO1   = clk_31p25M;       // 
   assign   FPGA_IO2   = DO_en_read;       // TP2: 센서 → FPGA read enable (센서의 o_en_read)
   assign   FPGA_IO3   = STROBE_PFI_5;     // TP3: LabVIEW clock (STROBE, 31.25MHz)
   assign   FPGA_IO4   = (state == S_READOUT);  // TP4: S_READOUT 상태
   assign   FPGA_IO5   = |DO_data[23:0];   // TP5: DO_data activity (데이터 출력 여부)
   
   // 기존 할당 (주석 처리):
   /*
   assign   FPGA_IO0   = PFI[1];            // LabVIEW trigger signal (PFI[1], active during S_READOUT)
   assign   FPGA_IO1   = DO_en_read;
   assign   FPGA_IO2   = STROBE_PFI_5;           
   assign   FPGA_IO3   = clk_31p25M;             // DIO[0] = cnt_mem2 LSB (to LabVIEW, 31.25MHz clock)
   assign   FPGA_IO4   = |DO_data[23:12];        // DIO[23:12] activity (any bit high)
   assign   FPGA_IO5   = |DO_data[11:0];         // DIO[11:0] activity (any bit high)
   */
   
   // Alternative: Activity indicators (can be uncommented if needed)
   //assign   FPGA_IO0   = DO_data[23];       // DO_data[23] = cnt_mem1 MSB (from sensor)
   //assign   FPGA_IO1   = DO_data[12];       // DO_data[12] = cnt_mem1 LSB (from sensor)
   //assign   FPGA_IO2   = DO_data[11];       // DO_data[11] = cnt_mem2 MSB (from sensor)
   //assign   FPGA_IO3   = DO_data[0];        // DO_data[0] = cnt_mem2 LSB (from sensor)
   //assign   FPGA_IO4   = |DO_data[23:12];     // DO_data[23:12] activity (any bit high)
   //assign   FPGA_IO5   = |DO_data[11:0];      // DO_data[11:0] activity (any bit high)
   
   // Alternative options (commented):
   //assign   FPGA_IO4   = DO_data[23] ^ DO_data[12];  // cnt_mem1 MSB vs cnt_mem2 MSB difference
   //assign   FPGA_IO4   = DO_data[23] ^ DO_data[22];  // cnt_mem1 upper 2 bits (limited meaning)
   //assign   FPGA_IO5   = |DO_data[23:0];    // DO_data activity (all bits OR)
   // Note: DO_mon_data is available on TP pin, not needed for FPGA_IO assignment
   
   // ============================================================================
   // For bgn test monitoring (DI_EXT_TRIG forced test)
   // ============================================================================
   // Recommended assignment for bgn test:
   //assign   FPGA_IO0   = DI_EXT_TRIG;        // External trigger signal (forced)
   //assign   FPGA_IO1   = DI_en_accum;        // Accumulation enable (MUST be 1 for bgn to increase)
   //assign   FPGA_IO2   = DI_rstn_accum;      // Accumulation reset (MUST be 1 to enable)
   //assign   FPGA_IO3   = (state == S_INTENSITY) ? 1'b1 : 1'b0;  // S_INTENSITY state
   //assign   FPGA_IO4   = DO_VANODE_mon;       // V anode monitor (optional)
   //assign   FPGA_IO5   = DO_fb_clk_mon;       // Feedback clock monitor (optional)
   // Note: DO_mon_data[3:0] (bgn value) is available on TP pin - check directly on board
   
   // ============================================================================
   // Other debug signal options (for future use)
   // ============================================================================
   //assign   FPGA_IO0   = DI_en_hist;        // Histogram enable
   //assign   FPGA_IO0   = (state == S_READOUT) ? 1'b1 : 1'b0;  // S_READOUT state
   //assign   FPGA_IO1   = DI_en_tg_cnt;      // TG counter enable
   //assign   FPGA_IO4   = DI_en_read;        // Read enable
   //assign   FPGA_IO0   = (state == S_INTENSITY) ? 1'b1 : 1'b0;  // S_INTENSITY state (where bgn increases)
   


/*
   assign   TP2   = DO_TRIG_BUS;
   assign   TP3   = DO_VANODE;
   assign   TP4   = DO_PLL_CLK_MON;
   assign   TP5   = FPGA_PLL_CLK_100M;
   assign   TP6   = DI_SC_IN;
   assign   TP7   = DI_SC_CLK;
   assign   TP22   = DI_COL_CLK_readout;
   assign   TP20 = DI_en_fine;
	assign	TP21	= r_fine_done;
*/
   assign in_VON = (16'h0001 << von_cnt);

	assign   r_hist_mem_num      = 100;      // target fine measurement #
   assign   r_accum_num         = 10;      // target accumulate clock #

clk_wiz_0   pll_fpga(
                .resetn (rstn_fpga),
                .clk_fpga_25M(CLK_25MHZ_Y0), //25Mhz input
                .clk_125M(clk_fpga), //125Mhz output
                .clk_100M(clk_100M), //100Mhz output
                .clk_25M(clk_25M), //25Mhz output
                .clk_62p5M(clk_62p5M), //62.5Mhz output
                .clk_12p5M(clk_12p5M), //12.5Mhz output
                .clk_6p25M(clk_6p25M), //6.25Mhz output
                .clk_31p25M(clk_31p25M) //31.25Mhz output
                //.locked(locked)
                 );
//assign clk_fpga= 1'b1;

EDL90B_scanchain   sc(
            .i_clk(clk_31p25M),
            .i_rstn(rstn_fpga),
            .state(state),
            .i_SC_OUT(DO_SC_OUT),
            .i_SIG_CHAIN(SIG_CHAIN),
            .o_SC_RSTN(DI_SC_RSTN),
            .o_SC_CLK(DI_SC_CLK),
            .o_SC_IN(DI_SC_IN),
            .o_SC_END(DI_SC_END),
            .o_sc_cnt(sc_cnt),
            .o_sc_clk_out(o_SC_CLK)
         );

EDL90B_pll pll(
            .i_clk(clk_31p25M),        
            .i_rstn(rstn_fpga),
            .state(state),
            .i_fb_clk_mon(DO_fb_clk_mon),
            .CLK_25MHZ_Y0(CLK_25MHZ_Y0),
            .clk_6p25M(clk_6p25M),     // 6.25MHz clock from clk_wiz_0
            .o_mclk_ref(DI_mclk_ref),  // sensor chip PLL reference clock (6.25MHz)
            .o_pll_en(DI_pll_en),
            .o_clkgen_rstb(DI_clkgen_rstb)
         );     

EDL90B_Pixel_driver  pd(
            .i_clk(clk_31p25M),
            .i_rstn(rstn_fpga),
            .state(state),
            .i_VANODE_mon(DO_VANODE_mon),
            .o_RSEL(DI_RSEL),
            .r_pixel_done(r_pixel_done)
         );

EDL90B_TDC   TDC(
            .i_clk(clk_31p25M),      // 31.25MHz clock
            .i_rstn(rstn_fpga),
            .state(state),
            .hist_reset_pulse(hist_reset_pulse),
         
            .r_hist_mem_num(r_hist_mem_num),
            .r_accum_num(r_accum_num),      
            .r_ro_done(r_ro_done),          // Connect r_ro_done from readout module to TDC module

            .o_en_hist(DI_en_hist),
            .o_rstn_tdcfe(DI_rstn_tdcfe),
            .o_en_tg_cnt(DI_en_tg_cnt),
            .o_en_tg_cpr(DI_en_tg_cpr),
            .o_en_accum(DI_en_accum),
            .o_EXT_TRIG(DI_EXT_TRIG),
            .o_rstn_tdc(DI_rstn_tdc),
            .o_rstn_trig(DI_rstn_trig),
            .o_rstn_accum(DI_rstn_accum),

            .LSC(LSC),
            .HSC(HSC),
            .TX_TRIG(FPGA_TX_TRIG),

            .r_hist_done(r_hist_done),
            .r_accum_done( r_accum_done)
         );
         
EDL90B_readout readout (
    .state(state),
    .i_clk(clk_31p25M),
    .i_rstn(rstn_fpga),
    .i_data(DO_data),
    .i_mon_data(DO_mon_data),
    .o_sel_row(DI_sel_row),
    .o_rstn_ro(DI_rstn_ro),
    .o_clk_ro(DI_clk_ro),
    .o_EN_TRIG_ODD(DI_EN_TRIG_ODD),
    .r_ro_done(r_ro_done),
    .data_start(data_start),
    .o_en_read(DI_en_read)
);
            
fpga_tx_control   tx(
            .clk(clk_31p25M),        // 31.25MHz clock
            .rstn(rstn_fpga),

            .tx_pos(r_row_num),
				//.tx_pos(9'd0),
            .LSC(LSC),
            .HSC(HSC),
         
            .TX_CH_DEMUX_EN(TX_CH_DEMUX_EN),
            .TX_CH_DEMUX_SEL(TX_CH_DEMUX_SEL)
      );


   always @(posedge clk_31p25M or negedge rstn_fpga) begin
      if (!rstn_fpga) begin
///////////////////////////Scan_Chain_96bit(valid 88bit)////////////////////////
      vdd_vco_mon_en   <= 1'b1;
      pll_ext_Vctrl_en   <= 1'b0;
      pll_res_sel      <= 4'b0111;
      pll_cp_ctrl      <= 2'b01;
      pll_div_sel      <= 4'b0100;
      SEL_IBIAS_PU_5U   <= 4'b1000;
      SEL_IBIAS_PU_0P5U   <= 4'b1000;
      EN_IBIAS_PU_5U   <= 1'b1;
      EN_IBIAS_PU_0P5U   <= 1'b1;
      ENB_IBIAS2      <= 1'b0;
      EN_IBIAS2      <= 1'b1;
      SEL_IBIAS_PQ      <= 4'b1000;
      SELB_IBIAS_PQ      <= 4'b0111;
      EN_IBIAS_PQ      <= 1'b1;
      EN_IBIAS      <= 1'b1;
      ENB_IBIAS_PQ      <= 1'b0;
      ENB_IBIAS      <= 1'b0;
      i_sel_mon      <= 4'b0111;    // i_sel_mon[3] = 1, i_sel_mon[2] = 0, i_sel_mon[1] = 1, i_sel_mon[0] = 0
      i_shift_win_ext2   <= 5'd0;   // External shift window2 input (5bit)
      i_shift_win_ext1   <= 5'd0;   // External shift window1 input (5bit)
      i_sel_win2      <= 1'b0;      // Selection: 0 -> internal logic, 1 -> external input
      i_sel_win1      <= 1'b0;      // Selection: 0 -> internal logic, 1 -> external input
      i_c_weight      <= 2'd1;      // External c_weight
      i_b_weight      <= 2'd1;      // External b_weight
      i_a_weight      <= 2'd1;      // External a_weight
      i_num_bins      <= 5'd16;      // External NUM_BINS (5-bit, adjustable) - Changed to 16
      i_threshold_ext   <= 7'd1;    // External threshold input
      i_sel_threshold   <= 1'b1;    // Selection signal: 0 -> use internal, 1 -> use external
      EN_EXT_TRIG      <= 1'b1;
////////////////////////////////////////////////////////////////////////////////
         von_cnt <= 4'd0;
         mclk_ref_sel <= 1'b0;

         //SIG_CHAIN <= {8'h80,88'h0};
         //SIG_CHAIN <= 96'h800000000000000000000001;
         //SIG_CHAIN <= 96'hFFFFFFFFFFFFFFFFFFFFFFFF;

          SIG_CHAIN <= {8'h80,i_shift_win_ext2[4],i_shift_win_ext1[4],in_VON,vdd_vco_mon_en,pll_ext_Vctrl_en,
             pll_res_sel[3:0],pll_cp_ctrl[1:0],pll_div_sel[3:0],
             SEL_IBIAS_PU_5U[3:0],SEL_IBIAS_PU_0P5U[3:0],EN_IBIAS_PU_5U,EN_IBIAS_PU_0P5U,ENB_IBIAS2,EN_IBIAS2,
             SEL_IBIAS_PQ[3:0],SELB_IBIAS_PQ[3:0],EN_IBIAS_PQ,EN_IBIAS,ENB_IBIAS_PQ,ENB_IBIAS,
             i_sel_mon[3:0],i_shift_win_ext2[3:0],i_shift_win_ext1[3:0],
             i_sel_win2,i_sel_win1,i_c_weight[1:0],i_b_weight[1:0],i_a_weight[1:0],i_num_bins[4:0],
             i_threshold_ext[6:0],i_sel_threshold,EN_EXT_TRIG};
   
         mem_initial   <= 0;
         state1_cnt   <= 0;

         r_row_num   <= 0;
         state      <= S_IDLE;
         hist_done_latched <= 0;
         last_state <= S_IDLE;
         hist_reset_pulse <= 0;
         r_readout_ready <= 1'b0;  // Reset readout ready signal
         DI_en_read_d <= 1'b0;  // Reset DI_en_read delayed version
         en_read_delay_cnt <= 2'd0;  // Reset delay counter

////////////////////////////////////////////////////////////////////////////////
      
         prev_SC_END <= 0;
         DI_SC_UPDATE <= 0;
         pll_first_cycle <= 1'b1;
         sc_update_cnt <= 2'd0;
      end
      else begin
         // Original SIG_CHAIN update logic commented out for testing
         // Update von_cnt and SIG_CHAIN only after scan chain shifting is complete (DI_SC_UPDATE=1)
          
          if (DI_SC_UPDATE) begin
             if (sc_update_cnt < 2) begin
                SIG_CHAIN <= {8'h80,i_shift_win_ext2[4],i_shift_win_ext1[4],16'h0001,vdd_vco_mon_en,pll_ext_Vctrl_en,
                   pll_res_sel[3:0],pll_cp_ctrl[1:0],pll_div_sel[3:0],SEL_IBIAS_PU_5U[3:0],SEL_IBIAS_PU_0P5U[3:0],EN_IBIAS_PU_5U,EN_IBIAS_PU_0P5U,
                   ENB_IBIAS2,EN_IBIAS2,SEL_IBIAS_PQ[3:0],SELB_IBIAS_PQ[3:0],EN_IBIAS_PQ,EN_IBIAS,ENB_IBIAS_PQ,ENB_IBIAS,
                   i_sel_mon[3:0],i_shift_win_ext2[3:0],i_shift_win_ext1[3:0],
                   i_sel_win2,i_sel_win1,i_c_weight[1:0],i_b_weight[1:0],i_a_weight[1:0],i_num_bins[4:0],
                   i_threshold_ext[6:0],i_sel_threshold,EN_EXT_TRIG};
                sc_update_cnt <= sc_update_cnt + 1;
             end 
             else begin
                von_cnt <= (von_cnt == 4'd15) ? 4'd0 : von_cnt + 1;
                SIG_CHAIN   <= {8'h80,i_shift_win_ext2[4],i_shift_win_ext1[4],(16'h0001 << ((von_cnt == 4'd15) ? 4'd0 : von_cnt + 1)),
                   vdd_vco_mon_en,pll_ext_Vctrl_en,pll_res_sel[3:0],pll_cp_ctrl[1:0],pll_div_sel[3:0],
                   SEL_IBIAS_PU_5U[3:0],SEL_IBIAS_PU_0P5U[3:0],EN_IBIAS_PU_5U,EN_IBIAS_PU_0P5U,ENB_IBIAS2,EN_IBIAS2,
                   SEL_IBIAS_PQ[3:0],SELB_IBIAS_PQ[3:0],EN_IBIAS_PQ,EN_IBIAS,ENB_IBIAS_PQ,ENB_IBIAS,
                   i_sel_mon[3:0],i_shift_win_ext2[3:0],i_shift_win_ext1[3:0],
                   i_sel_win2,i_sel_win1,i_c_weight[1:0],i_b_weight[1:0],i_a_weight[1:0],i_num_bins[4:0],
                   i_threshold_ext[6:0],i_sel_threshold,EN_EXT_TRIG};
             end
          end else begin
             // Keep SIG_CHAIN updated even when DI_SC_UPDATE is 0 to prevent X state
             SIG_CHAIN <= {8'h80,i_shift_win_ext2[4],i_shift_win_ext1[4],in_VON,vdd_vco_mon_en,pll_ext_Vctrl_en,pll_res_sel[3:0],
               pll_cp_ctrl[1:0],pll_div_sel[3:0],
                SEL_IBIAS_PU_5U[3:0],SEL_IBIAS_PU_0P5U[3:0],EN_IBIAS_PU_5U,EN_IBIAS_PU_0P5U,ENB_IBIAS2,EN_IBIAS2,
                SEL_IBIAS_PQ[3:0],SELB_IBIAS_PQ[3:0],EN_IBIAS_PQ,EN_IBIAS,ENB_IBIAS_PQ,ENB_IBIAS,
                i_sel_mon[3:0],i_shift_win_ext2[3:0],i_shift_win_ext1[3:0],
                i_sel_win2,i_sel_win1,i_c_weight[1:0],i_b_weight[1:0],i_a_weight[1:0],i_num_bins[4:0],
                i_threshold_ext[6:0],i_sel_threshold,EN_EXT_TRIG};
          end
         
         // Test SIG_CHAIN: Keep all 96 bits as 1 for DO_SC_OUT testing
         //SIG_CHAIN <= 96'hFFFFFFFFFFFFFFFFFFFFFFFF;
         //SIG_CHAIN <= {8'h80,88'h0};
         //SIG_CHAIN <= 96'h800000000000000000000001;

         // State transition and other logic (using case statement as before)
          case (state)
            S_IDLE : begin
               if (!pll_first_cycle && !DI_SC_END && prev_SC_END) begin  // Falling edge of DI_SC_END
                  state <= S_PIXEL_SET;
               end else if (pll_first_cycle && !DI_SC_END && prev_SC_END) begin  // Falling edge of DI_SC_END
                  state <= S_PLL;
                  pll_first_cycle <= 1'b0;
               end else begin
                  state <= S_IDLE;
               end
            end
            S_PLL : begin
               if (pll.r_pll_init_cnt == 8'd200) begin
                  state <= S_PIXEL_SET;
                  pll_first_cycle <= 1'b0;
               end else begin
                  state <= S_PLL;
               end
            end
            S_RESET : begin
               if (!mem_initial) begin
                  if (state1_cnt == 9'd400) begin  // initial set-up: delay for PLL locking
                     state1_cnt   <= 0;
                     state      <= S_PIXEL_SET; // Move to PIXEL_SET after RESET
                  end else begin
                     state1_cnt <= state1_cnt + 1;
                     state <= state;
                  end
               end else begin
                  mem_initial   <= 1;              // reset per 1 frame measurement
                  if (state1_cnt   == 9'd5) begin  
                     state1_cnt   <= 0;
                     state      <= S_PIXEL_SET; // Move to PIXEL_SET after RESET
                  end else begin
                     state1_cnt <= state1_cnt + 1;
                     state <= state;
                  end
               end
            end
            S_PIXEL_SET : begin
               if (r_pixel_done)
                  state <= S_INTENSITY;
               else
                  state <= state;
            end
            S_INTENSITY : begin
               if (r_accum_done) begin
                  state <= S_HIST;
               end else begin
                  state <= S_INTENSITY;
               end
            end
            S_HIST : begin
               if (r_hist_done && !hist_done_latched) begin
                  state <= S_READOUT;
                  // ORIGINAL CODE (기존 코드 - 주석 처리):
                  /*
                  // MODIFIED CODE (수정된 코드 - 실제 데이터 출력 시작 시점에 맞춤):
                  // r_readout_ready는 실제 데이터가 나오기 시작할 때 활성화 (지연)
                  // o_en_read가 활성화되고 센서가 데이터를 출력하기 시작할 때까지 대기
                  r_readout_ready <= 1'b0;  // 초기에는 0, 실제 데이터 출력 시작 시 1로 변경
                  */
                  
                  // MODIFIED CODE (수정된 코드 - EDL90A 방식으로 복원):
                  // EDL90A_TOP.v: r_readout_ready <= 1 when entering S_READOUT
                  // S_READOUT 진입 시 즉시 활성화하여 LabVIEW가 첫 번째 데이터부터 받을 수 있도록
                  // 주의: S_READOUT 상태에서도 r_readout_ready를 설정하지만, 여기서도 설정하여 일관성 유지
                  // 실제로는 S_READOUT 상태에서 last_state != S_READOUT 조건으로 활성화됨
                  // 하지만 여기서도 설정하여 명시적으로 활성화
                  r_readout_ready <= 1'b1;
               end else begin
                  state <= S_HIST;
               end
            end
            S_READOUT : begin
               // ORIGINAL CODE (기존 코드 - 주석 처리):
               /*
               // MODIFIED CODE (수정된 코드 - 실제 데이터 출력 시작 시점에 r_readout_ready 활성화):
               // 문제: 첫 번째 cycle과 두 번째 cycle 모두에서 초기 데이터 누락
               // 원인: r_readout_ready가 S_READOUT 진입 시 즉시 활성화되지만, 실제 데이터는 o_en_read 활성화 후 출력됨
               // 해결: o_en_read가 활성화되고 첫 번째 데이터가 안정화될 때까지 대기 후 r_readout_ready 활성화
               // EDL90A 방식: r_en_read가 r_cnt_ro = 7에서 시작하므로, 약간의 지연 후 r_readout_ready 활성화
               
               // DI_en_read 지연 카운터 및 r_readout_ready 활성화
               DI_en_read_d <= DI_en_read;
               
               if (last_state != S_READOUT) begin
                  // S_READOUT 진입 시 초기화
                  r_readout_ready <= 1'b0;
                  en_read_delay_cnt <= 2'd0;
               end else if (!r_readout_ready && DI_en_read) begin
                  // DI_en_read가 활성화되면 카운터 시작
                  if (en_read_delay_cnt < 2'd2) begin
                     // 2 clock cycles 지연 (EDL90A의 r_cnt_ro = 7 시작과 유사한 효과)
                     en_read_delay_cnt <= en_read_delay_cnt + 1;
                  end else begin
                     // 지연 후 r_readout_ready 활성화 (첫 번째 데이터가 안정화된 후)
                     r_readout_ready <= 1'b1;
                  end
               end else if (!DI_en_read) begin
                  // DI_en_read가 비활성화되면 카운터 리셋
                  en_read_delay_cnt <= 2'd0;
               end
               */
               
               // MODIFIED CODE (수정된 코드 - EDL90A 방식으로 복원):
               // EDL90A_TOP.v: r_readout_ready <= 1 when entering S_READOUT (S_FREQ_CHANGE -> S_READOUT)
               // 핵심: S_READOUT 진입 시 즉시 r_readout_ready 활성화하여 LabVIEW가 첫 번째 데이터부터 받을 수 있도록
               // 문제: 지연된 활성화로 인해 첫 번째 cycle의 초기 데이터 누락 (12799 num부터 시작)
               // 해결: EDL90A처럼 S_READOUT 진입 시 즉시 활성화
               if (last_state != S_READOUT) begin
                  // S_READOUT 진입 시 즉시 활성화 (EDL90A 방식)
                  r_readout_ready <= 1'b1;
               end
               
               if (r_ro_done) begin
                  // EDL90A_TOP.v: r_readout_ready <= 0 when readout done
                  r_readout_ready <= 1'b0;
                  if (readout.o_EN_TRIG_ODD == 0) begin
                     state <= S_INTENSITY;
                  end else begin
                     state <= S_IDLE; // Restart cycle
                  end
               end else begin
                  state <= state;
               end
            end
            default: begin
               state <= S_IDLE;
            end
         endcase

         prev_SC_END <= DI_SC_END;
         
         // DI_SC_UPDATE: Set to 1 after DI_SC_END completes (falls back to 0)
         if (DI_SC_END && !prev_SC_END) begin // Rising edge of DI_SC_END
            DI_SC_UPDATE <= 0;  // Keep 0 during DI_SC_END pulse
         end else if (!DI_SC_END && prev_SC_END) begin // Falling edge of DI_SC_END
            DI_SC_UPDATE <= 1;  // Set to 1 after DI_SC_END completes
         end else if (DI_SC_UPDATE) begin
            // Keep DI_SC_UPDATE high for only 1 clock cycle (pulse)
            DI_SC_UPDATE <= 0;  // Reset immediately after 1 clock cycle
         end

         if (state == S_HIST && last_state != S_HIST)
            hist_done_latched <= 0;
         else if (state == S_HIST)
            hist_done_latched <= r_hist_done;
         else
            hist_done_latched <= 0;
         if (state == S_HIST && last_state != S_HIST)
            hist_reset_pulse <= 1;
         else
            hist_reset_pulse <= 0;
         last_state <= state;
      end
   end

	
//clock//

   // Generate 25MHz clock from 125MHz input (divide by 5)
   // Stable and reliable for LabVIEW HSDIO (25MHz < 100MHz limit)
   // Duty cycle: 40% (High 2 cycles, Low 3 cycles) - stable for HSDIO sampling
   always @(posedge clk_fpga or negedge rstn_fpga) begin
      if (!rstn_fpga) begin
         clk_div_cnt <= 0;
         clk_fpga_25M <= 0;
      end 
      else if (mclk_ref_sel == 1'b0) begin
         if (clk_div_cnt == 4) begin
            clk_div_cnt <= 0;
         end else begin
            clk_div_cnt <= clk_div_cnt + 1;
         end
         // High for 2 cycles (clk_div_cnt = 0,1), Low for 3 cycles (clk_div_cnt = 2,3,4)
         // This gives stable 25MHz clock for LabVIEW
         if (clk_div_cnt < 2)
            clk_fpga_25M <= 1'b1;
         else
            clk_fpga_25M <= 1'b0;
      end
   end



   always @(posedge clk_fpga_25M or negedge rstn_fpga) begin
      if (!rstn_fpga) begin
         clk_fpga_12p5M <= 0;
      end
      else begin
         clk_fpga_12p5M <= ~clk_fpga_12p5M;
      end
   end

   always @(posedge clk_fpga_12p5M or negedge rstn_fpga) begin
      if (!rstn_fpga) begin
         sc_fpga_clk <= 0;
      end
      else begin
         sc_fpga_clk <= ~sc_fpga_clk;
      end
   end
	
   always @(posedge sc_fpga_clk or negedge rstn_fpga) begin
      if (!rstn_fpga) begin
         clk_fpga_3p125M <= 0;
      end
      else begin
         clk_fpga_3p125M <= ~clk_fpga_3p125M;
      end
   end
	
   always @(posedge clk_fpga_3p125M or negedge rstn_fpga) begin
      if (!rstn_fpga) begin
         clk_fpga_1M <= 0;
         clk_labview <= 0;
      end
      else begin
         clk_fpga_1M <= ~clk_fpga_1M;
         clk_labview <= clk_fpga_1M;
      end
   end
	

endmodule
