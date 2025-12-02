module EDL90B_readout(
   input    wire [2:0]  state,            // TOP State
   input    wire        i_clk,            // FPGA 125MHz clock
   input    wire        i_rstn,           // FPGA global negative reset
   input    wire [23:0] i_data,           // TDC data input
   input    wire [3:0]  i_mon_data,       // Monitor data input
   output   reg  [4:0]  o_sel_row,        // Row select signal (20 rows)
   output   reg         o_rstn_ro,        // CHIP control signal : readout block negative reset
   output   reg         o_clk_ro,         // Column transition clock signal
   output   reg         o_EN_TRIG_ODD,    // Odd/Even TDC selection (0: even columns, 1: odd columns)
   output   reg         r_ro_done,        // Readout finish signal
   output   reg         data_start,       // For labview start signal
   output   reg         o_en_read        // Read enable to sensor chip
   //output   wire        o_en_ro           // Enable readout signal (not needed - i_en_ro is for monitoring only)
);

// Readout counter
   reg      [6:0] r_ro_col_cnt;          // Column counter (40 columns)
   reg      [4:0] r_row_cnt;             // Counter for 20 rows per column
   reg      [3:0] r_ro_cnt;              // Counter for 15 TDC data per row, 0 is boundary (idle) cycle
   reg            ro_odd_flag;           // 0: even, 1: odd
   reg r_ro_done_d; // Delayed version for pulse generation
   reg [6:0] prev_ro_col_cnt; // Previous value for column edge detection
   reg [2:0] last_state; // For S_READOUT entry edge detection
   //reg r_en_ro; // Enable readout signal register (not needed - i_en_ro is for monitoring only)

// Move state localparam above assign
localparam  S_IDLE          = 3'b000,   // 0 : scanchain operate / pixel driver IDLE
            S_PLL           = 3'b001,   // 1 : PLL initialization and locking
            S_RESET         = 3'b010,   // 2 : TDC,Readout,Pixel-driver reset before operation 
            S_PIXEL_SET     = 3'b011,   // 3 : pixel driver operation
            S_INTENSITY     = 3'b100,   // 4 : intensity detection mode
            S_HIST          = 3'b101,   // 5 : histogram
            S_READOUT       = 3'b110;   // 6 : TDC data readout to Lab-view

//////////////////////////////////////////////////////////
//         state            //
//////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////
//          readout_main_code         //
//////////////////////////////////////////////////////////

// Assign output signals
//assign o_en_ro = r_en_ro;  // Not needed - i_en_ro is for monitoring only

// Readout 40 columns --> change i_sel_ro signal --> readout 40 columns ... repeat

always @(posedge i_clk or negedge i_rstn) begin
   if (!i_rstn) begin
      r_ro_cnt <= 0;
      r_row_cnt <= 0;
      r_ro_col_cnt <= 0;
      o_sel_row <= 0;
      r_ro_done <= 0;
      o_rstn_ro <= 0;
      o_clk_ro <= 0;
      data_start <= 0;
      o_EN_TRIG_ODD <= 0;
      ro_odd_flag <= 0;
      r_ro_done_d <= 0;
      last_state <= 0;
      prev_ro_col_cnt <= 0;
      o_en_read <= 0;
      //r_en_ro <= 0;  // Not needed
   end 
   else begin
      // data_start: 1-clock pulse at every entry to S_READOUT (state == 6)
      if (state == 3'b110 && last_state != 3'b110) begin
          data_start <= 1;
      end else begin
          data_start <= 0;
      end
      
      if (state != S_READOUT) begin
         r_ro_cnt <= 0;
         r_row_cnt <= 0;
         r_ro_col_cnt <= 0;
         o_sel_row <= 0;
         r_ro_done <= 0;
         o_clk_ro <= 0;
         o_en_read <= 0;
         //r_en_ro <= 0;  // Not needed
      end 
      else begin
         // Enable readout signal (always 1 during S_READOUT)
         //r_en_ro <= 1;  // Not needed - i_en_ro is for monitoring only
         
         // FPGA sends o_en_read signal to sensor chip
         // o_en_read = 1 only when r_ro_cnt is 1~15
         /*
         if (r_ro_cnt >= 1 && r_ro_cnt <= 15) begin
            o_en_read <= 1;
         end else begin
            o_en_read <= 0;
         end
         */
         // r_ro_cnt counter logic
         // IMPORTANT: We need to read 15 data samples (r_cnt_ro = 0~14 from sensor)
         // Sensor behavior (edl90b_top_v03.v):
         // - r_cnt_ro and ro_data update on same posedge i_clk (non-blocking assignment)
         // - When i_en_read = 1: r_cnt_ro increments, ro_data updates with NEW r_cnt_ro value
         // - When i_en_read = 0: r_cnt_ro resets to 0
         //
         // ACTUAL timing (non-blocking assignment):
         // Clock N:   FPGA r_ro_cnt = 0, o_en_read = 1
         //            Sensor i_en_read = 1, r_cnt_ro = 0 (OLD), ro_data = case(0), r_cnt_ro <= 1 (NEW)
         // Clock N:   FPGA reads DO_data = ro_data (r_cnt_ro=0 data) ✓
         // Clock N+1: FPGA r_ro_cnt = 1, o_en_read = 1
         //            Sensor r_cnt_ro = 1 (from previous), ro_data = case(1), r_cnt_ro <= 2 (NEW)
         // Clock N+1: FPGA reads DO_data = ro_data (r_cnt_ro=1 data) ✓
         // ...
         // Clock N+14: FPGA r_ro_cnt = 14, o_en_read = 1
         //             Sensor r_cnt_ro = 14, ro_data = case(14), r_cnt_ro <= 15 (NEW)
         // Clock N+14: FPGA reads DO_data = ro_data (r_cnt_ro=14 data) ✓
         // Clock N+15: FPGA r_ro_cnt = 15, o_en_read = 0
         //             Sensor i_en_read = 0, r_cnt_ro resets to 0
         // r_ro_cnt counter logic
         // ORIGINAL CODE (기존 코드 - 복원됨):
         if (r_ro_cnt == 0) begin
            // Start new row's TDC readout
            r_ro_cnt <= 1;
         end else if (r_ro_cnt < 15) begin
            // Reading TDC data (r_ro_cnt = 1~14, total 15 cycles for 15 data samples)
            r_ro_cnt <= r_ro_cnt + 1;
         end else if (r_ro_cnt == 15) begin
            // Current row complete, move to next row
            r_ro_cnt <= 0;
         
         // MODIFIED CODE (수정된 코드 - 주석 처리):
         /*
         // MODIFIED CODE (수정된 코드 - EDL90A 방식으로 지연 시작):
         // 문제: r_ro_cnt = 0에서 o_en_read 활성화 시 센서가 안정화되지 않아 첫 번째 데이터 누락
         // 해결: EDL90A처럼 지연 시작 (r_ro_cnt = 0~1은 idle, r_ro_cnt = 2부터 데이터 읽기)
         // EDL90A: r_en_read가 r_cnt_ro = 7에서 시작하므로, 약간의 지연 후 시작
         if (r_ro_cnt == 0) begin
            // Start new row's TDC readout (idle cycle)
            r_ro_cnt <= 1;
         end else if (r_ro_cnt == 1) begin
            // Second idle cycle (센서 안정화 대기)
            r_ro_cnt <= 2;
         end else if (r_ro_cnt < 17) begin
            // Reading TDC data (r_ro_cnt = 2~16, total 15 cycles for 15 data samples)
            r_ro_cnt <= r_ro_cnt + 1;
         end else if (r_ro_cnt == 17) begin
            // Current row complete, move to next row
            r_ro_cnt <= 0;
         */
         
         // MODIFIED CODE (수정된 코드 - 주석 처리):
         /*
         // CRITICAL: Apply EDL90A timing pattern for stable readout
         // EDL90A: r_en_read = 1 from count 7 to 25 (18 cycles)
         // EDL90B: Need sufficient delay and duration for sensor synchronization
         if (r_ro_cnt == 0) begin
            // Start new row's TDC readout
            r_ro_cnt <= 1;
         end else if (r_ro_cnt < 30) begin
            // Extended counter for stable timing (similar to EDL90A's 55 count limit)
            r_ro_cnt <= r_ro_cnt + 1;
         end else if (r_ro_cnt == 30) begin
            // Current row complete, move to next row
            r_ro_cnt <= 0;
         */
            if (r_row_cnt < 19) begin
               r_row_cnt <= r_row_cnt + 1;
               o_sel_row <= r_row_cnt + 1;
            end else begin
               r_row_cnt <= 0;
               o_sel_row <= 0;
               if (r_ro_col_cnt < 39) begin
                  r_ro_col_cnt <= r_ro_col_cnt + 1;
               end else begin
                  r_ro_col_cnt <= 0;
                  r_ro_done <= 1;
               end
            end
         end
         
         // o_clk_ro: 1-clock pulse when r_row_cnt changes from 19 to 0 (end of last row in a column)
         // ORIGINAL CODE (기존 코드 - 복원됨):
         if (r_ro_cnt == 15 && r_row_cnt == 19) begin
            o_clk_ro <= 1;
         end else begin
            o_clk_ro <= 0;
         end
         
         // MODIFIED CODE (수정된 코드 - 주석 처리):
         /*
         // MODIFIED CODE (수정된 코드 - r_ro_cnt 범위 변경에 맞춤):
         if (r_ro_cnt == 17 && r_row_cnt == 19) begin
            o_clk_ro <= 1;
         end else begin
            o_clk_ro <= 0;
         end
         */
         
         // MODIFIED CODE (수정된 코드 - 주석 처리):
         /*
         if (r_ro_cnt == 30 && r_row_cnt == 19) begin
            o_clk_ro <= 1;
         end else begin
            o_clk_ro <= 0;
         end
         */
         
         // Generate 1-clock pulse for o_rstn_ro when readout is done
         r_ro_done_d <= r_ro_done;
         if (r_ro_done && !r_ro_done_d) begin
            o_rstn_ro <= 1; // Pulse high for 1 clock
         end else begin
            o_rstn_ro <= 0;
         end
      end
      
      // FPGA sends o_en_read signal to sensor chip
      // ORIGINAL CODE (기존 코드):
      /*
      if (state == S_READOUT) begin
         // o_en_read = 1 when r_ro_cnt = 0~14 (15 cycles for 15 data samples)
         if (r_ro_cnt >= 0 && r_ro_cnt <= 14) begin
            o_en_read <= 1;
         end else begin
            o_en_read <= 0;
         end
      end else begin
         o_en_read <= 0;
      end
      */
      
      // IMPROVED CODE (개선된 코드 - 센서 타이밍 정확히 맞춤):
      // CRITICAL: 센서는 r_cnt_ro = 0~14에서만 유효한 데이터 출력 (15는 default = 0)
      // 문제: r_ro_cnt = 15에서 o_en_read = 1이면 센서 r_cnt_ro = 15 (default) 데이터를 읽음
      // 해결: r_ro_cnt = 0~14에서만 o_en_read = 1 (15개 데이터 샘플 정확히 읽기)
      if (state == S_READOUT) begin
         // 센서 r_cnt_ro = 0~14에서만 유효한 데이터 출력
         // r_ro_cnt = 0~14에서 o_en_read = 1 (15 cycles for 15 data samples)
         if (r_ro_cnt >= 0 && r_ro_cnt <= 14) begin
            o_en_read <= 1;  // 15 cycles active (0~14) - 센서의 15개 데이터 샘플 정확히 읽기
         end else begin
            o_en_read <= 0;
         end
      end else begin
         o_en_read <= 0;
      end
      
      // MODIFIED CODE (수정된 코드 - 주석 처리):
      /*
      // MODIFIED CODE (수정된 코드 - EDL90A 방식으로 지연 시작):
      // 문제: r_ro_cnt = 0에서 o_en_read 활성화 시 센서가 안정화되지 않아 첫 번째 데이터 누락
      // 해결: EDL90A처럼 지연 시작 (r_ro_cnt = 2~16에서 o_en_read 활성화)
      // EDL90A: r_en_read가 r_cnt_ro = 7에서 시작하므로, 약간의 지연 후 시작
      // 타이밍: r_ro_cnt = 0~1은 idle, r_ro_cnt = 2~16에서 o_en_read 활성화 (15 cycles)
      if (state == S_READOUT) begin
         // 센서 안정화를 위해 r_ro_cnt = 2~16에서 o_en_read 활성화 (15 cycles)
         // r_ro_cnt = 0~1: idle (센서 안정화 대기)
         // r_ro_cnt = 2~16: o_en_read 활성화 (센서 r_cnt_ro = 0~14 데이터 읽기)
         if (r_ro_cnt >= 2 && r_ro_cnt <= 16) begin
            o_en_read <= 1;  // 15 cycles active (2~16) - 센서의 15개 데이터 샘플 정확히 읽기
         end else begin
            o_en_read <= 0;
         end
      end else begin
         o_en_read <= 0;
      end
      */
      
      // MODIFIED CODE (수정된 코드 - 주석 처리):
      /*
      // CRITICAL: Apply EDL90A timing pattern for stable sensor readout
      // EDL90A: r_en_read = 1 from count 7 to 25 (18 cycles)
      // Problem: Sensor r_cnt_ro resets immediately when i_en_read = 0
      // Solution: Delayed start + sufficient duration like EDL90A
      if (state == S_READOUT) begin
         // EDL90A pattern: Start at count 7, end at count 25 (18 cycles active)
         // Apply similar delayed start and extended duration for sensor stability
         if (r_ro_cnt >= 3 && r_ro_cnt <= 20) begin
            o_en_read <= 1;  // 18 cycles active (3~20), similar to EDL90A (7~25)
         end else begin
            o_en_read <= 0;
         end
      end else begin
         o_en_read <= 0;
      end
      */
      prev_ro_col_cnt <= r_ro_col_cnt;
      last_state <= state;
      // Toggle o_EN_TRIG_ODD at the end of each S_READOUT
      if (state == S_READOUT && r_ro_done) begin
         o_EN_TRIG_ODD <= ~o_EN_TRIG_ODD;
      end
      // Reset o_EN_TRIG_ODD at the start of each cycle (S_PIXEL_SET)
      if (state == S_PIXEL_SET) begin
         o_EN_TRIG_ODD <= 0;
      end
   end
end

// o_en_read is already handled as reg in always block

endmodule
         
                  









