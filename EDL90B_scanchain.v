module EDL90B_scanchain (

   input i_clk,
   input i_rstn,
   
   input i_SC_OUT,      // Scan chain output from sensor chip
   input [95:0] i_SIG_CHAIN,   // 96-bit scan chain data
   input [2:0] state, // FSM state input
     
   output   reg   o_SC_RSTN,   // Scan chain reset (active high)
   output   reg   o_SC_CLK,    // Scan chain clock
   output   reg   o_SC_IN,     // Scan chain data input to sensor chip
   output   reg   o_SC_END,    // Scan chain shift done (1 after 96 bits)
   output reg [7:0] o_sc_cnt,
   output reg o_sc_clk_out

   );

   reg   [95:0] sig_chain;   // Internal shift register for scan chain
   reg   [7:0]   sc_cnt;     // Scan chain bit counter
   reg          r_sc_out;    // Register to store SC_OUT value
   reg   [2:0] last_state_sc;
   reg          sc_end_delay; // Delay for o_SC_END after o_SC_IN completion
   reg   [3:0] sc_rstn_delay_cnt; // Counter for o_SC_RSTN delay

   //////////////////////////////////////////////////////////
   //                State Definition                      //
   //////////////////////////////////////////////////////////

localparam  S_IDLE          = 3'b000,   // 0 : scanchain operate / pixel driver IDLE
            S_PLL           = 3'b001,   // 1 : PLL initialization and locking
            S_RESET         = 3'b010,   // 2 : TDC,Readout,Pixel-driver reset before operation 
            S_PIXEL_SET     = 3'b011,   // 3 : pixel driver operation
            S_INTENSITY     = 3'b100,   // 4 : intensity detection mode
            S_HIST          = 3'b101,   // 5 : histogram
            S_READOUT       = 3'b110;   // 6 : TDC data readout to Lab-view

   always @(posedge i_clk or negedge i_rstn) begin
      if (!i_rstn) begin
         o_SC_RSTN   <= 0;      // Initial reset (active low)
         o_SC_CLK    <= 0;
         o_SC_IN     <= 0;
         o_SC_END    <= 0;
         sig_chain   <= i_SIG_CHAIN;
         sc_cnt      <= 0;
         last_state_sc <= S_IDLE;
         o_sc_cnt <= 0;
         o_sc_clk_out <= 0;
         sc_end_delay <= 0;     // Initialize delay flag
         sc_rstn_delay_cnt <= 0; // Initialize counter
      end else begin
         // Wait for a few clock cycles after reset release before starting scan chain
         if (last_state_sc == S_IDLE && sc_rstn_delay_cnt < 4'd8) begin
            if (sc_rstn_delay_cnt < 4'd8) begin  // Wait for 8 clock cycles
               o_SC_RSTN <= 0;  // Keep scan chain reset active
               sc_rstn_delay_cnt <= sc_rstn_delay_cnt + 1;
            end else begin
               o_SC_RSTN <= 1;  // Release scan chain reset after delay
            end
         end else begin
            o_SC_RSTN <= 1;     // Keep scan chain reset released permanently
         end
         
         if (state == S_IDLE && o_SC_END == 1) begin
            sig_chain <= i_SIG_CHAIN;
            sc_cnt <= 0;
            o_SC_END <= 0;
            o_SC_CLK <= 0;
            o_SC_IN <= 0;
            sc_end_delay <= 0;  // Reset delay flag
            // sc_rstn_delay_cnt <= 0; // Remove this line - don't reset the counter
         end else begin
            if (state == S_IDLE) begin
               // Only start scan chain clock after o_SC_RSTN is released
               if (o_SC_RSTN == 1 && o_SC_END == 0) begin
                  if (o_SC_CLK == 0) begin
                     o_SC_CLK <= 1;  // Start scan chain clock
                  end else begin
                     o_SC_CLK <= 0;  // Toggle clock
                  end
               end
               if (o_SC_END == 0) begin
                  if (o_SC_CLK == 1) begin
                     // First clock: start outputting data immediately
                     if (sc_cnt == 0) begin
                        o_SC_IN <= sig_chain[95];  // Output first bit immediately
                        sc_cnt <= 1;
                     end else if (sc_cnt < 96) begin
                        o_SC_IN <= sig_chain[95];
                        sc_cnt <= sc_cnt + 1;
                     end else if (sc_cnt == 96) begin
                        o_SC_IN <= sig_chain[95];  // Output last bit
                        o_SC_END <= 1;  // Set o_SC_END immediately at 96th clock
                        sc_cnt <= 0;    // Reset counter
                     end
                  end 
                  else begin
                     if (sc_cnt == 0) begin
                        sig_chain <= i_SIG_CHAIN;  // Load new data
                     end
                     else begin
                        sig_chain <= sig_chain << 1;  // Shift data
                     end
                  end
               end
            end else begin
               o_SC_CLK <= 0;
               o_SC_IN  <= 0;
               o_SC_END <= 0;
               sc_cnt <= 0;
               sc_end_delay <= 0;  // Reset delay flag
            end
         end
         last_state_sc <= state;
         o_sc_cnt <= sc_cnt;
         o_sc_clk_out <= o_SC_CLK;
      end
   end
endmodule