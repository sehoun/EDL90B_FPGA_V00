module EDL90B_pll (
    input   wire    i_clk,          // FPGA clock 125MHz
    input   wire    i_rstn,         // FPGA global negative reset
    input   wire    [2:0]   state,  // TOP State
    input   wire    i_fb_clk_mon,   // Feedback clock monitor from sensor chip
    input   wire    CLK_25MHZ_Y0,   // External 25MHz oscillator input
    input   wire    clk_6p25M,      // 6.25MHz clock from clk_wiz_0
    
    output  wire     o_mclk_ref,     // Clock reference from FPGA to sensor chip PLL (6.25MHz)
    output  reg     o_pll_en,       // PLL enable signal
    output  reg     o_clkgen_rstb   // Clock generator reset signal
);

// Internal registers
reg     [7:0]   r_pll_init_cnt;  // PLL initialization counter

// Use 6.25MHz clock from clk_wiz_0
assign o_mclk_ref = clk_6p25M;

// Use external oscillator directly (commented out)
//assign o_mclk_ref = CLK_25MHZ_Y0;
// Previous: Use 12.5MHz clock from clk_wiz_0
//assign o_mclk_ref = clk_12p5M;

//////////////////////////////////////////////////////////
//			state				//
//////////////////////////////////////////////////////////

localparam  S_IDLE          = 3'b000,   // 0 : scanchain operate / pixel driver IDLE
            S_PLL           = 3'b001,   // 1 : PLL initialization and locking
            S_RESET         = 3'b010,   // 2 : TDC,Readout,Pixel-driver reset before operation 
            S_PIXEL_SET     = 3'b011,   // 3 : pixel driver operation
            S_INTENSITY     = 3'b100,   // 4 : intensity detection mode
            S_HIST          = 3'b101,   // 5 : histogram
            S_READOUT       = 3'b110;   // 6 : TDC data readout to Lab-view
	
//////////////////////////////////////////////////////////

always @(posedge i_clk or negedge i_rstn) begin
    if (!i_rstn) begin
        o_pll_en       <= 1'b0;    // Disable PLL
        o_clkgen_rstb  <= 1'b0;    // Reset clock generator
        r_pll_init_cnt <= 8'd0;
    end
    else begin

        // Clock control based on state
        case (state)
            S_IDLE: begin
                o_pll_en       <= 1'b0;    // PLL disabled
                o_clkgen_rstb  <= 1'b0;    // Clock generator reset
                r_pll_init_cnt <= 8'd0;    // Reset init counter
            end
            
            S_RESET: begin
                o_pll_en       <= 1'b0;    // PLL disabled
                o_clkgen_rstb  <= 1'b0;    // Clock generator reset
                r_pll_init_cnt <= 8'd0;    // Reset init counter
            end
            
            S_PLL: begin
                o_pll_en       <= 1'b1;    // Enable PLL
                o_clkgen_rstb  <= 1'b1;    // Release clock generator reset
                // PLL stabilization wait time (200 clock cycles ?�� 8μs)
                if (r_pll_init_cnt < 8'd200) begin
                    r_pll_init_cnt <= r_pll_init_cnt + 1;  // Increment counter
                    // Stay in S_PLL until counter reaches 200
                end
                // else: do nothing, upper state machine will handle state transition and reset
            end
            
            S_PIXEL_SET, S_HIST, S_INTENSITY, S_READOUT: begin
                o_pll_en       <= 1'b1;    // PLL enabled
                o_clkgen_rstb  <= 1'b1;    // Clock generator active
            end
            
            default: begin
                o_pll_en       <= 1'b1;    // PLL disabled
                o_clkgen_rstb  <= 1'b1;    // Clock generator reset
            end
        endcase
    end
end

endmodule