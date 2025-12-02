module EDL90B_Pixel_driver(
    input   wire    i_clk,          // FPGA clock 100MHz
    input   wire    i_rstn,         // FPGA global negative reset
    
    input   wire    [2:0]   state,  // TOP State
    input   wire    i_VANODE_mon,   // Monitor signal from sensor output
    
    output  reg     o_RSEL,         // Pixel row select (1-bit)
    output  reg     r_pixel_done    // Pixel operation done signal
);

//////////////////////////////////////////////////////////
//			state				//
//////////////////////////////////////////////////////////

localparam	S_IDLE          = 3'b000,   // 0 : scanchain operate / pixel driver IDLE
		    S_PLL           = 3'b001,   // 1 : PLL initialization and locking
		    S_RESET         = 3'b010,   // 2 : TDC,Readout,Pixel-driver reset before operation 
		    S_PIXEL_SET     = 3'b011,   // 3 : pixel driver operation
		    S_INTENSITY     = 3'b100,   // 4 : intensity detection mode
		    S_HIST          = 3'b101,   // 5 : histogram
		    S_READOUT       = 3'b110;   // 6 : TDC data readout to Lab-view

//////////////////////////////////////////////////////////

// Internal signals
reg [7:0] pixel_setup_cnt;  // Counter for pixel setup delay

always @(posedge i_clk or negedge i_rstn) begin
    if (!i_rstn) begin
        o_RSEL <= 1'b0;
        r_pixel_done <= 1'b0;
        pixel_setup_cnt <= 8'd0;
    end
    else begin
        // Pixel control based on state
        case (state)
            S_IDLE: begin
                o_RSEL <= 1'b0;
                r_pixel_done <= 1'b0;
                pixel_setup_cnt <= 8'd0;
            end
            
            S_RESET: begin
                o_RSEL <= 1'b0;
                r_pixel_done <= 1'b0;
                pixel_setup_cnt <= 8'd0;
            end
            
            S_PIXEL_SET: begin
                // Enable all pixels for flash lidar operation
                o_RSEL <= 1'b1;
                if (pixel_setup_cnt < 8'd100) begin  // Wait for 100 clock cycles
                    pixel_setup_cnt <= pixel_setup_cnt + 1;
                    r_pixel_done <= 1'b0;
                end else begin
                    r_pixel_done <= 1'b1;  // Pixel setup complete after delay
                end
            end
            
            default: begin
                o_RSEL <= 1'b1;
                r_pixel_done <= 1'b0;
                pixel_setup_cnt <= 8'd0;
            end
        endcase
    end
end

endmodule