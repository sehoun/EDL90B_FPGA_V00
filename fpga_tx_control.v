module fpga_tx_control(
input			clk,
input 			rstn,

input 		[8:0]	tx_pos, // enable row order (0~19)
input 			LSC,
input 			HSC,

output	reg	[12:0]	TX_CH_DEMUX_EN,
output	reg	[2:0] 	TX_CH_DEMUX_SEL
		);

always @ (posedge clk or negedge rstn) begin
	if(!rstn) begin
		TX_CH_DEMUX_EN <= 0; 
		TX_CH_DEMUX_SEL <= 0;
	end
	else begin //total TX channels : 64
		if(LSC == 1) begin
			TX_CH_DEMUX_EN <= 13'b0000100000000;
			if (tx_pos < 5)
				TX_CH_DEMUX_SEL	<= 3;
			else if (tx_pos < 10)
				TX_CH_DEMUX_SEL	<= 2;
			else if (tx_pos < 15) 
				TX_CH_DEMUX_SEL	<= 1;
			else
				TX_CH_DEMUX_SEL	<= 0;
		end
		else if(HSC == 1) begin
			if (tx_pos < 5) begin
				TX_CH_DEMUX_EN <= 13'b0000001000000;
				case(tx_pos)
					0: TX_CH_DEMUX_SEL	<= 6;
					1: TX_CH_DEMUX_SEL	<= 6;
					2: TX_CH_DEMUX_SEL	<= 6;
					3: TX_CH_DEMUX_SEL	<= 1;
					4: TX_CH_DEMUX_SEL	<= 1;
				endcase
			end
			else if (tx_pos < 10) begin
				TX_CH_DEMUX_EN <= 13'b0000000100000;
				case(tx_pos)
					5: TX_CH_DEMUX_SEL	<= 3;
					6: TX_CH_DEMUX_SEL	<= 3;
					7: TX_CH_DEMUX_SEL	<= 0;
					8: TX_CH_DEMUX_SEL	<= 0;
					9: TX_CH_DEMUX_SEL	<= 2;
				endcase
			end
			else if (tx_pos < 15) begin
				TX_CH_DEMUX_EN <= 13'b0000000010000;
				case(tx_pos)
					10: TX_CH_DEMUX_SEL	<= 5;
					11: TX_CH_DEMUX_SEL	<= 5;
					12: TX_CH_DEMUX_SEL	<= 7;
					13: TX_CH_DEMUX_SEL	<= 7;
					14: TX_CH_DEMUX_SEL	<= 4;
				endcase
			end
			else if (tx_pos < 20) begin
				TX_CH_DEMUX_EN <= 13'b0000000001000;
				case(tx_pos)
					15: TX_CH_DEMUX_SEL	<= 6;
					16: TX_CH_DEMUX_SEL	<= 6;
					17: TX_CH_DEMUX_SEL	<= 6;
					18: TX_CH_DEMUX_SEL	<= 6;
					19: TX_CH_DEMUX_SEL	<= 6;
				endcase
			end
			else begin
				TX_CH_DEMUX_EN	<= 0;
				TX_CH_DEMUX_SEL	<= 0;
			end
		end
		else begin
			TX_CH_DEMUX_EN <= 0;
			TX_CH_DEMUX_SEL <= 0;
		end
	end
end

endmodule
