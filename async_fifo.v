module async_fifo #(
	parameter WIDTH = 32,
  parameter NUM_ENTRIES = 8
	)(
	input  wire             reset,
  // Read.
  input  wire             read_clk,
  input  wire             read_en,
  output reg  [WIDTH-1:0] read_data,
  output wire             empty,
  // Write
  input  wire             write_clk,
  input  wire             write_en,
	input  wire[WIDTH-1:0]  write_data,
  output wire             full
  );
	
	localparam SIZE = $clog2(NUM_ENTRIES);
	
	reg  [WIDTH-1:0] ram [NUM_ENTRIES-1:0];
	reg  [SIZE:0]    wr_ptr, wr_ptr_rd_clk1, wr_ptr_rd_clk2;
	reg  [SIZE:0]    rd_ptr, rd_ptr_wr_clk1, rd_ptr_wr_clk2;
	reg              fifo_empty;
	reg              fifo_full;
	wire             rd_2nd_msb;
	wire             wr_2nd_msb;
	wire             valid_rd;
	wire             valid_wr;
	reg              reset_w1, reset_wsync;
	reg              reset_r1, reset_rsync;
	wire [SIZE:0]    wr_next;
	wire [SIZE:0]    rd_next;
	
	always @ (posedge write_clk or posedge reset) begin 
		if (reset) begin 
			reset_w1    <= 'd1;
			reset_wsync <= 'd1;
		end else begin 
			reset_w1    <= 'd0;
			reset_wsync <= reset_w1;
		end 
	end 
	
	always @ (posedge read_clk or posedge reset) begin 
		if (reset) begin 
			reset_r1    <= 'd1;
			reset_rsync <= 'd1;
		end else begin 
			reset_r1    <= 'd0;
			reset_rsync <= reset_r1;
		end 
	end 
	
	// read pointer synced to write clock 
	always @ (posedge write_clk or posedge reset_wsync) begin 
		if (reset_wsync) begin 
			rd_ptr_wr_clk1 <= 'd0;
			rd_ptr_wr_clk2 <= 'd0;
		end else begin 
			rd_ptr_wr_clk1 <= rd_ptr; 
			rd_ptr_wr_clk2 <= rd_ptr_wr_clk1;
		end 
	end 
	
	// write pointer synced to read clock
	always @ (posedge read_clk or posedge reset_rsync) begin 
		if (reset_rsync) begin 
			wr_ptr_rd_clk1 <= 'd0;
			wr_ptr_rd_clk2 <= 'd0;
		end else begin 
			wr_ptr_rd_clk1 <= wr_ptr; 
			wr_ptr_rd_clk2 <= wr_ptr_rd_clk1;
		end 
	end 
	
	wire [SIZE:0] rd_ptr_eff = valid_rd ? rd_next : rd_ptr;
	
	always @ (posedge read_clk or posedge reset_rsync) begin 
		if (reset_rsync) begin 
			fifo_empty <= 'd1;
		end else begin 
			fifo_empty <= (rd_ptr_eff == wr_ptr_rd_clk2);
		end 
	end 
	
	wire [SIZE:0]  wr_ptr_eff  = valid_wr ? wr_next : wr_ptr;
	
	assign wr_2nd_msb = wr_ptr_eff[SIZE]  ^ wr_ptr_eff[SIZE-1];
	assign rd_2nd_msb = rd_ptr_wr_clk2[SIZE] ^ rd_ptr_wr_clk2[SIZE-1];
	
	always @ (posedge write_clk or posedge reset_wsync) begin 
		if (reset_wsync) begin 
			fifo_full <= 'd0;
		end else begin 
			fifo_full <= ((wr_ptr_eff[SIZE] != rd_ptr_wr_clk2[SIZE]) && 
									  (wr_2nd_msb == rd_2nd_msb) &&
										(wr_ptr_eff[SIZE-2:0] == rd_ptr_wr_clk2[SIZE-2:0]));
		end 
	end 
	
	assign empty = fifo_empty;
	assign full  = fifo_full;
	
	assign valid_rd = read_en  && !empty;
	assign valid_wr = write_en && !full;
	
	// read pointer based on direct gray counter increment logic
	wire          p_rd;
	wire [SIZE:0] rmo1_rd;        // rightmost-one, one-hot
	wire [SIZE:0] flip_mask_rd;

	assign p_rd    = ^rd_ptr;
	assign rmo1_rd = rd_ptr & (~rd_ptr + 1'b1); // Isolate rightmost 1 using two's complement

	assign flip_mask_rd = p_rd
			? ( {rmo1_rd[SIZE-1:0], 1'b0}            // shift left (normal case)
				| {rmo1_rd[SIZE],   {(SIZE){1'b0}}} ) // retain MSB if it overflows
			: {{(SIZE){1'b0}}, 1'b1};            // p=0: always flip bit 0, Y ^ 1 = Y'
			
	assign rd_next = rd_ptr ^ flip_mask_rd;

	always @(posedge read_clk or posedge reset_rsync) begin 
			if (reset_rsync) 
				rd_ptr <= 'd0;
			else if (valid_rd)
				rd_ptr <= rd_next;
			else 
				rd_ptr <= rd_ptr;
	end 
	
	// write pointer based on direct gray counter increment logic
	wire          p_wr;
	wire [SIZE:0] rmo1_wr;        // rightmost-one, one-hot
	wire [SIZE:0] flip_mask_wr;

	assign p_wr    = ^wr_ptr;
	assign rmo1_wr = wr_ptr & (~wr_ptr + 1'b1); // Isolate rightmost 1 using two's complement

	assign flip_mask_wr = p_wr
			? ( {rmo1_wr[SIZE-1:0], 1'b0}            // shift left (normal case)
				| {rmo1_wr[SIZE],   {(SIZE){1'b0}}} ) // retain MSB if it overflows
			: {{(SIZE){1'b0}}, 1'b1};            // p=0: always flip bit 0, Y ^ 1 = Y'
			
	assign wr_next = wr_ptr ^ flip_mask_wr;

	always @(posedge write_clk or posedge reset_wsync) begin 
			if (reset_wsync) 
				wr_ptr <= 'd0;
			else if (valid_wr)
				wr_ptr <= wr_next;
			else 
				wr_ptr <= wr_ptr;
	end 
	
	always @ (posedge write_clk) begin 
		if (write_en && !full) begin 
			ram[wr_ptr[SIZE-1:0]] <= write_data;
		end else begin 
			ram[wr_ptr[SIZE-1:0]] <= ram[wr_ptr[SIZE-1:0]];
		end 
	end 
	
	always @ (posedge read_clk or posedge reset_rsync) begin 
	  if (reset_rsync) begin 
			read_data <= 'd0;
		end else if (read_en && !empty) begin 
			read_data <= ram[rd_ptr[SIZE-1:0]];
		end else begin 
			read_data <= read_data;
		end 
	end 
	
	
endmodule
