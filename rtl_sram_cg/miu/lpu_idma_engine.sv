// One byte range per command. The MIU returns this client's bursts in order.
// wr_fire is a write to the destination (or a lossless relay); done alone
// is not a page publication when a downstream relay still owns writes.
module lpu_idma_engine
	import lpu_miu_cfg_pkg::*;
#(
	parameter int OUT = 16
) (
	input logic clk_i,
	input logic rst_ni,

	// Instruction image command and cancellation.
	input logic cmd_valid,
	output logic cmd_ready,
	input logic [63:0] src,
	input logic [31:0] bytes,
	input logic [16:0] imem_base,
	input logic [15:0] words,
	input logic fmt128,
	input logic cancel,

	// DDR read bursts and ordered responses.
	output logic req_valid,
	input logic req_ready,
	output rd_req_t req,
	input logic rsp_valid,
	output logic rsp_ready,
	input rd_rsp_t rsp,

	// Destination iMEM words and word address.
	output logic wr_valid,
	input logic wr_ready,
	output logic [16:0] wr_addr,
	output logic [1:0] wr_count,
	output logic [255:0] wr_words,

	// Command progress and retirement.
	output logic busy,
	output logic done,
	output logic failed,
	output logic [31:0] pending_bytes
);
	logic stop, wide, offered;
	logic [63:0] addr;
	logic [31:0] to_issue, left;
	logic [15:0] to_write;
	logic [4:0] skip;
	logic [$clog2(OUT+1)-1:0] flight;
	logic [511:0] reservoir;
	logic [6:0] fill;
	wire [5:0] width_b = wide ? 16 : 12;
	wire [5:0] nwords = to_write == 1 ? 1 : 2;
	wire [5:0] emit_b = nwords * width_b;
	wire [5:0] take = (left < 32 - int'(skip)) ? 6'(left) : 6'd32 - {1'b0, skip};
	wire bad_beat = rsp_valid && rsp.resp != 0;
	assign cmd_ready = !busy;
	assign pending_bytes = busy && !stop ? 32'(to_write) * width_b : 0;
	assign wr_valid = busy && !stop && !cancel && to_write != 0 && fill >= emit_b;
	assign wr_count = nwords[1:0];
	assign wr_words = wide ? reservoir[255:0] : {32'b0, reservoir[191:96], 32'b0, reservoir[95:0]};
	wire wr_fire = wr_valid && wr_ready;
	wire [6:0] retained = fill - (wr_fire ? emit_b : 0);
	assign rsp_ready = busy && (stop || cancel || bad_beat || int'(retained) + int'(take) <= 64);
	wire rf = rsp_valid && rsp_ready, af = req_valid && req_ready;
	wire retire = rf && rsp.last;
	assign req_valid = busy && to_issue != 0 && (offered || (!stop && !cancel && !bad_beat && flight < OUT));
	wire [7:0] n = 8'(burst_beats(addr, to_issue));
	assign req = '{addr: addr, len: n - 1'b1};
	wire [64:0] last_byte = {1'b0, src} + 65'(bytes) - 65'd1;
	wire legal = words != 0 && bytes == 32'(words) * (fmt128 ? 16 : 12) && int'(imem_base) + int'(words) <= 131072 &&
		!last_byte[64];

	// Hold a stalled AR and advance the aligned DDR address only on acceptance. RLAST returns one outstanding burst.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			flight <= 0;
			offered <= 0;
			addr <= 0;
			to_issue <= 0;
		end
		else if(cmd_valid && cmd_ready)begin
			offered <= 0;
			addr <= {src[63:5], 5'b0};
			to_issue <= (33'(bytes) + 33'(src[4:0]) + 31) >> 5;
		end
		else if(busy)begin
			offered <= req_valid && !req_ready;
			if(af)begin
				addr <= addr + (64'(n) << 5);
				to_issue <= to_issue - n;
			end
			flight <= flight + int'(af) - int'(retire);
		end
	end

	// Pack returned bytes into 96- or 128-bit words. Complete on the last accepted write, or after draining a cancelled job.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			busy <= 0;
			done <= 0;
			failed <= 0;
			stop <= 0;
			fill <= 0;
			left <= 0;
			to_write <= 0;
			skip <= 0;
			wide <= 0;
			wr_addr <= 0;
		end
		else begin
			done <= 0;
			if(cmd_valid && cmd_ready)begin
				busy <= legal;
				done <= !legal;
				failed <= !legal;
				stop <= 0;
				wide <= fmt128;
				fill <= 0;
				skip <= src[4:0];

				wr_addr <= imem_base;
				to_write <= words;
				left <= bytes;
			end
			else if(busy)begin
				if(wr_fire)begin
					wr_addr <= wr_addr + wr_count;
					to_write <= to_write - wr_count;
				end
				if(stop || cancel || (rf && bad_beat))begin
					stop <= 1;
					failed <= 1;
					fill <= 0;
					if(!req_valid && flight == 0)begin
						busy <= 0;
						done <= 1;
					end
				end
				else begin
					// Emit from the low end first. Only the low fill bytes of the reservoir are valid.
					logic [511:0] next_data;
					next_data = wr_fire ? (reservoir >> (emit_b * 8)) : reservoir;
					if(rf)begin
						for(int b = 0; b < 32; b++)begin
							if(b < take)begin
								// NextByte[retained + b] = ResponseByte[skip + b]; b counts bytes of this R beat.
								next_data[(int'(retained)+b)*8+:8] = rsp.data[(int'(skip)+b)*8+:8];
							end
						end
						left <= left - take;
						skip <= 0;
					end
					reservoir <= next_data;
					fill <= retained + (rf ? take : 0);
					if(wr_fire && to_write == wr_count)begin
						busy <= 0;
						done <= 1;
					end
				end
			end
		end
	end
endmodule
