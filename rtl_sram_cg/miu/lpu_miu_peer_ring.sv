// Descriptor source for the existing fixed-peer native endpoint. No program
// relay or DDR payload port. A completed vector means link TX acceptance or
// actual native MEM retirement on RX, not acceptance of a command.
module lpu_miu_peer_ring
	import lpu_miu_cfg_pkg::*;
#(
	parameter bit ENABLE = 1,
	parameter int ROWS = 8192,
	BANKS = 104,
	parameter logic [7:0] REMOTE = 0
) (
	input logic clk_i,
	input logic rst_ni,

	// Peer descriptors, dependency events and ring completion.
	input logic [1:0] valid,
	input logic [1:0][255:0] desc,
	input logic [63:0] events,
	output logic [1:0] done,
	output logic [1:0] failed,

	// Physical peer endpoint command and retirement.
	output logic claim,
	output logic issue,
	output logic send,
	output logic hem,
	output logic ack,
	input logic accepted,
	input logic result,
	input logic error,
	input logic endpoint_busy,
	input logic link_drained,

	// Native MEM coordinates for the selected descriptor.
	output logic [6:0] bank,
	output logic [14:0] row,
	output logic [4:0] stream,
	output logic [2:0] lane
);
	typedef enum logic [1:0] {
		IDLE,
		POST,
		WAIT_RET,
		REPORT
	} st_t;
	st_t st;
	logic owner, turn, pick, found, bad;
	p_desc_t cur, choice;
	logic [31:0] left;
	logic [14:0] ptr;

	// Choose between the two descriptor rings using dependency events and the round-robin cursor.
	always_comb begin
		found = 0;
		pick = turn;
		choice = '0;
		for(int n = 0; n < 2; n++)begin
			logic j;
			p_desc_t d;
			j = turn ^ 1'(n);
			d = p_desc_t'(desc[j]);
			if(!found && valid[j] && (!ENABLE || d.dep_id[6] || !d.dep_id[7] || events[d.dep_id[5:0]]))begin
				pick = j;
				choice = d;
				found = 1;
			end
		end
	end
	wire malformed = !ENABLE || choice.remote_node != REMOTE || choice.reserved != 0 ||
		choice.opcode > PEER_BARRIER || choice.dep_id[6] || choice.signal_id[6] ||
		(choice.opcode != PEER_BARRIER &&
			(choice.bank >= BANKS || choice.count == 0 || 33'(choice.row) + 33'(choice.count) > ROWS)) ||
		(choice.opcode == PEER_BARRIER && choice.count != 0);
	assign claim = st == POST || st == WAIT_RET;
	assign issue = st == POST && cur.opcode != PEER_BARRIER;
	assign send = cur.opcode == PEER_SEND;
	assign {hem, bank, row, stream, lane} = {cur.hem, cur.bank, ptr, cur.stream, cur.lane};
	assign ack = st == WAIT_RET;
	assign done = (st == REPORT) ? (2'b01 << owner) : 2'b00;
	assign failed = bad ? done : 0;

	// Claim the peer endpoint, wait for each native result, then report completion to the owning ring.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			st <= IDLE;
			turn <= 0;
			owner <= 0;
			cur <= '0;
			left <= 0;
			ptr <= 0;
			bad <= 0;
		end
		else begin
			case (st)
				// Never steal the response of an older host command.
				IDLE:
				if(found && !endpoint_busy)begin
					cur <= choice;
					owner <= pick;
					left <= choice.count;
					ptr <= choice.row[14:0];
					bad <= malformed;
					st <= malformed ? REPORT : POST;
				end
				POST:
				if(cur.opcode == PEER_BARRIER)begin
					if(link_drained && !endpoint_busy)begin
						st <= REPORT;
					end
				end
				else if(accepted)begin
					st <= WAIT_RET;
				end
				WAIT_RET:
				if(result)begin
					bad <= error;
					if(error || left == 1)begin
						st <= REPORT;
					end
					else begin
						left <= left - 1;
						ptr <= ptr + 1'b1;
						st <= POST;
					end
				end
				REPORT: begin
					turn <= !owner;
					st <= IDLE;
				end
				default: st <= IDLE;
			endcase
		end
	end
endmodule
