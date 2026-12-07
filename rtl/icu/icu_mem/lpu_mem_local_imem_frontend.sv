module lpu_mem_local_imem_frontend #(
	parameter integer IMEM_DEPTH = 131072,
	parameter integer ADDRESS_WIDTH = IMEM_DEPTH <= 1 ? 1 : $clog2(IMEM_DEPTH),
	// Track the container's native/Macro mode bit for streams that carry it.
	parameter bit TRACK_NATIVE_IMAGE = 1'b0
) (
	// Clock and shared Queue-local reset.
	input logic clk_i,
	input logic rst_ni,

	// Program WRITE input carries a local word address, data, strobes and image-last marker.
	input  logic         load_valid_i,
	output logic         load_ready_o,
	input  logic [16:0]  load_imem_address_i,
	input  logic [127:0] load_data_i,
	input  logic [3:0]   load_strb_i,
	input  logic         load_last_i,

	// Legal PRIME switches the configured frontend from loading to instruction fetch.
	input  logic         prime_valid_i,
	output logic         prime_ready_o,

	// Fetched Word goes to the sibling Macro Frontend without another register.
	output logic fetch_word_valid_o,
	input logic fetch_word_ready_i,
	output logic [95:0] fetch_word_o,
	output logic fetch_word_last_o,

	// Committed image metadata and local load/storage/fetch status.
	output logic configured_o,
	output logic prime_started_o,
	output logic fetch_complete_o,
	output logic native_image_o,
	output logic fault_o,
	output logic [5:0] fault_code_o
);
	localparam integer WORD_COUNT_WIDTH = $clog2(IMEM_DEPTH + 1);
	localparam logic [5:0] FAULT_NONE = 6'd0;
	localparam logic [5:0] FAULT_LOAD = 6'd1;
	localparam logic [5:0] FAULT_PRIME = 6'd2;
	localparam logic [5:0] FAULT_IMEM = 6'd3;
	localparam logic [5:0] FAULT_FETCH = 6'd4;

	logic native_image_q;
	logic configured_q;
	logic prime_started_q;
	logic fetch_started_q;
	logic fetch_complete_q;
	logic load_last_seen_q;
	logic [ADDRESS_WIDTH-1:0] load_base_q;
	logic [ADDRESS_WIDTH:0] next_load_address_q;
	logic [WORD_COUNT_WIDTH-1:0] load_word_count_q;
	logic load_fire;
	logic load_record_illegal_w;
	logic prime_fire;
	logic prime_request_illegal_w;
	logic fault_q;
	logic [5:0] fault_code_q;

	logic imem_load_ready;
	logic imem_read_req_valid;
	logic imem_read_req_ready;
	logic [ADDRESS_WIDTH-1:0] imem_read_req_address;
	logic imem_read_req_last;
	logic imem_read_rsp_valid;
	logic imem_read_rsp_ready;
	logic [95:0] imem_read_rsp_data;
	logic imem_read_rsp_last;
	logic imem_idle;
	logic imem_fault;

	logic fetch_start_ready;
	logic fetch_done;
	logic fetch_fault;
	logic [1:0] fetch_fault_code;

	initial begin
		if(IMEM_DEPTH > 131072)begin
			$error("MEM local iMEM address port supports at most 131072 words");
		end
	end

	assign configured_o = configured_q;
	assign prime_started_o = prime_started_q;
	assign fetch_complete_o = fetch_complete_q;
	assign native_image_o = native_image_q;
	assign load_ready_o = !prime_started_q && imem_load_ready && !fault_q;
	// Handshake accepts a candidate 96-bit image word; only a legal, contiguous word reaches SRAM and updates metadata.
	assign load_fire = load_valid_i && load_ready_o;
	assign load_record_illegal_w = load_fire && ((load_strb_i != 4'b0111) ||
		(load_imem_address_i >= IMEM_DEPTH) || load_last_seen_q ||
		(configured_q && ((load_imem_address_i != next_load_address_q) ||
		(TRACK_NATIVE_IMAGE && (load_data_i[96] != native_image_q)))));

	assign prime_ready_o = !prime_started_q && imem_idle && !fault_q;
	// PRIME acceptance is checked separately from image completeness; only a configured nonempty image with a last word starts fetch.
	assign prime_fire = prime_valid_i && prime_ready_o;
	assign prime_request_illegal_w = prime_fire && (!configured_q || !load_last_seen_q ||
		(load_word_count_q == '0));
	assign fault_o = fault_q || imem_fault || fetch_fault;
	assign fault_code_o = fault_q ? fault_code_q :
		(imem_fault ? FAULT_IMEM : (fetch_fault ? {4'd0, fetch_fault_code} + FAULT_FETCH : FAULT_NONE));

	lpu_mem_local_imem #(
		.WORD_WIDTH(96),
		.DEPTH(IMEM_DEPTH),
		.ADDRESS_WIDTH(ADDRESS_WIDTH)
	) u_imem (
		.clk_i,
		.rst_ni,
		.load_mode_i(!prime_started_q),
		.load_valid_i(load_valid_i && load_ready_o && !load_record_illegal_w),
		.load_ready_o(imem_load_ready),
		.load_address_i(load_imem_address_i[ADDRESS_WIDTH-1:0]),
		.load_data_i(load_data_i[95:0]),
		.imem_read_req_valid_i(imem_read_req_valid),
		.imem_read_req_ready_o(imem_read_req_ready),
		.imem_read_req_address_i(imem_read_req_address),
		.imem_read_req_last_i(imem_read_req_last),
		.imem_read_rsp_valid_o(imem_read_rsp_valid),
		.imem_read_rsp_ready_i(imem_read_rsp_ready),
		.imem_read_rsp_data_o(imem_read_rsp_data),
		.imem_read_rsp_last_o(imem_read_rsp_last),
		.outstanding_o(),
		.idle_o(imem_idle),
		.fault_o(imem_fault)
	);

	lpu_mem_imem_fetch #(
		.IMEM_DEPTH(IMEM_DEPTH),
		.ADDRESS_WIDTH(ADDRESS_WIDTH),
		.WORD_WIDTH(96)
	) u_fetch (
		.clk_i,
		.rst_ni,
		.start_valid_i(prime_started_q && !fetch_started_q),
		.start_ready_o(fetch_start_ready),
		.start_base_address_i(load_base_q),
		.start_word_count_i(load_word_count_q),
		.imem_read_req_valid_o(imem_read_req_valid),
		.imem_read_req_ready_i(imem_read_req_ready),
		.imem_read_req_address_o(imem_read_req_address),
		.imem_read_req_last_o(imem_read_req_last),
		.imem_read_rsp_valid_i(imem_read_rsp_valid),
		.imem_read_rsp_ready_o(imem_read_rsp_ready),
		.imem_read_rsp_data_i(imem_read_rsp_data),
		.imem_read_rsp_last_i(imem_read_rsp_last),
		.word_valid_o(fetch_word_valid_o),
		.word_ready_i(fetch_word_ready_i),
		.word_o(fetch_word_o),
		.word_last_o(fetch_word_last_o),
		.busy_o(),
		.done_o(fetch_done),
		.fault_o(fetch_fault),
		.fault_code_o(fetch_fault_code)
	);

	// The descriptor is local to this Frontend; only contiguous committed words are visible.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			configured_q <= 1'b0;
			native_image_q <= 1'b0;
			load_last_seen_q <= 1'b0;
			load_base_q <= '0;
			next_load_address_q <= '0;
			load_word_count_q <= '0;
			prime_started_q <= 1'b0;
			fetch_started_q <= 1'b0;
			fetch_complete_q <= 1'b0;
		end
		else begin
			if(load_fire && !load_record_illegal_w)begin
				if(!configured_q)begin
					configured_q <= 1'b1;
					native_image_q <= TRACK_NATIVE_IMAGE && load_data_i[96];
					load_base_q <= load_imem_address_i[ADDRESS_WIDTH-1:0];
				end
				next_load_address_q <= {1'b0, load_imem_address_i[ADDRESS_WIDTH-1:0]} + 1'b1;
				load_word_count_q <= load_word_count_q + 1'b1;
				if(load_last_i)begin
					load_last_seen_q <= 1'b1;
				end
			end
			if(prime_fire && !prime_request_illegal_w)begin
				prime_started_q <= 1'b1;
			end
			if(prime_started_q && !fetch_started_q && fetch_start_ready)begin
				fetch_started_q <= 1'b1;
			end
			if(fetch_done)begin
				fetch_complete_q <= 1'b1;
			end
		end
	end

	// Local load and PRIME protocol violations remain sticky until the Frontend is reset.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			fault_q <= 1'b0;
			fault_code_q <= FAULT_NONE;
		end
		else if(!fault_q)begin
			if(load_record_illegal_w)begin
				fault_q <= 1'b1;
				fault_code_q <= FAULT_LOAD;
			end
			else if(prime_request_illegal_w)begin
				fault_q <= 1'b1;
				fault_code_q <= FAULT_PRIME;
			end
		end
	end
endmodule
