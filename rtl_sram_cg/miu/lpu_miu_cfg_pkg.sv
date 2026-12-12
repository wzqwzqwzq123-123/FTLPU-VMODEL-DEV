package lpu_miu_cfg_pkg;
	parameter int MIU_AXI_PORTS = 6;
	parameter int WAVE_MAX_STREAMS_PER_HEM = 10;
	parameter bit ENABLE_IMEM_PINGPONG = 1;
	parameter bit ENABLE_SOC_ARM_CTRL = 0;
	parameter int MIU_MAX_BURST_BEATS = 32;
	parameter int MIU_TARGET_BDP_CYCLES = 64;
	localparam int BEAT_BYTES = 32, ABI_PORTS = 8;
	typedef enum logic [1:0] {
		DESC,
		INS,
		DATA
	} plane_t;
	typedef enum logic [2:0] {
		STEADY,
		BOOT,
		BALANCED,
		WEIGHT,
		AUTO_MODE
	} mode_t;

	function automatic int md0(int m);
		return (m == 4) ? 3 : (m == 6) ? 4 : 6;
	endfunction

	function automatic int nd(int m);
		return m;
	endfunction

	function automatic int ni(int m);
		return m == 4 ? 2 : 4;
	endfunction

	function automatic int reasm_per_hem(int m);
		return ni(m) / 2;
	endfunction

	function automatic int waves(int m);
		return 2 * md0(m) < WAVE_MAX_STREAMS_PER_HEM ? 2 * md0(m) : WAVE_MAX_STREAMS_PER_HEM;
	endfunction
	// Partition W native issue lanes among M/2 DDR clients per hemisphere.
	// May be unequal (8 lanes among 3 clients, 10 lanes among 4).

	function automatic int dbase(int m, int client);
		return client * waves(m) / (nd(m) / 2);
	endfunction

	function automatic int dcontexts(int m, int client);
		return dbase(m, client + 1) - dbase(m, client);
	endfunction

	function automatic int rx_depth(plane_t pl);
		case (pl)
			INS: return MIU_TARGET_BDP_CYCLES;
			DATA: return 2 * MIU_TARGET_BDP_CYCLES;
			default: return MIU_TARGET_BDP_CYCLES / 4;
		endcase
	endfunction

	function automatic int default_data_ports(int m, mode_t mode);
		case (mode)
			BOOT: return m == 4 ? 1 : 2;
			BALANCED: return m / 2;
			WEIGHT: return m;
			default: return md0(m);
		endcase
	endfunction
	// Fold digits: 16 = 1 (mod 3,5), 8 = 1 (mod 7). For K=6 combine
	// mod-3 with the parity of the original address. No variable divider.

	function automatic int folded_mod(logic [63:0] stripe, int unsigned k);
		logic [65:0] z;
		int unsigned s, a, b, r;
		z = {2'b0, stripe};
		s = 0;
		case (k)
			2: return int'(stripe[0]);
			4: return int'(stripe[1:0]);
			8: return int'(stripe[2:0]);
			3, 5, 6: begin
				for(int j = 0; j < 16; j++)begin
					s += int'(z[4*j+:4]);
				end  // <=240
				a = (s & 15) + (s >> 4);
				b = (a & 15) + (a >> 4);  // <=15
				if(k == 5)begin
					if(b >= 10)begin
						b -= 10;
					end
					if(b >= 5)begin
						b -= 5;
					end
					return b;
				end
				if(b >= 12)begin
					b -= 12;
				end
				if(b >= 6)begin
					b -= 6;
				end
				if(b >= 3)begin
					b -= 3;
				end
				return k == 6 && b[0] != stripe[0] ? b + 3 : b;
			end
			7: begin
				for(int j = 0; j < 22; j++)begin
					s += int'(z[3*j+:3]);
				end  // <=148
				a = (s & 7) + (s >> 3);
				b = (a & 7) + (a >> 3);
				r = (b & 7) + (b >> 3);
				return r >= 7 ? r - 7 : r;
			end
			default: return 0;
		endcase
	endfunction
	typedef struct packed {
		logic [63:0] addr;
		logic [7:0]  len;
	} rd_req_t;
	typedef struct packed {
		logic [255:0] data;
		logic [1:0] resp;
		logic last;
	} rd_rsp_t;
	typedef struct packed {
		logic [63:0] addr;
		logic [7:0] id, len;
		logic [2:0] size;
		logic [1:0] burst;
	} ax_t;
	typedef struct packed {
		logic [255:0] data;
		logic [7:0] id;
		logic [1:0] resp;
		logic last;
	} r_t;
	typedef struct packed {
		logic [255:0] data;
		logic [31:0] strb;
		logic last;
	} w_t;
	typedef struct packed {
		logic [7:0] id;
		logic [1:0] resp;
	} b_t;
	typedef struct packed {
		logic av, wv, br, rv, rr;
		logic [15:0] wa, ra;
		logic [31:0] data;
		logic [3:0] strb;
	} lite_in_t;
	typedef struct packed {
		logic ar, wr, bv, rar, rv;
		logic [1:0] b, r;
		logic [31:0] data;
	} lite_out_t;
	typedef struct packed {
		logic arready, rvalid, awready, wready, bvalid;
		r_t   r;
		b_t   b;
	} mc_in_t;
	typedef struct packed {
		logic arvalid, rready, awvalid, wvalid, bready;
		ax_t ar, aw;
		w_t w;
	} mc_out_t;
	// Little-endian DDR ABI: common header first, opcode in byte zero.
	// Event fields: bit 7 enables, bits 5:0 select one of 64 event bits.
	typedef struct packed {
		logic [255:0] ext;
		logic [42:0] reserved;
		logic [7:0] mask_idx, lease, signal_id, dep_id;
		logic [31:0] stride;
		logic [63:0] addr;
		logic [31:0] count;
		logic [15:0] row_step, row;
		logic [4:0] stream;
		logic [6:0] bank;
		logic hem;
		logic [7:0] opcode;
	} d_desc_t;
	typedef enum logic [7:0] {
		DIRECT_LOAD,
		DIRECT_STORE,
		INDEXED_LOAD,
		BG_WEIGHT_LOAD,
		EXPERT_LOAD
	} d_op_t;
	typedef struct packed {
		logic [87:0] reserved;
		logic [7:0] signal_id, dep_id;
		logic [15:0] words;
		logic [16:0] base;
		logic [31:0] bytes;
		logic [63:0] addr;
		logic [7:0] queue_id;
		logic [3:0] kind;
		logic fmt128, hem, slot;
		logic [7:0] opcode;
	} i_desc_t;
	typedef struct packed {
		i_desc_t d;
		logic cmd, wr, abort_slot;
		logic [16:0] wa;
		logic [1:0] wc;
		logic [255:0] wd;
		logic [11:0] inspect;
	} iport_t;
	typedef struct packed {
		logic hit, ready, err, wready, werr, executing;
		logic [31:0] status;
	} iack_t;
	typedef struct packed {
		logic [227:0] mask;
		logic [63:0] gen;
		logic [31:0] tag;
		logic event_v, load_mode, run, clear_epoch, pv, lv;
		logic [7:0] queue_id;
		logic [8:0] base_idx, word_addr;
		logic [4:0] count;
		logic [95:0] word_data;
	} qout_t;
	typedef struct packed {
		logic [227:0] active;
		logic er, pr, lr, receipt, primed, done, fault;
		logic [63:0] generation, edge_stamp;
		logic [31:0] tag;
	} qin_t;
	typedef enum logic [7:0] {
		LOAD_IMEM,
		SEAL_SLOT,
		PRIME_SLOT,
		WAIT_EVENT,
		SIGNAL_EVENT,
		ARM_SLOT_SWAP
	} i_op_t;
	typedef struct packed {
		logic [159:0] reserved;
		logic [7:0] signal_id, dep_id;
		logic [31:0] count;
		logic [2:0] lane;
		logic [4:0] stream;
		logic [15:0] row;
		logic [6:0] bank;
		logic hem;
		logic [7:0] remote_node, opcode;
	} p_desc_t;
	typedef enum logic [7:0] {
		PEER_SEND,
		PEER_RECV,
		PEER_BARRIER
	} p_op_t;

	// The client number indexes descriptor, instruction and data requesters in that order.
	function automatic int client_idx(int m, plane_t pl, logic [2:0] sub_ch);
		return (pl == DESC ? 0 : pl == INS ? 2 : 2 + ni(m)) + int'(sub_ch);
	endfunction

	// Bound a 32-byte-beat burst by request size, the burst limit and the current 4 KiB page.
	function automatic int burst_beats(logic [63:0] addr, logic [31:0] remaining, int max_beats = MIU_MAX_BURST_BEATS);
		int room, n;
		room = (4096 - int'(addr[11:0])) / BEAT_BYTES;
		n = (remaining > max_beats) ? max_beats : int'(remaining);
		return n < room ? n : room;
	endfunction
endpackage
