package lpu_program_load_pkg;
	parameter integer PROGRAM_DDR_ADDRESS_WIDTH = 64;
	parameter integer PROGRAM_BYTE_COUNT_WIDTH = 32;
	parameter integer PROGRAM_HEMISPHERE_WIDTH = 2;
	parameter integer PROGRAM_TARGET_KIND_WIDTH = 4;
	parameter integer PROGRAM_QUEUE_ID_WIDTH = 8;
	parameter integer PROGRAM_FORMAT_WIDTH = 2;
	parameter integer PROGRAM_IMEM_ADDRESS_WIDTH = 17;
	parameter integer PROGRAM_WORD_COUNT_WIDTH = 16;
	parameter integer PROGRAM_DMA_ID_WIDTH = 8;
	parameter integer PROGRAM_WORD_STRB_WIDTH = 4;
	parameter integer PROGRAM_LOAD_CONTROL_WIDTH = 1;
	parameter integer PROGRAM_LOADER_OPCODE_WIDTH = 3;
	parameter integer PROGRAM_FAULT_CODE_WIDTH = 6;

	localparam integer NATIVE_EVENT_DEPTH = 64;
	localparam logic [1:0] PROGRAM_ENCODING_NATIVE = 2'd1;
	// Program Word transport is always 128 bits. Each strobe bit enables one 32-bit segment.
	typedef enum logic [PROGRAM_FORMAT_WIDTH-1:0] {
		PROGRAM_FORMAT_96 = 2'd0,
		PROGRAM_FORMAT_128 = 2'd1
	} lpu_program_format_e;

	typedef enum logic [PROGRAM_HEMISPHERE_WIDTH-1:0] {
		PROGRAM_HEMISPHERE_EAST = 2'd0,
		PROGRAM_HEMISPHERE_WEST = 2'd1,
		PROGRAM_HEMISPHERE_BOTH = 2'd2
	} lpu_program_hemisphere_e;

	typedef enum logic [PROGRAM_TARGET_KIND_WIDTH-1:0] {
		PROGRAM_TARGET_MEM = 4'd0,
		PROGRAM_TARGET_MXM_LOAD = 4'd1,
		PROGRAM_TARGET_MXM_DEQUANT = 4'd2,
		PROGRAM_TARGET_MXM_COMPUTE = 4'd3,
		PROGRAM_TARGET_VXM = 4'd4,
		PROGRAM_TARGET_SXM_TRANSPOSE = 4'd5,
		PROGRAM_TARGET_SXM_PERMUTE = 4'd6,
		PROGRAM_MACRO_PARAM = 4'd12, PROGRAM_MACRO_BACKEND = 4'd13,

		PROGRAM_PEER_IMEM = 4'd15 // internal sink for v41 native 96-bit endpoint/paired MEM images
	} lpu_program_target_kind_e;

	// Program Load controls manage local iMEM state. They are not FU instruction opcodes.
	typedef enum logic [PROGRAM_LOAD_CONTROL_WIDTH-1:0] {
		PROGRAM_LOAD_WRITE = 1'b0,
		PROGRAM_LOAD_PRIME = 1'b1
	} lpu_program_load_control_e;

	typedef enum logic [PROGRAM_LOADER_OPCODE_WIDTH-1:0] {
		PROGRAM_LOADER_LOAD_IMEM = 3'd0,
		PROGRAM_LOADER_WAIT_DMA = 3'd1,
		PROGRAM_LOADER_COMMIT_QUEUE = 3'd2,
		PROGRAM_LOADER_NEXT = 3'd3,
		PROGRAM_LOADER_JUMP = 3'd4,
		PROGRAM_LOADER_END = 3'd5,
		PROGRAM_LOADER_REFILL = 3'd6,
		PROGRAM_LOADER_SEAL_WRITES = 3'd7
	} lpu_program_loader_opcode_e;

	typedef enum logic [PROGRAM_FAULT_CODE_WIDTH-1:0] {
		PROGRAM_FAULT_NONE = 6'd0,
		PROGRAM_FAULT_DESCRIPTOR = 6'd1,
		PROGRAM_FAULT_DMA_ID = 6'd2,
		PROGRAM_FAULT_DMA_RESPONSE = 6'd3,
		PROGRAM_FAULT_BURST_LENGTH = 6'd4,
		PROGRAM_FAULT_KEEP = 6'd5,
		PROGRAM_FAULT_IMAGE_LENGTH = 6'd6,
		PROGRAM_FAULT_IMAGE_ORDER = 6'd7,
		PROGRAM_FAULT_ROUTE = 6'd8,
		PROGRAM_FAULT_COMMIT = 6'd9,
		PROGRAM_FAULT_COMMAND = 6'd10,
		PROGRAM_FAULT_ABORT_STALE = 6'd11
	} lpu_program_fault_e;
  // On the product wire, encoding metadata is separate from the physical 13-bit address.
  localparam PROGRAM_DESTINATION_INDEX_MSB=7, PROGRAM_DESTINATION_INDEX_LSB=0, PROGRAM_TARGET_INDEX_WIDTH=8;
  localparam logic [3:0] PROGRAM_TARGET_MXM_PARAM_LOAD=7, PROGRAM_TARGET_MXM_BACKEND=8;
  localparam PROGRAM_DESTINATION_WIDTH=13, PROGRAM_TRANSFER_KEY_WIDTH=15;
  localparam PROGRAM_DESTINATION_HEMISPHERE_BIT=12, PROGRAM_DESTINATION_KIND_MSB=11, PROGRAM_DESTINATION_KIND_LSB=8;
  localparam logic [1:0] PROGRAM_SCOPE_EAST=0,PROGRAM_SCOPE_WEST=1,PROGRAM_SCOPE_BOTH=2;
  function automatic logic [14:0] transfer_key(input logic [1:0] scope,input logic [3:0] alias_kind,input logic [7:0] idx);
    logic [3:0] k;logic [1:0] enc;
    begin k=alias_kind;enc=0;
      case(alias_kind)
        12:k=7;13:k=8;14:begin k=4;enc=2;end 15:k=9;default:;
      endcase
      return {enc,scope==PROGRAM_SCOPE_WEST,k,idx};
    end
  endfunction
  function automatic logic transfer_legal(input logic [14:0] key);
    case(key[14:13])
      0:return key[11:8]<=9;
      2:return key[11:8]==4;
      default:return 0;
    endcase
  endfunction
  function automatic logic [3:0] endpoint_kind(input logic [14:0] key);
    case({key[14:13],key[11:8]})
      6'h07:return 12;6'h08:return 13;6'h24:return 14;6'h09:return 15;
      default:return key[11:8];
    endcase
  endfunction
endpackage
