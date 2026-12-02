module lpu_vxm_stream_bridge #(
	parameter integer HEMISPHERES = 2,
	parameter integer TILES = 4,
	parameter integer STREAMS = 32,
	// Bits per packed Stream beat across Lanes; not the precision of a single FP16/BF16/FP32 element.
	parameter integer WORD_WIDTH = 64
) (
	input logic [HEMISPHERES*TILES*STREAMS-1:0] west_from_mem_valid_i,
	input logic [HEMISPHERES*TILES*STREAMS*WORD_WIDTH-1:0] west_from_mem_data_i,
	input logic [HEMISPHERES*TILES*STREAMS-1:0] external_east_valid_i,
	input logic [HEMISPHERES*TILES*STREAMS*WORD_WIDTH-1:0] external_east_data_i,
	// Per input boundary cell, the VXM used this West-arriving beat; unset cells remain eligible for cross-boundary bypass.
	input logic [HEMISPHERES*TILES*STREAMS-1:0] west_consumed_i,
	input logic [HEMISPHERES*TILES*STREAMS-1:0] produced_valid_i,
	input logic [HEMISPHERES*TILES*STREAMS*WORD_WIDTH-1:0] produced_data_i,

	output logic [HEMISPHERES*TILES*STREAMS-1:0] east_to_mem_valid_o,
	output logic [HEMISPHERES*TILES*STREAMS*WORD_WIDTH-1:0] east_to_mem_data_o,
	output logic conflict_o
);
	// Views East/West/ExternalEast/Produced[h][t][st] name the corresponding valid plus WORD_WIDTH-bit data buses.
	// h=hemisphere, t=physical Tile, st=Stream; route only present words, with conflicts reported instead of overwriting.
	always_comb begin
		east_to_mem_valid_o = '0;
		east_to_mem_data_o = '0;
		conflict_o = 1'b0;

		// External East producers enter their local hemisphere unchanged.
		// East[h][t][st]=ExternalEast[h][t][st] when that external word is valid; cell_index only accesses its packed representation.
		for (integer cell_index = 0; cell_index < HEMISPHERES * TILES * STREAMS; cell_index++)begin
			if(external_east_valid_i[cell_index])begin
				east_to_mem_valid_o[cell_index] = 1'b1;
				east_to_mem_data_o[cell_index*WORD_WIDTH+:WORD_WIDTH] = external_east_data_i[cell_index*WORD_WIDTH+:WORD_WIDTH];
			end
		end

		// Unconsumed West traffic crosses to the opposite hemisphere's East edge.
		// hemisphere is the source boundary [0,HEMISPHERES-1]; hemisphere^1 selects the opposite destination boundary.
		for (integer hemisphere = 0; hemisphere < HEMISPHERES; hemisphere++)begin
			// tile is the physical row [0,TILES-1]; bypass keeps the row unchanged across the two boundaries.
			for (integer tile = 0; tile < TILES; tile++)begin
				// If West[h][t][st] is valid and unconsumed: East[h^1][t][st]=West[h][t][st], preserving Tile/Stream/Lane coordinates.
				// stream=st [0,STREAMS-1]; an already-owned destination faults and keeps the earlier external word.
				for (integer stream = 0; stream < STREAMS; stream++)begin
					if(west_from_mem_valid_i[(hemisphere*TILES+tile)*STREAMS+stream] && !west_consumed_i[(hemisphere*TILES+tile)*STREAMS+stream])begin
						if(east_to_mem_valid_o[(((hemisphere^1)*TILES+tile)*STREAMS)+stream])begin
							conflict_o = 1'b1;
						end
						else begin
							east_to_mem_valid_o[(((hemisphere^1)*TILES+tile)*STREAMS)+stream] = 1'b1;
							east_to_mem_data_o[ ((((hemisphere^1)*TILES+tile)*STREAMS)+stream)*WORD_WIDTH +: WORD_WIDTH] = west_from_mem_data_i[ ((hemisphere*TILES+tile)*STREAMS+stream)*WORD_WIDTH +: WORD_WIDTH];
						end
					end
				end
			end
		end

		// Active VXM results have the same conflict rules as any other producer.
		// East[h][t][st]=Produced[h][t][st] for a valid produced word only when external/bypass traffic has not claimed that cell.
		for (integer cell_index = 0; cell_index < HEMISPHERES * TILES * STREAMS; cell_index++)begin
			if(produced_valid_i[cell_index])begin
				if(east_to_mem_valid_o[cell_index])begin
					conflict_o = 1'b1;
				end
				else begin
					east_to_mem_valid_o[cell_index] = 1'b1;
					east_to_mem_data_o[cell_index*WORD_WIDTH+:WORD_WIDTH] = produced_data_i[cell_index*WORD_WIDTH+:WORD_WIDTH];
				end
			end
		end
	end
endmodule
