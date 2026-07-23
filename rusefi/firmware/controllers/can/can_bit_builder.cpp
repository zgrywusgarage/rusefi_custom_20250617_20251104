#include "pch.h"
#include "can_bit_builder.h"
#include "can_channel_reader.h"

// Recursion depth tracking to prevent stack overflow from circular dependencies
static thread_local int bitBuilderRecursionDepth = 0;
constexpr int MAX_BIT_BUILDER_RECURSION_DEPTH = 8;

float readBitBuilderChannel(uint8_t index) {
	// Prevent stack overflow from circular dependencies
	if (bitBuilderRecursionDepth >= MAX_BIT_BUILDER_RECURSION_DEPTH) {
		return 0.0f;
	}
	
	if (index >= efi::size(engineConfiguration->bitBuilders)) {
		return 0.0f;
	}

	const auto& bb = engineConfiguration->bitBuilders[index];
	if (!bb.enable) {
		return 0.0f;
	}

	bitBuilderRecursionDepth++;

	uint8_t packedByte = 0;

	for (uint8_t bitIndex = 0; bitIndex < 8; bitIndex++) {
		const auto& bitConfig = bb.bit[bitIndex];
		bool bitValue = false;

		if (bitConfig.isVariable) {
			// Read from variable channel
			if (auto m = readCanOutputChannel(bitConfig.var); m.Valid) {
				// If value is non-zero, set the bit
				bitValue = (m.Value != 0.0f);
			}
		} else {
			// Use fixed value
			bitValue = bitConfig.fixed;
		}

		if (bitValue) {
			packedByte |= (1u << bitIndex);
		}
	}

	bitBuilderRecursionDepth--;
	return (float)packedByte;
}

