/**
 * @file	math_channel.cpp
 * @brief	Math channel computation
 *
 * @date November 3, 2025
 * @author See git history
 */

#include "pch.h"
#include "math_channel.h"

#if EFI_PROD_CODE
#include "can_channel_reader.h"
#endif

// Runtime state for exponential averaging
struct MathChannelState {
	float previousValue;
	bool isInitialized;
	math_function_e lastFunction;
};

static MathChannelState channelStates[8] = {};

// Recursion depth tracking to prevent stack overflow from circular dependencies
static thread_local int recursionDepth = 0;
constexpr int MAX_RECURSION_DEPTH = 8;

expected<float> getMathChannelInputValue(const MathChannelInput& input) {
	if (input.isVariable) {
		// Use variable from CAN channel
#if EFI_PROD_CODE
		return readCanOutputChannel(input.var);
#else
		return unexpected;
#endif
	} else {
		// Use constant value
		return input.value;
	}
}

expected<float> computeMathChannel(size_t channelIndex) {
	// Prevent stack overflow from circular dependencies
	if (recursionDepth >= MAX_RECURSION_DEPTH) {
		return unexpected;
	}
	
	if (channelIndex >= 8) {
		return unexpected;
	}

	// Increment recursion depth
	recursionDepth++;
	
	const auto& channel = engineConfiguration->mathChannels[channelIndex];
	auto& state = channelStates[channelIndex];
	
	// Reset state if function changed
	if (state.lastFunction != channel.function) {
		state.isInitialized = false;
		state.lastFunction = channel.function;
	}
	
	// If function is "Not used", return unexpected
	if (channel.function == MATH_None) {
		recursionDepth--;
		return unexpected;
	}

	// Get input values
	auto v1 = getMathChannelInputValue(channel.inputs[0]);
	auto v2 = getMathChannelInputValue(channel.inputs[1]);
	auto v3 = getMathChannelInputValue(channel.inputs[2]);
	auto v4 = getMathChannelInputValue(channel.inputs[3]);
	auto v5 = getMathChannelInputValue(channel.inputs[4]);

	// Helper to safely divide (return 0 on division by zero)
	auto safeDivide = [](float num, float denom) -> float {
		return (denom != 0.0f) ? (num / denom) : 0.0f;
	};
	
	// Helper to apply averaging to result
	auto applyAveraging = [&state, &channel](float rawValue) -> float {
		if (channel.averaging == 0) {
			return rawValue;
		}
		
		if (!state.isInitialized) {
			state.previousValue = rawValue;
			state.isInitialized = true;
			return rawValue;
		}
		
		float alpha = 1.0f - (channel.averaging / 100.0f);
		float averaged = alpha * rawValue + (1.0f - alpha) * state.previousValue;
		state.previousValue = averaged;
		return averaged;
	};

	// Compute based on function
	float rawResult = 0.0f;
	bool validResult = false;
	
	switch (channel.function) {
		case MATH_Abs:
			// abs(1)
			if (v1.Valid) {
				rawResult = (v1.Value < 0.0f) ? -v1.Value : v1.Value;
				validResult = true;
			}
			break;

		case MATH_Add:
			// 1+2
			if (v1.Valid && v2.Valid) {
				rawResult = v1.Value + v2.Value;
				validResult = true;
			}
			break;

		case MATH_Sub:
			// 1-2
			if (v1.Valid && v2.Valid) {
				rawResult = v1.Value - v2.Value;
				validResult = true;
			}
			break;

		case MATH_Mult:
			// 1*2
			if (v1.Valid && v2.Valid) {
				rawResult = v1.Value * v2.Value;
				validResult = true;
			}
			break;

		case MATH_Div:
			// 1/2
			if (v1.Valid && v2.Valid) {
				rawResult = safeDivide(v1.Value, v2.Value);
				validResult = true;
			}
			break;

		case MATH_Min:
			// min(1,2)
			if (v1.Valid && v2.Valid) {
				rawResult = (v1.Value < v2.Value) ? v1.Value : v2.Value;
				validResult = true;
			}
			break;

		case MATH_Max:
			// max(1,2)
			if (v1.Valid && v2.Valid) {
				rawResult = (v1.Value > v2.Value) ? v1.Value : v2.Value;
				validResult = true;
			}
			break;

		case MATH_Add3:
			// 1+2+3
			if (v1.Valid && v2.Valid && v3.Valid) {
				rawResult = v1.Value + v2.Value + v3.Value;
				validResult = true;
			}
			break;

		case MATH_MultAdd:
			// (1*2)+3
			if (v1.Valid && v2.Valid && v3.Valid) {
				rawResult = (v1.Value * v2.Value) + v3.Value;
				validResult = true;
			}
			break;

		case MATH_MultDiv:
			// (1*2)/3
			if (v1.Valid && v2.Valid && v3.Valid) {
				rawResult = safeDivide(v1.Value * v2.Value, v3.Value);
				validResult = true;
			}
			break;

		case MATH_SubMult:
			// (1-2)*3
			if (v1.Valid && v2.Valid && v3.Valid) {
				rawResult = (v1.Value - v2.Value) * v3.Value;
				validResult = true;
			}
			break;

		case MATH_Add4:
			// 1+2+3+4
			if (v1.Valid && v2.Valid && v3.Valid && v4.Valid) {
				rawResult = v1.Value + v2.Value + v3.Value + v4.Value;
				validResult = true;
			}
			break;

		case MATH_Mult3Div:
			// (1*2*3)/4
			if (v1.Valid && v2.Valid && v3.Valid && v4.Valid) {
				rawResult = safeDivide(v1.Value * v2.Value * v3.Value, v4.Value);
				validResult = true;
			}
			break;

		case MATH_MultDivMult:
			// (1*2)/(3*4)
			if (v1.Valid && v2.Valid && v3.Valid && v4.Valid) {
				rawResult = safeDivide(v1.Value * v2.Value, v3.Value * v4.Value);
				validResult = true;
			}
			break;

		case MATH_AddDivAdd:
			// ((1+2)/3)+4
			if (v1.Valid && v2.Valid && v3.Valid && v4.Valid) {
				rawResult = safeDivide(v1.Value + v2.Value, v3.Value) + v4.Value;
				validResult = true;
			}
			break;

		case MATH_DivAddMult:
			// ((1/2)+3)*4
			if (v1.Valid && v2.Valid && v3.Valid && v4.Valid) {
				rawResult = (safeDivide(v1.Value, v2.Value) + v3.Value) * v4.Value;
				validResult = true;
			}
			break;

		case MATH_Add5:
			// 1+2+3+4+5
			if (v1.Valid && v2.Valid && v3.Valid && v4.Valid && v5.Valid) {
				rawResult = v1.Value + v2.Value + v3.Value + v4.Value + v5.Value;
				validResult = true;
			}
			break;

		case MATH_MultAddDivAdd:
			// (1*2+3)/4+5
			if (v1.Valid && v2.Valid && v3.Valid && v4.Valid && v5.Valid) {
				rawResult = safeDivide(v1.Value * v2.Value + v3.Value, v4.Value) + v5.Value;
				validResult = true;
			}
			break;

		case MATH_AddDivMultAdd:
			// (1+2)/(3*4)+5
			if (v1.Valid && v2.Valid && v3.Valid && v4.Valid && v5.Valid) {
				rawResult = safeDivide(v1.Value + v2.Value, v3.Value * v4.Value) + v5.Value;
				validResult = true;
			}
			break;

		case MATH_MultDivMultMult:
			// ((1*2)/(3*4))*5
			if (v1.Valid && v2.Valid && v3.Valid && v4.Valid && v5.Valid) {
				rawResult = safeDivide(v1.Value * v2.Value, v3.Value * v4.Value) * v5.Value;
				validResult = true;
			}
			break;

		case MATH_Avg:
			// (1+2+3+4+5)/5
			if (v1.Valid && v2.Valid && v3.Valid && v4.Valid && v5.Valid) {
				rawResult = (v1.Value + v2.Value + v3.Value + v4.Value + v5.Value) / 5.0f;
				validResult = true;
			}
			break;

		default:
			break;
	}

	// If we get here, either function is invalid or required inputs are not valid
	if (!validResult) {
		recursionDepth--;
		return unexpected;
	}
	
	// Apply averaging and return
	auto result = applyAveraging(rawResult);
	recursionDepth--;
	return result;
}

