/**
 * @file	math_channel.h
 * @brief	Math channel computation
 *
 * @date November 3, 2025
 * @author See git history
 */

#pragma once

#include "rusefi_types.h"

// Compute the result of a math channel
// Returns the computed value, or unexpected if the channel is disabled or has an error
expected<float> computeMathChannel(size_t channelIndex);

// Helper function to get input value (either from variable or constant)
expected<float> getMathChannelInputValue(const MathChannelInput& input);

