/**
 * @file user_tables.cpp
 * @brief User-configurable 3D tables with dynamic axes
 *
 * @date Nov 3, 2024
 */

#include "pch.h"
#include "user_tables.h"
#include "can_channel_reader.h"

// Recursion depth tracking to prevent stack overflow from circular dependencies
static thread_local int userTableDirectRecursionDepth = 0;
constexpr int MAX_USER_TABLE_DIRECT_RECURSION_DEPTH = 8;

float getUserTableCorrection(user_table_action_e action) {
	if (action == UTA_None) {
		return 0.0f;
	}

	// Protect against circular dependencies
	if (userTableDirectRecursionDepth >= MAX_USER_TABLE_DIRECT_RECURSION_DEPTH) {
		return 0.0f;
	}
	userTableDirectRecursionDepth++;

	float result = 0.0f;
	bool foundAny = false;

	// Check table 1
	if (config->userTable1Action == action) {
		auto xAxisResult = readCanOutputChannel(config->userTable1XAxis);
		auto yAxisResult = readCanOutputChannel(config->userTable1YAxis);
		if (xAxisResult.Valid && yAxisResult.Valid) {
			float value = interpolate3d(config->userTable1,
				config->userTable1XBins, xAxisResult.Value,
				config->userTable1YBins, yAxisResult.Value);
			result = foundAny ? fmaxf(result, value) : value;
			foundAny = true;
		}
	}

	// Check table 2
	if (config->userTable2Action == action) {
		auto xAxisResult = readCanOutputChannel(config->userTable2XAxis);
		auto yAxisResult = readCanOutputChannel(config->userTable2YAxis);
		if (xAxisResult.Valid && yAxisResult.Valid) {
			float value = interpolate3d(config->userTable2,
				config->userTable2XBins, xAxisResult.Value,
				config->userTable2YBins, yAxisResult.Value);
			result = foundAny ? fmaxf(result, value) : value;
			foundAny = true;
		}
	}

	// Check table 3
	if (config->userTable3Action == action) {
		auto xAxisResult = readCanOutputChannel(config->userTable3XAxis);
		auto yAxisResult = readCanOutputChannel(config->userTable3YAxis);
		if (xAxisResult.Valid && yAxisResult.Valid) {
			float value = interpolate3d(config->userTable3,
				config->userTable3XBins, xAxisResult.Value,
				config->userTable3YBins, yAxisResult.Value);
			result = foundAny ? fmaxf(result, value) : value;
			foundAny = true;
		}
	}

	// Check table 4
	if (config->userTable4Action == action) {
		auto xAxisResult = readCanOutputChannel(config->userTable4XAxis);
		auto yAxisResult = readCanOutputChannel(config->userTable4YAxis);
		if (xAxisResult.Valid && yAxisResult.Valid) {
			float value = interpolate3d(config->userTable4,
				config->userTable4XBins, xAxisResult.Value,
				config->userTable4YBins, yAxisResult.Value);
			result = foundAny ? fmaxf(result, value) : value;
			foundAny = true;
		}
	}

	userTableDirectRecursionDepth--;
	return result;
}

void updateUserTableAxisOutputChannels() {
	// Protect against circular dependencies
	if (userTableDirectRecursionDepth >= MAX_USER_TABLE_DIRECT_RECURSION_DEPTH) {
		return;
	}
	userTableDirectRecursionDepth++;

	// Update userTable axis OutputChannels for live table highlighting
	{
		auto xAxisResult = readCanOutputChannel(config->userTable1XAxis);
		engine->outputChannels.userTableXAxis[0] = xAxisResult.Valid ? (int16_t)xAxisResult.Value : 0;
		
		auto yAxisResult = readCanOutputChannel(config->userTable1YAxis);
		engine->outputChannels.userTableYAxis[0] = yAxisResult.Valid ? yAxisResult.Value : 0.0f;
	}
	{
		auto xAxisResult = readCanOutputChannel(config->userTable2XAxis);
		engine->outputChannels.userTableXAxis[1] = xAxisResult.Valid ? (int16_t)xAxisResult.Value : 0;
		
		auto yAxisResult = readCanOutputChannel(config->userTable2YAxis);
		engine->outputChannels.userTableYAxis[1] = yAxisResult.Valid ? yAxisResult.Value : 0.0f;
	}
	{
		auto xAxisResult = readCanOutputChannel(config->userTable3XAxis);
		engine->outputChannels.userTableXAxis[2] = xAxisResult.Valid ? (int16_t)xAxisResult.Value : 0;
		
		auto yAxisResult = readCanOutputChannel(config->userTable3YAxis);
		engine->outputChannels.userTableYAxis[2] = yAxisResult.Valid ? yAxisResult.Value : 0.0f;
	}
	{
		auto xAxisResult = readCanOutputChannel(config->userTable4XAxis);
		engine->outputChannels.userTableXAxis[3] = xAxisResult.Valid ? (int16_t)xAxisResult.Value : 0;
		
		auto yAxisResult = readCanOutputChannel(config->userTable4YAxis);
		engine->outputChannels.userTableYAxis[3] = yAxisResult.Valid ? yAxisResult.Value : 0.0f;
	}

	userTableDirectRecursionDepth--;
}

