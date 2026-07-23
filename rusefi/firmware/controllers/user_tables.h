/**
 * @file user_tables.h
 * @brief User-configurable 3D tables with dynamic axes
 *
 * @date Nov 3, 2024
 */

#pragma once

#include "rusefi_enums.h"

/**
 * Get interpolated value from user tables for a specific action.
 * If multiple tables have the same action, returns the maximum value.
 * Returns 0.0f if no table has the specified action.
 */
float getUserTableCorrection(user_table_action_e action);

/**
 * Update OutputChannels for live table highlighting in TunerStudio.
 * Reads axis values from all user tables and writes to outputChannels arrays.
 */
void updateUserTableAxisOutputChannels();

