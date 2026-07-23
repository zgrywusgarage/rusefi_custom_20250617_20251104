#include "pch.h"
#include "can_outputs.h"
#include "can_msg_tx.h"
#include "can_channel_reader.h"

// Parse CAN ID from char[10] (hex or decimal), bounds-safe, no null terminator required
static uint32_t parseCanId(const char* s) {
	if (!s) return 0;

	// Skip leading whitespace (within 10 char limit)
	int idx = 0;
	while (idx < 10 && (s[idx] == ' ' || s[idx] == '\t')) {
		idx++;
	}
	if (idx >= 10) return 0;

	uint32_t id = 0;
	const char* p = s + idx;
	int remaining = 10 - idx;

	// Check for hex prefix (0x or 0X)
	if (remaining >= 2 && p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
		p += 2;
		remaining -= 2;
		// Parse hex digits
		for (int i = 0; i < remaining; i++) {
			char c = p[i];
			int v;
			if (c >= '0' && c <= '9') {
				v = c - '0';
			} else if (c >= 'a' && c <= 'f') {
				v = c - 'a' + 10;
			} else if (c >= 'A' && c <= 'F') {
				v = c - 'A' + 10;
			} else {
				break;  // Stop on invalid char
			}
			id = (id << 4) | (uint32_t)v;
		}
	} else {
		// Parse decimal
		for (int i = 0; i < remaining; i++) {
			char c = p[i];
			if (c >= '0' && c <= '9') {
				id = id * 10u + (uint32_t)(c - '0');
			} else {
				break;  // Stop on invalid char
			}
		}
	}

	// Clamp to 29-bit max extended CAN ID
	if (id > 0x1FFFFFFF) {
		efiPrintf("CAN ID 0x%x invalid. Valid: 0-536870911 or 0x0-0x1FFFFFFF", (unsigned)id);
		id = 0x1FFFFFFF;
	}

	return id;
}

static inline CI rateToCi(can_outputs_rate_e r) {
	switch ((unsigned)r) {
		case 0: return CI::_1000ms;
		case 1: return CI::_500ms;
		case 2: return CI::_250ms;
		case 3: return CI::_200ms;
		case 4: return CI::_100ms;
		case 5: return CI::_50ms;
		case 6: return CI::_20ms;
		case 7: return CI::_10ms;
		case 8: return CI::_5ms;
		default: return CI::_100ms;
	}
}

static inline uint8_t  clampU8 (int32_t v) { return (v < 0) ? 0u   : (v > 255)   ? 255u   : (uint8_t)v; }
static inline uint16_t clampU16(int64_t v) { return (v < 0) ? 0u   : (v > 65535) ? 65535u : (uint16_t)v; }

static inline int64_t roundAwayFromZero(float f) {
	return (f >= 0.0f) ? (int64_t)(f + 0.5f) : (int64_t)(f - 0.5f);
}

void canOutputsSend(CanCycle cycle) {
	for (size_t i = 0; i < efi::size(engineConfiguration->canOutputs); i++) {
		const CanOutput& co = engineConfiguration->canOutputs[i];
		if (!co.enable) {
			continue;
		}
		if (!cycle.isInterval(rateToCi(co.rate))) {
			continue;
		}

		const uint32_t canId = parseCanId(co.id);
		const bool     ext = IS_EXT_RANGE_ID(canId);
		const uint8_t  dlc = (uint8_t)co.dlc + 1u;
		if (dlc > 8) {
			continue;
		}
		const uint8_t bus = co.isSecondaryCAN ? 1u : 0u;

		{
			CanTxMessage msg(CanCategory::NBC, canId, dlc, bus, ext);

			for (uint8_t k = 0; k < dlc; ++k) {
				msg[k] = 0;
			}

			for (uint8_t b = 0; b < dlc; ) {
				const auto& bc = co.byte[b];

				const uint8_t t = (uint8_t)bc.type;
				bool isVar = (t >= 2);
				bool is16  = (t == 1 || t == 3);
				
				uint16_t mul = bc.multiplier;
				uint16_t div = bc.divider;
				if (mul == 0) mul = 1;
				if (div == 0) div = 1;
				const int16_t off = bc.offset;

				// Degrade 16-bit to 8-bit if it doesn't fit
				// (either byte 8, or insufficient DLC space)
				if (is16 && ((b == 7) || ((uint8_t)(b + 1) >= dlc))) {
					is16 = false;
				}

				int64_t scaled = 0;
				if (isVar) {
					float v = 0.0f;
					if (auto m = readCanOutputChannel(bc.var); m.Valid) {
						v = m.Value;
					}
					const float f = ((v * (float)mul) / (float)div) + (float)off;
					scaled = roundAwayFromZero(f);
				} else {
					const uint32_t baseFixed = bc.fixed;
					scaled = ((int64_t)baseFixed * (int64_t)mul) / (int64_t)div;
					scaled += (int64_t)off;
				}

				if (!is16) {
					msg[b] = clampU8((int32_t)scaled);
					b += 1;
				} else {
					const uint16_t v16 = clampU16(scaled);
					if (co.isBigEndian) {
						msg[b]     = (uint8_t)((v16 >> 8) & 0xFF);
						msg[b + 1] = (uint8_t)(v16 & 0xFF);
					} else {
						msg[b]     = (uint8_t)(v16 & 0xFF);
						msg[b + 1] = (uint8_t)((v16 >> 8) & 0xFF);
					}
					b += 2;
				}
			}
		}
	}
}

void sendManualCanMessage() {
	const CanOutput& co = engineConfiguration->manualCanSend;
	
	const uint32_t canId = parseCanId(co.id);
	const bool     ext = IS_EXT_RANGE_ID(canId);
	const uint8_t  dlc = (uint8_t)co.dlc + 1u;
	if (dlc > 8) {
		return;
	}
	const uint8_t bus = co.isSecondaryCAN ? 1u : 0u;

	{
		CanTxMessage msg(CanCategory::NBC, canId, dlc, bus, ext);

		for (uint8_t k = 0; k < dlc; ++k) {
			msg[k] = 0;
		}

		for (uint8_t b = 0; b < dlc; ) {
			const auto& bc = co.byte[b];

			const uint8_t t = (uint8_t)bc.type;
			bool isVar = (t >= 2);
			bool is16  = (t == 1 || t == 3);
			
			uint16_t mul = bc.multiplier;
			uint16_t div = bc.divider;
			if (mul == 0) mul = 1;
			if (div == 0) div = 1;
			const int16_t off = bc.offset;

			// Degrade 16-bit to 8-bit if it doesn't fit
			// (either byte 8, or insufficient DLC space)
			if (is16 && ((b == 7) || ((uint8_t)(b + 1) >= dlc))) {
				is16 = false;
			}

			int64_t scaled = 0;
			if (isVar) {
				float v = 0.0f;
				if (auto m = readCanOutputChannel(bc.var); m.Valid) {
					v = m.Value;
				}
				const float f = ((v * (float)mul) / (float)div) + (float)off;
				scaled = roundAwayFromZero(f);
			} else {
				const uint32_t baseFixed = bc.fixed;
				scaled = ((int64_t)baseFixed * (int64_t)mul) / (int64_t)div;
				scaled += (int64_t)off;
			}

			if (!is16) {
				msg[b] = clampU8((int32_t)scaled);
				b += 1;
			} else {
				const uint16_t v16 = clampU16(scaled);
				if (co.isBigEndian) {
					msg[b]     = (uint8_t)((v16 >> 8) & 0xFF);
					msg[b + 1] = (uint8_t)(v16 & 0xFF);
				} else {
					msg[b]     = (uint8_t)(v16 & 0xFF);
					msg[b + 1] = (uint8_t)((v16 >> 8) & 0xFF);
				}
				b += 2;
			}
		}
	}
}