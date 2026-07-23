/**
 * @file	can_rx.cpp
 *
 * CAN reception handling.  This file handles multiplexing incoming CAN frames as appropriate
 * to the subsystems that consume them.
 *
 * @date Mar 19, 2020
 * @author Matthew Kennedy, (c) 2020
 */

#include "pch.h"

#include "rusefi_lua.h"
#include "can_bench_test.h"
#include "bench_test.h"
#include "can_common.h"

#if EFI_CAN_SUPPORT

#include "can_rx.h"
#include "obd2.h"
#include "can_sensor.h"
#include "can_vss.h"
#include "rusefi_wideband.h"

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

/**
 * this build-in CAN sniffer is very basic but that's our CAN sniffer
 */
static void printPacket(const size_t busIndex, const CANRxFrame &rx) {
	// only print info if we're in can debug mode

	int id = CAN_ID(rx);

	if (CAN_ISX(rx)) {
		// print extended IDs in hex only
		efiPrintf("CAN%d RX: ID %07x DLC %d: %02x %02x %02x %02x %02x %02x %02x %02x",
				busIndex + 1,
				id,
				rx.DLC,
				rx.data8[0], rx.data8[1], rx.data8[2], rx.data8[3],
				rx.data8[4], rx.data8[5], rx.data8[6], rx.data8[7]);
	} else {
		// internet people use both hex and decimal to discuss packed IDs, for usability it's better to print both right here
		efiPrintf("CAN%d RX: ID %03x(%d) DLC %d: %02x %02x %02x %02x %02x %02x %02x %02x",
				busIndex + 1,
				id,	id, // once in hex, once in dec
				rx.DLC,
				rx.data8[0], rx.data8[1], rx.data8[2], rx.data8[3],
				rx.data8[4], rx.data8[5], rx.data8[6], rx.data8[7]);
	}
}

struct CanListenerTailSentinel : public CanListener {
	CanListenerTailSentinel()
		: CanListener(0)
	{
	}

	bool acceptFrame(const CANRxFrame&) const override {
		return false;
	}

	void decodeFrame(const CANRxFrame&, efitick_t) override {
		// nothing to do
	}
};

static CanListenerTailSentinel tailSentinel;
CanListener *canListeners_head = &tailSentinel;

void serviceCanSubscribers(const CANRxFrame &frame, efitick_t nowNt) {
	CanListener *current = canListeners_head;
	size_t iterationValidationCounter = 0;

	while (current) {
		current = current->processFrame(frame, nowNt);
		if (iterationValidationCounter++ > 239) {
		  criticalError("forever loop canListeners_head");
		  return;
		}
	}
}

void registerCanListener(CanListener& listener) {
	// If the listener already has a next, it's already registered
	if (!listener.hasNext()) {
		listener.setNext(canListeners_head);
		canListeners_head = &listener;
	}
}

void registerCanSensor(CanSensorBase& sensor) {
	registerCanListener(sensor);
	sensor.Register();
}

/*
 * TODO:
 *  - convert to CanListener
 *  - move to hw_layer/sensors/yaw_rate_sensor.cpp | accelerometer.cpp ?
 */

#define VAG_YAW_RATE_G_LAT 0x130
#define VAG_YAW_ACCEL_G_LONG 0x131

/* Bosch Acceleration Sensor MM5.10 quantizations */
#define MM5_10_RATE_QUANT			0.005
#define MM5_10_ACC_QUANT			0.0001274

/* Bosch Acceleration Sensor MM5.10 CAN IDs */
#define MM5_10_YAW_Y				0x174
#define MM5_10_ROLL_X				0x178
#define MM5_10_Z					0x17C

/* Mercedes pn: A 006 542 26 18 CAN IDs */
#define MM5_10_MB_YAW_Y_CANID		0x150
#define MM5_10_MB_ROLL_X_CANID		0x151

uint16_t getTwoBytesLsb(const CANRxFrame& frame, int offset) {
	return (frame.data8[offset + 1] << 8) + frame.data8[offset];
}

uint16_t getTwoBytesMsb(const CANRxFrame& frame, int offset) {
	return (frame.data8[offset] << 8) + frame.data8[offset + 1];
}

static int16_t getShiftedLSB_intel(const CANRxFrame& frame, int offset) {
	return getTwoBytesLsb(frame, offset) - 0x8000;
}

static void processCanRxImu_BoschM5_10_YawY(const CANRxFrame& frame) {
	float yaw = getShiftedLSB_intel(frame, 0);
	float accY = getShiftedLSB_intel(frame, 4);

	efiPrintf("CAN_rx MM5_10_YAW_Y %f %f", yaw, accY);
	engine->sensors.accelerometer.yawRate = yaw * MM5_10_RATE_QUANT;
	engine->sensors.accelerometer.lat = accY * MM5_10_ACC_QUANT;
}

static void processCanRxImu_BoschM5_10_RollX(const CANRxFrame& frame) {
	float accX = getShiftedLSB_intel(frame, 4);
	efiPrintf("CAN_rx MM5_10_ROLL_X %f", accX);

	engine->sensors.accelerometer.lon = accX * MM5_10_ACC_QUANT;
}

static void processCanRxImu_BoschM5_10_Z(const CANRxFrame& frame) {
	float accZ = getShiftedLSB_intel(frame, 4);
	efiPrintf("CAN_rx MM5_10_Z %f", accZ);
	engine->sensors.accelerometer.vert = accZ * MM5_10_ACC_QUANT;
}

static void processCanRxImu(const CANRxFrame& frame) {
/*
	if (CAN_SID(frame) == 0x130) {
		float a = getShiftedLSB_intel(frame, 0);
		float b = getShiftedLSB_intel(frame, 4);
		efiPrintf("CAN_rx 130 %f %f", a, b);
	}

	if (engineConfiguration->imuType == IMU_VAG) {
		if (CAN_SID(frame) == VAG_YAW_RATE_G_LAT) {
			efiPrintf("CAN_rx VAG_YAW_RATE_G_LAT");
		} else if (CAN_SID(frame) == VAG_YAW_ACCEL_G_LONG) {
			efiPrintf("CAN_rx VAG_YAW_ACCEL_G_LONG");
		}
	}
	*/

	if (engineConfiguration->imuType == IMU_MM5_10) {
		if (CAN_SID(frame) == MM5_10_YAW_Y) {
			processCanRxImu_BoschM5_10_YawY(frame);
		} else if (CAN_SID(frame) == MM5_10_ROLL_X) {
			processCanRxImu_BoschM5_10_RollX(frame);
		} else if (CAN_SID(frame) == MM5_10_Z) {
			processCanRxImu_BoschM5_10_Z(frame);
		}
	} else if (engineConfiguration->imuType == IMU_TYPE_MB_A0065422618) {
		if (CAN_SID(frame) == MM5_10_MB_YAW_Y_CANID) {
			processCanRxImu_BoschM5_10_YawY(frame);
		} else if (CAN_SID(frame) == MM5_10_MB_ROLL_X_CANID) {
			processCanRxImu_BoschM5_10_RollX(frame);
		}
	}
}

extern bool verboseRxCan;

PUBLIC_API_WEAK void boardProcessCanRxMessage(const size_t, const CANRxFrame &, efitick_t) { }

#if EFI_GPIO_HARDWARE
static void processCanInputPins(const size_t busIndex, const CANRxFrame& frame) {
	for (size_t i = 0; i < CAN_VIRTUAL_INPUT_PINS_COUNT; i++) {
		const auto& inputConf = engineConfiguration->canVirtualInputs[i];

		if (CAN_SID(frame) != parseCanId(inputConf.id)) continue;

		// Bounds check byte index
		if (inputConf.byte > 7) {
			firmwareError(ObdCode::OBD_PCM_Processor_Fault, "invalid CAN virtual byte index %u", inputConf.byte);
			continue;
		}

		bool value = (frame.data8[inputConf.byte] >> inputConf.bitOffset) & 0x01;

		setCanVirtualInput(i, value);
	}
}

static void processCanAnalogInputPins(const size_t busIndex, const CANRxFrame& frame) {
    for (size_t i = 0; i < CAN_VIRTUAL_INPUT_PINS_COUNT; i++) {
        const auto& cfg = engineConfiguration->canAnalogInputs[i];
        if (CAN_SID(frame) != parseCanId(cfg.id)) continue;

        const uint8_t needed = cfg.is16bit ? 2u : 1u;
        if (cfg.byte > (uint8_t)(8 - needed)) {
            firmwareError(ObdCode::OBD_PCM_Processor_Fault, "invalid CAN analog byte index %u", cfg.byte);
            continue;
        }

        // Prevent division by zero
        if (cfg.divider == 0) {
            firmwareError(ObdCode::OBD_PCM_Processor_Fault, "invalid CAN analog divider 0 for input %u", i);
            continue;
        }

        uint16_t raw;
		if (cfg.is16bit) {
			const uint8_t b0 = frame.data8[cfg.byte];
			const uint8_t b1 = frame.data8[cfg.byte + 1];
			const uint16_t word = cfg.isBigEndian
				? (static_cast<uint16_t>(b0) << 8) | b1
				: (static_cast<uint16_t>(b1) << 8) | b0;

			raw = (uint16_t)(((uint32_t)word * ADC_MAX_VALUE + 32767u) / 65535u);
		} else {
			raw = (uint16_t)(((uint32_t)frame.data8[cfg.byte] * ADC_MAX_VALUE + 127u) / 255u);
		}

        //const int scaled = int(raw * cfg.multiplier + float(cfg.offset));
		const uint32_t num = (uint32_t)raw * (uint32_t)cfg.multiplier;
		const uint32_t scaledRounded = (num + (uint32_t)(cfg.divider / 2u)) / (uint32_t)cfg.divider;
		const int scaled = (int)scaledRounded + (int)cfg.offset;
        setCanAnalogInput(i, scaled);
    }
}

#endif

void processCanRxMessage(const size_t busIndex, const CANRxFrame &frame, efitick_t nowNt) {
	if ((engineConfiguration->verboseCan && busIndex == 0) || verboseRxCan) {
		printPacket(busIndex, frame);
	} else if (engineConfiguration->verboseCan2 && busIndex == 1) {
		printPacket(busIndex, frame);
	}

	boardProcessCanRxMessage(busIndex, frame, nowNt);

    // see AemXSeriesWideband as an example of CanSensorBase/CanListener
	serviceCanSubscribers(frame, nowNt);

	// todo: convert to CanListener or not?
	//Vss is configurable, should we handle it here:
	processCanRxVss(frame, nowNt);

	if (!engineConfiguration->useSpiImu) {
		// todo: convert to CanListener or not?
		processCanRxImu(frame);
	}

	processCanQcBenchTest(frame);
	processCanEcuControl(frame);
	
	if (engineConfiguration->canNbcType == CAN_BUS_BMW_E46)
	{
		if (CAN_SID(frame) == 0x615)
		{
			engine->engineState.lua.acRequestState = (frame.data8[0] & (1 << 6)) != 0;
		}
		if (CAN_SID(frame) == 0x153)
		{
			engine->outputChannels.ascReduction = (0xFF - frame.data8[3]) * 0.00390625;
		}
	}

	processLuaCan(busIndex, frame);
	
	#if EFI_GPIO_HARDWARE
		processCanInputPins(busIndex, frame);
		processCanAnalogInputPins(busIndex, frame);
	#endif

	{
		obdOnCanPacketRx(frame, busIndex);
	}

#if EFI_ENGINE_CONTROL
	if (CAN_EID(frame) == GDI4_BASE_ADDRESS && frame.data8[7] == GDI4_MAGIC) {
//	    efiPrintf("CAN GDI4 says hi");
	    getLimpManager()->externalGdiCanBusComms.reset();
	}
#endif // EFI_ENGINE_CONTROL

	handleWidebandCan(frame);
#if EFI_USE_OPENBLT
#include "openblt/efi_blt_ids.h"
	if ((CAN_SID(frame) == BOOT_COM_CAN_RX_MSG_ID) && (frame.DLC == 2)) {
		/* TODO: gracefull shutdown? */
		if (((busIndex == 0) && (engineConfiguration->canOpenBLT)) ||
			((busIndex == 1) && (engineConfiguration->can2OpenBLT))) {
			jump_to_openblt();
		}
	}
#endif
}

#endif // EFI_CAN_SUPPORT
