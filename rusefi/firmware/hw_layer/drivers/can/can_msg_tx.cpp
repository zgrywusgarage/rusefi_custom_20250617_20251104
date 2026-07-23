/**
 * @file	can_msg_tx.cpp
 *
 * CAN message transmission
 *
 * @date Mar 13, 2020
 * @author Matthew Kennedy, (c) 2012-2020
 */

#include "pch.h"

#include "can_msg_tx.h"
#include "auto_generated_can_category.h"

#include "can.h"

#if EFI_SIMULATOR || EFI_UNIT_TEST
#include "fifo_buffer.h"
fifo_buffer<CANTxFrame, 1024> txCanBuffer;
#endif // EFI_SIMULATOR

#if EFI_CAN_SUPPORT
/*static*/ CANDriver* CanTxMessage::s_devices[2] = {nullptr, nullptr};

/*static*/ void CanTxMessage::setDevice(CANDriver* device1, CANDriver* device2) {
	s_devices[0] = device1;
	s_devices[1] = device2;
}

// CAN bus load tracking
static uint64_t canBusLoadBitsTotal[2] = {0, 0};  // Total bits transmitted per bus
static efitimems_t canBusLoadLastUpdateMs[2] = {0, 0};
static constexpr uint32_t CAN_BUS_LOAD_UPDATE_PERIOD_MS = 1000;  // Update every second

// Convert canBaudRate enum to actual baudrate in bits per second
static uint32_t getCanBaudRateBitsPerSecond(can_baudrate_e baudRateEnum, size_t busIndex) {
	// Get baudrate from config (default to bus 0's config, or bus 1's can2BaudRate)
	can_baudrate_e configBaudRate = (busIndex == 0) ? 
		engineConfiguration->canBaudRate : 
		engineConfiguration->can2BaudRate;
	
	switch (configBaudRate) {
		case can_baudrate_e_B33KBPS: return 33330;
		case can_baudrate_e_B50KBPS: return 50000;
		case can_baudrate_e_B83KBPS: return 83330;
		case can_baudrate_e_B100KBPS: return 100000;
		case can_baudrate_e_B125KBPS: return 125000;
		case can_baudrate_e_B250KBPS: return 250000;
		case can_baudrate_e_B500KBPS: return 500000;
		case can_baudrate_e_B1MBPS: return 1000000;
		default: return 500000;  // Default to 500kbps
	}
}

// Calculate CAN frame bits including overhead and bit stuffing
static uint32_t calculateCanFrameBits(uint8_t dlc, bool isExtended) {
	// CAN frame structure:
	// Standard: 1 (SOF) + 11 (ID) + 1 (RTR) + 1 (IDE) + 1 (r0) + 4 (DLC) + 0-64 (data) + 15 (CRC) + 
	//           1 (CRC delim) + 1 (ACK) + 1 (ACK delim) + 7 (EOF) + 3 (IFS) = ~47 + data bits
	// Extended: 1 (SOF) + 29 (ID) + 1 (RTR) + 1 (IDE) + 2 (r0/r1) + 4 (DLC) + 0-64 (data) + 15 (CRC) +
	//           1 (CRC delim) + 1 (ACK) + 1 (ACK delim) + 7 (EOF) + 3 (IFS) = ~66 + data bits
	// Bit stuffing adds ~20% overhead worst case, average ~10%
	// Simplified: base overhead + data bytes * 10 bits (accounts for stuffing)
	uint32_t baseBits = isExtended ? 66 : 47;
	uint32_t dataBits = dlc * 10;  // 8 data bits + stuffing overhead
	return baseBits + dataBits;
}

// Update CAN bus load calculation (TX or RX)
void updateCanBusLoadRxTx(size_t busIndex, uint8_t dlc, bool isExtended) {
	efitimems_t nowMs = getTimeNowMs();
	
	// Initialize timestamp on first use
	if (canBusLoadLastUpdateMs[busIndex] == 0) {
		canBusLoadLastUpdateMs[busIndex] = nowMs;
		return;  // Skip first frame, start counting from next one
	}
	
	// Add bits for this frame
	uint32_t frameBits = calculateCanFrameBits(dlc, isExtended);
	canBusLoadBitsTotal[busIndex] += frameBits;
	
	// Update load percentage every second
	if (nowMs - canBusLoadLastUpdateMs[busIndex] >= CAN_BUS_LOAD_UPDATE_PERIOD_MS) {
		uint32_t baudrateBps = getCanBaudRateBitsPerSecond(engineConfiguration->canBaudRate, busIndex);
		
		// Calculate load: (bits transmitted + received in last second) / (baudrate) * 100
		// canBusLoadBitsTotal is accumulated over the period (includes both TX and RX)
		float loadPercent = (float)canBusLoadBitsTotal[busIndex] / (float)baudrateBps * 100.0f;
		
		// Clamp to 0-100% and convert to uint8_t
		uint8_t loadPercentU8 = 0;
		if (loadPercent > 100.0f) {
			loadPercentU8 = 100;
		} else if (loadPercent > 0.0f) {
			loadPercentU8 = (uint8_t)(loadPercent + 0.5f);  // Round to nearest
		}
		
		// Update output channel (only bus 0 for now, could extend to bus 1)
		if (busIndex == 0) {
			engine->outputChannels.canBusLoad = loadPercentU8;
		}
		
		// Reset for next period
		canBusLoadBitsTotal[busIndex] = 0;
		canBusLoadLastUpdateMs[busIndex] = nowMs;
	}
}
#endif // EFI_CAN_SUPPORT

CanTxMessage::CanTxMessage(CanCategory p_category, uint32_t eid, uint8_t dlc, size_t bus, bool isExtended) {
    category = p_category;
#if HAS_CAN_FRAME
#ifndef STM32H7XX
	// ST bxCAN device
	m_frame.IDE = isExtended ? CAN_IDE_EXT : CAN_IDE_STD;
	m_frame.RTR = CAN_RTR_DATA;
#else /* if STM32H7XX */
	// Bosch M_CAN FDCAN device
	m_frame.common.XTD = isExtended;
	m_frame.common.RTR = 0;
#endif

	if (isExtended) {
		CAN_EID(m_frame) = eid;
	} else {
	    if (eid >= 0x800) {
	        criticalError("Looks like extended CAN ID %x %s", eid, getCanCategory(category));
	        return;
	    }
		CAN_SID(m_frame) = eid;
	}

	setDlc(dlc);

	setBus(bus);

	setArrayValues(m_frame.data8, 0);
#endif // HAS_CAN_FRAME
}

CanTxMessage::~CanTxMessage() {
#if EFI_SIMULATOR || EFI_UNIT_TEST
	txCanBuffer.put(m_frame);

#if EFI_UNIT_TEST
	printf("%s Sending CAN%d message: ID=%x/l=%x %x %x %x %x %x %x %x %x \n",
		   getCanCategory(category),
		   busIndex + 1,
#ifndef STM32H7XX
		   (unsigned int)((m_frame.IDE == CAN_IDE_EXT) ? CAN_EID(m_frame) : CAN_SID(m_frame)),
#else
		   (unsigned int)(m_frame.common.XTD ? CAN_EID(m_frame) : CAN_SID(m_frame)),
#endif
		   m_frame.DLC,
		   m_frame.data8[0], m_frame.data8[1],
		   m_frame.data8[2], m_frame.data8[3],
		   m_frame.data8[4], m_frame.data8[5],
		   m_frame.data8[6], m_frame.data8[7]);
#endif
#endif // EFI_SIMULATOR

#if EFI_CAN_SUPPORT
	ScopePerf pc(PE::CanDriverTx);

	if (!engine->allowCanTx) {
		return;
	}

	auto device = s_devices[busIndex];
	if (!device) {
		criticalError("Send: CAN%d device not configured %s %x", busIndex + 1, getCanCategory(category),
#ifndef STM32H7XX
		   (unsigned int)((m_frame.IDE == CAN_IDE_EXT) ? CAN_EID(m_frame) : CAN_SID(m_frame))
#else
		   (unsigned int)(m_frame.common.XTD ? CAN_EID(m_frame) : CAN_SID(m_frame))
#endif
			);
		return;
	}

	bool verboseCan0 = engineConfiguration->verboseCan && busIndex == 0;
	bool verboseCan1 = engineConfiguration->verboseCan2 && busIndex == 1;

	if (verboseCan0 || verboseCan1) {
		efiPrintf("%s Sending CAN%d message: ID=%x/l=%x %x %x %x %x %x %x %x %x",
				getCanCategory(category),
				busIndex + 1,
#ifndef STM32H7XX
				(unsigned int)((m_frame.IDE == CAN_IDE_EXT) ? CAN_EID(m_frame) : CAN_SID(m_frame)),
#else
				(unsigned int)(m_frame.common.XTD ? CAN_EID(m_frame) : CAN_SID(m_frame)),
#endif
				m_frame.DLC,
				m_frame.data8[0], m_frame.data8[1],
				m_frame.data8[2], m_frame.data8[3],
				m_frame.data8[4], m_frame.data8[5],
				m_frame.data8[6], m_frame.data8[7]);
	}

	// 100 ms timeout
	msg_t msg = canTransmit(device, CAN_ANY_MAILBOX, &m_frame, TIME_MS2I(100));
#if EFI_TUNER_STUDIO
	if (msg == MSG_OK) {
		engine->outputChannels.canWriteOk++;
		// Update bus load calculation for successful transmission
		updateCanBusLoadRxTx(busIndex, m_frame.DLC, 
#ifndef STM32H7XX
			(m_frame.IDE == CAN_IDE_EXT)
#else
			m_frame.common.XTD
#endif
		);
	} else {
		engine->outputChannels.canWriteNotOk++;
	}
#endif // EFI_TUNER_STUDIO
#endif /* EFI_CAN_SUPPORT */
}

#if HAS_CAN_FRAME
void CanTxMessage::setDlc(uint8_t dlc) {
	m_frame.DLC = dlc;
}

void CanTxMessage::setBus(size_t bus) {
	busIndex = bus;
}

// LSB Little-endian System, "Intel"
void CanTxMessage::setShortValue(uint16_t value, size_t offset) {
	m_frame.data8[offset] = value & 0xFF;
	m_frame.data8[offset + 1] = value >> 8;
}

// MOTOROLA order, MSB (Most Significant Byte/Big Endian) comes first.
void CanTxMessage::setShortValueMsb(uint16_t value, size_t offset) {
	m_frame.data8[offset] = value >> 8;
	m_frame.data8[offset + 1] = value & 0xFF;
}

void CanTxMessage::setBit(size_t byteIdx, size_t bitIdx) {
	m_frame.data8[byteIdx] |= 1 << bitIdx;
}

uint8_t& CanTxMessage::operator[](size_t index) {
	return m_frame.data8[index];
}
#endif // HAS_CAN_FRAME

