/**
 * @file	rusefi_enums.h
 * @brief	Fundamental rusEFI enumerable types live here
 *
 * This and few over headers are part of integration API between C/C++ and code generator for memory meta and java code.
 * TODO: move enums which should not be visible outside of the firmware out of 'integration API' headers like this one
 *
 * @note this file should probably not include any other files
 *
 * @date Jan 14, 2014
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#pragma once

#include <rusefi/true_false.h>
#include "efifeatures.h"
#include "obd_error_codes.h"
#include "engine_types.h"
#include "engine_type_e.h"
// we do not want to start the search for header from current folder so we use brackets here
// https://stackoverflow.com/questions/21593/what-is-the-difference-between-include-filename-and-include-filename
#include <rusefi_hw_enums.h>
#include "rusefi_hw_pin_mode.h"

#define PERCENT_MULT 100.0f
#define PERCENT_DIV 0.01f

/* diagnostic for brain pins
 * can be combination of few bits
 * defined as bit mask
 * PIN_UNKNOWN is reported for pins with no diagnostic support, like on-chip gpio
 */
typedef enum __attribute__ ((__packed__))
{
	PIN_OK = 0,
	PIN_OPEN = 0x01,
	PIN_SHORT_TO_GND = 0x02,
	PIN_SHORT_TO_BAT = 0x04,
	PIN_OVERLOAD =	0x08,
	PIN_DRIVER_OVERTEMP = 0x10,
	PIN_DRIVER_OFF = 0x20,
	PIN_UNKNOWN = 0x80
} brain_pin_diag_e;

// see also PWM_PHASE_MAX_WAVE_PER_PWM
// todo: better names?
enum class TriggerWheel : uint8_t {
	T_PRIMARY = 0,
	T_SECONDARY = 1,
};

typedef enum  __attribute__ ((__packed__)) {
	/**
	 * This mode is useful for troubleshooting and research - events are logged but no effects on phase synchronization
	 */
	VVT_INACTIVE = 0,

	/**
	 * Single tooth on the camshaft anywhere in the 720 degree cycle
	 */
	VVT_SINGLE_TOOTH = 1,
	/**
	 * Toyota 2JZ has three cam tooth. We pick one of these three tooth to synchronize based on the expected angle position of the event
	 */
	VVT_TOYOTA_3_TOOTH = 2,
	/**
	 * Mazda NB2 has three cam tooth. We synchronize based on gap ratio.
	 * @see TT_VVT_MIATA_NB
	 */
	VVT_MIATA_NB = 3,

	VVT_MITSUBISHI_4G69 = 4,

	/**
	 * @see TT_VVT_BOSCH_QUICK_START
	 */
	VVT_BOSCH_QUICK_START = 5,

	/**
	 * 1.8l Toyota 1ZZ-FE https://rusefi.com/forum/viewtopic.php?f=3&t=1735
	 * 4 minus one
	 */
	VVT_TOYOTA_4_1 = 6,

	VVT_FORD_ST170 = 7,

	VVT_BARRA_3_PLUS_1 = 8,

	VVT_NISSAN_VQ = 9,

	/**
	 * 4 equally spaced no way to sync
	 */
	VVT_HONDA_K_INTAKE = 10,

	VVT_NISSAN_MR = 11,

	VVT_MITSUBISHI_3A92 = 12,

	VVT_MAP_V_TWIN = 13,

  VVT_CHRYSLER_PHASER = 14,

	VVT_MAZDA_SKYACTIV = 15,

	/**
	 * 4 plus one
	 */
	VVT_HONDA_K_EXHAUST = 16,

	VVT_UNUSED_17 = 17,
	// also 4G92/93/94
	VVT_MITSUBISHI_4G63 = 18,

	VVT_FORD_COYOTE = 19,

  VVT_MITSUBISHI_6G72 = 20,

  VVT_HONDA_CBR_600 = 21,

  VVT_MAZDA_L = 22,

  VVT_DEV = 23,

  VVT_HR12DDR_IN = 24,

  VVT_CUSTOM_25 = 25,

  VVT_CUSTOM_26 = 26,

  VVT_TOYOTA_3TOOTH_UZ = 27,
} vvt_mode_e;

/**
 * This enum is used to select your desired Engine Load calculation algorithm
 */
typedef enum __attribute__ ((__packed__)) {
	/**
	 * Speed Density algorithm - Engine Load is a function of MAP, VE and target AFR
	 * http://articles.sae.org/8539/
	 */
	LM_SPEED_DENSITY = 0,

	/**
	 * MAF with a known kg/hour function
	 */
	LM_REAL_MAF = 1,

	LM_ALPHA_N = 2,

	LM_LUA = 3,

	// This mode is for unit testing only, so that tests don't have to rely on a particular real airmass mode
	LM_MOCK = 100,

} engine_load_mode_e;

typedef enum __attribute__ ((__packed__)) {
	DM_NONE = 0,
	DM_HD44780 = 1,
	DM_HD44780_OVER_PCF8574 = 2,


} display_mode_e;

typedef enum  __attribute__ ((__packed__)) {
	TL_AUTO = 0,
	TL_SEMI_AUTO = 1,
	TL_MANUAL = 2,
	TL_HALL = 3,

} tle8888_mode_e;

typedef enum __attribute__ ((__packed__)) {
	DWELL_2MS = 0,
	DWELL_4MS = 1,
	DWELL_8MS = 2,
	DWELL_16MS = 3,
	DWELL_32MS = 4,
	DWELL_64MS = 5,

} mc33810maxDwellTimer_e;

typedef enum __attribute__ ((__packed__)) {
	/**
	 * In auto mode we currently have some pid-like-but-not really PID logic which is trying
	 * to get idle RPM to desired value by dynamically adjusting idle valve position.
	 * TODO: convert to PID
	 */
	IM_AUTO = 0,
	/**
	 * Manual idle control is extremely simple: user just specifies desired idle valve position
	 * which could be adjusted according to current CLT
	 */
	IM_MANUAL = 1,

} idle_mode_e;

enum class SentEtbType : uint8_t {
	NONE = 0,
	GM_TYPE_1 = 1,
	FORD_TYPE_1 = 2,
	CUSTOM = 3,
};

enum class SentFuelHighPressureType : uint8_t {
	NONE = 0,
	GM_TYPE = 1,
};

enum class SentInput : uint8_t {
	NONE = 0,
	INPUT1 = 1,
	INPUT2 = 2,
	INPUT3 = 3,
	INPUT4 = 4,
	INPUT5 = 5,
	INPUT6 = 6,
	INPUT7 = 7
};

enum class CanGpioType : uint8_t {
	NONE = 0,
	DRT = 1,
	MS = 2,
};

enum class MsIoBoxId : uint8_t {
	OFF = 0,
	ID200 = 1,
	ID220 = 2,
	ID240 = 3
};

enum class MsIoBoxVss : uint8_t {
	OFF = 0,
	VR12 = 1,
	HALL34 = 2,
	ALL1234 = 3
};

enum class UiMode : uint8_t {
	FULL = 0,
	INSTALLATION = 1,
	TUNING = 2,
};

typedef enum __attribute__ ((__packed__)) {
	/**
	 * GND for logical OFF, VCC for logical ON
	 */
	OM_DEFAULT = 0,
	/**
	 * GND for logical ON, VCC for logical OFF
	 */
	OM_INVERTED = 1,
	/**
	 * logical OFF is floating, logical ON is GND
	 */
	OM_OPENDRAIN = 2,
	OM_OPENDRAIN_INVERTED = 3
} pin_output_mode_e;

typedef enum __attribute__ ((__packed__)) {
	PI_DEFAULT = 0,
	PI_PULLUP = 1,
	PI_PULLDOWN = 2,
	/**
	 * bit 2 is used as inverted flag, so skip one here
	 */
	PI_INVERTED_DEFAULT = 4,
	PI_INVERTED_PULLUP = 5,
	PI_INVERTED_PULLDOWN = 6
} pin_input_mode_e;

/**
 * @see getCycleDuration
 * @see getEngineCycle
 */
// todo: better enum name
typedef enum {
	OM_NONE = 0,
	/**
	 * 720 degree engine cycle but trigger is defined using a 360 cycle which is when repeated.
	 * For historical reasons we have a pretty weird approach where one crank trigger revolution is
	 * defined as if it's stretched to 720 degrees. See CRANK_MODE_MULTIPLIER
	 */
	FOUR_STROKE_CRANK_SENSOR = 1,
	/**
	 * 720 degree engine and trigger cycle
	 */
	FOUR_STROKE_CAM_SENSOR = 2,
	/**
	 * 360 degree cycle
	 */
	TWO_STROKE = 3,

	/**
	 * 720 degree engine cycle but trigger is defined using a 180 cycle which is when repeated three more times
	 * In other words, same pattern is repeated on the crank wheel twice.
	 */
	FOUR_STROKE_SYMMETRICAL_CRANK_SENSOR = 4,

	/**
	 * Same pattern repeated three times on crank wheel. Crazy, I know!
	 */
	FOUR_STROKE_THREE_TIMES_CRANK_SENSOR = 5,

	// Same pattern TWELVE TIMES on the crank wheel!
	// This usually means Honda, which often has a 12 tooth crank wheel or 24 tooth cam wheel
	// without a missing tooth, plus a single tooth cam channel to resolve the engine phase.
	FOUR_STROKE_TWELVE_TIMES_CRANK_SENSOR = 6,

	/**
	 * Same pattern repeated six times on crank wheel like 1995 Lamborghini Diablo
	 */
	FOUR_STROKE_SIX_TIMES_CRANK_SENSOR = 7,
} operation_mode_e;

/**
 * @brief Ignition Mode
 */
typedef enum __attribute__ ((__packed__)) {
	/**
	 * in this mode only SPARKOUT_1_OUTPUT is used
	 */
	IM_ONE_COIL = 0,
	/**
	 * in this mode we use as many coils as we have cylinders
	 */
	IM_INDIVIDUAL_COILS = 1,
	IM_WASTED_SPARK = 2,

	/**
	 * some v12 engines line BMW M70 and M73 run two distributors, one for each bank of cylinders
	 */
	IM_TWO_COILS = 3,

} ignition_mode_e;

/**
 * @see getNumberOfInjections
 */
typedef enum __attribute__ ((__packed__)) {
	/**
	 * each cylinder has it's own injector but they all works in parallel
	 */
	IM_SIMULTANEOUS = 0,
	/**
	 * each cylinder has it's own injector, each injector is wired separately
	 */
	IM_SEQUENTIAL = 1,
	/**
	 * each cylinder has it's own injector but these injectors work in pairs. Injectors could be wired in pairs or separately.
	 * Each pair is fired once per engine cycle
	 * todo: we might want to implement one additional mode where each pair of injectors is floating twice per engine cycle.
	 * todo: this could reduce phase offset from injection to stroke but would not work great for large injectors
	 */
	IM_BATCH = 2,
	/**
	 * only one injector located in throttle body
	 */
	IM_SINGLE_POINT = 3,

} injection_mode_e;

typedef enum __attribute__ ((__packed__)) {
	UART_NONE = 0,
	UART_DEVICE_1 = 1,
	UART_DEVICE_2 = 2,
	UART_DEVICE_3 = 3,
	UART_DEVICE_4 = 4,
} uart_device_e;

/**
 * See spi3mosiPin
 * See spi2MisoMode
 */
typedef enum __attribute__ ((__packed__)) {
	SPI_NONE = 0,
	SPI_DEVICE_1 = 1,
	SPI_DEVICE_2 = 2,
	SPI_DEVICE_3 = 3,
	SPI_DEVICE_4 = 4,
	SPI_DEVICE_5 = 5,
	SPI_DEVICE_6 = 6,
} spi_device_e;

#define SPI_TOTAL_COUNT 6

typedef enum __attribute__ ((__packed__)) {
	BMW_e46 = 0,
	W202 = 1,
	BMW_e90 = 2,
	NISSAN_350 = 3,
	HYUNDAI_PB = 4,
  HONDA_CIVIC9 = 5,
} can_vss_nbc_e;

/**
 * inertia measurement unit, yawn accelerometer
 * By the way both kinds of BOSCH use Housing : TE 1-967640-1, pins 144969-1 seal 967056-1 plug 967067-2
 */
typedef enum __attribute__ ((__packed__)) {
	IMU_NONE = 0,
	IMU_VAG = 1,
	/**
	 * f037000002
	 * https://github.com/rusefi/rusefi_documentation/blob/master/OEM-Docs/Bosch/Data%20Sheet_68903691_Acceleration_Sensor_MM5.10.pdf
	 */
	IMU_MM5_10 = 2,
	IMU_TYPE_3 = 3,
	IMU_TYPE_4 = 4,
	/**
	 * Mercedes pn: A 006 542 26 18
	 * Almost the same as BOSCH above, but XY only and different CAN IDs
	 */
	IMU_TYPE_MB_A0065422618 = 5,
} imu_type_e;

typedef enum __attribute__ ((__packed__)) {
	ES_BPSX_D1 = 0,
	/**
	 * same as innovate LC2
	 * 0v->7.35afr, 5v->22.39
	 */
	ES_Innovate_MTX_L = 1,
	/**
	 * Same as AEM
	 * 0v->10.0afr
	 * 5v->20.0afr
	 */
	ES_14Point7_Free = 2,

	ES_PLX = 4,

	ES_Custom = 5,

	ES_AEM = 6,

} ego_sensor_e;

typedef enum __attribute__ ((__packed__)) {
	MT_CUSTOM = 0,
	MT_DENSO183 = 1,
	/**
	 * 20 to 250 kPa (2.9 to 36.3 psi) 0.2 to 4.9 V OUTPUT
	 */
	MT_MPX4250 = 2,
	MT_HONDA3BAR = 3,
	MT_DODGE_NEON_2003 = 4,
	/**
	 * 22012AA090
	 */
	MT_SUBY_DENSO = 5,
	/**
	 * 16040749
	 */
	MT_GM_3_BAR = 6,

	/**
	 * 20 to 105 kPa (2.9 to 15.2 psi) 0.3 to 4.9 V Output
	 */
	MT_MPX4100 = 7,

	/**
	 * http://rusefi.com/forum/viewtopic.php?f=3&t=906&p=18976#p18976
	 * Toyota 89420-02010
	 */
	MT_TOYOTA_89420_02010 = 8,

	/**
	 * 20 to 250 kPa (2.9 to 36.3 psi) 0.25 to 4.875 OUTPUT
	 * More precise calibration data for new NXP sensor revisions MPX4250A and MPXA4250A.
	 * For an old Freescale MPX4250D use "MT_MPX4250".
	 * See https://www.nxp.com/docs/en/data-sheet/MPX4250A.pdf
	 */
	MT_MPX4250A = 9,


	/**
	 * Bosch 2.5 Bar TMap Map Sensor with IAT
	 * 20 kPa at 0.40V, 250 kPa at 4.65V
	 * 4 pin:
	 *    Pin 1 : Sensor Ground
	 *    Pin 2 : Temp Signal
	 *    Pin 3 : 5v
	 *    Pin 4 : Map Signal
	 * Volkswagen Passat B6
	 */

	MT_BOSCH_2_5 = 10,

	MT_MAZDA_1_BAR = 11,

	MT_GM_2_BAR = 12,

	MT_GM_1_BAR = 13,

	/**
	 * 4 bar
	 */
	MT_MPXH6400 = 14,
	/**
	 * 3 bar
	 */
	MT_MPXH6300 = 15,

} air_pressure_sensor_type_e;

typedef enum {
	REVERSE = -1,
	NEUTRAL = 0,
	GEAR_1 = 1,
	GEAR_2 = 2,
	GEAR_3 = 3,
	GEAR_4 = 4,

} gear_e;

typedef enum __attribute__ ((__packed__)) {
	CUSTOM = 0,
	Bosch0280218037 = 1,
	Bosch0280218004 = 2,
	DensoTODO = 3,

} maf_sensor_type_e;

typedef enum __attribute__ ((__packed__)) {
	/**
	 * This is the default mode in which ECU controls timing dynamically
	 */
	TM_DYNAMIC = 0,
	/**
	 * Fixed timing is useful while you are playing with a timing gun - you need to have fixed
	 * timing if you want to install your distributor at some specific angle
	 */
	TM_FIXED = 1,

} timing_mode_e;

/**
 * Net Body Computer types
 */
typedef enum __attribute__ ((__packed__)) {
	CAN_BUS_NBC_NONE = 0,
	CAN_BUS_NBC_FIAT = 1,
	CAN_BUS_NBC_VAG = 2,
	CAN_BUS_MAZDA_RX8 = 3,
	CAN_BUS_BMW_E46 = 4,
	CAN_BUS_W202_C180 = 5,
    CAN_BUS_BMW_E90 = 6,
	CAN_BUS_Haltech = 7,
	CAN_BUS_MQB = 8,
	CAN_BUS_NISSAN_VQ = 9,
	CAN_BUS_GENESIS_COUPE = 10,
	CAN_BUS_HONDA_K = 11,
	CAN_AIM_DASH = 12,
	CAN_BUS_MS_SIMPLE_BROADCAST = 13,

} can_nbc_e;

typedef enum __attribute__ ((__packed__)) {
	TCHARGE_MODE_RPM_TPS = 0,
	TCHARGE_MODE_AIR_INTERP = 1,
	TCHARGE_MODE_AIR_INTERP_TABLE = 2,

} tChargeMode_e;

typedef enum __attribute__ ((__packed__)) {
	INIT = 0,
	TPS_THRESHOLD = 1,
	RPM_DEAD_ZONE = 2,
	PID_VALUE = 4,
	PID_UPPER = 16,
	BLIP = 64,

} idle_state_e;

// todo: should this be just a boolean?
typedef enum __attribute__ ((__packed__)) {
	OPEN_LOOP = 0,
	CLOSED_LOOP = 1,

} boostType_e;

typedef enum __attribute__ ((__packed__)) {
	SWITCH_INPUT_LAUNCH = 0,
	CLUTCH_INPUT_LAUNCH = 1,
	ALWAYS_ACTIVE_LAUNCH = 2,
	STOP_INPUT_LAUNCH = 3,
} launchActivationMode_e;

typedef enum __attribute__ ((__packed__)) {
	TORQUE_REDUCTION_BUTTON = 0,
	LAUNCH_BUTTON = 1,
	TORQUE_REDUCTION_CLUTCH_DOWN_SWITCH = 2,
	TORQUE_REDUCTION_CLUTCH_UP_SWITCH = 3,
} torqueReductionActivationMode_e;

typedef enum __attribute__ ((__packed__)) {
	DIGITAL_SWITCH_INPUT = 0,
	LUA_GAUGE = 1,
} nitrous_arming_method_e;

typedef enum __attribute__ ((__packed__)) {
	LUA_GAUGE_1 = 0,
	LUA_GAUGE_2 = 1,
	LUA_GAUGE_3 = 2,
	LUA_GAUGE_4 = 3,
	LUA_GAUGE_5 = 4,
	LUA_GAUGE_6 = 5,
	LUA_GAUGE_7 = 6,
	LUA_GAUGE_8 = 7,
} lua_gauge_e;

typedef enum __attribute__ ((__packed__)) {
	LUA_GAUGE_LOWER_BOUND = 0,
	LUA_GAUGE_UPPER_BOUND = 1,
} lua_gauge_meaning_e;

typedef enum __attribute__ ((__packed__)) {
	SWITCH_INPUT_ANTILAG = 0,
	ALWAYS_ON_ANTILAG = 1,
} antiLagActivationMode_e;

typedef enum __attribute__ ((__packed__)) {
	GPPWM_Zero = 0,
	GPPWM_Tps = 1,
	GPPWM_Map = 2,
	GPPWM_Clt = 3,
	GPPWM_Iat = 4,
	GPPWM_FuelLoad = 5,
	GPPWM_IgnLoad = 6,
	GPPWM_AuxTemp1 = 7,
	GPPWM_AuxTemp2 = 8,
	GPPWM_AccelPedal = 9,
	GPPWM_Vbatt = 10,
	GPPWM_VVT_1I = 11,
	GPPWM_VVT_1E = 12,
	GPPWM_VVT_2I = 13,
	GPPWM_VVT_2E = 14,
	GPPWM_EthanolPercent = 15,
	GPPWM_AuxLinear1 = 16,
	GPPWM_AuxLinear2 = 17,
	GPPWM_GppwmOutput1 = 18,
	GPPWM_GppwmOutput2 = 19,
	GPPWM_GppwmOutput3 = 20,
	GPPWM_GppwmOutput4 = 21,
	GPPWM_LuaGauge1 = 22,
	GPPWM_LuaGauge2 = 23,
	GPPWM_Rpm = 24,
	GPPWM_DetectedGear = 25,
	GPPWM_BaroPressure = 26,
	GPPWM_Egt1 = 27,
	GPPWM_Egt2 = 28,
	GPPWM_AuxLinear3 = 29,
	GPPWM_AuxLinear4 = 30,
	GPPWM_VehicleSpeed = 31,
	GPPWM_OilPressure = 32,
	GPPWM_OilTemp = 33,
	GPPWM_FuelPressure = 34,
	GPPWM_ThrottleRatio = 35,
	GPPWM_ACState = 36,
	GPPWM_BoostTarget = 37,
	GPPWM_CanInput1 = 38,
	GPPWM_CanInput2 = 39,
	GPPWM_CanInput3 = 40,
	GPPWM_CanInput4 = 41,
	GPPWM_CanInput5 = 42,
	GPPWM_CanInput6 = 43,
	GPPWM_CanInput7 = 44,
	GPPWM_CanInput8 = 45,
	GPPWM_Mfl0 = 46,
	GPPWM_Mfl1 = 47,
	GPPWM_Mfl2 = 48,
	GPPWM_Mfl3 = 49,
	// remember to manually sync 'pwmAxisLabels' in tunerstudio.template.ini
	// todo: rename 'pwmAxisLabels' and maybe even gppwm_channel_e since we now use wider than just 'gppwm'?
} gppwm_channel_e;

typedef enum __attribute__ ((__packed__)) {
    CANCH_Zero = 0,
    CANCH_AcButtonState = 1,
    CANCH_AcPressure = 2,
    CANCH_AcState = 3,
    CANCH_AcceleratorPedal = 4,
    CANCH_AcceleratorPedalPrimary = 5,
    CANCH_AcceleratorPedalSecondary = 6,
    CANCH_Afr = 7,
    CANCH_Afr2 = 8,
    CANCH_AmbientTemperature = 9,
    CANCH_AntilagTriggered = 10,
    CANCH_ASCReduction = 11,
    CANCH_AuxAnalog1 = 12,
    CANCH_AuxAnalog2 = 13,
    CANCH_AuxAnalog3 = 14,
    CANCH_AuxAnalog4 = 15,
    CANCH_AuxAnalog5 = 16,
    CANCH_AuxAnalog6 = 17,
    CANCH_AuxAnalog7 = 18,
    CANCH_AuxAnalog8 = 19,
    CANCH_AuxLinear1 = 20,
    CANCH_AuxLinear2 = 21,
    CANCH_AuxLinear3 = 22,
    CANCH_AuxLinear4 = 23,
    CANCH_AuxSpeed1 = 24,
    CANCH_AuxSpeed2 = 25,
    CANCH_AuxTemp1 = 26,
    CANCH_AuxTemp2 = 27,
    CANCH_BaroPressure = 28,
    CANCH_BatteryVoltage = 29,
    CANCH_BitBuilder1 = 30,
    CANCH_BitBuilder2 = 31,
    CANCH_BitBuilder3 = 32,
    CANCH_BitBuilder4 = 33,
    CANCH_BitBuilder5 = 34,
    CANCH_BitBuilder6 = 35,
    CANCH_BitBuilder7 = 36,
    CANCH_BitBuilder8 = 37,
    CANCH_BoostControlTarget = 38,
    CANCH_BoostOutput = 39,
    CANCH_BrakePedalState = 40,
    CANCH_CanSwitch1 = 41,
    CANCH_CanSwitch2 = 42,
    CANCH_CanSwitch3 = 43,
    CANCH_CanSwitch4 = 44,
    CANCH_CanSwitch5 = 45,
    CANCH_CanSwitch6 = 46,
    CANCH_CanSwitch7 = 47,
    CANCH_CanSwitch8 = 48,
    CANCH_Clt = 49,
    CANCH_ClutchDownState = 50,
    CANCH_ClutchUpState = 51,
    CANCH_CoilDutyCycle = 52,
    CANCH_CompressorDischargePressure = 53,
    CANCH_CompressorDischargeTemperature = 54,
    CANCH_DetectedGear = 55,
    CANCH_DfcoActive = 56,
    CANCH_DriverThrottleIntent = 57,
    CANCH_Egt1 = 58,
    CANCH_Egt2 = 59,
    CANCH_Egt3 = 60,
    CANCH_Egt4 = 61,
    CANCH_Egt5 = 62,
    CANCH_Egt6 = 63,
    CANCH_Egt7 = 64,
    CANCH_Egt8 = 65,
    CANCH_EngineRunTime = 66,
    CANCH_Etb1Duty = 67,
    CANCH_Etb1Target = 68,
    CANCH_Etb2Target = 69,
    CANCH_EthanolPercent = 70,
    CANCH_FuelCutReason = 71,
    CANCH_FuelFlowRate = 72,
    CANCH_FuelLevel = 73,
    CANCH_FuelLoad = 74,
    CANCH_FuelPressure = 75,
    CANCH_FuelPressureDelta = 76,
    CANCH_FuelPressureHigh = 77,
    CANCH_FuelPressureLow = 78,
    CANCH_FuelTemperature = 79,
    CANCH_GppwmOutput1 = 80,
    CANCH_GppwmOutput2 = 81,
    CANCH_GppwmOutput3 = 82,
    CANCH_GppwmOutput4 = 83,
    CANCH_Iat = 84,
    CANCH_IdlePosition = 85,
    CANCH_IdleTarget = 86,
    CANCH_IgnitionAdvance = 87,
    CANCH_IgnitionLoad = 88,
    CANCH_InjectionPulseWidth = 89,
    CANCH_InjectionPulseWidthStage2 = 90,
    CANCH_InjectorDutyCycle = 91,
    CANCH_InjectorDutyCycleStage2 = 92,
    CANCH_KnockCount = 93,
    CANCH_KnockCyl1 = 94,
    CANCH_KnockCyl2 = 95,
    CANCH_KnockCyl3 = 96,
    CANCH_KnockCyl4 = 97,
    CANCH_KnockCyl5 = 98,
    CANCH_KnockCyl6 = 99,
    CANCH_KnockCyl7 = 100,
    CANCH_KnockCyl8 = 101,
    CANCH_KnockCyl9 = 102,
    CANCH_KnockCyl10 = 103,
    CANCH_KnockCyl11 = 104,
    CANCH_KnockCyl12 = 105,
    CANCH_KnockLevel = 106,
    CANCH_KnockThreshold = 107,
    CANCH_Lambda1 = 108,
    CANCH_Lambda2 = 109,
    CANCH_LaunchTriggered = 110,
    CANCH_LogicOutput1 = 111,
    CANCH_LogicOutput2 = 112,
    CANCH_LogicOutput3 = 113,
    CANCH_LogicOutput4 = 114,
    CANCH_LogicOutput5 = 115,
    CANCH_LogicOutput6 = 116,
    CANCH_LogicOutput7 = 117,
    CANCH_LogicOutput8 = 118,
    CANCH_LogicOutput9 = 119,
    CANCH_LogicOutput10 = 120,
    CANCH_LuaGauge1 = 121,
    CANCH_LuaGauge2 = 122,
    CANCH_LuaGauge3 = 123,
    CANCH_LuaGauge4 = 124,
    CANCH_LuaGauge5 = 125,
    CANCH_LuaGauge6 = 126,
    CANCH_LuaGauge7 = 127,
    CANCH_LuaGauge8 = 128,
    CANCH_Maf = 129,
    CANCH_Maf2 = 130,
    CANCH_Map = 131,
    CANCH_Map2 = 132,
    CANCH_MathChannel1 = 133,
    CANCH_MathChannel2 = 134,
    CANCH_MathChannel3 = 135,
    CANCH_MathChannel4 = 136,
    CANCH_MathChannel5 = 137,
    CANCH_MathChannel6 = 138,
    CANCH_MathChannel7 = 139,
    CANCH_MathChannel8 = 140,
    CANCH_McuTemperature = 141,
    CANCH_MflIo = 142,
    CANCH_MflMinus = 143,
    CANCH_MflOn = 144,
    CANCH_MflPlus = 145,
    CANCH_OilPressure = 146,
    CANCH_OilTemp = 147,
    CANCH_RawAcPressureV = 148,
    CANCH_RawAfrV = 149,
    CANCH_RawAmbientTempV = 150,
    CANCH_RawAuxTemp1V = 151,
    CANCH_RawAuxTemp2V = 152,
    CANCH_RawBatteryV = 153,
    CANCH_RawCltV = 154,
    CANCH_RawFuelLevelV = 155,
    CANCH_RawIatV = 156,
    CANCH_RawIdlePositionSensorV = 157,
    CANCH_RawMafV = 158,
    CANCH_RawMaf2V = 159,
    CANCH_RawMapV = 160,
    CANCH_RawOilPressureV = 161,
    CANCH_RawPpsPrimaryV = 162,
    CANCH_RawPpsSecondaryV = 163,
    CANCH_RawTps1PrimaryV = 164,
    CANCH_RawTps1SecondaryV = 165,
    CANCH_RawTps2PrimaryV = 166,
    CANCH_RawTps2SecondaryV = 167,
    CANCH_RawWastegatePositionV = 168,
    CANCH_Rpm = 169,
    CANCH_Seconds = 170,
    CANCH_SparkCutReason = 171,
    CANCH_TargetAfr = 172,
    CANCH_TargetLambda = 173,
    CANCH_ThrottleEffectiveAreaOpening = 174,
    CANCH_ThrottleInletPressure = 175,
    CANCH_ThrottlePressureRatio = 176,
    CANCH_TotalSparkCut = 177,
    CANCH_Tps1 = 178,
    CANCH_Tps1Primary = 179,
    CANCH_Tps1Secondary = 180,
    CANCH_Tps2 = 181,
    CANCH_Tps2Primary = 182,
    CANCH_Tps2Secondary = 183,
    CANCH_TurbochargerSpeed = 184,
    CANCH_UserTable1 = 185,
    CANCH_UserTable2 = 186,
    CANCH_UserTable3 = 187,
    CANCH_UserTable4 = 188,
    CANCH_VECurrent = 189,
    CANCH_VehicleSpeed = 190,
    CANCH_VehicleSpeedFrontLeft = 191,
    CANCH_VehicleSpeedFrontRight = 192,
    CANCH_VehicleSpeedRearLeft = 193,
    CANCH_VehicleSpeedRearRight = 194,
    CANCH_VirtualDynoHp = 195,
    CANCH_VirtualDynoTorque = 196,
    CANCH_Vvt1ExActual = 197,
    CANCH_Vvt1ExTarget = 198,
    CANCH_Vvt1InActual = 199,
    CANCH_Vvt1InTarget = 200,
    CANCH_Vvt2ExActual = 201,
    CANCH_Vvt2ExTarget = 202,
    CANCH_Vvt2InActual = 203,
    CANCH_Vvt2InTarget = 204,
    CANCH_WastegatePosition = 205,
    CANCH_WheelSlipRatio = 206
} can_channel_e;

typedef enum __attribute__ ((__packed__)) {
	UTA_None = 0,
	UTA_FuelAdder = 1,
	UTA_FuelMultiplier = 2,
	UTA_LambdaTargetAdder = 3,
	UTA_LambdaTargetMultiplier = 4,
	UTA_IgnitionAdder = 5,
	UTA_IgnitionMultiplier = 6,
	UTA_SparkCutRatioSoft = 7,
	UTA_SparkCutRatioHard = 8,
	UTA_BoostOpenLoopAdder = 9,
	UTA_BoostOpenLoopMultiplier = 10,
	UTA_BoostClosedLoopTargetAdder = 11,
	UTA_BoostClosedLoopTargetMultiplier = 12,
	UTA_EtbPedalTargetAdder = 13,
	UTA_EtbPedalTargetMultiplier = 14,
	UTA_IdleOpenLoopAdder = 15,
	UTA_IdleOpenLoopMultiplier = 16,
	UTA_IdleClosedLoopTargetAdder = 17,
	UTA_IdleClosedLoopTargetMultiplier = 18,
} user_table_action_e;

typedef enum __attribute__ ((__packed__)) {
	B33KBPS = 0, // 33.33kbps
	B50KBPS = 1, // 50kbps
	B83KBPS = 2, // 83.33kbps
	B100KBPS = 3, // 100kbps
	B125KBPS = 4, // 125kbps
	B250KBPS = 5, // 250kbps
	B500KBPS = 6, // 500kbps
	B1MBPS = 7, // 1Mbps
} can_baudrate_e;

typedef enum __attribute__ ((__packed__)) {
	RUSEFI = 0,
	AEM = 1,
	DISABLED = 2
} can_wbo_type_e;

typedef enum __attribute__ ((__packed__)) {
	WBO_RE_IDLE	= 0,
	WBO_RE_DONE = 1,
	WBO_RE_BUSY = 2,
	WBO_RE_FAILED = 3
} can_wbo_re_status_e;

typedef enum __attribute__ ((__packed__)) {
	GPPWM_GreaterThan = 0,
	GPPWM_LessThan = 1,
} gppwm_compare_mode_e;

typedef enum __attribute__ ((__packed__)) {
	VE_None = 0,
	VE_MAP = 1,
	VE_TPS = 2,
} ve_override_e;

typedef enum __attribute__ ((__packed__)) {
	AFR_None = 0,
	AFR_MAP = 1,
	AFR_Tps = 2,
	AFR_AccPedal = 3,
	AFR_CylFilling = 4,
} load_override_e;

typedef enum __attribute__ ((__packed__)) {
	DC_None = 0,
	DC_Throttle1 = 1,
	DC_Throttle2 = 2,
	// this is about SINGLE DC-motor idle valve like 90s volkswagen/earlier M111 engines
	// NOT to be used in dual H-bridge stepper control
	DC_IdleValve = 3,
	DC_Wastegate = 4,
} dc_function_e;

typedef enum __attribute__ ((__packed__)) {
	STEPPER_FULL = 0,
	STEPPER_HALF = 2,
	STEPPER_FOURTH = 4,
	STEPPER_EIGHTH = 8,
} stepper_num_micro_steps_e;

typedef enum __attribute__ ((__packed__)) {
	IPT_Low = 0,
	IPT_High = 1,
} injector_pressure_type_e;

typedef enum __attribute__ ((__packed__)) {
	ICM_None = 0,
	ICM_FixedRailPressure = 1,
	ICM_SensedRailPressure = 2,
  	ICM_HPFP_Manual_Compensation = 3,
} injector_compensation_mode_e;

typedef enum __attribute__ ((__packed__)) {
	FPM_Absolute = 0,
	FPM_Gauge = 1,
	FPM_Differential = 2,
} fuel_pressure_sensor_mode_e;

typedef enum __attribute__ ((__packed__)) {
	INJ_None = 0,
	INJ_PolynomialAdder = 1,
	INJ_FordModel = 2,
} InjectorNonlinearMode;

typedef enum __attribute__ ((__packed__)) {
    HPFP_CAM_NONE = 0,
    HPFP_CAM_IN1 = 1,
    HPFP_CAM_EX1 = 2,
    HPFP_CAM_IN2 = 3,
    HPFP_CAM_EX2 = 4,
} hpfp_cam_e;

typedef enum __attribute__((__packed__)) {
    DLC1 = 0,
    DLC2 = 1,
    DLC3 = 2,
    DLC4 = 3,
    DLC5 = 4,
    DLC6 = 5,
    DLC7 = 6,
    DLC8 = 7,
} can_outputs_dlc_e;

typedef enum __attribute__((__packed__)) {
    Rate1000ms = 0,  // 1 Hz
    Rate500ms  = 1,  // 2 Hz
    Rate250ms  = 2,  // 4 Hz
    Rate200ms  = 3,  // 5 Hz
    Rate100ms  = 4,  // 10 Hz
    Rate50ms   = 5,  // 20 Hz
    Rate20ms   = 6,  // 50 Hz
    Rate10ms   = 7,  // 100 Hz
    Rate5ms    = 8,  // 200 Hz
} can_outputs_rate_e;

typedef enum __attribute__((__packed__)) {
    CanOutput_Fixed8   = 0,  // Fixed 8-bit
    CanOutput_Fixed16  = 1,  // Fixed 16-bit
    CanOutput_Var8     = 2,  // Variable 8-bit
    CanOutput_Var16    = 3,  // Variable 16-bit
} can_outputs_type_e;

typedef enum __attribute__ ((__packed__)) {
    LOGIC_1                          = 0,
    LOGIC_1or2                       = 1,
    LOGIC_1and2                      = 2,
    LOGIC_1set_2reset                = 3,
    LOGIC_1or2or3                    = 4,
    LOGIC_1and2or3                   = 5,
    LOGIC_1or2_and3                  = 6,
    LOGIC_1and2and3                  = 7,
    LOGIC_1or2or3or4                 = 8,
    LOGIC_1and2or3or4                = 9,
    LOGIC_1and2and3and4              = 10,
    LOGIC_1or2_and3and4              = 11,
    LOGIC_1or2or3_and4               = 12,
    LOGIC_1or2or3or4or5              = 13,
    LOGIC_1and2and3and4and5          = 14,
    LOGIC_1or2or3or4_and5            = 15
} logic_output_logic_e;

typedef enum __attribute__ ((__packed__)) {
    FLASH_Off       = 0,
    FLASH_Slow      = 1,  // 1 Hz
    FLASH_Fast      = 2,  // 5 Hz
    FLASH_VeryFast  = 3   // 10 Hz
} output_flash_e;

typedef enum __attribute__ ((__packed__)) {
    ACTION_None                  = 0,
    ACTION_TurnOffEngine         = 1,
    ACTION_CutFuel               = 2,
    ACTION_CutIgnition           = 3,
    ACTION_CutFuelAndSpark       = 4,
    ACTION_LimitRpm              = 5
} logic_output_action_e;

typedef enum __attribute__ ((__packed__)) {
    CMP_Equal_Value             = 0,
    CMP_NotEqual_Value          = 1,
    CMP_GreaterThan_Value       = 2,
    CMP_LessThan_Value          = 3,
    CMP_GreaterOrEqual_Value    = 4,
    CMP_LessOrEqual_Value       = 5,
    CMP_Equal_Var               = 6,
    CMP_NotEqual_Var            = 7,
    CMP_GreaterThan_Var         = 8,
    CMP_LessThan_Var            = 9,
    CMP_GreaterOrEqual_Var      = 10,
    CMP_LessOrEqual_Var         = 11
} comparison_operator_e;

typedef enum __attribute__ ((__packed__)) {
    MATH_None = 0,
    MATH_Abs = 1,                    // abs(1)
    MATH_Add = 2,                    // 1+2
    MATH_Sub = 3,                    // 1-2
    MATH_Mult = 4,                   // 1*2
    MATH_Div = 5,                    // 1/2
    MATH_Min = 6,                    // min(1,2)
    MATH_Max = 7,                    // max(1,2)
    MATH_Add3 = 8,                   // 1+2+3
    MATH_MultAdd = 9,                // (1*2)+3
    MATH_MultDiv = 10,               // (1*2)/3
    MATH_SubMult = 11,               // (1-2)*3
    MATH_Add4 = 12,                  // 1+2+3+4
    MATH_Mult3Div = 13,              // (1*2*3)/4
    MATH_MultDivMult = 14,           // (1*2)/(3*4)
    MATH_AddDivAdd = 15,             // ((1+2)/3)+4
    MATH_DivAddMult = 16,            // ((1/2)+3)*4
    MATH_Add5 = 17,                  // 1+2+3+4+5
    MATH_MultAddDivAdd = 18,         // (1*2+3)/4+5
    MATH_AddDivMultAdd = 19,         // (1+2)/(3*4)+5
    MATH_MultDivMultMult = 20,       // ((1*2)/(3*4))*5
    MATH_Avg = 21                    // (1+2+3+4+5)/5
} math_function_e;

#if __cplusplus
#include <cstdint>

enum class TsCalMode : uint8_t {
	None = 0,
	Tps1Max = 1,
	Tps1Min = 2,
	EtbKp = 3,
	EtbKi = 4,
	EtbKd = 5,
	Tps1SecondaryMax = 6,
	Tps1SecondaryMin = 7,
	Tps2Max = 8,
	Tps2Min = 9,
	Tps2SecondaryMax = 10,
	Tps2SecondaryMin = 11,
	PedalMin = 12,
	PedalMax = 13,
	EwgPosMax = 14,
	EwgPosMin = 15,
};

enum class GearControllerMode : uint8_t {
	None = 0,
	ButtonShift = 1,
	Automatic = 2,
	Generic = 3,
};

enum class TransmissionControllerMode : uint8_t {
	None = 0,
	SimpleTransmissionController = 1,
	Generic4 = 2,
	Gm4l6x = 3,
};

enum class InjectionTimingMode : uint8_t {
	End = 0,
	Start = 1,
	Center = 2,
};

enum class SelectedGear : uint8_t {
	Invalid = 0,
	ManualPlus = 1,
	ManualMinus = 2,
	Park = 3,
	Reverse = 4,
	Neutral = 5,
	Drive = 6,
	Manual = 7,
	Manual3 = 8,
	Manual2 = 9,
	Manual1 = 10,
	Low = 11,
};

#define SC_Exhaust_First 1

#endif // __cplusplus
