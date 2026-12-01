#if defined(MOTOR_TYPE) && (MOTOR_TYPE == 1)
// -DMOTOR_HBL3850 would need to be added to platformio.ini to use HBL3850 motors.

#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

// FreeRTOS.h must come before task.h
#include "FreeRTOS.h"
#include "task.h"

#include "application/logger/log.h"
#include "application/telemetry/telemetry.h"
#include "drivers/hbl3850/hbl3850_driver.h"
#include "drivers/timer/timer.h"
#include "rocketlib.h"
#include "stm32h7xx_hal.h"

#include "application/health_checks/health_checks.h"

// Fallback for the sim's HAL mock; the real HAL defines this
#ifndef FDCAN_FILTER_MASK
#define FDCAN_FILTER_MASK ((uint32_t)0x00000002U)
#endif

#define OUR_NODE_ID 10U // DroneCAN node ID of this board

#define CMD_PRIORITY 8U
#define COMMAND_TYPE_UNITLESS 0U
#define ARRAY_COMMAND_TYPE 1010U
#define ARRAY_COMMAND_LEN 5U // actuator ID, command type, float16 value, tail
#define ACTUATOR_STATUS_TYPE 1011U
#define NODE_STATUS_TYPE 341U
#define TEMPERATURE_STATUS_TYPE 1110U
#define CIRCUIT_STATUS_TYPE 1091U
#define PARAM_GETSET_SERVICE_ID 11U
#define PARAM_GETSET_SIGNATURE 0xa7b622f939d1a4d5ULL
#define PARAM_GETSET_NAME_MAX_LEN 92U
#define PARAM_GETSET_INTEGER_TAG 1U
// Two Value unions can each hold a 128-byte string. The numeric bounds use up to 9 bytes each.
#define PARAM_GETSET_RESPONSE_MAX_LEN (2U * (2U + 128U) + 2U * 9U + PARAM_GETSET_NAME_MAX_LEN)
#define PARAM_GETSET_TIMEOUT_MS 1500U
#define MKS_NEUTRALPOINT_INDEX 2U
#define MKS_NEUTRALPOINT_UNITS_PER_DEG 10.0F
#define MKS_NEUTRALPOINT_MIN (-75)
#define MKS_NEUTRALPOINT_MAX 75
#define MKS_NEUTRALPOINT_STEP_DEG 0.1F
#define MOTOR_TEST_ZERO_TOLERANCE_DEG (MKS_NEUTRALPOINT_STEP_DEG / 2.0F)
#define MOTOR_TEST_STARTUP_DRIFT_TOLERANCE_DEG 0.2F
#define MOTOR_TEST_MAX_TRIM_WRITES 3U

#define ACTUATOR_STATUS_SIGNATURE 0x5e9bba44faf1ea04ULL
#define TAIL_START_OF_TRANSFER 0x80U
#define TAIL_END_OF_TRANSFER 0x40U
#define TAIL_TOGGLE 0x20U
#define TAIL_TRANSFER_ID_MASK 0x1fU // transfer ID is 5 bits, wraps at 32

#define CAN_CLASSIC_MAX_LEN 8U // max payload bytes in a classic CAN frame
#define DRONECAN_MAX_NODE_ID 127U

// DroneCAN 29-bit message ID: priority (bits 28-24), type ID (bits 23-8), service (bit 7), source
// node ID (bits 6-0)
#define DRONECAN_PRIORITY_SHIFT 24U
#define DRONECAN_TYPE_ID_SHIFT 8U
#define DRONECAN_TYPE_ID_MASK 0xffffU
#define DRONECAN_SERVICE_SHIFT 7U
#define DRONECAN_SERVICE_MASK 0x01U
#define DRONECAN_SOURCE_NODE_MASK 0x7fU
#define DRONECAN_SERVICE_ID_SHIFT 16U
#define DRONECAN_SERVICE_ID_MASK 0xffU
#define DRONECAN_SERVICE_REQUEST_BIT (1U << 15)
#define DRONECAN_DESTINATION_NODE_SHIFT 8U

// Frame lengths in bytes, including the tail byte
#define NODE_STATUS_FRAME_LEN 8U
#define CIRCUIT_STATUS_FRAME_LEN 8U
#define TEMPERATURE_FRAME_LEN 6U
#define ACTUATOR_STATUS_FRAME1_LEN 8U // CRC (2) + payload 0-4 (5) + tail
#define ACTUATOR_STATUS_FRAME2_LEN 4U // payload 5-7 (3) + tail
#define ACTUATOR_STATUS_FRAME1_PAYLOAD 5U // payload bytes carried in frame 1
#define ACTUATOR_STATUS_PAYLOAD_LEN 8U // full reassembled payload

// NodeStatus byte 4: health (bits 7-6), mode (bits 5-3)
#define NODE_STATUS_HEALTH_SHIFT 6U
#define NODE_STATUS_HEALTH_MASK 0x03U
#define NODE_STATUS_MODE_SHIFT 3U
#define NODE_STATUS_MODE_MASK 0x07U

#define KELVIN_TO_CELSIUS_OFFSET 273.15F
#define HBL3850_MAX_ANGLE_DEG 60.0F // unitless +/-1 maps to +/-60 degrees
#define INIT_POLL_PERIOD_MS 500U
#define HBL3850_RAD_TO_DEG (180.0F / 3.14159265F)

#define FP32_MANT_BITS 23U
#define FP16_MANT_BITS 10U
#define BIAS_DELTA (127U - 15U)
#define MANT_DELTA (FP32_MANT_BITS - FP16_MANT_BITS)

#define FP16_SIGN_MASK 0x8000U
#define FP16_EXPONENT_MASK 0x7c00U
#define FP16_MANT_MASK 0x03ffU

#define FP32_SIGN_MASK 0x80000000U
#define FP32_EXPONENT_MASK 0x7f800000U
#define FP32_MANT_MASK 0x007fffffU

// Staleness thresholds for get_status. NodeStatus uses DroneCAN's standard OFFLINE_TIMEOUT_MS
// (3x its 1 s max publish period). CircuitStatus (10 Hz) and Temperature (1 Hz) reuse it, based on
// MKS default publish rates. TODO: confirm the rates on the bench
#define HBL3850_NODE_TIMEOUT_MS 3000U
#define HBL3850_CIRCUIT_TIMEOUT_MS 3000U
#define HBL3850_TEMP_TIMEOUT_MS 3000U

// Motor test procedure (hbl3850_motor_test)
#define MOTOR_TEST_PERIOD_MS 20U // time between test commands (50 Hz)
#define MOTOR_TEST_START_DEG 0.0F // start point of the test
#define MOTOR_TEST_RAMP_LIMIT_DEG 20.0F // the slow ramps go to -/+ this angle
#define MOTOR_TEST_HOLD_MS 1000U // each "wait 10 s"
#define MOTOR_TEST_STEP_MS 500U // time between step commands
#define MOTOR_TEST_ALT_MAX_DEG 10 // alternating steps go 0, +/-1 ... +/-this
#define MOTOR_TEST_MS_PER_S 1000.0F


/**
 * @brief Reassembly buffer for a multi-frame Actuator.Status transfer. Only the RX callback uses
 * it.
 */
typedef struct {
	uint8_t payload[ACTUATOR_STATUS_PAYLOAD_LEN]; // the 8 Status payload bytes, filled in across
	                                              // both frames
	uint8_t len; // bytes received so far (0 means no transfer in progress)
	uint16_t crc; // CRC from bytes 0–1 of frame 1
	uint8_t transfer_id; // from the tail byte, must match in frame 2
	bool expect_toggle; // toggle bit expected in the next frame
} hbl3850_rx_transfer_t;

/**
 * @brief Raw motor health data from NodeStatus, CircuitStatus and Temperature. float16 values are
 * stored as raw bits (to limit operations in an ISR) and converted in hbl3850_get_health
 */
typedef struct {
	hbl3850_node_health_t node_health;
	hbl3850_node_mode_t node_mode;
	uint32_t nodestatus_timestamp_ms;
	uint16_t voltage_bits; // float16, volts
	uint16_t current_bits; // float16, amps
	hbl3850_circuit_err_t circuit_err_flags;
	uint32_t circuit_timestamp_ms;
	uint16_t temperature_bits; // float16, Kelvin
	hbl3850_temp_err_t temp_err_flags;
	uint32_t temp_timestamp_ms;
} hbl3850_health_raw_t;

/**
 * @brief Raw motor encoder data from Actuator.Status (to limit operations in an ISR)
 */
typedef struct {
	uint16_t pos_bits;
	uint16_t speed_bits;
	uint32_t timestamp_ms;
} hbl3850_encoder_raw_t;

typedef struct {
	uint8_t payload[PARAM_GETSET_RESPONSE_MAX_LEN];
	size_t len;
	uint16_t crc;
	uint16_t frames;
	uint16_t sequence_errors;
	uint8_t transfer_id;
	bool expect_toggle;
	bool multi_frame;
	bool pending;
	bool complete;
} hbl3850_param_response_t;

typedef struct {
	int64_t value;
	int64_t min_value;
	int64_t max_value;
	uint8_t name[PARAM_GETSET_NAME_MAX_LEN];
	size_t name_len;
} hbl3850_neutralpoint_t;

/**
 * @brief Per-motor configuration and state. One entry per slot in s_motors.
 */
typedef struct {
	uint8_t node_id;
	uint8_t actuator_id;
	uint8_t param_getset_transfer_id;
	hbl3850_param_response_t param_response;
	hbl3850_encoder_raw_t encoder_raw;
	uint16_t startup_pos_bits;
	bool encoder_received;
	bool startup_pos_received;
	bool test_trim_written;
	bool test_zero_ready;
	float32_t test_zero_offset_deg;
	hbl3850_health_raw_t health;
	bool configured;
	hbl3850_rx_transfer_t status_rx;
	volatile bool heard; // NodeStatus received at least once
	bool circuit_received; // CircuitStatus received at least once
	bool temperature_received; // Temperature received at least once
} hbl3850_motor_t;

/**
 * @brief Copy of one motor's state that get_status reads, taken in a single critical section
 */
typedef struct {
	bool configured;
	uint8_t node_id;
	hbl3850_health_raw_t health;
	bool node_received;
	bool circuit_received;
	bool temperature_received;
	uint32_t now_ms; // time of the snapshot, read after the critical section
} hbl3850_motor_snapshot_t;

/**
 * @brief Status variables describing the health of the HBL3850 driver module
 */
typedef struct {
	bool is_init;
	uint32_t invalid_args; // NULL or out-of-range arguments
	uint32_t reinit_attempts; // driver_init called after a successful init
	uint32_t init_fdcan_filter_cfg_fails;
	uint32_t init_fdcan_start_fails;
	uint32_t init_fdcan_notification_fails;
	uint32_t init_fdcan_timeout; // a configured motor wasn't heard during init
	uint32_t timer_get_ms_fails;
	uint32_t tx_errors; // HAL_FDCAN_AddMessageToTxFifoQ failures
	volatile uint32_t rx_fifo_lost_events;
	uint32_t rx_errors; // HAL_FDCAN_GetRxMessage failures or malformed frames
	uint32_t status_crc_fails; // Actuator.Status transfer CRC mismatches
	uint32_t status_seq_drops; // out-of-sequence Status frames
	uint32_t fdcan_stop_fails;
	uint32_t sd_log_data_fails;
} hbl3850_driver_health_t;

static const uint16_t LOG_WAIT_MS = 0;
static FDCAN_HandleTypeDef *g_hfdcan = NULL;
static uint8_t g_cmd_transfer_id = 0;
// ArrayCommand CAN ID: priority (bits 28-24) | message type (bits 23-8) | our node ID (bits 6-0)
static const uint32_t can_id = ((uint32_t)CMD_PRIORITY << DRONECAN_PRIORITY_SHIFT) |
                               ((uint32_t)ARRAY_COMMAND_TYPE << DRONECAN_TYPE_ID_SHIFT) |
                               OUR_NODE_ID;
static hbl3850_motor_t s_motors[HBL3850_MOTOR_COUNT];
static hbl3850_driver_health_t s_driver_health = {0};

static w_status_t hbl3850_can_transmit_ext(uint32_t ext_id, const uint8_t *data, uint8_t len);

static uint32_t last_tx_errors = 0;
static uint32_t last_rx_errors = 0;
static uint32_t last_crc_fails = 0;

// Final phase of the motor test procedure, each held for MOTOR_TEST_STEP_MS
static const float32_t MOTOR_TEST_STEP_SEQUENCE_DEG[] = {5.0F, -5.0F, 10.0F,  -10.0F, 15.0F,
                                                         -15.0F, 20.0F, -20.0F, 0.0f};

static const float32_t MOTOR_TEST_STEP_SEQUENCE_DEG_2[] = {0.0F, 20.0F, -20.0F, 30.0F, -30.0F,
                                                         60.0f, -60.0f, 0.0f};

/************************************** TELEM **************************************/
#define MAX_MOTOR_ENCODER_SD_DELAY 100
#define MAX_MOTOR_HEALTH_SD_DELAY 1000

static w_status_t hbl3850_sd_telemetry(void) {
	hbl3850_encoder_t motor_encode_fb = {0};
	hbl3850_health_t motor_health_fb = {0};
	for (hbl3850_motor_id_t motor_id = 0; motor_id < HBL3850_MOTOR_COUNT; ++motor_id) {
		if (s_motors[motor_id].configured) {
			if ((W_SUCCESS != hbl3850_get_encoder(motor_id, &motor_encode_fb)) ||
			    (W_SUCCESS != hbl3850_get_health(motor_id, &motor_health_fb))) {
				return W_FAILURE;
			}

			// set up the log data
			log_data_container_t log_container = {0};

			// motor
			log_container.servo_motor.motor_id = motor_id;
			log_container.servo_motor.motor_angle = motor_encode_fb.position_deg;
			log_container.servo_motor.motor_current = motor_health_fb.current_a;
			log_container.servo_motor.motor_voltage = motor_health_fb.voltage_v;
			log_container.servo_motor.motor_temperature = motor_health_fb.temperature_c;

			if (log_data(LOG_WAIT_MS, LOG_TYPE_SERVO_MOTOR, &log_container) != W_SUCCESS) {
				s_driver_health.sd_log_data_fails++;
				return W_FAILURE;
			}
		}
	}
	return W_SUCCESS;
}

/************************************** TELEM **************************************/

w_status_t hbl3850_motor_init(hbl3850_motor_id_t motor_id, uint8_t node_id, uint8_t actuator_id) {
	if (s_driver_health.is_init) {
		return W_FAILURE;
	}
	if (motor_id >= HBL3850_MOTOR_COUNT) {
		++s_driver_health.invalid_args;
		return W_INVALID_PARAM;
	}
	if (s_motors[motor_id].configured) {
		++s_driver_health.invalid_args;
		return W_INVALID_PARAM;
	}
	if (OUR_NODE_ID == node_id) {
		++s_driver_health.invalid_args;
		return W_INVALID_PARAM;
	}
	for (hbl3850_motor_id_t other_motor_id = 0; other_motor_id < HBL3850_MOTOR_COUNT;
	     ++other_motor_id) {
		if (s_motors[other_motor_id].configured &&
		    ((s_motors[other_motor_id].node_id == node_id) ||
		     (s_motors[other_motor_id].actuator_id == actuator_id))) {
			++s_driver_health.invalid_args;
			return W_INVALID_PARAM;
		}
	}
	if ((0 == node_id) || (node_id > DRONECAN_MAX_NODE_ID)) {
		++s_driver_health.invalid_args;
		return W_INVALID_PARAM;
	}
	s_motors[motor_id].node_id = node_id;
	s_motors[motor_id].actuator_id = actuator_id;
	s_motors[motor_id].configured = true;
	return W_SUCCESS;
}

/**
 * @brief Convert a float to IEEE 754 half precision bits
 * @param[in] value Value to convert
 * @return float16 bit pattern
 */
static uint16_t float_to_half(float32_t value) {
	uint32_t fp32 = 0U;
	memcpy(&fp32, &value, sizeof(fp32));

	uint16_t sign = (uint16_t)((fp32 & FP32_SIGN_MASK) >> 16);
	uint32_t raw_exponent = (fp32 & FP32_EXPONENT_MASK) >> FP32_MANT_BITS;
	uint32_t mant = fp32 & FP32_MANT_MASK;

	// FP32 is Infinity or NaN (all 8 exponent bits are 1)
	if (0xffU == raw_exponent) {
		if (mant != 0U) {
			// Preserve NaN (set quiet NaN bit 0x0200U + top mantissa bits)
			return (uint16_t)(sign | (0x1fU << FP16_MANT_BITS) | 0x0200U | (mant >> MANT_DELTA));
		}
		// Infinity
		return (uint16_t)(sign | (0x1fU << FP16_MANT_BITS));
	}

	// Re-bias exponent from FP32 (bias 127) to FP16 (bias 15) using signed int to detect underflow
	int32_t exponent = (int32_t)raw_exponent - (int32_t)BIAS_DELTA;

	// Overflow (larger than max normal FP16 exponent 30) -> clamp to Infinity
	if (exponent > 30) {
		return (uint16_t)(sign | (0x1fU << FP16_MANT_BITS));
	}

	// Underflow to signed zero or subnormal FP16
	if (exponent <= 0) {
		if (exponent < -10) {
			// Too small even for a 10-bit FP16 subnormal -> signed zero (+/- 0.0)
			return sign;
		}

		// Restore implicit leading 1 bit of FP32 mantissa and shift right into subnormal position
		mant |= 0x00800000U;
		uint32_t shift = (uint32_t)(14 - exponent);
		uint16_t sub_mant = (uint16_t)(mant >> shift);

		// Round to nearest using the highest discarded bit
		if (((mant >> (shift - 1U)) & 1U) != 0U) {
			sub_mant++;
		}
		return (uint16_t)(sign | sub_mant);
	}

	// Normal number (1 <= exponent <= 30)
	uint16_t fp16_exp = (uint16_t)((uint32_t)exponent << FP16_MANT_BITS);
	uint16_t fp16_mant = (uint16_t)(mant >> MANT_DELTA);

	// Round to nearest using bit 12 (the highest discarded mantissa bit)
	if ((mant & 0x00001000U) != 0U) {
		fp16_mant++;
	}

	// Add (not OR) so a rounding carry out of the mantissa bumps the exponent
	return (uint16_t)(sign | (uint16_t)(fp16_exp + fp16_mant));
}

/**
 * @brief Convert IEEE 754 half precision bits to a float
 * @param[in] value float16 bit pattern
 * @return Converted value
 */
static float32_t half_to_float(uint16_t value) {
	uint32_t sign = ((uint32_t)(value & FP16_SIGN_MASK)) << 16;
	uint32_t exponent = ((uint32_t)(value & FP16_EXPONENT_MASK)) >> FP16_MANT_BITS;
	uint32_t mant = (uint32_t)(value & FP16_MANT_MASK);

	uint32_t fp32 = 0U;

	if (0U == exponent) {
		if (0U == mant) {
			// Signed zero (+/- 0.0)
			fp32 = sign;
		} else {
			// Subnormal FP16: shift mantissa left until implicit leading 1 reaches bit 10
			exponent = BIAS_DELTA + 1U;
			while (0U == (mant & 0x0400U)) {
				mant <<= 1;
				exponent--;
			}
			mant &= FP16_MANT_MASK;
			fp32 = sign | (exponent << FP32_MANT_BITS) | (mant << MANT_DELTA);
		}
	} else if (31U == exponent) {
		// Infinity (mant == 0) or NaN (mant != 0)
		fp32 = sign | (0xffU << FP32_MANT_BITS) | (mant << MANT_DELTA);
	} else {
		// Normal number: re-bias exponent to FP32 and pad mantissa with 13 trailing zeros
		fp32 = sign | ((exponent + BIAS_DELTA) << FP32_MANT_BITS) | (mant << MANT_DELTA);
	}

	// Reinterpret raw IEEE 754 bits as float32_t without numeric conversion
	float32_t result = 0.0F;
	memcpy(&result, &fp32, sizeof(result));
	return result;
}

/**
 * @brief Add one byte to a running CRC-16-CCITT (polynomial 0x1021)
 * @param[in] crc  Running CRC value
 * @param[in] byte Byte to add
 * @return Updated CRC
 */
static uint16_t crc16_add_byte(uint16_t crc, uint8_t byte) {
	crc ^= (uint16_t)byte << 8;
	for (int i = 0; i < 8; ++i) {
		if ((crc & 0x8000U) != 0U) {
			crc = (crc << 1) ^ 0x1021;
		} else {
			crc = crc << 1;
		}
	}
	return crc;
}

/**
 * @brief Compute the DroneCAN transfer CRC of a reassembled multi-frame payload
 * @param[in] signature Data type signature of the message
 * @param[in] payload   Reassembled payload bytes
 * @param[in] len       Number of payload bytes
 * @return Transfer CRC
 */
static uint16_t dronecan_transfer_crc(uint64_t signature, const uint8_t *payload, size_t len) {
	// CRC's initial value is 0xFFFF and signature is fed in first.
	uint16_t crc = 0xffff;
	for (int i = 0; i < 8; ++i) {
		crc = crc16_add_byte(crc, (uint8_t)(signature >> (i * 8)));
	}
	for (size_t i = 0; i < len; ++i) {
		crc = crc16_add_byte(crc, (uint8_t)(payload[i]));
	}
	return crc;
}

// Track matching frames until the end-of-transfer bit, including single-frame error replies.
static void handle_param_getset_response(hbl3850_param_response_t *rx, const uint8_t *data,
                                        size_t len) {
	if (!rx->pending || rx->complete || len == 0U || len > CAN_CLASSIC_MAX_LEN) {
		return;
	}
	uint8_t tail = data[len - 1U];
	if ((tail & TAIL_TRANSFER_ID_MASK) != rx->transfer_id) {
		return;
	}
	++rx->frames;
	bool start = (tail & TAIL_START_OF_TRANSFER) != 0U;
	bool end = (tail & TAIL_END_OF_TRANSFER) != 0U;
	bool toggle = (tail & TAIL_TOGGLE) != 0U;
	if (start) {
		rx->len = 0U;
		if (toggle || (!end && len < 4U)) {
			++rx->sequence_errors;
			return;
		}
		rx->multi_frame = !end;
		if (rx->multi_frame) {
			rx->crc = (uint16_t)(data[0] | (data[1] << 8));
			rx->expect_toggle = true;
			data += 2;
			len -= 2U;
		}
	} else if (rx->len == 0U || toggle != rx->expect_toggle || (!end && len == 1U)) {
		rx->len = 0U;
		++rx->sequence_errors;
		return;
	} else {
		rx->expect_toggle = !rx->expect_toggle;
	}
	size_t chunk_len = len - 1U;
	if (chunk_len > sizeof(rx->payload) - rx->len) {
		rx->len = 0U;
		++rx->sequence_errors;
		return;
	}
	memcpy(rx->payload + rx->len, data, chunk_len);
	rx->len += chunk_len;
	rx->complete = end;
}

/**
 * @brief Stop the FDCAN peripheral
 */
static void stop_can(void) {
	if (HAL_FDCAN_Stop(g_hfdcan) != HAL_OK) {
		++s_driver_health.fdcan_stop_fails;
	}
}

/**
 * @brief Handle one Actuator.Status frame. Reassembles the 2-frame transfer, checks its CRC and
 * stores the raw position and speed bits for the motor. Called from ISR context.
 * @param[in] motor_index Index into s_motors of the sending motor
 * @param[in] rx_data     Frame payload
 * @param[in] len         Frame payload length in bytes
 * @param[in] now_ms      Time the frame was received
 */
static void handle_actuator_status(int motor_index, const uint8_t *rx_data, uint32_t len,
                                   uint32_t now_ms) {
	// Tail byte: start (bit 7), end (bit 6), toggle (bit 5), transfer ID (bits 4-0)
	uint8_t tail = rx_data[len - 1];
	bool tail_start = ((tail & TAIL_START_OF_TRANSFER) != 0);
	bool tail_end = ((tail & TAIL_END_OF_TRANSFER) != 0);
	bool tail_toggle = ((tail & TAIL_TOGGLE) != 0);
	uint8_t transfer_id = tail & TAIL_TRANSFER_ID_MASK;
	hbl3850_motor_t *motor = &s_motors[motor_index];
	hbl3850_rx_transfer_t *rx = &motor->status_rx;

	if ((tail_start && !tail_end && !tail_toggle) && (ACTUATOR_STATUS_FRAME1_LEN == len)) {
		// Frame 1: transfer CRC (bytes 0-1), payload 0-4 (bytes 2-6), tail
		rx->crc = (uint16_t)(rx_data[0] | (rx_data[1] << 8));
		rx->payload[0] = rx_data[2];
		rx->payload[1] = rx_data[3];
		rx->payload[2] = rx_data[4];
		rx->payload[3] = rx_data[5];
		rx->payload[4] = rx_data[6];
		rx->transfer_id = transfer_id;
		rx->expect_toggle = true;
		rx->len = ACTUATOR_STATUS_FRAME1_PAYLOAD;
	} else if ((!tail_start && tail_end && tail_toggle) && (ACTUATOR_STATUS_FRAME2_LEN == len) &&
	           (ACTUATOR_STATUS_FRAME1_PAYLOAD == rx->len) && (transfer_id == rx->transfer_id)) {
		// TODO: record frame 1's receive time and reject frame 2 if it arrives after the DroneCAN
		// transfer timeout (2 s), so a stale frame 1 can't pair with a much later frame 2
		// Frame 2: payload 5-7 (bytes 0-2), tail
		rx->payload[5] = rx_data[0];
		rx->payload[6] = rx_data[1];
		rx->payload[7] = rx_data[2];
		uint16_t calc = dronecan_transfer_crc(ACTUATOR_STATUS_SIGNATURE, rx->payload,
		                                      ACTUATOR_STATUS_PAYLOAD_LEN);
		bool crc_ok = (calc == rx->crc);
		rx->len = 0;
		// Payload: actuator ID (0), position (1-2), force (3-4), speed (5-6), power (7)
		if (!crc_ok) {
			// Corrupted or mismatched frames, drop the reading
			++s_driver_health.status_crc_fails;
		} else if (rx->payload[0] != motor->actuator_id) {
			// Reading is for a different actuator, drop it
			++s_driver_health.rx_errors;
		} else {
			// Store raw float16 bits; get_encoder converts them in task context
			uint16_t position = (uint16_t)((rx->payload[2] << 8) | rx->payload[1]);
			motor->encoder_raw.pos_bits = position;
			motor->encoder_raw.speed_bits = (uint16_t)((rx->payload[6] << 8) | rx->payload[5]);
			motor->encoder_raw.timestamp_ms = now_ms;
			motor->encoder_received = true;
			if (!motor->startup_pos_received &&
			    (position & FP16_EXPONENT_MASK) != FP16_EXPONENT_MASK) {
				motor->startup_pos_bits = position;
				motor->startup_pos_received = true;
			}
		}
	} else {
		// Out-of-sequence or malformed frame: drop any partial transfer
		rx->len = 0;
		++s_driver_health.status_seq_drops;
	}
}

/**
 * @brief Check that a frame is a complete single-frame transfer of the expected length
 * @param[in] rx_data      Frame payload
 * @param[in] len          Frame payload length in bytes
 * @param[in] expected_len Required payload length, including the tail byte
 * @return true if the length matches and the tail has start and end set and toggle clear
 */
static bool is_single_frame(const uint8_t *rx_data, uint32_t len, uint32_t expected_len) {
	if (len != expected_len) {
		return false;
	}
	uint8_t tail = rx_data[len - 1];
	return ((tail & TAIL_START_OF_TRANSFER) != 0) && ((tail & TAIL_END_OF_TRANSFER) != 0) &&
	       (0 == (tail & TAIL_TOGGLE));
}

/**
 * @brief Handle one NodeStatus frame and update the motor's health. Called from ISR context.
 * @param[in] motor_index Index into s_motors of the sending motor
 * @param[in] rx_data     Frame payload
 * @param[in] len         Frame payload length in bytes
 * @param[in] now_ms      Time the frame was received
 */
static void handle_node_status(int motor_index, const uint8_t *rx_data, uint32_t len,
                               uint32_t now_ms) {
	if (!is_single_frame(rx_data, len, NODE_STATUS_FRAME_LEN)) {
		++s_driver_health.rx_errors;
		return;
	}
	s_motors[motor_index].health.node_health =
		(rx_data[4] >> NODE_STATUS_HEALTH_SHIFT) & NODE_STATUS_HEALTH_MASK;
	s_motors[motor_index].health.node_mode =
		(rx_data[4] >> NODE_STATUS_MODE_SHIFT) & NODE_STATUS_MODE_MASK;
	s_motors[motor_index].health.nodestatus_timestamp_ms = now_ms;
	// Set after health is written, so anything waiting on heard sees complete data
	s_motors[motor_index].heard = true;
}

/**
 * @brief Handle one CircuitStatus frame and store its raw values. Called from ISR context.
 * @param[in] motor_index Index into s_motors of the sending motor
 * @param[in] rx_data     Frame payload
 * @param[in] len         Frame payload length in bytes
 * @param[in] now_ms      Time the frame was received
 */
static void handle_circuit_status(int motor_index, const uint8_t *rx_data, uint32_t len,
                                  uint32_t now_ms) {
	if (!is_single_frame(rx_data, len, CIRCUIT_STATUS_FRAME_LEN)) {
		++s_driver_health.rx_errors;
		return;
	}
	// Store raw float16 bits; get_health converts them in task context
	s_motors[motor_index].health.voltage_bits = (uint16_t)(rx_data[2] | (rx_data[3] << 8));
	s_motors[motor_index].health.current_bits = (uint16_t)(rx_data[4] | (rx_data[5] << 8));
	s_motors[motor_index].health.circuit_err_flags = rx_data[6];
	s_motors[motor_index].health.circuit_timestamp_ms = now_ms;
	s_motors[motor_index].circuit_received = true;
}

/**
 * @brief Handle one Temperature frame and store its raw values. Called from ISR context.
 * @param[in] motor_index Index into s_motors of the sending motor
 * @param[in] rx_data     Frame payload
 * @param[in] len         Frame payload length in bytes
 * @param[in] now_ms      Time the frame was received
 */
static void handle_temperature(int motor_index, const uint8_t *rx_data, uint32_t len,
                               uint32_t now_ms) {
	if (!is_single_frame(rx_data, len, TEMPERATURE_FRAME_LEN)) {
		++s_driver_health.rx_errors;
		return;
	}
	// Store raw float16 bits; get_health converts them in task context
	s_motors[motor_index].health.temperature_bits = (uint16_t)(rx_data[2] | (rx_data[3] << 8));
	s_motors[motor_index].health.temp_err_flags = rx_data[4];
	s_motors[motor_index].health.temp_timestamp_ms = now_ms;
	s_motors[motor_index].temperature_received = true;
}

/**
 * @brief Check whether NodeStatus has been received from every configured motor
 * @return true if all configured motors have been heard, false otherwise
 */
static bool all_motors_heard(void) {
	for (hbl3850_motor_id_t motor_id = 0; motor_id < HBL3850_MOTOR_COUNT; ++motor_id) {
		if ((!s_motors[motor_id].heard) && s_motors[motor_id].configured) {
			return false;
		}
	}
	return true;
}

/**
 * @brief Find a configured motor in s_motors by its DroneCAN node ID
 * @param[in] node_id DroneCAN node ID of the sender
 * @return Index into s_motors, or -1 if no configured motor has that node ID
 */
static int find_motor_by_node_id(uint8_t node_id) {
	for (hbl3850_motor_id_t motor_id = 0; motor_id < HBL3850_MOTOR_COUNT; ++motor_id) {
		if ((s_motors[motor_id].node_id == node_id) && s_motors[motor_id].configured) {
			return motor_id;
		}
	}
	return -1;
}

// static w_status_t request_actuator_id(hbl3850_motor_t *motor) {
// 	uint32_t request_id = (CMD_PRIORITY << DRONECAN_PRIORITY_SHIFT) |
// 	                      (PARAM_GETSET_SERVICE_ID << DRONECAN_SERVICE_ID_SHIFT) |
// 	                      DRONECAN_SERVICE_REQUEST_BIT |
// 	                      ((uint32_t)motor->node_id << DRONECAN_DESTINATION_NODE_SHIFT) |
// 	                      (1U << DRONECAN_SERVICE_SHIFT) | OUR_NODE_ID;
// 	// MKS actuatorID is index 0. The 13-bit index and 3-bit Empty value tag are both zero.
// 	// Tail-array optimization omits the empty name. The HAL reads TX data in 4-byte groups.
// 	const uint8_t data[4] = {0, 0, TAIL_START_OF_TRANSFER | TAIL_END_OF_TRANSFER |
// 	                                  motor->param_getset_transfer_id};
// 	w_status_t status = hbl3850_can_transmit_ext(request_id, data, 3U);
// 	if (status == W_SUCCESS) {
// 		motor->param_getset_transfer_id = (motor->param_getset_transfer_id + 1U) &
// 		                                 TAIL_TRANSFER_ID_MASK;
// 	}
// 	return status;
// }

w_status_t hbl3850_driver_init(FDCAN_HandleTypeDef *hfdcan, const uint32_t can_init_timeout_ms) {
	if (s_driver_health.is_init) {
		++s_driver_health.reinit_attempts;
		return W_FAILURE;
	}

	if (NULL == hfdcan) {
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "Invalid pointers");
		++s_driver_health.invalid_args;
		return W_INVALID_PARAM;
	}

	g_hfdcan = hfdcan;
	// bool configured_motors = false;
	// for (hbl3850_motor_id_t motor_id = 0; motor_id < HBL3850_MOTOR_COUNT; ++motor_id) {
	// 	if (s_motors[motor_id].configured) {
	// 		configured_motors = true;
	// 	}
	// }
	// if (!configured_motors) {
	// 	log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "No motors are configured");
	// 	++s_driver_health.invalid_args;
	// 	return W_FAILURE;
	// }

	// Reset the RX state of each configured motor before receive interrupts start
	for (hbl3850_motor_id_t motor_id = 0; motor_id < HBL3850_MOTOR_COUNT; ++motor_id) {
		if (s_motors[motor_id].configured) {
			s_motors[motor_id].encoder_received = false;
			s_motors[motor_id].startup_pos_received = false;
			s_motors[motor_id].heard = false;
			s_motors[motor_id].circuit_received = false;
			s_motors[motor_id].temperature_received = false;
			s_motors[motor_id].status_rx.len = 0;
			// TODO: also clear health and encoder_raw, so a retried init can't return stale data
			// from the failed attempt
		}
	}

	// Accept all extended IDs into RX FIFO1
	FDCAN_FilterTypeDef filter = {0};
	filter.IdType = FDCAN_EXTENDED_ID;
	filter.FilterIndex = 0;
	filter.FilterType = FDCAN_FILTER_MASK;
	filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
	filter.FilterID1 = 0;
	filter.FilterID2 = 0;

	if (HAL_FDCAN_ConfigFilter(g_hfdcan, &filter) != HAL_OK) {
		++s_driver_health.init_fdcan_filter_cfg_fails;
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "FDCAN filter config failed");
		return W_FAILURE;
	}

	if (HAL_FDCAN_Start(g_hfdcan) != HAL_OK) {
		++s_driver_health.init_fdcan_start_fails;
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "FDCAN start failed");
		stop_can();
		return W_FAILURE;
	}

	if (HAL_FDCAN_ActivateNotification(g_hfdcan,
	                                   FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_MESSAGE_LOST,
	                                   0) != HAL_OK) {
		++s_driver_health.init_fdcan_notification_fails;
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "FDCAN activate notification failed");
		stop_can();
		return W_FAILURE;
	}

	// for (hbl3850_motor_id_t motor_id = 0; motor_id < HBL3850_MOTOR_COUNT; ++motor_id) {
	// 	hbl3850_motor_t *motor = &s_motors[motor_id];
	// 	if (motor->configured && request_actuator_id(motor) != W_SUCCESS) {
	// 		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "actuatorID request failed for node %u",
	// 		         motor->node_id);
	// 	}
	// }

	// Wait for NodeStatus from every configured motor
	uint32_t start_ms = 0;
	if (timer_get_ms(&start_ms) != W_SUCCESS) {
		++s_driver_health.timer_get_ms_fails;
		stop_can();
		return W_FAILURE;
	}
	uint32_t now_ms = start_ms;
	while ((!all_motors_heard()) && ((now_ms - start_ms) <= can_init_timeout_ms)) {
		// TODO: sleep min(500, remaining) so a short can_init_timeout_ms isn't overshot by up to
		// 500 ms
		vTaskDelay(pdMS_TO_TICKS(INIT_POLL_PERIOD_MS));
		if (timer_get_ms(&now_ms) != W_SUCCESS) {
			++s_driver_health.timer_get_ms_fails;
			stop_can();
			return W_FAILURE;
		}
	}
	if (!all_motors_heard()) {
		for (hbl3850_motor_id_t motor_id = 0; motor_id < HBL3850_MOTOR_COUNT; ++motor_id) {
			if (s_motors[motor_id].configured && (!s_motors[motor_id].heard)) {
				log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "No NodeStatus from node %u",
				         s_motors[motor_id].node_id);
			}
		}
		++s_driver_health.init_fdcan_timeout;
		stop_can();
		return W_FAILURE;
	}
	s_driver_health.is_init = true;
	log_text(LOG_WAIT_MS, LOG_LVL_INFO, "hbl3850", "Init successful");

	// add the telem data points
	// Register telemetry callbacks
	// No telem sent during SLEEP or ERROR phases
	static const telemetry_source_config_t telemetry_sources[] = {
		{"Motor SD", hbl3850_sd_telemetry, STATE_IDLE, 1000 / 1},
		{"Motor SD", hbl3850_sd_telemetry, STATE_PAD_FILTER, 1000 / 10},
		{"Motor SD", hbl3850_sd_telemetry, STATE_PAD_NAV, 1000 / MAX_LOGGING_RATE_HZ},
		{"Motor SD", hbl3850_sd_telemetry, STATE_BOOST, 1000 / MAX_LOGGING_RATE_HZ},
		{"Motor SD", hbl3850_sd_telemetry, STATE_ACT_ALLOWED, 1000 / MAX_LOGGING_RATE_HZ},
		{"Motor SD", hbl3850_sd_telemetry, STATE_RECOVERY, 1000 / 10},
		{"Motor SD", hbl3850_sd_telemetry, STATE_SLEEPY, 1000 / 1},

	};

	static const size_t telemetry_source_count =
		sizeof(telemetry_sources) / sizeof(telemetry_source_config_t);
	w_status_t telemetry_register_status = W_SUCCESS;

	// Register callbacks and check
	for (size_t i = 0; i < telemetry_source_count; i++) {
		telemetry_register_status |= telemetry_register(&telemetry_sources[i]);
	}

	return telemetry_register_status;
}

/**
 * @brief Transmit 29-bit ID via FDCAN
 *
 * @param[in] ext_id  29-bit extended CAN ID
 * @param[in] data    Pointer to payload data
 * @param[in] len     Payload length
 * @return W_SUCCESS on success, W_FAILURE on error
 */
static w_status_t hbl3850_can_transmit_ext(uint32_t ext_id, const uint8_t *data, uint8_t len) {
	if ((NULL == g_hfdcan) || (NULL == data) || (len > CAN_CLASSIC_MAX_LEN)) {
		++s_driver_health.invalid_args;
		return W_FAILURE;
	}

	// Reinit the CAN module if a bus off state was detected
	FDCAN_ProtocolStatusTypeDef protocolStatus = {};
	HAL_FDCAN_GetProtocolStatus(g_hfdcan, &protocolStatus);
	if (protocolStatus.BusOff) {
		CLEAR_BIT(g_hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
	}

	FDCAN_TxHeaderTypeDef tx_header = {0};
	tx_header.Identifier = ext_id;
	tx_header.IdType = FDCAN_EXTENDED_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	tx_header.DataLength = len;

	if (HAL_FDCAN_AddMessageToTxFifoQ(g_hfdcan, &tx_header, data) != HAL_OK) {
		++s_driver_health.tx_errors;
		return W_FAILURE;
	}
	return W_SUCCESS;
}

static uint32_t param_getset_request_id(uint8_t node_id) {
	return (CMD_PRIORITY << DRONECAN_PRIORITY_SHIFT) |
	       (PARAM_GETSET_SERVICE_ID << DRONECAN_SERVICE_ID_SHIFT) | DRONECAN_SERVICE_REQUEST_BIT |
	       ((uint32_t)node_id << DRONECAN_DESTINATION_NODE_SHIFT) |
	       (1U << DRONECAN_SERVICE_SHIFT) | OUR_NODE_ID;
}

static uint8_t next_param_transfer_id(hbl3850_motor_t *motor) {
	uint8_t transfer_id = motor->param_getset_transfer_id;
	motor->param_getset_transfer_id = (transfer_id + 1U) & TAIL_TRANSFER_ID_MASK;
	return transfer_id;
}

static int64_t decode_param_integer(const uint8_t *data) {
	uint64_t bits = 0U;
	for (size_t i = 0; i < sizeof(bits); ++i) {
		bits |= (uint64_t)data[i] << (8U * i);
	}
	int64_t value;
	memcpy(&value, &bits, sizeof(value));
	return value;
}

static bool decode_neutralpoint(const hbl3850_param_response_t *rx, hbl3850_neutralpoint_t *param) {
	// Each response union starts on a byte boundary after its DSDL padding field.
	// MKS V1.1.2 specifies an integer parameter and shows bounds of -75 to 75 on page 12.
	size_t offset = 0U;
	param->min_value = MKS_NEUTRALPOINT_MIN;
	param->max_value = MKS_NEUTRALPOINT_MAX;
	for (size_t field = 0U; field < 4U; ++field) {
		if (offset >= rx->len) {
			return false;
		}
		// Value is used for current and default. Max and min use NumericValue.
		uint8_t tag = rx->payload[offset++] & (field < 2U ? 7U : 3U);
		if (tag == 0U && field != 0U) {
			continue;
		}
		if (tag != PARAM_GETSET_INTEGER_TAG || sizeof(int64_t) > rx->len - offset) {
			return false;
		}
		if (field == 0U) {
			param->value = decode_param_integer(rx->payload + offset);
		} else if (field == 2U) {
			param->max_value = decode_param_integer(rx->payload + offset);
		} else if (field == 3U) {
			param->min_value = decode_param_integer(rx->payload + offset);
		}
		offset += sizeof(int64_t);
	}

	// MKS includes a unit annotation after the name in the parameter table. Preserve those bytes.
	static const char expected_name[] = "mks.servo.neutralpoint";
	size_t prefix_len = sizeof(expected_name) - 1U;
	const uint8_t *name = rx->payload + offset;
	size_t name_len = rx->len - offset;
	if (name_len < prefix_len || name_len > sizeof(param->name) ||
	    memcmp(name, expected_name, prefix_len) != 0 ||
	    (name_len > prefix_len && !isspace(name[prefix_len])) ||
	    param->value < param->min_value || param->value > param->max_value) {
		return false;
	}

	memcpy(param->name, name, name_len);
	param->name_len = name_len;
	return true;
}

static bool read_neutralpoint(hbl3850_motor_t *motor, hbl3850_neutralpoint_t *param) {
	hbl3850_param_response_t *rx = &motor->param_response;
	taskENTER_CRITICAL();
	uint8_t transfer_id = next_param_transfer_id(motor);
	rx->transfer_id = transfer_id;
	rx->len = 0U;
	rx->frames = 0U;
	rx->sequence_errors = 0U;
	rx->complete = false;
	rx->pending = true;
	uint32_t fifo_losses_before = s_driver_health.rx_fifo_lost_events;
	taskEXIT_CRITICAL();

	// uint13 index 2 and a 3-bit Empty tag occupy two bytes. The empty name has no bytes.
	const uint8_t frame[4] = {MKS_NEUTRALPOINT_INDEX, 0U,
	                          TAIL_START_OF_TRANSFER | TAIL_END_OF_TRANSFER | transfer_id};
	TickType_t started = xTaskGetTickCount();
	bool queued = hbl3850_can_transmit_ext(param_getset_request_id(motor->node_id), frame, 3U) ==
	              W_SUCCESS;
	while (queued && (xTaskGetTickCount() - started) < pdMS_TO_TICKS(PARAM_GETSET_TIMEOUT_MS)) {
		taskENTER_CRITICAL();
		bool complete = rx->complete;
		taskEXIT_CRITICAL();
		if (complete) {
			break;
		}
		vTaskDelay(1);
	}

	// Once pending is cleared, the ISR leaves the reassembly buffer alone.
	taskENTER_CRITICAL();
	rx->pending = false;
	uint32_t fifo_losses = s_driver_health.rx_fifo_lost_events - fifo_losses_before;
	taskEXIT_CRITICAL();
	if (!queued || !rx->complete) {
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850",
		         "GetSet read node %u %s: %u frames, %u bytes, %u seq errors, %lu FIFO losses",
		         (unsigned)motor->node_id, queued ? "incomplete" : "TX failed", (unsigned)rx->frames,
		         (unsigned)rx->len, (unsigned)rx->sequence_errors, (unsigned long)fifo_losses);
		return false;
	}
	if (rx->multi_frame &&
	    dronecan_transfer_crc(PARAM_GETSET_SIGNATURE, rx->payload, rx->len) != rx->crc) {
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "GetSet read: transfer CRC mismatch");
		return false;
	}
	if (!decode_neutralpoint(rx, param)) {
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "GetSet read: invalid neutralpoint response");
		return false;
	}
	return true;
}

static bool queue_neutralpoint_write(hbl3850_motor_t *motor, const hbl3850_neutralpoint_t *param) {
	uint8_t transfer[2U + 2U + sizeof(int64_t) + PARAM_GETSET_NAME_MAX_LEN] = {0};
	uint8_t *payload = transfer + 2U; // Reserve the first two bytes for the transfer CRC.
	payload[1] = PARAM_GETSET_INTEGER_TAG; // Index is zero for a named write.
	for (size_t i = 0; i < sizeof(int64_t); ++i) {
		payload[2U + i] = (uint8_t)((uint64_t)param->value >> (8U * i));
	}
	memcpy(payload + 2U + sizeof(int64_t), param->name, param->name_len);
	size_t payload_len = 2U + sizeof(int64_t) + param->name_len;
	uint16_t crc = dronecan_transfer_crc(PARAM_GETSET_SIGNATURE, payload, payload_len);
	transfer[0] = (uint8_t)crc;
	transfer[1] = (uint8_t)(crc >> 8U);

	// The name is at least "neutralpoint", so the write always uses a multi-frame transfer.
	uint8_t transfer_id = next_param_transfer_id(motor);
	uint32_t request_id = param_getset_request_id(motor->node_id);
	const size_t transfer_len = payload_len + 2U;
	TickType_t started = xTaskGetTickCount();
	uint8_t toggle = 0U;
	for (size_t offset = 0U; offset < transfer_len;) {
		uint8_t frame[CAN_CLASSIC_MAX_LEN] = {0};
		size_t chunk_len = transfer_len - offset;
		if (chunk_len >= sizeof(frame)) {
			chunk_len = sizeof(frame) - 1U;
		}
		memcpy(frame, transfer + offset, chunk_len);
		frame[chunk_len] = transfer_id | toggle;
		if (offset == 0U) {
			frame[chunk_len] |= TAIL_START_OF_TRANSFER;
		}
		offset += chunk_len;
		if (offset == transfer_len) {
			frame[chunk_len] |= TAIL_END_OF_TRANSFER;
		}
		while (HAL_FDCAN_GetTxFifoFreeLevel(g_hfdcan) == 0U) {
			if ((xTaskGetTickCount() - started) >= pdMS_TO_TICKS(PARAM_GETSET_TIMEOUT_MS)) {
				return false;
			}
			vTaskDelay(1);
		}
		if (hbl3850_can_transmit_ext(request_id, frame, (uint8_t)(chunk_len + 1U)) != W_SUCCESS) {
			return false;
		}
		toggle ^= TAIL_TOGGLE;
	}
	return true;
}

w_status_t hbl3850_send_position_cmd(hbl3850_motor_id_t motor_id, float32_t angle_deg) {
	if ((motor_id >= HBL3850_MOTOR_COUNT) || isnan(angle_deg)) {
		++s_driver_health.invalid_args;
		return W_INVALID_PARAM;
	}
	if (!s_motors[motor_id].configured) {
		++s_driver_health.invalid_args;
		return W_INVALID_PARAM;
	}
	// ArrayCommand payload: actuator ID, command type, float16 value (low byte first), tail.
	// The HAL copies TX data 4 bytes at a time, so the buffer is 8 bytes and only 5 are sent.
	uint8_t data[CAN_CLASSIC_MAX_LEN] = {0};
	data[0] = s_motors[motor_id].actuator_id;
	data[1] = COMMAND_TYPE_UNITLESS;
	// The motor maps the unitless range -1..1 to -60..+60 degrees
	float32_t converted_angle = (angle_deg + s_motors[motor_id].test_zero_offset_deg) /
	                             HBL3850_MAX_ANGLE_DEG;
	// TODO: these clamp logs fire on every call while the FSM commands past +/-60 degrees (~100
	// Hz). Count clamps in s_driver_health and report from get_status instead.
	if (converted_angle > 1.0F) {
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "Command angle is over 60 degrees");
		converted_angle = 1.0F;
	}
	if (converted_angle < -1.0F) {
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "Command angle is lower than -60 degrees");
		converted_angle = -1.0F;
	}
	uint16_t angle_bits = float_to_half(converted_angle);

	data[2] = (uint8_t)(angle_bits & 0xff);
	data[3] = angle_bits >> 8;
	// Single-frame transfer, so start and end are both set
	data[4] = TAIL_START_OF_TRANSFER | TAIL_END_OF_TRANSFER | g_cmd_transfer_id;
	g_cmd_transfer_id = (g_cmd_transfer_id + 1) & TAIL_TRANSFER_ID_MASK;

	return hbl3850_can_transmit_ext(can_id, data, ARRAY_COMMAND_LEN);
}

static bool read_encoder_sample(const hbl3850_motor_t *motor, hbl3850_encoder_t *encoder) {
	// Copy the latest reading and its flag together, since the RX ISR writes them.
	taskENTER_CRITICAL();
	hbl3850_encoder_raw_t raw = motor->encoder_raw;
	bool received = motor->encoder_received;
	taskEXIT_CRITICAL();
	if (received) {
		// MKS Actuator.Status reports position in degrees and speed in degrees per second.
		encoder->position_deg = half_to_float(raw.pos_bits);
		encoder->speed_dps = half_to_float(raw.speed_bits);
		encoder->timestamp_ms = raw.timestamp_ms;
	}
	return received;
}

w_status_t hbl3850_get_encoder(hbl3850_motor_id_t motor_id, hbl3850_encoder_t *encoder) {
	if (motor_id >= HBL3850_MOTOR_COUNT) {
		++s_driver_health.invalid_args;
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "motor does not exist.");
		return W_INVALID_PARAM;
	}
	if (NULL == encoder) {
		++s_driver_health.invalid_args;
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "Encoder does not exist");
		return W_FAILURE;
	}
	if (!s_motors[motor_id].configured) {
		++s_driver_health.invalid_args;
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "motor is not configured");
		return W_INVALID_PARAM;
	}

	if (!read_encoder_sample(&s_motors[motor_id], encoder)) {
		// TODO: this fires on every call until the first Status arrives (FSM polls at ~100 Hz).
		// Count it in s_driver_health and report from get_status instead.
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "No feedback received yet");
		return W_FAILURE;
	}

	return W_SUCCESS;
}

// Decode one frame from RX FIFO 1 in ISR context.
static void handle_dronecan_frame(const FDCAN_RxHeaderTypeDef *header, const uint8_t *rx_data) {
	// DroneCAN frames always use 29-bit IDs and end with a tail byte
	if (header->IdType != FDCAN_EXTENDED_ID || header->RxFrameType != FDCAN_DATA_FRAME ||
	    header->DataLength == 0U) {
		return;
	}

	// DroneCAN 29-bit ID: type ID = bits 23-8, service = bit 7, source node = bits 6-0
	uint32_t id = header->Identifier;
	uint32_t typeID = (id >> DRONECAN_TYPE_ID_SHIFT) & DRONECAN_TYPE_ID_MASK;
	uint32_t service = (id >> DRONECAN_SERVICE_SHIFT) & DRONECAN_SERVICE_MASK;
	uint32_t source = id & DRONECAN_SOURCE_NODE_MASK;
	int motor_index = find_motor_by_node_id((uint8_t)source);

	if (-1 == motor_index) {
		return;
	}
	if (service != 0U) {
		uint32_t service_id = (id >> DRONECAN_SERVICE_ID_SHIFT) & DRONECAN_SERVICE_ID_MASK;
		uint32_t destination = (id >> DRONECAN_DESTINATION_NODE_SHIFT) & DRONECAN_MAX_NODE_ID;
		if (service_id == PARAM_GETSET_SERVICE_ID && destination == OUR_NODE_ID &&
		    (id & DRONECAN_SERVICE_REQUEST_BIT) == 0U) {
			handle_param_getset_response(&s_motors[motor_index].param_response, rx_data,
			                             header->DataLength);
		}
		return;
	}

	uint32_t now_ms = 0;

	if (timer_get_ms(&now_ms) != W_SUCCESS) {
		++s_driver_health.timer_get_ms_fails;
		++s_driver_health.rx_errors;
		return;
	}

	uint32_t len = header->DataLength;
	if (ACTUATOR_STATUS_TYPE == typeID) {
		handle_actuator_status(motor_index, rx_data, len, now_ms);
	} else if (NODE_STATUS_TYPE == typeID) {
		handle_node_status(motor_index, rx_data, len, now_ms);
	} else if (CIRCUIT_STATUS_TYPE == typeID) {
		handle_circuit_status(motor_index, rx_data, len, now_ms);
	} else if (TEMPERATURE_STATUS_TYPE == typeID) {
		handle_temperature(motor_index, rx_data, len, now_ms);
	}
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs) {
	if (hfdcan != g_hfdcan) {
		return;
	}
	if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_MESSAGE_LOST) != 0U) {
		++s_driver_health.rx_fifo_lost_events;
	}

	// The HAL clears the interrupt flags before calling us. Multiple queued frames can share
	// one notification, so keep consuming until the FIFO is empty.
	while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1) != 0U) {
		FDCAN_RxHeaderTypeDef header;
		uint8_t data[CAN_CLASSIC_MAX_LEN];
		if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &header, data) != HAL_OK) {
			++s_driver_health.rx_errors;
			return;
		}
		handle_dronecan_frame(&header, data);
	}
}

/**
 * @brief Copy a motor's health state and validity flags together, since the RX ISR writes them.
 * The clock is read after the critical section to keep it short. Don't read it before the critical
 * section: the ISR could then store a timestamp newer than now_ms, and the unsigned age would wrap
 * and report a healthy motor as offline.
 * @param[in]  motor_id Index into s_motors
 * @param[out] snapshot Copy of the motor's state
 * @return W_SUCCESS, or W_FAILURE if the current time couldn't be read. The other fields are copied
 * either way, so the caller can still check snapshot->configured
 */
static w_status_t take_motor_snapshot(hbl3850_motor_id_t motor_id,
                                      hbl3850_motor_snapshot_t *snapshot) {
	w_status_t status = W_SUCCESS;

	// Single exit after taskEXIT_CRITICAL, so interrupts are always re-enabled
	taskENTER_CRITICAL();
	snapshot->configured = s_motors[motor_id].configured;
	snapshot->node_id = s_motors[motor_id].node_id;
	snapshot->health = s_motors[motor_id].health;
	snapshot->node_received = s_motors[motor_id].heard;
	snapshot->circuit_received = s_motors[motor_id].circuit_received;
	snapshot->temperature_received = s_motors[motor_id].temperature_received;
	taskEXIT_CRITICAL();

	if (timer_get_ms(&snapshot->now_ms) != W_SUCCESS) {
		status = W_FAILURE;
	}
	return status;
}

health_status_t hbl3850_get_status(void) {
	health_status_t status = {
		.severity = CANARDS_HEALTH_SEVERITY_HEALTH_OK,
		// TODO: add CANARDS_MODULE_ID_HBL3850 to rocketlib. AK45 is a placeholder; the two motor
		// drivers are never built together.
		.module_id = CANARDS_MODULE_ID_AK45,

		.error_bitfield = 0
	};

	bool any_configured = false;

	if (!s_driver_health.is_init) {
		status.error_bitfield |= (1U << CANARDS_MODULE_E_NOT_INIT_OFFSET);
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "Driver not initialized");
	}

	for (unsigned int motor_id = 0; motor_id < HBL3850_MOTOR_COUNT; ++motor_id) {
		hbl3850_motor_snapshot_t snap;
		w_status_t snap_status = take_motor_snapshot((hbl3850_motor_id_t)motor_id, &snap);

		// Only configured motors are checked (no continue/break, per safety-critical style)
		if (snap.configured) {
			any_configured = true;

			if (snap_status != W_SUCCESS) {
				++s_driver_health.timer_get_ms_fails;
				status.error_bitfield |= (1U << CANARDS_MODULE_E_INTERNAL_OFFSET);
				log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "Failed to get time");
			} else {
				if (!snap.node_received) {
					status.error_bitfield |= (1U << CANARDS_MODULE_E_TIMEOUT_OFFSET);
					log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850",
					         "Motor %u (node %u): no NodeStatus", motor_id, snap.node_id);
				} else {
					if ((uint32_t)(snap.now_ms - snap.health.nodestatus_timestamp_ms) >
					    HBL3850_NODE_TIMEOUT_MS) {
						status.error_bitfield |= (1U << CANARDS_MODULE_E_TIMEOUT_OFFSET);
						log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850",
						         "Motor %u (node %u): offline", motor_id, snap.node_id);
					}

					if (snap.health.node_health != 0U) {
						status.error_bitfield |= (1U << CANARDS_MODULE_E_ERROR_STATE_OFFSET);
						log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850",
						         "Motor %u (node %u): NodeStatus health %u", motor_id, snap.node_id,
						         snap.health.node_health);
					}
				}

				if ((!snap.circuit_received) ||
				    ((uint32_t)(snap.now_ms - snap.health.circuit_timestamp_ms) >
				     HBL3850_CIRCUIT_TIMEOUT_MS)) {
					status.error_bitfield |= (1U << CANARDS_MODULE_E_NO_DATA_OFFSET);
					log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850",
					         "Motor %u (node %u): no recent CircuitStatus", motor_id, snap.node_id);
				} else if (snap.health.circuit_err_flags != HBL3850_CIRCUIT_ERR_NONE) {
					status.error_bitfield |= (1U << CANARDS_MODULE_E_DEVICE_FAULT_OFFSET);
					log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850",
					         "Motor %u (node %u): circuit error flags 0x%02x", motor_id,
					         snap.node_id, snap.health.circuit_err_flags);
				}

				if ((!snap.temperature_received) ||
				    ((uint32_t)(snap.now_ms - snap.health.temp_timestamp_ms) >
				     HBL3850_TEMP_TIMEOUT_MS)) {
					status.error_bitfield |= (1U << CANARDS_MODULE_E_NO_DATA_OFFSET);
					log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850",
					         "Motor %u (node %u): no recent Temperature", motor_id, snap.node_id);
				} else if (snap.health.temp_err_flags != HBL3850_TEMP_ERR_NONE) {
					status.error_bitfield |= (1U << CANARDS_MODULE_E_DEVICE_FAULT_OFFSET);
					log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850",
					         "Motor %u (node %u): temperature error flags 0x%02x", motor_id,
					         snap.node_id, snap.health.temp_err_flags);
				}
			}
		}
	}

	if (!any_configured) {
		status.error_bitfield |= (1U << CANARDS_MODULE_E_NOT_INIT_OFFSET);
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "No motors configured");
	}

	// Driver-wide errors: report only if the counter went up since the last health check
	// TODO: read each counter once into a local and use that for the compare, log and baseline, so
	// an ISR increment between the log and the baseline update isn't lost

	if (s_driver_health.tx_errors != last_tx_errors) {
		status.error_bitfield |= (1U << CANARDS_MODULE_E_TX_FAILURE_OFFSET);
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "TX errors: %lu", s_driver_health.tx_errors);
		last_tx_errors = s_driver_health.tx_errors;
	}
	if (s_driver_health.rx_errors != last_rx_errors) {
		status.error_bitfield |= (1U << CANARDS_MODULE_E_RX_FAILURE_OFFSET);
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "RX errors: %lu", s_driver_health.rx_errors);
		last_rx_errors = s_driver_health.rx_errors;
	}
	if (s_driver_health.status_crc_fails != last_crc_fails) {
		status.error_bitfield |= (1U << CANARDS_MODULE_E_CRC_FAILED_OFFSET);
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "Status CRC fails: %lu",
		         s_driver_health.status_crc_fails);
		last_crc_fails = s_driver_health.status_crc_fails;
	}

	// Set severity last, after every bit has been added
	if (status.error_bitfield != 0U) {
		status.severity = CANARDS_HEALTH_SEVERITY_HEALTH_ERROR;
	}

	return status;
}

w_status_t hbl3850_get_health(hbl3850_motor_id_t motor_id, hbl3850_health_t *health_stats) {
	if ((unsigned int)motor_id >= HBL3850_MOTOR_COUNT) {
		++s_driver_health.invalid_args;
		return W_INVALID_PARAM;
	}

	if (!s_motors[motor_id].configured) {
		++s_driver_health.invalid_args;
		return W_INVALID_PARAM;
	}

	if (NULL == health_stats) {
		++s_driver_health.invalid_args;
		return W_FAILURE;
	}

	// Copy the raw data and its validity flags together, since the RX ISR writes them
	taskENTER_CRITICAL();
	hbl3850_health_raw_t raw = s_motors[motor_id].health;
	bool any_received = s_motors[motor_id].heard || s_motors[motor_id].circuit_received ||
	                    s_motors[motor_id].temperature_received;
	taskEXIT_CRITICAL();

	if (!any_received) {
		return W_FAILURE;
	}

	// Convert outside the critical section and the ISR to keep both short
	health_stats->node_health = raw.node_health;
	health_stats->node_mode = raw.node_mode;
	health_stats->nodestatus_timestamp_ms = raw.nodestatus_timestamp_ms;
	health_stats->voltage_v = half_to_float(raw.voltage_bits);
	health_stats->current_a = half_to_float(raw.current_bits);
	health_stats->circuit_err_flags = raw.circuit_err_flags;
	health_stats->circuit_timestamp_ms = raw.circuit_timestamp_ms;
	// DroneCAN sends temperature in Kelvin
	health_stats->temperature_c = half_to_float(raw.temperature_bits) - KELVIN_TO_CELSIUS_OFFSET;
	health_stats->temp_err_flags = raw.temp_err_flags;
	health_stats->temp_timestamp_ms = raw.temp_timestamp_ms;
	return W_SUCCESS;
}

/**
 * @brief One motor test step: send the command and wait one test period. A failed command doesn't
 * stop the test; it's counted in tx_errors and reported when the test ends.
 * @param[in] motor_id Motor under test
 * @param[in] cmd_deg  Angle to command
 */
static void motor_test_tick(hbl3850_motor_id_t motor_id, float32_t cmd_deg) {
	(void)hbl3850_send_position_cmd(motor_id, cmd_deg);
	vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_PERIOD_MS));
}

static bool wait_for_startup_angle(const hbl3850_motor_t *motor, float32_t *angle_deg) {
	TickType_t started = xTaskGetTickCount();
	while ((xTaskGetTickCount() - started) < pdMS_TO_TICKS(PARAM_GETSET_TIMEOUT_MS)) {
		taskENTER_CRITICAL();
		bool received = motor->startup_pos_received;
		uint16_t position = motor->startup_pos_bits;
		taskEXIT_CRITICAL();
		if (received) {
			*angle_deg = half_to_float(position);
			return true;
		}
		vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_PERIOD_MS));
	}
	return false;
}

// Wait for feedback published after the call. After writing trim, give the servo time to react.
static bool wait_for_test_angle(const hbl3850_motor_t *motor, const float32_t *before_write,
                                float32_t *angle_deg) {
	uint32_t started_ms;
	if (timer_get_ms(&started_ms) != W_SUCCESS) {
		return false;
	}
	bool received = false;
	TickType_t started = xTaskGetTickCount();
	while ((xTaskGetTickCount() - started) < pdMS_TO_TICKS(PARAM_GETSET_TIMEOUT_MS)) {
		hbl3850_encoder_t encoder;
		if (read_encoder_sample(motor, &encoder) &&
		    (int32_t)(encoder.timestamp_ms - started_ms) > 0 && isfinite(encoder.position_deg)) {
			*angle_deg = encoder.position_deg;
			received = true;
			if (before_write == NULL || fabsf(*angle_deg) <= MOTOR_TEST_ZERO_TOLERANCE_DEG ||
			    fabsf(*angle_deg - *before_write) >= MOTOR_TEST_ZERO_TOLERANCE_DEG) {
				return true;
			}
		}
		vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_PERIOD_MS));
	}
	return received;
}

static int64_t next_neutralpoint(const hbl3850_neutralpoint_t *param, int64_t delta) {
	if (delta > 0 && param->value > INT64_MAX - delta) {
		return param->max_value;
	}
	if (delta < 0 && param->value < INT64_MIN - delta) {
		return param->min_value;
	}
	int64_t requested = param->value + delta;
	if (requested > param->max_value) {
		return param->max_value;
	}
	if (requested < param->min_value) {
		return param->min_value;
	}
	return requested;
}

static bool trim_startup_angle(hbl3850_motor_t *motor, float32_t *angle_deg) {
	hbl3850_neutralpoint_t param;
	if (fabsf(*angle_deg) <= MOTOR_TEST_ZERO_TOLERANCE_DEG || !read_neutralpoint(motor, &param)) {
		return true;
	}

	// The correction is for the startup shaft position. Skip hardware trim if it has since moved.
	float32_t current_deg;
	if (!wait_for_test_angle(motor, NULL, &current_deg) ||
	    fabsf(current_deg - *angle_deg) > MOTOR_TEST_STARTUP_DRIFT_TOLERANCE_DEG) {
		return true;
	}

	// Start with the documented resolution and measure the sign and scale of the actual response.
	float32_t feedback_deg_per_unit = -MKS_NEUTRALPOINT_STEP_DEG;
	for (unsigned attempt = 0U; attempt < MOTOR_TEST_MAX_TRIM_WRITES; ++attempt) {
		int64_t delta = llroundf(-*angle_deg / feedback_deg_per_unit);
		if (delta == 0) {
			break;
		}
		int64_t previous_trim = param.value;
		param.value = next_neutralpoint(&param, delta);
		if (param.value == previous_trim) {
			log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "Neutralpoint reached servo trim limit");
			break;
		}
		if (!queue_neutralpoint_write(motor, &param)) {
			log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "Could not queue neutralpoint write");
			break;
		}
		motor->test_trim_written = true;

		// Use Actuator.Status to select the next correction. No position commands are sent here.
		float32_t previous_deg = current_deg;
		if (!wait_for_test_angle(motor, &previous_deg, &current_deg)) {
			return false;
		}
		*angle_deg = current_deg;
		if (fabsf(current_deg) <= MOTOR_TEST_ZERO_TOLERANCE_DEG) {
			return true;
		}
		float32_t change_deg = current_deg - previous_deg;
		if (fabsf(change_deg) < MOTOR_TEST_ZERO_TOLERANCE_DEG) {
			log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "Encoder did not respond to neutralpoint");
			break;
		}
		feedback_deg_per_unit = change_deg / (float32_t)(param.value - previous_trim);
	}
	return true;
}

static w_status_t motor_test_zero_at_startup_position(hbl3850_motor_t *motor) {
	if (motor->test_zero_ready) {
		return W_SUCCESS;
	}
	float32_t angle_deg;
	// If feedback was lost after a queued write, resolve the reference before sending movement.
	bool have_angle;
	if (motor->test_trim_written) {
		have_angle = wait_for_test_angle(motor, NULL, &angle_deg);
	} else {
		have_angle = wait_for_startup_angle(motor, &angle_deg) && trim_startup_angle(motor, &angle_deg);
	}
	if (!have_angle) {
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "No encoder feedback for test zero");
		return W_FAILURE;
	}

	// The remaining angle is the startup shaft position in the servo's current coordinates.
	motor->test_zero_offset_deg = fabsf(angle_deg) <= MOTOR_TEST_ZERO_TOLERANCE_DEG ? 0.0F : angle_deg;
	motor->test_zero_ready = true;
	if (motor->test_zero_offset_deg != 0.0F) {
		log_text(LOG_WAIT_MS, LOG_LVL_WARN, "hbl3850", "Using software zero offset %ld (0.1 deg)",
		         lroundf(motor->test_zero_offset_deg * MKS_NEUTRALPOINT_UNITS_PER_DEG));
	}
	return W_SUCCESS;
}

/**
 * @brief Command a fixed angle for duration_ms. The first command is a jump at full speed, and
 * resending it every test period keeps the servo's command-lost failsafe from releasing it.
 * @param[in] motor_id    Motor under test
 * @param[in] angle_deg   Angle to hold
 * @param[in] duration_ms How long to hold it
 * @return W_SUCCESS, or W_FAILURE if the time couldn't be read
 */
static w_status_t motor_test_hold(hbl3850_motor_id_t motor_id, float32_t angle_deg,
                                  uint32_t duration_ms) {
	uint32_t start_ms = 0U;
	if (W_SUCCESS != timer_get_ms(&start_ms)) {
		return W_FAILURE;
	}
	uint32_t now_ms = start_ms;

	while ((now_ms - start_ms) < duration_ms) {
		motor_test_tick(motor_id, angle_deg);
		if (W_SUCCESS != timer_get_ms(&now_ms)) {
			return W_FAILURE;
		}
	}
	return W_SUCCESS;
}

w_status_t hbl3850_motor_test(hbl3850_motor_id_t motor_id) {
	if (motor_id >= HBL3850_MOTOR_COUNT) {
		++s_driver_health.invalid_args;
		return W_INVALID_PARAM;
	}
	if (!s_motors[motor_id].configured) {
		++s_driver_health.invalid_args;
		return W_INVALID_PARAM;
	}
	if (!s_driver_health.is_init) {
		return W_FAILURE;
	}

	// 1. Set the startup position as zero, using a command offset for any remaining error.
	w_status_t status = motor_test_zero_at_startup_position(&s_motors[motor_id]);
	if (W_SUCCESS != status) {
		return status;
	}
	uint32_t tx_errors_at_start = s_driver_health.tx_errors;

	// 2. The slow sweep is disabled for this test.

	// 3. Wait 10 s at +20
	status = motor_test_hold(motor_id, MOTOR_TEST_RAMP_LIMIT_DEG, MOTOR_TEST_HOLD_MS);
	if (W_SUCCESS != status) {
		return status;
	}

	// 4. Command back to 0 (no speed limit from here on) and wait 10 s
	status = motor_test_hold(motor_id, MOTOR_TEST_START_DEG, MOTOR_TEST_HOLD_MS);
	if (W_SUCCESS != status) {
		return status;
	}

	// 5. 0 -> 1 -> -1 -> 2 -> -2 -> ... -> 10 -> -10, 0.5 s each
	status = motor_test_hold(motor_id, MOTOR_TEST_START_DEG, MOTOR_TEST_STEP_MS);
	if (W_SUCCESS != status) {
		return status;
	}
	// for (int32_t deg = 1; deg <= 20; ++deg) {
	// 	status = motor_test_hold(motor_id, (float32_t)deg, MOTOR_TEST_STEP_MS);
	// 	if (W_SUCCESS != status) {
	// 		return status;
	// 	}
	// 	status = motor_test_hold(motor_id, (float32_t)(-deg), MOTOR_TEST_STEP_MS);
	// 	if (W_SUCCESS != status) {
	// 		return status;
	// 	}
	// }

	// 6. Wait 10 s at -10, where step 5 ended
	status = motor_test_hold(motor_id, -(float32_t)MOTOR_TEST_ALT_MAX_DEG, MOTOR_TEST_HOLD_MS);
	if (W_SUCCESS != status) {
		return status;
	}

	// 7. -20 -> -10 -> 10 -> 20 -> 10 -> 0 -> -10 -> -20 -> 20, 0.5 s each
	const uint32_t step_sequence_len =
		sizeof(MOTOR_TEST_STEP_SEQUENCE_DEG) / sizeof(MOTOR_TEST_STEP_SEQUENCE_DEG[0]);
	for (uint32_t i = 0U; i < step_sequence_len; ++i) {
		status = motor_test_hold(motor_id, MOTOR_TEST_STEP_SEQUENCE_DEG[i], MOTOR_TEST_STEP_MS);
		if (W_SUCCESS != status) {
			return status;
		}
	}

	float32_t motor_slow_seq[4] = {0.0, -60, 20, 0.0};

	float32_t last_enc_data = 0;

	for (uint8_t i = 0; i < 4; ++i) {
		hbl3850_encoder_t enc = {0};
		last_enc_data = 1000;
		hbl3850_get_encoder(motor_id, &enc);
		float32_t diff = ((enc.position_deg -  s_motors[motor_id].test_zero_offset_deg) > motor_slow_seq[i]) ? -1 : 1;
		while (W_SUCCESS == hbl3850_get_encoder(motor_id, &enc) && ((enc.position_deg -  s_motors[motor_id].test_zero_offset_deg) != last_enc_data) && ((motor_slow_seq[i] - (enc.position_deg -  s_motors[motor_id].test_zero_offset_deg)) * diff > 0)) {
			motor_test_hold(motor_id, (enc.position_deg -  s_motors[motor_id].test_zero_offset_deg) + diff * 5, 50);
			motor_test_hold(motor_id, (enc.position_deg -  s_motors[motor_id].test_zero_offset_deg) + diff * 5, 50);

			last_enc_data = (enc.position_deg -  s_motors[motor_id].test_zero_offset_deg);
		}
	}


	const uint32_t step_sequence_len_2 =
		sizeof(MOTOR_TEST_STEP_SEQUENCE_DEG_2) / sizeof(MOTOR_TEST_STEP_SEQUENCE_DEG_2[0]);
	for (uint32_t i = 0U; i < step_sequence_len_2; ++i) {
		status = motor_test_hold(motor_id, MOTOR_TEST_STEP_SEQUENCE_DEG_2[i], MOTOR_TEST_STEP_MS);
		if (W_SUCCESS != status) {
			return status;
		}
	}

	// Failed commands don't stop the test, so report them here
	if (s_driver_health.tx_errors != tx_errors_at_start) {
		return W_FAILURE;
	}
	return W_SUCCESS;
}
#elif !defined(MOTOR_TYPE)
#warning "REQUIRE A MOTOR_TYPE defined"
#endif
