#ifndef HBL3850_DRIVER_H
#define HBL3850_DRIVER_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "rocketlib.h"
#include "stm32h7xx_hal.h"

#include "application/health_checks/health_checks.h"

// Motor IDs
typedef enum {
	HBL3850_MOTOR_1 = 0,
	HBL3850_MOTOR_2 = 1,
	HBL3850_MOTOR_3 = 2,
	HBL3850_MOTOR_4 = 3,
	HBL3850_MOTOR_COUNT = 4
} hbl3850_motor_id_t;

// CircuitStatus error flags
typedef enum {
	HBL3850_NODE_HEALTH_OK = 0,
	// below are unused
	HBL3850_NODE_HEALTH_WARNING = 1,
	HBL3850_NODE_HEALTH_ERROR = 2,
	HBL3850_NODE_HEALTH_CRITICAL = 3
} hbl3850_node_health_t;

// CircuitStatus error flags
typedef enum {
	HBL3850_NODE_MODE_OPERATIONAL = 0,
	HBL3850_NODE_HEALTH_INITIALIZATION = 1, // not used by HBL3850
	HBL3850_NODE_HEALTH_MAINTANCE = 2,
	HBL3850_NODE_HEALTH_SOFTWARE_UPDATE = 3,
	HBL3850_NODE_HEALTH_OFFLINE = 7 // not used by HBL3850
} hbl3850_node_mode_t;

// CircuitStatus error flags
typedef enum {
	HBL3850_CIRCUIT_ERR_NONE = 0,
	HBL3850_CIRCUIT_ERR_OVERVOLTAGE = 1,
	HBL3850_CIRCUIT_ERR_UNDERVOLTAGE = 2,
	HBL3850_CIRCUIT_ERR_OVERCURRENT = 4,
	HBL3850_CIRCUIT_ERR_OVERCURRENT_PROTECTION = 8
} hbl3850_circuit_err_t;

// Temperature error flags
typedef enum {
	HBL3850_TEMP_ERR_NONE = 0,
	HBL3850_TEMP_ERR_OVERHEATING = 1,
	HBL3850_TEMP_ERR_OVERCOOLING = 2
} hbl3850_temp_err_t;

/**
 * @brief Decoded encoder values from Motor encoder
 */
typedef struct {
	float32_t position_deg;
	float32_t speed_dps;
	uint32_t timestamp_ms;
} hbl3850_encoder_t;

/**
 * @brief (Decoded) health values from NodeStatus, CircuitStatus and Temperature. Also includes
 * circuit and temperature errors
 */
typedef struct {
	hbl3850_node_health_t node_health;
	hbl3850_node_mode_t node_mode;
	uint32_t nodestatus_timestamp_ms;
	float32_t voltage_v;
	float32_t current_a;
	hbl3850_circuit_err_t circuit_err_flags;
	uint32_t circuit_timestamp_ms;
	float32_t temperature_c;
	hbl3850_temp_err_t temp_err_flags;
	uint32_t temp_timestamp_ms;
} hbl3850_health_t;

/**
 * @brief Assign a motor node ID and actuator ID
 * @param[in] motor_id Which motor (HBL3850_MOTOR_1..HBL3850_MOTOR_4)
 * @param[in] node_id Motor's DroneCAN node ID (1..127), set on the motor with the GUI Tool
 * @param[in] actuator_id Motor's actuator ID, used in ArrayCommand
 * @return W_SUCCESS, W_FAILURE if hbl3850_driver_init has been called, or W_INVALID_PARAM
 * if motor_id is invalid or already configured, node_id is outside 1..127 or is this board's own
 * node ID, or node_id or actuator_id is already used by another motor
 */
w_status_t hbl3850_motor_init(hbl3850_motor_id_t motor_id, uint8_t node_id, uint8_t actuator_id);

/**
 * @brief Initialize hbl3850 driver. Start FDCAN peripheral. Call hbl3850_motor_init() for each
 * motor before calling this.
 * @param[in] hfdcan Pointer to FDCAN handle struct for FDCAN peripheral
 * @param[in] can_init_timeout_ms Amount of time to wait to receive NodeStatus
 * @return W_SUCCESS, W_INVALID_PARAM if hfdcan is NULL, W_FAILURE if no motors are configured,
 * if CAN setup fails, if a configured motor isn't heard within the timeout,
 * or if the driver has already initialized successfully.
 */
w_status_t hbl3850_driver_init(FDCAN_HandleTypeDef *hfdcan, const uint32_t can_init_timeout_ms);

/**
 * @brief Send a position command. Apply any startup-zero offset, then clip the resulting angle to
 * +/-60 degrees and convert it to a unitless ArrayCommand value (between -1 and 1).
 * @param[in] motor_id Which motor (HBL3850_MOTOR_1..HBL3850_MOTOR_4)
 * @param[in] angle_deg Position command in degrees
 * @return W_SUCCESS on success, W_FAILURE on error, W_INVALID_PARAM if motor_id is invalid or not
 * configured, or angle_deg is NaN
 */
w_status_t hbl3850_send_position_cmd(hbl3850_motor_id_t motor_id, float32_t angle_deg);

/**
 * @brief Copies the motor's latest encoder reading to an hbl3850_encoder_t struct variable
 * @param[in] motor_id Which motor (HBL3850_MOTOR_1..HBL3850_MOTOR_4)
 * @param[out] encoder Pointer to hbl3850_encoder_t struct variable
 * @return W_SUCCESS on success, W_FAILURE if encoder is NULL or no reading received yet,
 * W_INVALID_PARAM if motor_id is invalid or not configured
 */
w_status_t hbl3850_get_encoder(hbl3850_motor_id_t motor_id, hbl3850_encoder_t *encoder);

// HAL_FDCAN_RxFifo1Callback is declared by HAL

/**
 * @brief Get and report the HBL3850 status for the health check system. Built from the latest
 * NodeStatus, CircuitStatus and Temperature values.
 * @return CAN board status bitfield
 */
health_status_t hbl3850_get_status(void);

/**
 * @brief Copy the latest decoded health values (NodeStatus, CircuitStatus, Temperature) into
 * health_stats
 * @param[in] motor_id Which motor (HBL3850_MOTOR_1..HBL3850_MOTOR_4)
 * @param[out] health_stats Pointer to hbl3850_health_t struct variable
 * @return W_SUCCESS on success, W_FAILURE if health_stats is NULL or no health data received yet,
 * W_INVALID_PARAM if motor_id is invalid or not configured
 */
w_status_t hbl3850_get_health(hbl3850_motor_id_t motor_id, hbl3850_health_t *health_stats);

/**
 * @brief Run the bench motor test procedure on one motor. Blocks until the procedure finishes.
 * Steps: ramp to 0 at 1 deg/s, ramp to -20 then +20 at 1 deg/s, wait 10 s, jump to 0 and wait 10 s,
 * step 0, +/-1 ... +/-10 every 0.5 s, wait 10 s, then step -20, -10, 10, 20, 10, 0, -10, -20, 20
 * every 0.5 s. Commands are resent every 20 ms, so waits don't trip the servo's command-lost
 * failsafe. Nothing else may command the motor while this runs.
 * @param[in] motor_id Which motor (HBL3850_MOTOR_1..HBL3850_MOTOR_4)
 * @return W_SUCCESS, W_INVALID_PARAM if motor_id is invalid or not configured, or W_FAILURE if the
 * driver isn't initialized, the start angle or time couldn't be read, or any command failed
 */
w_status_t hbl3850_motor_test(hbl3850_motor_id_t motor_id);

#endif // HBL3850_DRIVER_H
