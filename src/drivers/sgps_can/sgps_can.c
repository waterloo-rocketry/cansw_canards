#include "FreeRTOS.h"
#include "task.h"

#include "application/can_handler/can_telemetry_scaling.h"
#include "application/telemetry/telemetry.h"
#include "common/math/math.h"
#include "drivers/sgps_can/sgps_can.h"
#include "drivers/timer/timer.h"

typedef struct {
	uint8_t num_sat;
	uint8_t quality;
} gps_info_t;

typedef struct {
	float32_t baro_pressure_pa;
	float32_t baro_temp_deg;
} baro_ms5611_t;

typedef struct {
	uint32_t altitude;
	uint8_t daltitude;
} gps_altitude_t;

/**
 * @note is_valid is a flag to check if data has been received
 */
typedef struct {
	vector3d_t mag_buffer;
	uint32_t timestamp;
	bool is_valid;
} iis2mdc_data_t;

typedef struct {
	gps_utc_time_t utc_time_buffer;
	uint32_t timestamp;
	bool is_valid;
} gps_utc_time_data_t;

typedef struct {
	gps_latitude_data_t lat_buffer;
	uint32_t timestamp;
	bool is_valid;
} gps_lat_data_t;

typedef struct {
	gps_longitude_data_t lon_buffer;
	uint32_t timestamp;
	bool is_valid;
} gps_lon_data_t;

typedef struct {
	gps_info_t gps_info_buffer;
	uint32_t timestamp;
	bool is_valid;
} gps_info_data_t;

typedef struct {
	gps_altitude_t altitude_buffer;
	uint32_t timestamp;
	bool is_valid;
} gps_altitude_data_t;

typedef struct {
	baro_ms5611_t baro_buffer;
	uint32_t timestamp;
	bool is_valid;
} ms5611_data_t;

iis2mdc_data_t iis2mdc_data = {0};
gps_utc_time_data_t gps_utc_time_data = {0};
gps_lat_data_t gps_lat_data = {0};
gps_lon_data_t gps_lon_data = {0};
gps_altitude_data_t gps_altitude_data = {0};
gps_info_data_t gps_info_data = {0};
ms5611_data_t ms5611_data = {0};

/**
 * @brief callback function for the IIS2MDC mag sensor; raised when corresponding can message is
 * read and writes to buffer
 * @param msg incoming can message
 * @note the mag sensor has some encoding before being sent to the can, so we need to decode here
 * @return status of the operation
 */
static w_status_t iis2mdc_mag_callback(const can_msg_t *msg) {
	can_dem_3d_sensor_id_t sensor_id = DEM_3D_SENSOR_ENUM_MAX;
	uint16_t x = 0;
	uint16_t y = 0;
	uint16_t z = 0;
	if (W_SUCCESS != get_3d_analog_sensor_data_16bit(msg, &sensor_id, &x, &y, &z)) {
		return W_FAILURE;
	}
	if (DEM_3D_SENSOR_CANARD_IIS2MDC_MAG == sensor_id) {
		if (W_SUCCESS != timer_get_ms(&iis2mdc_data.timestamp)) {
			return W_FAILURE;
		}
		taskENTER_CRITICAL();
		iis2mdc_data.mag_buffer.x =
			(float64_t)((x - TELEMETRY_INT16_OFFSET)) / can_scale_factor[SCALE_BOARD_MAG].scale;
		iis2mdc_data.mag_buffer.y =
			(float64_t)((y - TELEMETRY_INT16_OFFSET)) / can_scale_factor[SCALE_BOARD_MAG].scale;
		iis2mdc_data.mag_buffer.z =
			(float64_t)((z - TELEMETRY_INT16_OFFSET)) / can_scale_factor[SCALE_BOARD_MAG].scale;
		taskEXIT_CRITICAL();
		iis2mdc_data.is_valid = true;
	}
	return W_SUCCESS;
}

/**
 * @brief callback function for the gps timestamp can message and writes message to buffer.
 * @param msg incoming can message
 * @return status of the operation
 */
static w_status_t sgps_can_utc_time_callback(const can_msg_t *msg) {
	uint8_t utc_hours = 0;
	uint8_t utc_minutes = 0;
	uint8_t utc_seconds = 0;
	uint8_t utc_dseconds = 0;
	if (W_SUCCESS != get_gps_time(msg, &utc_hours, &utc_minutes, &utc_seconds, &utc_dseconds)) {
		return W_FAILURE;
	}
	if (W_SUCCESS != timer_get_ms(&gps_utc_time_data.timestamp)) {
		return W_FAILURE;
	}
	taskENTER_CRITICAL();
	// TODO: check whether data is valid
	gps_utc_time_data.utc_time_buffer.utc_hours = utc_hours;
	gps_utc_time_data.utc_time_buffer.utc_minutes = utc_minutes;
	gps_utc_time_data.utc_time_buffer.utc_seconds = utc_seconds;
	gps_utc_time_data.utc_time_buffer.utc_dseconds = utc_dseconds;
	taskEXIT_CRITICAL();
	gps_utc_time_data.is_valid = true;
	return W_SUCCESS;
}

/**
 * @brief callback function for the gps altitude can message and writes message to buffer.
 * @param msg incoming can message
 * @return status of the operation
 */
static w_status_t sgps_can_altitude_callback(const can_msg_t *msg) {
	uint32_t altitude = 0;
	uint8_t daltitude = 0;
	if (W_SUCCESS != get_gps_alt(msg, &altitude, &daltitude)) {
		return W_FAILURE;
	}
	if (W_SUCCESS != timer_get_ms(&gps_altitude_data.timestamp)) {
		return W_FAILURE;
	}
	taskENTER_CRITICAL();
	gps_altitude_data.altitude_buffer.altitude = altitude;
	gps_altitude_data.altitude_buffer.daltitude = daltitude;
	taskEXIT_CRITICAL();

	gps_altitude_data.is_valid = true;
	return W_SUCCESS;
}

/**
 * @brief callback function for the gps latitude can message and writes message to buffer.
 * @param msg incoming can message
 * @return status of the operation
 */
static w_status_t sgps_can_latitude_callback(const can_msg_t *msg) {
	uint8_t lat_degrees = 0;
	uint8_t lat_minutes = 0;
	uint16_t lat_dminutes = 0;
	uint8_t lat_dir = 0;
	if (W_SUCCESS != get_gps_lat(msg, &lat_degrees, &lat_minutes, &lat_dminutes, &lat_dir)) {
		return W_FAILURE;
	}
	if (W_SUCCESS != timer_get_ms(&gps_lat_data.timestamp)) {
		return W_FAILURE;
	}
	taskENTER_CRITICAL();
	gps_lat_data.lat_buffer.lat_degrees = lat_degrees;
	gps_lat_data.lat_buffer.lat_minutes = lat_minutes;
	gps_lat_data.lat_buffer.lat_dminutes = lat_dminutes;
	gps_lat_data.lat_buffer.lat_dir = lat_dir;
	taskEXIT_CRITICAL();
	gps_lat_data.is_valid = true;
	return W_SUCCESS;
}

/**
 * @brief callback function for the gps longitude can message and writes message to buffer.
 * @param msg incoming can message
 * @return status of the operation
 */
static w_status_t sgps_can_longitude_callback(const can_msg_t *msg) {
	uint8_t lon_degrees = 0;
	uint8_t lon_minutes = 0;
	uint16_t lon_dminutes = 0;
	uint8_t lon_dir = 0;
	if (W_SUCCESS != get_gps_lon(msg, &lon_degrees, &lon_minutes, &lon_dminutes, &lon_dir)) {
		return W_FAILURE;
	}
	if (W_SUCCESS != timer_get_ms(&gps_lon_data.timestamp)) {
		return W_FAILURE;
	}
	taskENTER_CRITICAL();
	gps_lon_data.lon_buffer.lon_degrees = lon_degrees;
	gps_lon_data.lon_buffer.lon_minutes = lon_minutes;
	gps_lon_data.lon_buffer.lon_dminutes = lon_dminutes;
	gps_lon_data.lon_buffer.lon_dir = lon_dir;
	taskEXIT_CRITICAL();
	gps_lon_data.is_valid = true;
	return W_SUCCESS;
}

/**
 * @brief callback function for the gps info can message and writes message to buffer.
 * @param msg incoming can message
 * @return status of the operation
 */
static w_status_t sgps_can_info_callback(const can_msg_t *msg) {
	uint8_t num_sat = 0;
	uint8_t quality = 0;

	if (W_SUCCESS != get_gps_info(msg, &num_sat, &quality)) {
		return W_FAILURE;
	}
	if (W_SUCCESS != timer_get_ms(&gps_info_data.timestamp)) {
		return W_FAILURE;
	}
	taskENTER_CRITICAL();
	gps_info_data.gps_info_buffer.num_sat = num_sat;
	gps_info_data.gps_info_buffer.quality = quality;
	taskEXIT_CRITICAL();
	gps_info_data.is_valid = true;
	return W_SUCCESS;
}

/**
 * @brief callback function for the ms5611 barometer can message and writes message to buffer.
 * @param msg incoming can message
 * @note board baro scaling is equal to 1
 * @return status of the operation
 */
static w_status_t ms5611_baro_callback(const can_msg_t *msg) {
	can_dem_2d_sensor_id_t sensor_id = DEM_2D_SENSOR_ENUM_MAX;
	uint32_t baro_pressure_pa = 0;
	uint32_t baro_temp_deg = 0;
	if (W_SUCCESS !=
	    get_2d_analog_sensor_data_24bit(msg, &sensor_id, &baro_pressure_pa, &baro_temp_deg)) {
		return W_FAILURE;
	}
	if (DEM_2D_SENSOR_CANARD_MS5611_BARO_TEMP == sensor_id) {
		if (W_SUCCESS != timer_get_ms(&ms5611_data.timestamp)) {
			return W_FAILURE;
		}
		taskENTER_CRITICAL();
		ms5611_data.baro_buffer.baro_pressure_pa = (float32_t)baro_pressure_pa;
		ms5611_data.baro_buffer.baro_temp_deg = (float32_t)baro_temp_deg;
		taskEXIT_CRITICAL();
		ms5611_data.is_valid = true;
	}
	return W_SUCCESS;
}

/**
 * @brief initiates this current driver and registers all callback function with corresponding can
 * message type
 * @param none
 * @return status of the operation
 */
w_status_t sgps_can_init(void) {
	if (W_SUCCESS != can_handler_register_callback(MSG_SENSOR_3D_ANALOG16, iis2mdc_mag_callback) ||
	    W_SUCCESS != can_handler_register_callback(MSG_GPS_TIMESTAMP, sgps_can_utc_time_callback) ||
	    W_SUCCESS != can_handler_register_callback(MSG_GPS_ALTITUDE, sgps_can_altitude_callback) ||
	    W_SUCCESS != can_handler_register_callback(MSG_GPS_LATITUDE, sgps_can_latitude_callback) ||
	    W_SUCCESS !=
	        can_handler_register_callback(MSG_GPS_LONGITUDE, sgps_can_longitude_callback) ||
	    W_SUCCESS != can_handler_register_callback(MSG_GPS_INFO, sgps_can_info_callback) ||
	    W_SUCCESS != can_handler_register_callback(MSG_SENSOR_2D_ANALOG24, ms5611_baro_callback)) {
		return W_FAILURE;
	}
	return W_SUCCESS;
}

/**
 * @brief read the freshest magnetometer vector provided over CAN
 * @param[out] mag_data outputs the three-axis magnetic-field reading
 * @param[out] timestamp_ms outputs the timestamp of when we first recived the message over CAN
 * @return status of the operation
 */
w_status_t sgps_can_get_iis2mdc(vector3d_t *mag_data, uint32_t *timestamp_ms) {
	if ((NULL == mag_data) || (NULL == timestamp_ms)) {
		return W_FAILURE;
	}
	if (!iis2mdc_data.is_valid) {
		return W_NO_DATA;
	}
	taskENTER_CRITICAL();
	mag_data->x = iis2mdc_data.mag_buffer.x;
	mag_data->y = iis2mdc_data.mag_buffer.y;
	mag_data->z = iis2mdc_data.mag_buffer.z;
	*timestamp_ms = iis2mdc_data.timestamp;
	taskEXIT_CRITICAL();
	return W_SUCCESS;
}

/**
 * @brief reads the latest gps UTC time received over CAN
 * @param[out] utc_time_data  outputs the GPS UTC time data
 * @param[out] timestamp_ms  outputs the timestamp of when we first recived the message over CAN
 * @note the utc_time_data gives out the time from the gps board while the timestamp is the time of
 * the board that this function is running off
 * @return status of the operation
 */
w_status_t sgps_can_get_utc_time(gps_utc_time_t *utc_time_data, uint32_t *timestamp_ms) {
	if ((NULL == utc_time_data) || (NULL == timestamp_ms)) {
		return W_FAILURE;
	}
	if (!gps_utc_time_data.is_valid) {
		return W_NO_DATA;
	}
	taskENTER_CRITICAL();
	utc_time_data->utc_hours = gps_utc_time_data.utc_time_buffer.utc_hours;
	utc_time_data->utc_minutes = gps_utc_time_data.utc_time_buffer.utc_minutes;
	utc_time_data->utc_seconds = gps_utc_time_data.utc_time_buffer.utc_seconds;
	utc_time_data->utc_dseconds = gps_utc_time_data.utc_time_buffer.utc_dseconds;
	*timestamp_ms = gps_utc_time_data.timestamp;
	taskEXIT_CRITICAL();
	return W_SUCCESS;
}

/**
 * @brief read freshest GPS latitude in the degrees/minutes representation of the CAN message
 * @param[out] latitude outputs latitude in degrees, minutes, deciminutes, and direction
 * @param[out] timestamp_ms outputs the timestamp of when we first recived the message over CAN
 * @return status of the operation
 */
w_status_t sgps_can_get_latitude(gps_latitude_data_t *latitude, uint32_t *timestamp_ms) {
	if (!gps_lat_data.is_valid) {
		return W_NO_DATA;
	}
	if ((NULL == latitude) || (NULL == timestamp_ms)) {
		return W_FAILURE;
	}
	taskENTER_CRITICAL();
	latitude->lat_degrees = gps_lat_data.lat_buffer.lat_degrees;
	latitude->lat_minutes = gps_lat_data.lat_buffer.lat_minutes;
	latitude->lat_dminutes = gps_lat_data.lat_buffer.lat_dminutes;
	latitude->lat_dir = gps_lat_data.lat_buffer.lat_dir;
	*timestamp_ms = gps_lat_data.timestamp;
	taskEXIT_CRITICAL();
	return W_SUCCESS;
}

/**
 * @brief read freshest GPS longitude in the degrees/minutes representation of the CAN message
 * @param[out] longitude outputs longitude in degrees, minutes, deciminutes, and direction
 * @param[out] timestamp_ms outputs the timestamp of when we first recived the message over CAN
 * @return status of the operation
 */
w_status_t sgps_can_get_longitude(gps_longitude_data_t *longitude, uint32_t *timestamp_ms) {
	if (!gps_lon_data.is_valid) {
		return W_NO_DATA;
	}
	if ((NULL == longitude) || (NULL == timestamp_ms)) {
		return W_FAILURE;
	}
	taskENTER_CRITICAL();
	longitude->lon_degrees = gps_lon_data.lon_buffer.lon_degrees;
	longitude->lon_minutes = gps_lon_data.lon_buffer.lon_minutes;
	longitude->lon_dminutes = gps_lon_data.lon_buffer.lon_dminutes;
	longitude->lon_dir = gps_lon_data.lon_buffer.lon_dir;
	*timestamp_ms = gps_lon_data.timestamp;
	taskEXIT_CRITICAL();
	return W_SUCCESS;
}

/**
 * @brief read freshest GPS altitude in the degrees/minutes representation of the CAN message
 * @param[out] altitude outputs gps altitude
 * @param[out] daltitude  outputs the gps deci-altitude
 * @param[out] timestamp_ms  outputs the timestamp of when we first recived the message over CAN
 * @note there is lacking documentation on the daltitude data
 * @return status of the operation
 */
w_status_t sgps_can_get_altitude(uint32_t *altitude, uint8_t *daltitude, uint32_t *timestamp_ms) {
	if (!gps_altitude_data.is_valid) {
		return W_NO_DATA;
	}
	if ((NULL == altitude) || (NULL == daltitude) || (NULL == timestamp_ms)) {
		return W_FAILURE;
	}
	taskENTER_CRITICAL();
	*altitude = gps_altitude_data.altitude_buffer.altitude;
	*daltitude = gps_altitude_data.altitude_buffer.daltitude;
	*timestamp_ms = gps_altitude_data.timestamp;
	taskEXIT_CRITICAL();
	return W_SUCCESS;
}

/**
 * @brief read freshest gps info received over CAN
 * @param[out] num_sat  outputs the number of satellites
 * @param[out] quality outputs the quality of the GPS fix
 * @param[out] timestamp_ms outputs the timestamp of when we first recived the message over CAN
 * @return status of the operation
 */
w_status_t sgps_can_get_info(uint8_t *num_sat, uint8_t *quality, uint32_t *timestamp_ms) {
	if (!gps_info_data.is_valid) {
		return W_NO_DATA;
	}
	if ((NULL == num_sat) || (NULL == quality) || (NULL == timestamp_ms)) {
		return W_FAILURE;
	}
	taskENTER_CRITICAL();
	*num_sat = gps_info_data.gps_info_buffer.num_sat;
	*quality = gps_info_data.gps_info_buffer.quality;
	*timestamp_ms = gps_info_data.timestamp;
	taskEXIT_CRITICAL();
	return W_SUCCESS;
}

/**
 * @brief read freshest barometric pressure and temperature received over CAN
 * @param[out] baro_pressure_pa outputs barometer pressure in Pa
 * @param[out] baro_temp_deg outputs barometer temperature in degrees Celsius
 * @param[out] timestamp_ms outputs the timestamp of when we first recived the message over CAN
 * @return status of the operation
 */
w_status_t sgps_can_get_ms5611(float32_t *baro_pressure_pa, float32_t *baro_temp_deg,
                               uint32_t *timestamp_ms) {
	if (!ms5611_data.is_valid) {
		return W_NO_DATA;
	}
	if ((NULL == baro_pressure_pa) || (NULL == baro_temp_deg) || (NULL == timestamp_ms)) {
		return W_FAILURE;
	}
	taskENTER_CRITICAL();
	*baro_pressure_pa = ms5611_data.baro_buffer.baro_pressure_pa;
	*baro_temp_deg = ms5611_data.baro_buffer.baro_temp_deg;
	*timestamp_ms = ms5611_data.timestamp;
	taskEXIT_CRITICAL();
	return W_SUCCESS;
}

