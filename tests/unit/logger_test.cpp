#include "fff.h"
#include <gtest/gtest.h>
#include <string.h>

DEFINE_FFF_GLOBALS;

extern "C" {
#include "FreeRTOS.h"
#include "application/fsm/fsm.h"
#include "application/logger/log.h"
#include "application/logger/log_definitions.h"
#include "application/logging_formatter/logging_formatter.h"
#include "drivers/gpio/gpio.h"
#include "drivers/timer/timer.h"
#include "queue.h"
#include "rocketlib.h"
#include "semphr.h"
#include "task.h"

FAKE_VALUE_FUNC(w_status_t, timer_get_ms, uint32_t *);
// log.c reaches raw_logger only through logging_formatter, so fake that layer
FAKE_VALUE_FUNC(w_status_t, logging_formatter_create_file, formatter_file_ctx_t *,
                logging_formatter_data_type_t);
FAKE_VALUE_FUNC(w_status_t, logging_formatter_write, const uint8_t *, uint32_t,
                formatter_file_ctx_t *);
FAKE_VALUE_FUNC(fsm_state_t, fsm_get_state);
FAKE_VALUE_FUNC(w_status_t, gpio_toggle, gpio_pin_t, uint32_t);
}

// Mirror of the private log_error_msg_t in log.c, used to decode records from the error buffer
typedef struct {
	uint32_t timestamp;
	log_error_id_t log_error_id;
	log_task_id_t log_task_id;
	log_file_id_t log_file_id;
	uint16_t line_number;
	uint16_t counter;
	uint32_t args[MAX_LOG_ERROR_ARGS];
} test_error_msg_t;

static_assert(sizeof(test_error_msg_t) == MAX_ERROR_MSG_LENGTH, "must match log_error_msg_t");

// C++ stand-in for LOG_ERROR
#define TEST_LOG_ERROR(site, timeout, error_id, ...)                                               \
	([&]() {                                                                                       \
		const uint32_t test_log_error_args_[MAX_LOG_ERROR_ARGS] = {__VA_ARGS__};                   \
		return log_error((site), (timeout), LOG_FILES_TELEMETRY_C, 42, (error_id),                 \
		                 test_log_error_args_);                                                    \
	}())

// Dummy handles handed out by the FreeRTOS fakes. Queues are created in the order data, text, error
static int error_queue_dummy = 0;
static int data_queue_dummy = 0;
static int text_queue_dummy = 0;
static QueueHandle_t queue_handles[] = {&data_queue_dummy, &text_queue_dummy, &error_queue_dummy};
static int mutex_dummy = 0;
static int counting_sem_dummy = 0;

// Controllable fake state
static uint32_t mock_now_ms = 0;
static BaseType_t mutex_take_result = pdPASS;

// The error buffer passed to xQueueSendToBack once it fills up (buffer data is at offset 0)
static const char *captured_error_buffer = nullptr;

// Timer custom function to get any time
static w_status_t timer_get_ms_custom(uint32_t *p_ms) {
	*p_ms = mock_now_ms;
	return W_SUCCESS;
}

// Semaphore custom
static BaseType_t semaphore_take_custom(SemaphoreHandle_t handle, TickType_t) {
	// log_reset_buffer() drains counting semaphores until a take fails, so always fail those
	if (handle == &counting_sem_dummy) {
		return pdFAIL;
	}
	return mutex_take_result;
}

static BaseType_t queue_send_to_back_custom(QueueHandle_t queue, const void *item, TickType_t) {
	if (queue == &error_queue_dummy) {
		captured_error_buffer = *(const char *const *)item;
	}
	return pdPASS;
}

class LoggerTest : public ::testing::Test {
protected:
	void SetUp() override {
		RESET_FAKE(xQueueCreate);
		RESET_FAKE(xQueueSendToBack);
		RESET_FAKE(xSemaphoreCreateMutex);
		RESET_FAKE(xSemaphoreCreateCounting);
		RESET_FAKE(xSemaphoreTake);
		RESET_FAKE(xSemaphoreGive);
		RESET_FAKE(xTaskGetCurrentTaskHandle);
		RESET_FAKE(uxTaskGetTaskNumber);
		RESET_FAKE(timer_get_ms);
		RESET_FAKE(logging_formatter_create_file);
		RESET_FAKE(logging_formatter_write);
		RESET_FAKE(fsm_get_state);
		RESET_FAKE(gpio_toggle);
		FFF_RESET_HISTORY();

		mock_now_ms = 1000;
		mutex_take_result = pdPASS;
		captured_error_buffer = nullptr;

		SET_RETURN_SEQ(xQueueCreate, queue_handles, 3);
		xQueueSendToBack_fake.custom_fake = queue_send_to_back_custom;
		xSemaphoreCreateMutex_fake.return_val = &mutex_dummy;
		xSemaphoreCreateCounting_fake.return_val = &counting_sem_dummy;
		xSemaphoreTake_fake.custom_fake = semaphore_take_custom;
		xSemaphoreGive_fake.return_val = pdPASS;
		uxTaskGetTaskNumber_fake.return_val = LOG_TASK_FSM;
		timer_get_ms_fake.custom_fake = timer_get_ms_custom;

		logging_formatter_create_file_fake.return_val = W_SUCCESS;
		logging_formatter_write_fake.return_val = W_SUCCESS;
	}

	/**
	 * Helpers for more complicated checks which require reading the buffer:
	 * LOG_ERROR_RECORD_CONTENTS
	 * LOG_ERROR_COUNTER_SATURATES
	 * LOG_ERROR_FULL_BUFFER
	 */
	// Write unique records until the error buffer fills and is queued. Returns the queued buffer
	const char *fill_error_buffer() {
		log_error_site_t filler_site = {0};
		for (uint32_t i = 0; (i < ERROR_MSGS_PER_BUFFER) && (nullptr == captured_error_buffer);
		     i++) {
			// unique arg each time so nothing aggregates
			TEST_LOG_ERROR(&filler_site, 10, LOG_ERROR_ERROR, 0xf0000000U + i);
		}
		return captured_error_buffer;
	}

	// Decode the record at msg_num from an error buffer
	static test_error_msg_t read_record(const char *buffer, uint16_t msg_num) {
		test_error_msg_t msg = {};
		memcpy(&msg, buffer + (msg_num * MAX_ERROR_MSG_LENGTH), sizeof(msg));
		return msg;
	}
};

// All log functions shall fail before log_init()
TEST_F(LoggerTest, LOG_FUNCTIONS_FAIL_BEFORE_INIT) {
	log_error_site_t site = {0};
	log_data_container_t data = {};

	EXPECT_EQ(W_FAILURE, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR));
	EXPECT_EQ(W_FAILURE, log_text(10, LOG_LVL_INFO, "test", "hello"));
	EXPECT_EQ(W_FAILURE, log_data(10, LOG_TYPE_TEST, &data));

	// nothing should have been written or locked
	EXPECT_EQ(0U, xSemaphoreTake_fake.call_count);
	EXPECT_EQ(0U, site.last_logged_version);
}

// log_init() shall fail and report an OS error if a queue can't be created
TEST_F(LoggerTest, INIT_FAILS_WHEN_QUEUE_CREATE_FAILS) {
	QueueHandle_t handles[] = {&error_queue_dummy, NULL, &text_queue_dummy};
	SET_RETURN_SEQ(xQueueCreate, handles, 3);

	EXPECT_EQ(W_FAILURE, log_init());
	// no files should be touched
	EXPECT_EQ(0U, logging_formatter_create_file_fake.call_count);
}

// log_init() shall fail and report an OS error if a mutex can't be created
TEST_F(LoggerTest, INIT_FAILS_WHEN_MUTEX_CREATE_FAILS) {
	xSemaphoreCreateMutex_fake.return_val = NULL;

	EXPECT_NE(W_SUCCESS, log_init());
}

// log_init() shall fail and report an OS error if a counting semaphore can't be created
TEST_F(LoggerTest, INIT_FAILS_WHEN_COUNTING_SEMAPHORE_CREATE_FAILS) {
	xSemaphoreCreateCounting_fake.return_val = NULL;

	EXPECT_NE(W_SUCCESS, log_init());
}

// log_init() shall fail and report a file system error if a log file can't be created
// NOTE: must run before any test where log_init() succeeds, since is_init is static in log.c
TEST_F(LoggerTest, INIT_FAILS_WHEN_LOG_FILE_CREATE_FAILS) {
	// data file create fails
	w_status_t create_results[] = {W_SUCCESS, W_FAILURE, W_SUCCESS};
	SET_RETURN_SEQ(logging_formatter_create_file, create_results, 3);

	EXPECT_NE(W_SUCCESS, log_init());
}

// log_init() shall create one formatter file each for text, data, and error logs
TEST_F(LoggerTest, INIT_CREATES_LOG_FILES) {
	EXPECT_EQ(W_SUCCESS, log_init());

	ASSERT_EQ(3U, logging_formatter_create_file_fake.call_count);
	EXPECT_EQ(LOGGING_FORMATTING_TEXT, logging_formatter_create_file_fake.arg1_history[0]);
	EXPECT_EQ(LOGGING_FORMATTING_DATA, logging_formatter_create_file_fake.arg1_history[1]);
	EXPECT_EQ(LOGGING_FORMATTING_ERROR, logging_formatter_create_file_fake.arg1_history[2]);
	// each file gets its own ctx
	EXPECT_NE(logging_formatter_create_file_fake.arg0_history[0],
	          logging_formatter_create_file_fake.arg0_history[1]);
	EXPECT_NE(logging_formatter_create_file_fake.arg0_history[1],
	          logging_formatter_create_file_fake.arg0_history[2]);
}

// A second log_init() call shall succeed without re-creating anything
TEST_F(LoggerTest, INIT_CAN_INIT_TWICE) {
	ASSERT_EQ(W_SUCCESS, log_init());
	const unsigned queue_creates = xQueueCreate_fake.call_count;
	const unsigned file_creates = logging_formatter_create_file_fake.call_count;

	EXPECT_EQ(W_SUCCESS, log_init());
	EXPECT_EQ(queue_creates, xQueueCreate_fake.call_count);
	EXPECT_EQ(file_creates, logging_formatter_create_file_fake.call_count);
}

// log_error() shall reject a NULL site and report an invalid param
TEST_F(LoggerTest, LOG_ERROR_NULL_SITE_IS_INVALID) {
	ASSERT_EQ(W_SUCCESS, log_init());

	EXPECT_EQ(W_INVALID_PARAM, TEST_LOG_ERROR(NULL, 10, LOG_ERROR_ERROR));
}

// log_error() shall fail and report a timeout if the mutex can't be taken in time
TEST_F(LoggerTest, LOG_ERROR_MUTEX_TIMEOUT) {
	ASSERT_EQ(W_SUCCESS, log_init());
	mutex_take_result = pdFAIL;
	log_error_site_t site = {0};

	EXPECT_EQ(W_FAILURE, TEST_LOG_ERROR(&site, 25, LOG_ERROR_ERROR));
}

// The first log_error() from a site shall write a record and record where it went in the site
TEST_F(LoggerTest, LOG_ERROR_FIRST_CALL_UPDATES_SITE) {
	ASSERT_EQ(W_SUCCESS, log_init());
	log_error_site_t site = {0};

	EXPECT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 7));

	EXPECT_EQ(1U, site.last_logged_version); // buffer versions start at 1
	EXPECT_EQ(0U, site.last_logged_buffer);
}

// Consecutive records from different sites shall go into consecutive regions
TEST_F(LoggerTest, LOG_ERROR_DIFFERENT_SITES_GET_CONSECUTIVE_REGIONS) {
	ASSERT_EQ(W_SUCCESS, log_init());
	log_error_site_t site_a = {0};
	log_error_site_t site_b = {0};

	ASSERT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site_a, 10, LOG_ERROR_ERROR, 1));
	ASSERT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site_b, 10, LOG_ERROR_ERROR, 1));

	// Log_b is after log_b, not aggregaed
	EXPECT_EQ(site_a.last_logged_msg_num + 1, site_b.last_logged_msg_num);
}

// The same site, task, and args within 1s shall aggregate instead of writing a new record
TEST_F(LoggerTest, LOG_ERROR_AGGREGATES_REPEATS) {
	ASSERT_EQ(W_SUCCESS, log_init());
	log_error_site_t site = {0};
	log_error_site_t next_site = {0};

	ASSERT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 5));
	const uint16_t first_msg_num = site.last_logged_msg_num;

	mock_now_ms += 1000; // exactly 1s later still aggregates
	EXPECT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 5));
	EXPECT_EQ(first_msg_num, site.last_logged_msg_num);

	// no region was used by the repeat, so the next new record goes right after the first
	ASSERT_EQ(W_SUCCESS, TEST_LOG_ERROR(&next_site, 10, LOG_ERROR_ERROR, 5));
	EXPECT_EQ(first_msg_num + 1, next_site.last_logged_msg_num);
}

// Different args shall not aggregate
TEST_F(LoggerTest, LOG_ERROR_NO_AGGREGATE_DIFFERENT_ARGS) {
	ASSERT_EQ(W_SUCCESS, log_init());
	log_error_site_t site = {0};

	ASSERT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 5));
	const uint16_t first_msg_num = site.last_logged_msg_num;

	EXPECT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 6));

	// Did not aggregate
	EXPECT_EQ(first_msg_num + 1, site.last_logged_msg_num);
}

// More than 1s after the first record shall not aggregate
TEST_F(LoggerTest, LOG_ERROR_NO_AGGREGATE_AFTER_1S) {
	ASSERT_EQ(W_SUCCESS, log_init());
	log_error_site_t site = {0};

	ASSERT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 5));
	const uint16_t first_msg_num = site.last_logged_msg_num;

	mock_now_ms += 1001;
	EXPECT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 5));
	EXPECT_EQ(first_msg_num + 1, site.last_logged_msg_num);
}

// The 1s window is measured from the first record, not from the latest repeat
TEST_F(LoggerTest, LOG_ERROR_AGGREGATE_WINDOW_FROM_FIRST_RECORD) {
	ASSERT_EQ(W_SUCCESS, log_init());
	log_error_site_t site = {0};

	ASSERT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 5));
	const uint16_t first_msg_num = site.last_logged_msg_num;

	mock_now_ms += 600;
	ASSERT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 5)); // aggregates
	EXPECT_EQ(first_msg_num, site.last_logged_msg_num);

	mock_now_ms += 600; // 1200ms after the first record
	ASSERT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 5)); // new record
	EXPECT_EQ(first_msg_num + 1, site.last_logged_msg_num);
}

// The same site called from a different task shall not aggregate
TEST_F(LoggerTest, LOG_ERROR_NO_AGGREGATE_DIFFERENT_TASK) {
	ASSERT_EQ(W_SUCCESS, log_init());
	log_error_site_t site = {0};

	uxTaskGetTaskNumber_fake.return_val = LOG_TASK_FSM;
	ASSERT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 5));
	const uint16_t first_msg_num = site.last_logged_msg_num;

	uxTaskGetTaskNumber_fake.return_val = LOG_TASK_TELEMETRY;
	EXPECT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 5));
	EXPECT_EQ(first_msg_num + 1, site.last_logged_msg_num);
}

// Records shall hold the right fields, and repeats shall bump the counter of the original record
// Basically just checking general normal function
TEST_F(LoggerTest, LOG_ERROR_RECORD_CONTENTS) {
	ASSERT_EQ(W_SUCCESS, log_init());
	log_error_site_t site = {0};
	// 0x3f800000 is the bit pattern of 1.0f (a float literal would be a narrowing error here)
	const uint32_t args[MAX_LOG_ERROR_ARGS] = {0xdeadbeef, (uint32_t)-3, 'c', 1u, 0x3f800000U};

	// Log the error and two repeats
	for (int i = 0; i < 3; i++) {
		mock_now_ms = 1234 + i;
		uxTaskGetTaskNumber_fake.return_val = LOG_TASK_TELEMETRY;
		ASSERT_EQ(W_SUCCESS, log_error(&site, 10, LOG_FILES_TELEMETRY_C, 123,
		                               LOG_ERROR_ERROR, args));
	}

	// Fill the buffer to get access to it
	const char *buffer = fill_error_buffer();
	ASSERT_NE(nullptr, buffer);

	// Read the record and ensure all members are as expected
	test_error_msg_t msg = read_record(buffer, site.last_logged_msg_num);
	EXPECT_EQ(1234U, msg.timestamp); // timestamp of the first occurrence
	EXPECT_EQ(LOG_ERROR_ERROR, msg.log_error_id);
	EXPECT_EQ(LOG_TASK_TELEMETRY, msg.log_task_id);
	EXPECT_EQ(LOG_FILES_TELEMETRY_C, msg.log_file_id);
	EXPECT_EQ(123U, msg.line_number);
	EXPECT_EQ(3U, msg.counter); // counter is extra repeats, first occurrence is 1
	for (int i = 0; i < MAX_LOG_ERROR_ARGS; i++) {
		EXPECT_EQ(args[i], msg.args[i]);
	}
}

// The repeat counter shall saturate at UINT16_MAX instead of wrapping
TEST_F(LoggerTest, LOG_ERROR_COUNTER_SATURATES) {
	ASSERT_EQ(W_SUCCESS, log_init());
	log_error_site_t site = {0};

	// Execute the same log error until saturation
	for (uint32_t i = 0; i < (uint32_t)UINT16_MAX + 10; i++) {
		ASSERT_EQ(W_SUCCESS, TEST_LOG_ERROR(&site, 10, LOG_ERROR_ERROR, 9));
	}

	// Fill buffer to gain access to it
	const char *buffer = fill_error_buffer();
	ASSERT_NE(nullptr, buffer);
	EXPECT_EQ(UINT16_MAX, read_record(buffer, site.last_logged_msg_num).counter);
}

// Filling the error buffer shall queue it once, then reject new records until it's flushed
TEST_F(LoggerTest, LOG_ERROR_FULL_BUFFER) {
	ASSERT_EQ(W_SUCCESS, log_init());

	// Log one record before filling so there's an existing site to try aggregating into
	log_error_site_t old_site = {0};
	ASSERT_EQ(W_SUCCESS, TEST_LOG_ERROR(&old_site, 10, LOG_ERROR_ERROR, 1));

	// Fill the buffer
	ASSERT_NE(nullptr, fill_error_buffer());

	// Any brand new record is rejected and old site can't aggregate
	log_error_site_t new_site = {0};
	EXPECT_EQ(W_FAILURE, TEST_LOG_ERROR(&new_site, 10, LOG_ERROR_ERROR, 2));
	EXPECT_EQ(W_FAILURE, TEST_LOG_ERROR(&old_site, 10, LOG_ERROR_ERROR, 1));
}
