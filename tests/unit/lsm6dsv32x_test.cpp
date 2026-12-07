#include "fff.h"
#include <gtest/gtest.h>
#include <cstring>
#include <limits.h>

extern "C" {
#include "FreeRTOS.h"
#include "stm32h7xx_hal.h"
#include "task.h"
#include "drivers/lsm6dsv32x/LSM6DSV32X.h"
#include "drivers/lsm6dsv32x/LSM6DSV32X_regmap.h"
#include "drivers/i2c/i2c.h"
#include "application/logger/log.h"
#include "common/math/math.h"
#include "drivers/gpio/gpio.h"

// Needed only so lsm6dsv32x_init() can run in test setup
FAKE_VALUE_FUNC(w_status_t, i2c_write_reg, i2c_bus_t, uint8_t, uint8_t, const uint8_t *, uint8_t)
FAKE_VALUE_FUNC(w_status_t, i2c_read_reg, i2c_bus_t, uint8_t, uint8_t, uint8_t *, uint8_t)
FAKE_VALUE_FUNC_VARARG(w_status_t, log_text, uint32_t, log_level_t, const char *, const char *, ...)
FAKE_VALUE_FUNC(w_status_t, timer_get_ms, uint32_t *)
FAKE_VALUE_FUNC(w_status_t, timer_get_tenth_ms, uint32_t *)

FAKE_VALUE_FUNC(w_status_t, gpio_register_interrupt_callback, gpio_isr_callback_t, uint16_t)

extern void lsm6dsv32x_dma_complete_handle(I2C_HandleTypeDef *hi2c);
I2C_HandleTypeDef hi2c1;
}
#define LSM6DSV32X_ADDR 0x6A

static w_status_t timer_get_ms_custom_fake(uint32_t *ms) {
    if (NULL == ms) {
        return W_INVALID_PARAM;
    }

    *ms = 1234; // arbitrary deterministic timestamp
    return W_SUCCESS;
}

static w_status_t i2c_read_reg_custom_fake_whoami(
    i2c_bus_t bus, uint8_t device_addr, uint8_t reg, uint8_t *data, uint8_t len
) {
    (void)bus;
    (void)device_addr;
    (void)reg;
    (void)len;
    *data = 0x70; // expected WHO_AM_I for LSM6DSV32X
    return W_SUCCESS;
}


static w_status_t i2c_read_reg_custom_fake_false_whoami(
    i2c_bus_t bus, uint8_t device_addr, uint8_t reg, uint8_t *data, uint8_t len
) {
    (void)bus;
    (void)device_addr;
    (void)reg;
    (void)len;
    *data = 0x72; // expected WHO_AM_I for LSM6DSV32X
    return W_SUCCESS;
}

// DMA fakes: 
static HAL_StatusTypeDef dma_read_custom_fake_two_words(I2C_HandleTypeDef *hi2c, uint16_t dev,
                                                        uint16_t reg, uint16_t reg_size,
                                                        uint8_t *data, uint16_t size) {
    (void)hi2c;
    (void)dev;
    (void)reg;
    (void)reg_size;
    const uint8_t words[14] = {
        0x01 << 3, 0x10, 0x00, 0x20, 0x00, 0x30, 0x00, // gyro:  x=16, y=32, z=48
        0x02 << 3, 0x40, 0x00, 0x50, 0x00, 0x60, 0x00, // accel: x=64, y=80, z=96
    };
    memcpy(&data[size - sizeof(words)], words, sizeof(words));
    return HAL_OK;
}

static HAL_StatusTypeDef dma_read_wrong_word_types(I2C_HandleTypeDef *hi2c, uint16_t dev, uint16_t reg, uint16_t reg_size, uint8_t *data, uint16_t size){
  (void) hi2c;
  (void) dev;
  (void) reg;
  (void) reg_size;
  // just random data, but with tags that don't mark either gyro or acc
  const uint8_t words[21] = {
    0x00 << 3, 0x10, 0xCC, 0xCC, 0xCC,  0x10, 0xCC, 
    0x07 << 3, 0xCC, 0x10, 0xCC, 0xCC, 0xCC,  0x10,
    0x05 << 3, 0xCC, 0x10, 0xCC, 0xCC, 0xCC,  0x10,
  };
  memcpy(&data[size - sizeof(words)], words, sizeof(words));
  return HAL_OK;
}

static HAL_StatusTypeDef dma_read_only_three_correct_words(I2C_HandleTypeDef *hi2c, uint16_t dev, uint16_t reg, uint16_t reg_size, uint8_t *data, uint16_t size){
  (void) hi2c;
  (void) dev;
  (void) reg;
  (void) reg_size;
  // just random data, but with tags that don't mark either gyro or acc
  const uint8_t words[28] = {
    0x00 << 3, 0x10, 0xCC, 0xCC, 0xCC,  0x10, 0xCC, 
    0x01 << 3, 0xCC, 0x10, 0xCC, 0xCC, 0xCC,  0x10,
    0x01 << 3, 0xBB, 0xAA, 0xCC, 0x10, 0x00,  0x10,
    0x02 << 3, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE,  0xFF,
  };
  memcpy(&data[size - sizeof(words)], words, sizeof(words));
  return HAL_OK;
}

class Lsm6dsv32xTest : public ::testing::Test {

    void SetUp() override {
        RESET_FAKE(i2c_write_reg);
        RESET_FAKE(i2c_read_reg);
        RESET_FAKE(timer_get_ms);
        RESET_FAKE(timer_get_tenth_ms);
        RESET_FAKE(log_text);
        RESET_FAKE(gpio_register_interrupt_callback);
        FFF_RESET_HISTORY();

    }

    void TearDown() override {}
};

TEST_F(Lsm6dsv32xTest, InitSuccess) {
    i2c_write_reg_fake.return_val = W_SUCCESS;
    gpio_register_interrupt_callback_fake.return_val = W_SUCCESS;
    i2c_read_reg_fake.custom_fake = i2c_read_reg_custom_fake_whoami;

    EXPECT_EQ(lsm6dsv32x_init(), W_SUCCESS);
}

TEST_F(Lsm6dsv32xTest, InitFailByI2CWrite) {
    i2c_write_reg_fake.return_val = W_FAILURE;
    gpio_register_interrupt_callback_fake.return_val = W_SUCCESS;
    i2c_read_reg_fake.custom_fake = i2c_read_reg_custom_fake_whoami;

    EXPECT_EQ(lsm6dsv32x_init(), W_FAILURE);
}

TEST_F(Lsm6dsv32xTest, InitFailBySanityCheck) {
    i2c_write_reg_fake.return_val = W_SUCCESS;
    gpio_register_interrupt_callback_fake.return_val = W_SUCCESS;
    i2c_read_reg_fake.custom_fake = i2c_read_reg_custom_fake_false_whoami;

    EXPECT_EQ(lsm6dsv32x_init(), W_FAILURE);
}

TEST_F(Lsm6dsv32xTest, InitFailByCallback) {
    i2c_write_reg_fake.return_val = W_SUCCESS;
    gpio_register_interrupt_callback_fake.return_val = W_FAILURE;
    i2c_read_reg_fake.custom_fake = i2c_read_reg_custom_fake_whoami;

    EXPECT_EQ(lsm6dsv32x_init(), W_FAILURE);
}

TEST_F(Lsm6dsv32xTest, GetGyroAccDataEvenIfNotFresh) {
    // Arrange
    // set up init
    i2c_write_reg_fake.return_val = W_SUCCESS;
    i2c_read_reg_fake.custom_fake = i2c_read_reg_custom_fake_whoami;
    timer_get_ms_fake.custom_fake = timer_get_ms_custom_fake;

    lsm6dsv32x_init();

    // assume called isr but not call dma callback yet
    lsm6dsv32x_int1_isr_handler();

    // Act
    vector3d_t acc_data;
    vector3d_t gyro_data;
    lsm6dsv32x_raw_imu_data_t raw_acc;
    lsm6dsv32x_raw_imu_data_t raw_gyro;

    w_status_t status = lsm6dsv32x_get_gyro_acc_data(&acc_data, &gyro_data, &raw_acc, &raw_gyro);

    // Assert
    // buffer holds no gyro/acc samples yet
    EXPECT_EQ(status, W_FAILURE);
}



TEST_F(Lsm6dsv32xTest, GetGyroAccDataDataReady) {
    // Arrange
    // set up init
    i2c_write_reg_fake.return_val = W_SUCCESS;
    i2c_read_reg_fake.custom_fake = i2c_read_reg_custom_fake_whoami;
    timer_get_ms_fake.custom_fake = timer_get_ms_custom_fake;

    lsm6dsv32x_init();


    HAL_I2C_Mem_Read_DMA_fake.custom_fake = dma_read_custom_fake_two_words;
    // got dma callback
    lsm6dsv32x_int1_isr_handler();
    lsm6dsv32x_dma_complete_handle(&hi2c1);

    // Act
    vector3d_t acc_data;
    vector3d_t gyro_data;
    lsm6dsv32x_raw_imu_data_t raw_acc;
    lsm6dsv32x_raw_imu_data_t raw_gyro;

    w_status_t status = lsm6dsv32x_get_gyro_acc_data(&acc_data, &gyro_data, &raw_acc, &raw_gyro);

    // Assert
    EXPECT_EQ(status, W_SUCCESS);
    EXPECT_EQ(raw_gyro.x, 16);
    EXPECT_EQ(raw_acc.z, 96);
}

TEST_F(Lsm6dsv32xTest, WrongWordTypes) {
    // Arrange
    // set up init
    i2c_write_reg_fake.return_val = W_SUCCESS;
    i2c_read_reg_fake.custom_fake = i2c_read_reg_custom_fake_whoami;
    timer_get_ms_fake.custom_fake = timer_get_ms_custom_fake;

    lsm6dsv32x_init();


    HAL_I2C_Mem_Read_DMA_fake.custom_fake = dma_read_wrong_word_types;
    // got dma callback
    lsm6dsv32x_int1_isr_handler();
    lsm6dsv32x_dma_complete_handle(&hi2c1);

    // Act
    lsm6dsv32x_raw_imu_data_t raw_acc[LSM6DSV32X_FIFO_READ_THRESHOLD];
    lsm6dsv32x_raw_imu_data_t raw_gyro[LSM6DSV32X_FIFO_READ_THRESHOLD];
    uint8_t gyro_sample_count;
    uint8_t acc_sample_count;

    w_status_t status = lsm6dsv32x_get_full_gyro_acc_data(raw_acc, raw_gyro, &acc_sample_count, &gyro_sample_count);

    // Assert
    EXPECT_EQ(status, W_FAILURE);
    EXPECT_EQ(gyro_sample_count, 0);
    EXPECT_EQ(acc_sample_count, 0);
}

TEST_F(Lsm6dsv32xTest, OnlySomeCorrectWordTypes) {
    // Arrange
    // set up init
    i2c_write_reg_fake.return_val = W_SUCCESS;
    i2c_read_reg_fake.custom_fake = i2c_read_reg_custom_fake_whoami;
    timer_get_ms_fake.custom_fake = timer_get_ms_custom_fake;

    lsm6dsv32x_init();


    HAL_I2C_Mem_Read_DMA_fake.custom_fake = dma_read_only_three_correct_words;
    // got dma callback
    lsm6dsv32x_int1_isr_handler();
    lsm6dsv32x_dma_complete_handle(&hi2c1);

    // Act
    lsm6dsv32x_raw_imu_data_t raw_acc[LSM6DSV32X_FIFO_READ_THRESHOLD];
    lsm6dsv32x_raw_imu_data_t raw_gyro[LSM6DSV32X_FIFO_READ_THRESHOLD];
    uint8_t gyro_sample_count;
    uint8_t acc_sample_count;

    w_status_t status = lsm6dsv32x_get_full_gyro_acc_data(raw_acc, raw_gyro, &acc_sample_count, &gyro_sample_count);

    // data from the fake
    // gyro 1: 0xCC, 0x10, 0xCC, 0xCC, 0xCC,  0x10,
    // gyro 2: 0xBB, 0xAA, 0xCC, 0x10, 0x00,  0x10,
    // acc 1: 0xAA, 0xBB, 0xCC, 0xDD, 0xEE,  0xFF,
    // Assert
    EXPECT_EQ(status, W_SUCCESS);
    EXPECT_EQ(gyro_sample_count, 2);
    EXPECT_EQ(acc_sample_count, 1);

    EXPECT_EQ(raw_gyro[0].x, (uint16_t) 0x10 << 8 | 0xCC);
    EXPECT_EQ(raw_gyro[0].y, (uint16_t) 0xCC << 8 | 0xCC);
    EXPECT_EQ(raw_gyro[0].z, (uint16_t) 0x10 << 8 | 0xCC);

    EXPECT_EQ(raw_gyro[1].x, (uint16_t) 0xAA << 8 | 0xBB);
    EXPECT_EQ(raw_gyro[1].y, (uint16_t) 0x10 << 8 | 0xCC);
    EXPECT_EQ(raw_gyro[1].z, (uint16_t) 0x10 << 8 | 0x00);

    EXPECT_EQ(raw_acc[0].x, (uint16_t) 0xBB << 8 | 0xAA);
    EXPECT_EQ(raw_acc[0].y, (uint16_t) 0xDD << 8 | 0xCC);
    EXPECT_EQ(raw_acc[0].z, (uint16_t) 0xFF << 8 | 0xEE);
}

TEST_F(Lsm6dsv32xTest, BothDataGetFunctionsMatch) {
    // Arrange
    // set up init
    i2c_write_reg_fake.return_val = W_SUCCESS;
    i2c_read_reg_fake.custom_fake = i2c_read_reg_custom_fake_whoami;
    timer_get_ms_fake.custom_fake = timer_get_ms_custom_fake;

    lsm6dsv32x_init();


    HAL_I2C_Mem_Read_DMA_fake.custom_fake = dma_read_only_three_correct_words;
    // got dma callback
    lsm6dsv32x_int1_isr_handler();
    lsm6dsv32x_dma_complete_handle(&hi2c1);

    // Act
    lsm6dsv32x_raw_imu_data_t raw_acc[LSM6DSV32X_FIFO_READ_THRESHOLD];
    lsm6dsv32x_raw_imu_data_t raw_gyro[LSM6DSV32X_FIFO_READ_THRESHOLD];
    uint8_t gyro_sample_count;
    uint8_t acc_sample_count;

    vector3d_t single_acc;
    vector3d_t single_gyro;
    lsm6dsv32x_raw_imu_data_t single_raw_acc;
    lsm6dsv32x_raw_imu_data_t single_raw_gyro;

    w_status_t status = lsm6dsv32x_get_full_gyro_acc_data(raw_acc, raw_gyro, &acc_sample_count, &gyro_sample_count);
    w_status_t single_status = lsm6dsv32x_get_gyro_acc_data(&single_acc, &single_gyro, &single_raw_acc, &single_raw_gyro);

    // data from the fake
    // gyro 1: 0xCC, 0x10, 0xCC, 0xCC, 0xCC,  0x10,
    // gyro 2: 0xBB, 0xAA, 0xCC, 0x10, 0x00,  0x10,
    // acc 1: 0xAA, 0xBB, 0xCC, 0xDD, 0xEE,  0xFF,
    // Assert
    EXPECT_EQ(status, W_SUCCESS);
    EXPECT_EQ(single_status, W_SUCCESS);
    EXPECT_EQ(gyro_sample_count, 2);
    EXPECT_EQ(acc_sample_count, 1);

    EXPECT_EQ(raw_gyro[0].x, (uint16_t) 0x10 << 8 | 0xCC);
    EXPECT_EQ(raw_gyro[0].y, (uint16_t) 0xCC << 8 | 0xCC);
    EXPECT_EQ(raw_gyro[0].z, (uint16_t) 0x10 << 8 | 0xCC);

    EXPECT_EQ(raw_gyro[1].x, single_raw_gyro.x);
    EXPECT_EQ(raw_gyro[1].y, single_raw_gyro.y);
    EXPECT_EQ(raw_gyro[1].z, single_raw_gyro.z);

    EXPECT_EQ(raw_acc[0].x, single_raw_acc.x);
    EXPECT_EQ(raw_acc[0].y, single_raw_acc.y);
    EXPECT_EQ(raw_acc[0].z, single_raw_acc.z);
}

// TODO: figure out how to test convertion
// TEST_F(Lsm6dsv32xTest, GetGyroAccDataConvertsFakeFIFOData) {
//     // Arrange
//     // FIFO layout in driver:
//     //   bytes 0..5   = gyro X/Y/Z (little-endian)
//     //   bytes 6..11  = accel X/Y/Z (little-endian)
//     //
//     // Gyro raw values:
//     //   X = 0x2333  -> 1100.0091555 dps
//     //   Y = 0x4333  -> 2100.0396740 dps
//     //   Z = 0xDCCD  -> -1100.0091555 dps
//     //
//     // Acc raw values:
//     //   X = 0x08CD  ->  2.200262459 g
//     //   Y = 0x1199  ->  4.399548326 g
//     //   Z = 0xE59A  -> -6.599810785 g

//     uint8_t *buf = ctx.dual_buffer[IMU_READ_BUFFER];
//     buf[0]  = 0x33; buf[1]  = 0x23; // gyro X
//     buf[2]  = 0x33; buf[3]  = 0x43; // gyro Y
//     buf[4]  = 0xCD; buf[5]  = 0xDC; // gyro Z
//     buf[6]  = 0xCD; buf[7]  = 0x08; // acc X
//     buf[8]  = 0x99; buf[9]  = 0x11; // acc Y
//     buf[10] = 0x9A; buf[11] = 0xE5; // acc Z

//     ctx.stale_data = IMU_DATA_READY;

//     // Act
//     vector3d_t acc_data;
//     vector3d_t gyro_data;
//     lsm6dsv32x_raw_imu_data_t raw_acc;
//     lsm6dsv32x_raw_imu_data_t raw_gyro;

//     w_status_t status = lsm6dsv32x_get_gyro_acc_data(&acc_data, &gyro_data, &raw_acc, &raw_gyro);

//     // Assert
//     EXPECT_EQ(status, W_SUCCESS);

//     EXPECT_EQ(raw_gyro.x, 0x2333);
//     EXPECT_EQ(raw_gyro.y, 0x4333);
//     EXPECT_EQ(raw_gyro.z, 0xDCCD);

//     EXPECT_EQ(raw_acc.x, 0x08CD);
//     EXPECT_EQ(raw_acc.y, 0x1199);
//     EXPECT_EQ(raw_acc.z, 0xE59A);

//     const float gyro_fs = 4000.0f / INT16_MAX;
//     const float acc_fs  = 32.0f / INT16_MAX;

//     EXPECT_NEAR(gyro_data.x, (int16_t)0x2333 * gyro_fs, 0.001f);
//     EXPECT_NEAR(gyro_data.y, (int16_t)0x4333 * gyro_fs, 0.001f);
//     EXPECT_NEAR(gyro_data.z, (int16_t)0xDCCD * gyro_fs, 0.001f);

//     EXPECT_NEAR(acc_data.x, (int16_t)0x08CD * acc_fs, 0.0001f);
//     EXPECT_NEAR(acc_data.y, (int16_t)0x1199 * acc_fs, 0.0001f);
//     EXPECT_NEAR(acc_data.z, (int16_t)0xE59A * acc_fs, 0.0001f);

//     EXPECT_EQ(ctx.stale_data, IMU_DATA_STALE);
// }
