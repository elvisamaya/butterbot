/* vl53l1x_mini.h - minimal VL53L1X driver for STM32 HAL (ButterBot)
 * Based on ST's VL53L1X Ultra Lite Driver (ULD), BSD-3-Clause,
 * Copyright (c) 2018 STMicroelectronics. See vl53l1x_mini.c for the licence text.
 */
#ifndef VL53L1X_MINI_H
#define VL53L1X_MINI_H
#include "main.h"

#define VL53L1X_ADDR  (0x29 << 1)     /* 7-bit 0x29 -> HAL 8-bit 0x52 */

/* returns 0 on success */
int  vl53_is_booted(I2C_HandleTypeDef *hi2c);              /* 1 = booted, 0 = not yet, -1 = no reply */
int  vl53_get_id(I2C_HandleTypeDef *hi2c, uint16_t *id);    /* should read 0xEACC */
int  vl53_init(I2C_HandleTypeDef *hi2c);                   /* load default config (long mode, ~100 ms) */
int  vl53_start(I2C_HandleTypeDef *hi2c);
int  vl53_stop(I2C_HandleTypeDef *hi2c);
int  vl53_data_ready(I2C_HandleTypeDef *hi2c);              /* 1 = new reading, 0 = not yet, -1 = error */
int  vl53_read(I2C_HandleTypeDef *hi2c, uint16_t *mm, uint8_t *status); /* status 0 = good reading */
int  vl53_clear(I2C_HandleTypeDef *hi2c);

#endif
