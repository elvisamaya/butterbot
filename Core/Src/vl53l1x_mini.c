/* vl53l1x_mini.c - minimal VL53L1X driver for STM32 HAL (ButterBot)
 *
 * Register sequence and default configuration taken from ST's VL53L1X
 * Ultra Lite Driver (STSW-IMG009 / stm32duino VL53L1X), which is:
 *   Copyright (c) 2018 STMicroelectronics. All rights reserved.
 *   Redistribution and use in source and binary forms, with or without
 *   modification, are permitted provided that the following conditions are met:
 *   1. Redistributions of source code must retain the above copyright notice,
 *      this list of conditions and the following disclaimer.
 *   2. Redistributions in binary form must reproduce the above copyright notice,
 *      this list of conditions and the following disclaimer in the documentation
 *      and/or other materials provided with the distribution.
 *   3. Neither the name of STMicroelectronics nor the names of its contributors
 *      may be used to endorse or promote products derived from this software
 *      without specific prior written permission.
 *   THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *   AND ANY EXPRESS OR IMPLIED WARRANTIES ARE DISCLAIMED. (Full text: BSD-3-Clause.)
 */
#include "vl53l1x_mini.h"

#define T_MS 50   /* I2C timeout */

static const uint8_t DEFAULT_CFG[] = {   /* registers 0x2D .. 0x87 */
  0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01,
  0x01, 0x00, 0x00, 0x00, 0x00, 0xff, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x20, 0x0b, 0x00, 0x00, 0x02, 0x0a, 0x21, 0x00, 0x00, 0x05, 0x00,
  0x00, 0x00, 0x00, 0xc8, 0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00,
  0x00, 0x01, 0xcc, 0x0f, 0x01, 0xf1, 0x0d, 0x01, 0x68, 0x00, 0x80, 0x08,
  0xb8, 0x00, 0x00, 0x00, 0x00, 0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x01, 0x0f, 0x0d, 0x0e, 0x0e, 0x00, 0x00, 0x02, 0xc7, 0xff,
  0x9B, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00
};

static int wr8(I2C_HandleTypeDef *h, uint16_t reg, uint8_t v)
{
  return HAL_I2C_Mem_Write(h, VL53L1X_ADDR, reg, I2C_MEMADD_SIZE_16BIT, &v, 1, T_MS) == HAL_OK ? 0 : -1;
}
static int rd8(I2C_HandleTypeDef *h, uint16_t reg, uint8_t *v)
{
  return HAL_I2C_Mem_Read(h, VL53L1X_ADDR, reg, I2C_MEMADD_SIZE_16BIT, v, 1, T_MS) == HAL_OK ? 0 : -1;
}
static int rd16(I2C_HandleTypeDef *h, uint16_t reg, uint16_t *v)
{
  uint8_t b[2];
  if (HAL_I2C_Mem_Read(h, VL53L1X_ADDR, reg, I2C_MEMADD_SIZE_16BIT, b, 2, T_MS) != HAL_OK) return -1;
  *v = (uint16_t)((b[0] << 8) | b[1]);
  return 0;
}

int vl53_is_booted(I2C_HandleTypeDef *h)
{
  uint8_t s;
  if (rd8(h, 0x00E5, &s)) return -1;          /* FIRMWARE__SYSTEM_STATUS */
  return (s & 0x01) ? 1 : 0;
}

int vl53_get_id(I2C_HandleTypeDef *h, uint16_t *id)
{
  return rd16(h, 0x010F, id);                 /* IDENTIFICATION__MODEL_ID */
}

int vl53_start(I2C_HandleTypeDef *h) { return wr8(h, 0x0087, 0x40); }   /* SYSTEM__MODE_START */
int vl53_stop (I2C_HandleTypeDef *h) { return wr8(h, 0x0087, 0x00); }
int vl53_clear(I2C_HandleTypeDef *h) { return wr8(h, 0x0086, 0x01); }   /* SYSTEM__INTERRUPT_CLEAR */

int vl53_data_ready(I2C_HandleTypeDef *h)
{
  uint8_t mux, st;
  if (rd8(h, 0x0030, &mux)) return -1;        /* GPIO_HV_MUX__CTRL -> interrupt polarity */
  uint8_t pol = !((mux & 0x10) >> 4);
  if (rd8(h, 0x0031, &st)) return -1;         /* GPIO__TIO_HV_STATUS */
  return ((st & 0x01) == pol) ? 1 : 0;
}

int vl53_init(I2C_HandleTypeDef *h)
{
  for (uint16_t a = 0x2D; a <= 0x87; a++)
    if (wr8(h, a, DEFAULT_CFG[a - 0x2D])) return -1;
  if (vl53_start(h)) return -1;
  uint32_t t0 = HAL_GetTick();
  int r;
  while ((r = vl53_data_ready(h)) == 0)
    if (HAL_GetTick() - t0 > 1000) return -2;  /* no first reading within 1 s */
  if (r < 0) return -1;
  vl53_clear(h);
  vl53_stop(h);
  wr8(h, 0x0008, 0x09);                      /* VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND */
  wr8(h, 0x000B, 0x00);                      /* start VHV from previous temperature */
  return 0;
}

int vl53_read(I2C_HandleTypeDef *h, uint16_t *mm, uint8_t *status)
{
  static const uint8_t map[24] = {255,255,255,5,2,4,1,7,3,0,255,255,9,13,255,255,255,255,10,6,255,255,11,12};
  uint8_t rs;
  if (rd8(h, 0x0089, &rs)) return -1;         /* RESULT__RANGE_STATUS */
  rs &= 0x1F;
  *status = (rs < 24) ? map[rs] : 255;
  return rd16(h, 0x0096, mm);                 /* final range in mm */
}
