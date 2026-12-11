#include <stdlib.h>
#include "robot.h"
#include "vl53l1x_mini.h"

#define ACC_ADDR   (0x19 << 1)
#define WHO_AM_I_A 0x0F
#define CTRL_REG1  0x20
#define CTRL_REG4  0x23
#define OUT_X_L    0x28

static int tof_ok = 0;
static uint16_t last_mm = 9999;
static uint32_t last_good = 0;

static int base_x, base_y, base_z;

// ---------- VL53L1X ----------

int tof_init(void)
{
  uint16_t id = 0;
  uint32_t t0 = HAL_GetTick();

  while (vl53_is_booted(&hi2c1) != 1 && HAL_GetTick() - t0 < 1000)
    HAL_Delay(5);

  vl53_get_id(&hi2c1, &id);
  if (id != 0xEACC) return -1;
  if (vl53_init(&hi2c1) != 0) return -1;
  if (vl53_start(&hi2c1) != 0) return -1;

  tof_ok = 1;
  return 0;
}

void tof_update(void)
{
  uint16_t mm;
  uint8_t status;

  if (!tof_ok) return;
  if (vl53_data_ready(&hi2c1) != 1) return;

  vl53_read(&hi2c1, &mm, &status);
  vl53_clear(&hi2c1);

  if (status == 0) {
    last_mm = mm;
    last_good = HAL_GetTick();
  } else {
    last_mm = 9999;   // out of range / weak signal = nothing close
  }
}

uint16_t tof_mm(void)
{
  if (HAL_GetTick() - last_good > 500) return 9999;
  return last_mm;
}

// ---------- LSM303AGR accelerometer (same as lab 3) ----------

static int read_accel(int *x, int *y, int *z)
{
  uint8_t buf[6];

  // 0x80 = auto increment so we get all 3 axes in one read
  if (HAL_I2C_Mem_Read(&hi2c1, ACC_ADDR, OUT_X_L | 0x80, I2C_MEMADD_SIZE_8BIT, buf, 6, 20) != HAL_OK)
    return -1;

  // high res mode: 12 bit left justified, ~1 mg per count
  *x = (int16_t)(buf[1] << 8 | buf[0]) >> 4;
  *y = (int16_t)(buf[3] << 8 | buf[2]) >> 4;
  *z = (int16_t)(buf[5] << 8 | buf[4]) >> 4;
  return 0;
}

int accel_init(void)
{
  uint8_t id = 0, v;

  HAL_I2C_Mem_Read(&hi2c1, ACC_ADDR, WHO_AM_I_A, I2C_MEMADD_SIZE_8BIT, &id, 1, 20);
  if (id != 0x33) return -1;

  v = 0x57;   // 100 Hz, xyz on
  HAL_I2C_Mem_Write(&hi2c1, ACC_ADDR, CTRL_REG1, I2C_MEMADD_SIZE_8BIT, &v, 1, 20);
  v = 0x88;   // block update, high res, +-2g
  HAL_I2C_Mem_Write(&hi2c1, ACC_ADDR, CTRL_REG4, I2C_MEMADD_SIZE_8BIT, &v, 1, 20);
  HAL_Delay(50);

  // sensor is mounted tilted in the head, so save the resting reading
  return read_accel(&base_x, &base_y, &base_z);
}

// 1 if the robot is tipped compared to how it sat at startup
int tilted(void)
{
  int x, y, z;
  if (read_accel(&x, &y, &z) != 0) return 0;
  return abs(x - base_x) + abs(y - base_y) + abs(z - base_z) > TILT_LIMIT_MG;
}
