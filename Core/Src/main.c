/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "vl53l1x_mini.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef hlpuart1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM4_Init(void);
static void MX_I2C1_Init(void);
static void MX_LPUART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ===== TEST MODE =====  0 = sensor test (motors + servo held still)   1 = motor test */
#define RUN_MOTOR_TEST 0
/* 1 = servo range test: glide slowly to one end, then the other end, then the middle */
#define RUN_SERVO_TEST 0
/* 1 = camera test: read the XIAO's detections on D0/D1 and print them (motors + servo still) */
#define RUN_CAMERA_TEST 0
/* 1 = BUTTER HUNT: spin 360 in steps looking for butter, then approach it slowly and stop at the scoop */
#define RUN_BUTTER_HUNT 1

#define PWM_MAX      999   /* matches Counter Period 999                    */
#define MAX_SPEED    999   /* full power allowed                           */
#define TEST_SPEED   999   /* test at full power                           */
#define INVERT_LEFT  1     /* LEFT motor is wired reversed: "forward" ran it backwards */
#define INVERT_RIGHT 0     /* set to 1 if RIGHT runs backwards on "forward" */

/* Timer input clock: equals PCLK if the APB divider is 1, else 2 x PCLK */
static uint32_t tim_clock(int apb2)
{
  uint32_t pclk = apb2 ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
  return (pclk == HAL_RCC_GetHCLKFreq()) ? pclk : pclk * 2;
}

/* Set prescaler so PWM is ~20 kHz (quiet) whatever the clock setup is */
static void set_pwm_freq(TIM_HandleTypeDef *h, uint32_t clk)
{
  uint32_t psc = (clk >= 20000000u) ? (clk / 20000000u) - 1u : 0u;
  __HAL_TIM_SET_PRESCALER(h, psc);
  h->Instance->EGR = TIM_EGR_UG;          /* load new prescaler now */
}

/* One motor: speed -MAX_SPEED..+MAX_SPEED, 0 = coast */
static void motor(TIM_HandleTypeDef *hf, uint32_t chf,
                  TIM_HandleTypeDef *hr, uint32_t chr,
                  int speed, int invert)
{
  if (speed >  MAX_SPEED) speed =  MAX_SPEED;
  if (speed < -MAX_SPEED) speed = -MAX_SPEED;
  if (invert) speed = -speed;

  if (speed > 0) {                         /* forward: PWM IN1, IN2 low */
    __HAL_TIM_SET_COMPARE(hr, chr, 0);
    __HAL_TIM_SET_COMPARE(hf, chf, speed);
  } else if (speed < 0) {                  /* reverse: IN1 low, PWM IN2 */
    __HAL_TIM_SET_COMPARE(hf, chf, 0);
    __HAL_TIM_SET_COMPARE(hr, chr, -speed);
  } else {                                 /* coast: both low */
    __HAL_TIM_SET_COMPARE(hf, chf, 0);
    __HAL_TIM_SET_COMPARE(hr, chr, 0);
  }
}

static void drive(int left, int right)
{
  motor(&htim1, TIM_CHANNEL_3, &htim1, TIM_CHANNEL_2, left,  INVERT_LEFT);  /* AIN1/AIN2 */
  motor(&htim1, TIM_CHANNEL_1, &htim4, TIM_CHANNEL_4, right, INVERT_RIGHT); /* BIN1/BIN2 */
}

static void blink_step(int n)
{
  for (int i = 0; i < n; i++) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);   /* LD2 blue on  */
    HAL_Delay(200);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); /* LD2 blue off */
    HAL_Delay(250);
  }
  HAL_Delay(500);
}

static void __attribute__((unused)) test_step(int n, int left, int right, uint32_t ms)
{
  static const char *names[] = {"", "left forward", "left reverse", "right forward", "right reverse",
                                 "both forward", "both reverse", "spin left", "spin right"};
  printf("Step %d: %s\r\n", n, (n >= 1 && n <= 8) ? names[n] : "?");
  blink_step(n);
  drive(left, right);
  HAL_Delay(ms);
  drive(0, 0);
  HAL_Delay(1000);
}

/* ---- motors: keep everything at 0 ---- */
static void motors_off(void) { drive(0, 0); }

/* ---- printf -> LPUART1 (ST-LINK virtual COM port) ---- */
int __io_putchar(int ch)
{
  uint8_t c = (uint8_t)ch;
  HAL_UART_Transmit(&hlpuart1, &c, 1, 10);
  return ch;
}

/* ---- LSM303AGR (Adafruit 4413) ---- */
#define LSM_ACC  (0x19 << 1)
#define LSM_MAG  (0x1E << 1)

static int lsm_wr(uint16_t dev, uint8_t reg, uint8_t v)
{
  return HAL_I2C_Mem_Write(&hi2c1, dev, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 50) == HAL_OK ? 0 : -1;
}
static int lsm_rd(uint16_t dev, uint8_t reg, uint8_t *v)
{
  return HAL_I2C_Mem_Read(&hi2c1, dev, reg, I2C_MEMADD_SIZE_8BIT, v, 1, 50) == HAL_OK ? 0 : -1;
}
static int lsm_rd16(uint16_t dev, uint8_t reg_lo, int16_t *out)
{
  uint8_t lo, hi;
  if (lsm_rd(dev, reg_lo, &lo) || lsm_rd(dev, reg_lo + 1, &hi)) return -1;
  *out = (int16_t)((hi << 8) | lo);
  return 0;
}

static int lsm_init(void)
{
  uint8_t id_a = 0, id_m = 0;
  lsm_rd(LSM_ACC, 0x0F, &id_a);            /* WHO_AM_I_A, expect 0x33 */
  lsm_rd(LSM_MAG, 0x4F, &id_m);            /* WHO_AM_I_M, expect 0x40 */
  printf("LSM303 accel ID 0x%02X (want 0x33), mag ID 0x%02X (want 0x40)\r\n", id_a, id_m);
  if (id_a != 0x33 || id_m != 0x40) return -1;
  lsm_wr(LSM_ACC, 0x20, 0x57);             /* CTRL_REG1_A: 100 Hz, X/Y/Z on     */
  lsm_wr(LSM_ACC, 0x23, 0x88);             /* CTRL_REG4_A: block update, high-res, +/-2 g */
  lsm_wr(LSM_MAG, 0x60, 0x80);             /* CFG_REG_A_M: temp comp, 10 Hz, continuous */
  lsm_wr(LSM_MAG, 0x62, 0x10);             /* CFG_REG_C_M: block update        */
  return 0;
}

/* accel in milli-g, mag in milli-gauss */
static int lsm_read(int *ax, int *ay, int *az, int *mx, int *my, int *mz)
{
  int16_t r[6];
  for (int i = 0; i < 3; i++) if (lsm_rd16(LSM_ACC, 0x28 + 2 * i, &r[i]))     return -1;
  for (int i = 0; i < 3; i++) if (lsm_rd16(LSM_MAG, 0x68 + 2 * i, &r[3 + i])) return -1;
  *ax = (r[0] >> 4); *ay = (r[1] >> 4); *az = (r[2] >> 4);   /* 12-bit, ~1 mg per count */
  *mx = (r[3] * 3) / 2; *my = (r[4] * 3) / 2; *mz = (r[5] * 3) / 2;   /* 1.5 mG per count */
  return 0;
}

/* ---- I2C scan: shows which sensors answer ---- */
static void i2c_scan(void)
{
  printf("I2C scan:");
  int n = 0;
  for (uint16_t a = 1; a < 128; a++)
    if (HAL_I2C_IsDeviceReady(&hi2c1, a << 1, 2, 5) == HAL_OK) { printf(" 0x%02X", a); n++; }
  printf("%s\r\n", n ? "" : " nothing found - check SDA/SCL/VIN/GND");
  printf("  expect 0x19 + 0x1E (LSM303) and 0x29 (VL53L1X)\r\n");
}

static const char *tof_status(uint8_t s)
{
  switch (s) {
    case 0: return "ok";
    case 1: return "weak/noisy";
    case 2: return "too little light back";
    case 4: return "out of range";
    case 7: return "wraparound";
    default: return "invalid";
  }
}

/* ---- servo on PA6 = D12 = TIM3_CH1, 50 Hz, set up here (no CubeMX change needed) ---- */
#define SERVO_CENTER_US  1500     /* middle of the servo's travel                      */
#define SERVO_SWING_US    300     /* +/-300 us ~ +/-27 deg at the servo ~ +/-11 deg at the arms */
#define SERVO_MIN_US     1000     /* one end  (most servos: 1000 standard, 500 = full 180 deg) */
#define SERVO_MAX_US     2400     /* other end: SG92R goes to ~2400 us (trophy lift)             */
static TIM_HandleTypeDef htim3_servo;
static uint32_t servo_now = SERVO_CENTER_US;

static void servo_us(uint32_t us)
{
  if (us < SERVO_MIN_US) us = SERVO_MIN_US;
  if (us > SERVO_MAX_US) us = SERVO_MAX_US;
  servo_now = us;
  __HAL_TIM_SET_COMPARE(&htim3_servo, TIM_CHANNEL_1, us);
}

static void servo_init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_6;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOA, &g);

  htim3_servo.Instance = TIM3;
  htim3_servo.Init.Prescaler = tim_clock(0) / 1000000u - 1u;   /* 1 us per count (TIM3 is on APB1) */
  htim3_servo.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3_servo.Init.Period = 19999;                             /* 20 ms = 50 Hz */
  htim3_servo.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3_servo.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(&htim3_servo);
  TIM_OC_InitTypeDef oc = {0};
  oc.OCMode = TIM_OCMODE_PWM1;
  oc.Pulse = SERVO_CENTER_US;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&htim3_servo, &oc, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3_servo, TIM_CHANNEL_1);
  servo_now = SERVO_CENTER_US;
}

/* glide slowly: 4 us every 20 ms = 200 us per second (end to end ~5 s) */
static void servo_glide(uint32_t target)
{
  printf("Servo %lu us -> %lu us\r\n", (unsigned long)servo_now, (unsigned long)target);
  while (servo_now != target) {
    uint32_t n = servo_now;
    if (n < target) n = (target - n > 4) ? n + 4 : target;
    else            n = (n - target > 4) ? n - 4 : target;
    servo_us(n);
    drive(0, 0);                 /* motors stay off */
    HAL_Delay(20);
  }
}


/* ===================================================================
 * XIAO camera link: USART3 on D0 (PD9, RX <- green) / D1 (PD8, TX -> blue)
 * SenseCraft firmware talks at 921600 8N1, AT commands in, JSON lines out.
 * Set up here in code, so no CubeMX change is needed.
 * =================================================================== */
#define CAM_RING 2048
static UART_HandleTypeDef huart_cam;
static volatile uint8_t  cam_ring[CAM_RING];
static volatile uint16_t cam_head = 0, cam_tail = 0;
static volatile uint32_t cam_bytes = 0, cam_errors = 0;

void USART3_IRQHandler(void)            /* overrides the weak default */
{
  uint32_t isr = USART3->ISR;
  if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
    USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    cam_errors++;
  }
  while (USART3->ISR & UART_FLAG_RXNE) {
    uint8_t c = (uint8_t)USART3->RDR;
    uint16_t n = (uint16_t)((cam_head + 1) % CAM_RING);
    if (n != cam_tail) { cam_ring[cam_head] = c; cam_head = n; }
    cam_bytes++;
  }
}

static int cam_getc(void)
{
  if (cam_tail == cam_head) return -1;
  uint8_t c = cam_ring[cam_tail];
  cam_tail = (uint16_t)((cam_tail + 1) % CAM_RING);
  return c;
}

static void cam_send(const char *s)
{
  HAL_UART_Transmit(&huart_cam, (uint8_t *)s, (uint16_t)strlen(s), 50);
}

static void cam_init(void)
{
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_USART3_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_8 | GPIO_PIN_9;               /* PD8 TX, PD9 RX */
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  g.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOD, &g);

  huart_cam.Instance = USART3;
  huart_cam.Init.BaudRate = 921600;
  huart_cam.Init.WordLength = UART_WORDLENGTH_8B;
  huart_cam.Init.StopBits = UART_STOPBITS_1;
  huart_cam.Init.Parity = UART_PARITY_NONE;
  huart_cam.Init.Mode = UART_MODE_TX_RX;
  huart_cam.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart_cam.Init.OverSampling = UART_OVERSAMPLING_8;   /* closer to 921600 at 32 MHz */
  huart_cam.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart_cam.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart_cam.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  HAL_UART_Init(&huart_cam);

  __HAL_UART_ENABLE_IT(&huart_cam, UART_IT_RXNE);
  HAL_NVIC_SetPriority(USART3_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(USART3_IRQn);
}

/* latest detection */
typedef struct { int valid, x, y, w, h, score, cls; uint32_t t; } cam_det_t;
static cam_det_t cam_best = {0};
static int cam_img_w = 0, cam_img_h = 0;
static uint32_t cam_last_msg = 0;
static volatile uint32_t cam_frames = 0;   /* +1 for every result the XIAO sends */
static int cam_top_score = 0, cam_top_x = 0, cam_nboxes = 0;   /* strongest box of the last result, any score */
static int cam_raw_shown = 0;
#define CAM_MIN_CONF 50          /* ignore weak guesses (camera's own threshold is ~44) */

static char cam_line[1024];
static int  cam_len = 0;

/* read up to n ints after position p, skipping non-number chars, stop at ']' */
static int read_ints(const char **pp, int *out, int n)
{
  const char *p = *pp; int k = 0;
  while (*p && k < n) {
    if (*p == ']') break;
    if (*p == '-' || (*p >= '0' && *p <= '9')) { out[k++] = (int)strtol(p, (char **)&p, 10); continue; }
    p++;
  }
  *pp = p; return k;
}

static void cam_parse(const char *s)
{
  const char *r = strstr(s, "resolution");
  if (r) { int v[2]; r = strchr(r, '['); if (r && read_ints(&r, v, 2) == 2) { cam_img_w = v[0]; cam_img_h = v[1]; } }

  const char *b = strstr(s, "boxes");
  if (!b) return;
  cam_last_msg = HAL_GetTick();
  b = strchr(b, '[');                       /* outer [ */
  if (!b) return;
  b++;
  cam_det_t best = {0};
  cam_top_score = 0; cam_top_x = 0; cam_nboxes = 0;
  while (*b) {
    while (*b == ' ' || *b == ',') b++;
    if (*b != '[') break;                   /* end of list */
    b++;
    int v[6];
    int got = read_ints(&b, v, 6);
    if (got == 6) { cam_nboxes++; if (v[4] > cam_top_score) { cam_top_score = v[4]; cam_top_x = v[0]; } }
    if (got == 6 && v[4] >= CAM_MIN_CONF && v[4] > best.score) {
      best.valid = 1; best.x = v[0]; best.y = v[1]; best.w = v[2]; best.h = v[3]; best.score = v[4]; best.cls = v[5];
    }
    while (*b && *b != ']') b++;
    if (*b == ']') b++;
  }
  best.t = HAL_GetTick();
  cam_best = best;                          /* empty list -> valid = 0 */
  cam_frames++;
}

static void cam_poll(void)
{
  int c;
  while ((c = cam_getc()) >= 0) {
    if (c == '\n' || c == '\r') {
      if (cam_len > 0) {
        cam_line[cam_len] = 0;
        if (cam_raw_shown < 4) { printf("CAM RAW: %.200s\r\n", cam_line); cam_raw_shown++; }
        cam_parse(cam_line);
        cam_len = 0;
      }
    } else if (cam_len < (int)sizeof(cam_line) - 1) {
      cam_line[cam_len++] = (char)c;
    } else {
      cam_len = 0;                          /* overlong line, drop */
    }
  }
}


/* ===================== BUTTER HUNT v3 (simple) ===========================================
 *   1) SPIN  : turn ~20 deg, stop, look. Repeat (keeps turning round) until the camera sees butter.
 *   2) ALIGN : turn by the measured angle until the butter is dead centre in the picture
 *              (within +/- HUNT_ALIGN_PX). Turns teach themselves: a turn that didn't move the
 *              butter makes turns longer; one that overshot makes them shorter; butter moving the
 *              wrong way twice = picture mirrored, aim flips.
 *   3) CHARGE: drive straight at it like the motor test (soft start, full power). Distance comes
 *              from the camera; the ToF stops it when the butter is in the scoop.
 *      After a charge: butter still in view -> align + charge again; out of view (under the
 *      camera) -> one last straight push, then stop.
 * The XIAO needs ~1.1 s per picture, so the robot always stops before it looks.            */
#define HUNT_SPEED            999   /* PWM for all moves                                          */
#define HUNT_SEARCH_DEG        25   /* spin step while searching (a bit under the 28 deg view)    */
#define HUNT_CHARGES_THEN_LIFT  1   /* after this many charges: stop and lift the arms            */
#define HUNT_CAM_FOV_DEG       28   /* camera view width                                          */
#define HUNT_ALIGN_PX           8   /* "dead centre" = within +/- 8 px of 240 (about 1 deg)        */
#define HUNT_TURN_DEAD_MS     280   /* start guess: pulse time that does nothing (your tracks: ~285 ms) */
#define HUNT_TURN_MS_PER_DEG  9.0f  /* start guess: extra ms per degree of turn                   */
#define HUNT_TURN_MAX_MS     1500   /* longest single turn pulse                                  */
#define HUNT_CHARGE_MAX_MS   5000   /* longest single charge                                      */
#define HUNT_FINAL_PUSH_MS   2500   /* last straight push once the butter is under the camera     */
#define HUNT_CAPTURE_MM        75   /* ToF closer than this = butter in the scoop                 */
#define CAM_HEIGHT_MM         240   /* camera lens height above the floor                         */
#define CAM_TILT_DEG           10   /* camera tilted down this much                               */
#define CAM_VFOV_DEG           28   /* camera view height                                         */
#define CAM_TO_SCOOP_MM       150   /* scoop lip is this far in front of the camera               */
#define HUNT_OVERDRIVE_MM      80   /* drive this much past the butter so it ends up deep in the scoop */
#define HUNT_TILT_MAX_DEG      45   /* tilted a LOT (more than this) = stop moving for good       */
#define SCAN_STEPS             15   /* after the pickup: 15 x 25 deg = one full 360 scan          */
#define SCAN_STOP_MM          150   /* after the pickup: drive to more butter, stop this far away */
#define SCAN_TOF_MAX_MM      1000   /* ToF sees something closer than this straight ahead...      */
#define SCAN_WEAK_CONF         30   /* ...and the camera has at least this much of a guess = butter */
#define HUNT_MAX_TIME_MS   300000   /* stop everything after 5 minutes                            */
#define CAM_IMG_SIZE          240   /* the XIAO reports boxes in a 240 x 240 picture              */
#define HUNT_USE_ARMS           0   /* 1 = hold arms down while hunting, lift at the end          */
#define ARMS_DOWN_US         1000   /* set these from the arm test (which end is DOWN/UP)         */
#define ARMS_UP_US           2400   /* trophy height: ~50 deg at the arms (CAD sweep clear to 72) */

static int hunt_tof_ok = 0, hunt_imu_ok = 0;
static void hunt_tilt_stop(void);
static uint16_t hunt_mm = 0; static uint8_t hunt_st = 255;
static uint32_t hunt_t0 = 0;
static float g0x, g0y, g0z, imu_tilt = 0;
static uint32_t imu_last = 0;
static float hunt_speed = 0.15f;                       /* mm per ms (150 mm/s), learned from the camera */
static float turn_dead = HUNT_TURN_DEAD_MS;            /* learned: ms of a pulse that does nothing      */
static float turn_ms_per_deg = HUNT_TURN_MS_PER_DEG;   /* learned: ms per degree after that             */
static int aim_sign = 1, wrong_way = 0;                /* aim_sign -1 = picture mirrored                */

static void hunt_tof(void)
{
  if (hunt_tof_ok && vl53_data_ready(&hi2c1) == 1) { vl53_read(&hi2c1, &hunt_mm, &hunt_st); vl53_clear(&hi2c1); }
}
static int hunt_tof_mm(void) { return (hunt_tof_ok && (hunt_st == 0 || hunt_st == 1) && hunt_mm > 0) ? (int)hunt_mm : 9999; }

static void imu_update(void)                           /* tilt only (picked up / tipped over) */
{
  int ax, ay, az, mx, my, mz;
  if (!hunt_imu_ok || HAL_GetTick() - imu_last < 20) return;
  imu_last = HAL_GetTick();
  if (lsm_read(&ax, &ay, &az, &mx, &my, &mz)) return;
  float n = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az), n0 = sqrtf(g0x * g0x + g0y * g0y + g0z * g0z);
  if (n > 100 && n0 > 100) {
    float c = (ax * g0x + ay * g0y + az * g0z) / (n * n0);
    if (c > 1) c = 1;
    if (c < -1) c = -1;
    imu_tilt = acosf(c) * 57.2958f;
  }
}
static void imu_rest_pose(void)                        /* gravity while standing still at the start */
{
  float sx = 0, sy = 0, sz = 0; int n = 0;
  for (int i = 0; i < 25; i++) {
    int ax, ay, az, mx, my, mz;
    if (lsm_read(&ax, &ay, &az, &mx, &my, &mz) == 0) { sx += ax; sy += ay; sz += az; n++; }
    HAL_Delay(20);
  }
  if (n) { g0x = sx / n; g0y = sy / n; g0z = sz / n; }
  float g = sqrtf(g0x * g0x + g0y * g0y + g0z * g0z);
  printf("IMU rest: gravity %d mg (want ~1000)\r\n", (int)g);
  if (g < 700 || g > 1300) { printf("IMU reading looks wrong - tilt check OFF\r\n"); hunt_imu_ok = 0; }
}

static void hunt_wait(uint32_t ms)                     /* delay that keeps reading the sensors */
{
  uint32_t t = HAL_GetTick();
  while (HAL_GetTick() - t < ms) { cam_poll(); hunt_tof(); imu_update(); if (hunt_imu_ok && imu_tilt > HUNT_TILT_MAX_DEG) hunt_tilt_stop(); }
}
static int hunt_timeout(void) { return HAL_GetTick() - hunt_t0 > HUNT_MAX_TIME_MS; }

static void hunt_tilt_stop(void)                       /* tilted a lot: stop moving for good */
{
  drive(0, 0);
  printf("\r\n==== TILTED %d deg - STOPPED (reset the board to run again) ====\r\n", (int)imu_tilt);
  while (1) { HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_7); HAL_Delay(100); }
}
static void hunt_safety(void)
{
  imu_update();
  if (hunt_imu_ok && imu_tilt > HUNT_TILT_MAX_DEG) hunt_tilt_stop();
}

static void hunt_lift(void)                            /* arms up (servo glides, ~5 s) */
{
  drive(0, 0);
  printf("Lifting arms\r\n");
  servo_init();                                        /* servo was off while hunting */
  servo_us(ARMS_DOWN_US); servo_now = ARMS_DOWN_US;    /* start from the down end, no jump to the middle */
  HAL_Delay(300);
  printf("TROPHY LIFT %d us -> %d us\r\n", ARMS_DOWN_US, ARMS_UP_US);
  while (servo_now < ARMS_UP_US) {                     /* ~2.5 s up: 12 us every 20 ms */
    uint32_t n = servo_now + 12; if (n > ARMS_UP_US) n = ARMS_UP_US;
    servo_us(n); HAL_Delay(20);
  }
}

static void hunt_scan_more(void);
static void hunt_done(const char *why)
{
  drive(0, 0);
  printf("\r\n==== HUNT OVER: %s ====\r\n", why);
  if (why[0] == 'G' || why[0] == 'C') { hunt_lift(); hunt_scan_more(); }   /* lift it, then look for more */
  while (1) { HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_7); HAL_Delay(why[0] == 'G' ? 150 : 600); }
}

/* turn in place by deg (+ = right). returns the pulse length used */
static uint32_t hunt_turn(float deg)
{
  hunt_safety();
  int side = deg >= 0 ? 1 : -1;
  float t = turn_dead + fabsf(deg) * turn_ms_per_deg;
  uint32_t ms = t > HUNT_TURN_MAX_MS ? HUNT_TURN_MAX_MS : (uint32_t)t;
  drive(side * HUNT_SPEED, -side * HUNT_SPEED);
  hunt_wait(ms);
  drive(0, 0);
  return ms;
}

/* drive straight forward like the motor test: soft start, then full power.
   stops early when the ToF sees the butter in the scoop. returns 1 = ToF stop */
static int hunt_forward(uint32_t ms)
{
  hunt_safety();
  uint32_t t = HAL_GetTick(); int why = 0;
  for (int p = 450; p < HUNT_SPEED; p += 110) { drive(p, p); HAL_Delay(50); }   /* soft start ~250 ms */
  drive(HUNT_SPEED, HUNT_SPEED);
  while (HAL_GetTick() - t < ms) {
    HAL_Delay(50);
    hunt_tof(); hunt_safety();
    if (hunt_tof_mm() < HUNT_CAPTURE_MM) { why = 1; break; }
  }
  drive(0, 0);
  return why;
}

static int hunt_in_scoop(void)                         /* 2 ToF readings in a row say "in the scoop" */
{
  hunt_wait(60); int a = hunt_tof_mm();
  hunt_wait(60); int b = hunt_tof_mm();
  return a < HUNT_CAPTURE_MM && b < HUNT_CAPTURE_MM;
}

/* stop and wait for a picture taken after we stopped (2 results); returns the best butter */
static cam_det_t hunt_look(void)
{
  static uint32_t last_ask = 0;
  drive(0, 0);
  uint32_t f0 = cam_frames, t = HAL_GetTick();
  while (cam_frames < f0 + 2 && HAL_GetTick() - t < 4000) {
    cam_poll(); hunt_tof(); imu_update();
    if (HAL_GetTick() - cam_last_msg > 3000 && HAL_GetTick() - last_ask > 3000) {
      cam_send("AT+INVOKE=-1,0,1\r\n"); last_ask = HAL_GetTick();
      printf("  (camera quiet - asking again)\r\n");
    }
  }
  cam_det_t d = cam_best;
  if (cam_frames < f0 + 2) d.valid = 0;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, d.valid ? GPIO_PIN_SET : GPIO_PIN_RESET);
  return d;
}

/* floor distance camera -> butter, from where the bottom of its box sits in the picture */
static float cam_dist_mm(int bottom_px, int H)
{
  float a = CAM_TILT_DEG + ((float)bottom_px / H - 0.5f) * CAM_VFOV_DEG;   /* degrees below horizontal */
  if (a < 3) a = 3;
  return CAM_HEIGHT_MM / tanf(a * 0.01745f);
}

/* AFTER THE PICKUP: 360 scan for more butter (arms stay up).
   Butter = camera sees it, or the camera has a weak guess AND the ToF sees something ahead.
   Found -> aim at it, drive up to it (ToF stops at SCAN_STOP_MM), stop.                      */
static void hunt_scan_more(void)
{
  printf("\r\n==== SCAN: 360 for more butter ====\r\n");
  for (int i = 1; i <= SCAN_STEPS; i++) {
    cam_det_t d = hunt_look();
    int W = cam_img_w ? cam_img_w : CAM_IMG_SIZE, H = cam_img_h ? cam_img_h : CAM_IMG_SIZE;
    int mm = hunt_tof_mm();
    int weak = (!d.valid && cam_nboxes && cam_top_score >= SCAN_WEAK_CONF && mm < SCAN_TOF_MAX_MM);
    printf("SCAN %2d/%d: camera %s | ToF %d mm\r\n", i, SCAN_STEPS,
           d.valid ? "sees butter" : weak ? "weak guess + ToF sees something" : "nothing", mm == 9999 ? -1 : mm);
    if (d.valid || weak) {
      int x = d.valid ? d.x : cam_top_x;
      float deg = (float)(x - W / 2) * HUNT_CAM_FOV_DEG / W * aim_sign;
      if (fabsf(deg) > 2) { printf("  -> aim %d deg\r\n", (int)deg); hunt_turn(deg); hunt_wait(300); mm = hunt_tof_mm(); }
      float dist = (mm < SCAN_TOF_MAX_MM) ? (float)mm : (d.valid ? cam_dist_mm(d.y + d.h / 2, H) - CAM_TO_SCOOP_MM : 500);
      uint32_t ms = (uint32_t)((dist - SCAN_STOP_MM) / hunt_speed); if (ms > 6000) ms = 6000;
      printf("  -> MORE BUTTER ~%d mm ahead, driving up to it (ToF stops at %d mm)\r\n", (int)dist, SCAN_STOP_MM);
      if (dist > SCAN_STOP_MM) {
        uint32_t t = HAL_GetTick();
        for (int p = 450; p < HUNT_SPEED; p += 110) { drive(p, p); HAL_Delay(50); }
        drive(HUNT_SPEED, HUNT_SPEED);
        while (HAL_GetTick() - t < ms) { HAL_Delay(50); hunt_tof(); hunt_safety(); if (hunt_tof_mm() < SCAN_STOP_MM) break; }
        drive(0, 0);
      }
      printf("\r\n==== SCAN: parked in front of more butter ====\r\n");
      return;
    }
    hunt_turn(HUNT_SEARCH_DEG);
  }
  printf("\r\n==== SCAN: full 360, no more butter ====\r\n");
}

static void butter_hunt(void)
{
  hunt_t0 = HAL_GetTick();
  int charges = 0;
  int searches = 0, aims = 0, last_turn_dir = 0, last_x = 0, last_err = 0, charged = 0;
  float last_turn_deg = 0, last_dist = 0; uint32_t last_turn_ms = 0, last_charge_ms = 0;
  printf("\r\n==== BUTTER HUNT (simple): spin -> align -> charge ====\r\n");

  while (!hunt_timeout()) {
    cam_det_t d = hunt_look();
    int W = cam_img_w ? cam_img_w : CAM_IMG_SIZE, H = cam_img_h ? cam_img_h : CAM_IMG_SIZE;

    /* ---------- no butter in the picture ---------- */
    if (!d.valid) {
      if (charged) {                                 /* we just charged at it: it's under the camera now */
        printf("CHARGE %d: butter is under the camera - last straight push\r\n", ++charges);
        int r = hunt_forward(HUNT_FINAL_PUSH_MS);
        if (r == 1 || hunt_in_scoop()) hunt_done("GOT THE BUTTER (ToF sees it in the scoop)");
        hunt_done("CHARGED - check the scoop (ToF didn't confirm)");
      }
      if (last_turn_dir && aims) {                   /* lost right after an aiming turn: undo it */
        if (abs(last_err) < W / 4) {                 /* it was near the middle: that turn overshot */
          turn_dead *= 0.6f; if (turn_dead < 20) turn_dead = 20;
          turn_ms_per_deg *= 0.8f; if (turn_ms_per_deg < 1) turn_ms_per_deg = 1;
          printf("  (aim overshot - turns now start at %d ms)\r\n", (int)turn_dead);
        } else if (++wrong_way >= 2) {               /* it was at the edge and left the picture */
          aim_sign = -aim_sign; wrong_way = 0;
          printf("  (butter keeps leaving the picture when aimed at - picture mirrored, flipping aim)\r\n");
        }
        printf("LOST after aiming - turning back %d deg\r\n", (int)(fabsf(last_turn_deg) + 0.5f));
        hunt_turn(-last_turn_deg);
        last_turn_dir = 0;                           /* keep 'aims' so the centring window can widen */
        continue;
      }
      searches++;
      printf("SPIN %d: no butter (camera results %lu%s), turning %d deg\r\n", searches,
             (unsigned long)cam_frames, cam_nboxes ? ", weak guess only" : "", HUNT_SEARCH_DEG);
      hunt_turn(HUNT_SEARCH_DEG);
      last_turn_dir = 0; aims = 0;
      continue;
    }

    /* ---------- butter in the picture ---------- */
    searches = 0;
    int err = d.x - W / 2;
    int bottom = d.y + d.h / 2;
    float dist = cam_dist_mm(bottom, H);
    printf("SEE butter x=%3d y=%3d %dx%d conf=%d%% | off-centre %+4d px | ~%d mm away | ToF %d mm\r\n",
           d.x, d.y, d.w, d.h, d.score, err, (int)dist, hunt_tof_mm() == 9999 ? -1 : hunt_tof_mm());

    /* learn from the last aiming turn */
    if (last_turn_dir && aims) {
      int moved = (last_x - d.x) * last_turn_dir * aim_sign;   /* px it moved towards the centre-ward side */
      int want  = abs(last_err);
      if (abs(last_x - d.x) <= 3) {                  /* didn't move at all: pulses too short */
        turn_dead += 60; if (turn_dead > 600) turn_dead = 600;
        printf("  (turn didn't move the robot - turns now start at %d ms)\r\n", (int)turn_dead);
      } else if (moved < 0) {                        /* moved the wrong way */
        if (++wrong_way >= 2) { aim_sign = -aim_sign; wrong_way = 0; printf("  (butter moved the WRONG way twice - picture mirrored, flipping aim)\r\n"); }
      } else {                                       /* right way: correct the ms-per-degree */
        wrong_way = 0;
        float moved_deg = (float)moved * HUNT_CAM_FOV_DEG / W;
        if (moved_deg > 0.5f && last_turn_ms > turn_dead) {
          float k = (last_turn_ms - turn_dead) / moved_deg;
          if (k < 1) k = 1;
          if (k > 60) k = 60;
          turn_ms_per_deg = 0.5f * turn_ms_per_deg + 0.5f * k;
          if (moved > want + want / 2 && turn_dead > 40) turn_dead -= 20;   /* big overshoot: start shorter */
        }
      }
    }

    /* 2) ALIGN until dead centre */
    int tol = HUNT_ALIGN_PX;
    if (aims >= 4) tol = HUNT_ALIGN_PX * 2;          /* wiggled a lot: the robot can't turn finer */
    if (aims >= 7) tol = HUNT_ALIGN_PX * 3;
    if (abs(err) > tol) {
      float deg = (float)err * HUNT_CAM_FOV_DEG / W * aim_sign;
      printf("  -> ALIGN: turn %s %d deg\r\n", deg > 0 ? "right" : "left", (int)(fabsf(deg) + 0.5f));
      last_x = d.x; last_err = err; last_turn_deg = deg; last_turn_dir = deg > 0 ? 1 : -1; aims++;
      last_turn_ms = hunt_turn(deg);
      charged = 0;
      continue;
    }

    /* 3) CHARGE */
    if (charged && last_dist > 0 && last_charge_ms > 300 && last_dist > dist + 40) {   /* learn real speed */
      float v = (last_dist - dist) / last_charge_ms;
      if (v > 0.03f && v < 0.6f) hunt_speed = 0.6f * hunt_speed + 0.4f * v;
    }
    float go = dist - CAM_TO_SCOOP_MM + HUNT_OVERDRIVE_MM;
    if (go < 60) go = 60;
    float t = go / hunt_speed;
    uint32_t ms = t < 300 ? 300 : t > HUNT_CHARGE_MAX_MS ? HUNT_CHARGE_MAX_MS : (uint32_t)t;
    printf("  -> CENTRED (%+d px). CHARGE %d: %lu ms\r\n", err, ++charges, (unsigned long)ms);
    uint32_t t0 = HAL_GetTick();
    int r = hunt_forward(ms);
    last_charge_ms = HAL_GetTick() - t0; last_dist = dist;
    if (r == 1 || hunt_in_scoop()) hunt_done("GOT THE BUTTER (ToF sees it in the scoop)");
    if (charges >= HUNT_CHARGES_THEN_LIFT) hunt_done("CHARGED - lifting");
    charged = 1; last_turn_dir = 0; aims = 0;
  }
  hunt_done("time limit reached");
}
/* ======================================================================================= */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_I2C1_Init();
  MX_LPUART1_UART_Init();
  /* USER CODE BEGIN 2 */
  set_pwm_freq(&htim1, tim_clock(1));      /* TIM1 is on APB2 */
  set_pwm_freq(&htim4, tim_clock(0));      /* TIM4 is on APB1 */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
  drive(0, 0);                             /* motors off */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);   /* servo signal LOW: no pulses, it stays put */
  setvbuf(stdout, NULL, _IONBF, 0);        /* print immediately */
#if RUN_SERVO_TEST
  servo_init();                            /* starts at the middle position */
  printf("\r\n==== ButterBot ARM test: %d us <-> %d us, starts at the middle ====\r\n", SERVO_MIN_US, SERVO_MAX_US);
  HAL_Delay(2000);
#endif

#if RUN_MOTOR_TEST
  printf("\r\n==== ButterBot motor test: starts in 3 s, hands clear ====\r\n");
  HAL_Delay(3000);                         /* 3 s to get your hands clear */
#else
  HAL_Delay(200);
  printf("\r\n==== ButterBot sensor test ====\r\n");
  printf("Motors OFF, servo signal LOW\r\n");
  i2c_scan();

  int tof_ok = 0, lsm_ok = 0;
  uint16_t id = 0;
  uint32_t t0 = HAL_GetTick();
  while (vl53_is_booted(&hi2c1) != 1 && HAL_GetTick() - t0 < 1000) HAL_Delay(5);
  if (vl53_get_id(&hi2c1, &id) == 0) printf("VL53L1X ID 0x%04X (want 0xEACC)\r\n", id);
  else                               printf("VL53L1X not answering\r\n");
  if (id == 0xEACC && vl53_init(&hi2c1) == 0 && vl53_start(&hi2c1) == 0) tof_ok = 1;
  printf("VL53L1X: %s\r\n", tof_ok ? "ready" : "FAILED");

  lsm_ok = (lsm_init() == 0);
  printf("LSM303:  %s\r\n\r\n", lsm_ok ? "ready" : "FAILED");

  uint16_t last_mm = 0; uint8_t last_st = 255;
#endif
#if RUN_CAMERA_TEST || RUN_BUTTER_HUNT
  cam_init();
  HAL_Delay(1500);                         /* let the XIAO finish booting */
  cam_send("AT+INVOKE=-1,0,1\r\n");       /* run the model forever, results only */
  printf("Camera link on D0/D1 @921600 - asked XIAO to start detecting\r\n");
  uint32_t cam_last_print = 0, cam_last_ask = HAL_GetTick();
  (void)cam_last_print; (void)cam_last_ask;
#endif
#if RUN_BUTTER_HUNT
  hunt_tof_ok = tof_ok;
  hunt_imu_ok = lsm_ok;
  if (hunt_imu_ok) { lsm_wr(LSM_MAG, 0x60, 0x88); imu_rest_pose(); }   /* compass 50 Hz; gravity at rest */
#if HUNT_USE_ARMS
  servo_init(); servo_glide(ARMS_DOWN_US);
#endif
  printf("BUTTER HUNT starts in 5 s - lift the robot for the first run!\r\n");
  for (int i = 5; i > 0; i--) { printf("  %d\r\n", i); hunt_wait(1000); }
#endif

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#if RUN_SERVO_TEST
    printf("-> ARMS to END A (%d us): are they UP or DOWN here?\r\n", SERVO_MAX_US);
    servo_glide(SERVO_MAX_US);
    HAL_Delay(2000);
    printf("-> ARMS to END B (%d us)\r\n", SERVO_MIN_US);
    servo_glide(SERVO_MIN_US);
    HAL_Delay(2000);
    printf("-> ARMS to middle (%d us)\r\n", SERVO_CENTER_US);
    servo_glide(SERVO_CENTER_US);
    HAL_Delay(3000);
#elif RUN_BUTTER_HUNT
    butter_hunt();                                  /* never returns */
#elif RUN_CAMERA_TEST
    drive(0, 0);                                    /* motors off */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);   /* servo still */
    cam_poll();
    if (tof_ok && vl53_data_ready(&hi2c1) == 1) { vl53_read(&hi2c1, &last_mm, &last_st); vl53_clear(&hi2c1); }

    /* nothing heard for 3 s -> ask again */
    if (HAL_GetTick() - cam_last_msg > 3000 && HAL_GetTick() - cam_last_ask > 3000) {
      cam_send("AT+INVOKE=-1,0,1\r\n");
      cam_last_ask = HAL_GetTick();
      printf("(no camera data yet: bytes in=%lu, errors=%lu - asking again)\r\n",
             (unsigned long)cam_bytes, (unsigned long)cam_errors);
    }

    if (HAL_GetTick() - cam_last_print > 250) {
      cam_last_print = HAL_GetTick();
      cam_det_t d = cam_best;
      if (d.valid && HAL_GetTick() - d.t < 1500) {
        int mid = cam_img_w ? cam_img_w / 2 : 96;
        const char *where = (d.x < mid - mid / 4) ? "LEFT" : (d.x > mid + mid / 4) ? "RIGHT" : "CENTRE";
        printf("FACE %-6s x=%3d y=%3d size=%3dx%-3d conf=%2d%% | ToF %4u mm\r\n",
               where, d.x, d.y, d.w, d.h, d.score, tof_ok ? last_mm : 0);
      } else {
        printf("no face            | ToF %4u mm\r\n", tof_ok ? last_mm : 0);
      }
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, (d.valid && HAL_GetTick() - d.t < 1500) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
#elif RUN_MOTOR_TEST
    test_step(1,  TEST_SPEED,  0,           2000);  /* left forward  */
    test_step(2, -TEST_SPEED,  0,           2000);  /* left reverse  */
    test_step(3,  0,           TEST_SPEED,  2000);  /* right forward */
    test_step(4,  0,          -TEST_SPEED,  2000);  /* right reverse */
    test_step(5,  TEST_SPEED,  TEST_SPEED,  2000);  /* both forward  */
    test_step(6, -TEST_SPEED, -TEST_SPEED,  2000);  /* both reverse  */
    test_step(7, -TEST_SPEED,  TEST_SPEED,  1500);  /* spin left     */
    test_step(8,  TEST_SPEED, -TEST_SPEED,  1500);  /* spin right    */
    HAL_Delay(4000);                                /* pause, repeat */
#else
    motors_off();                                   /* belt and braces */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);

    if (tof_ok && vl53_data_ready(&hi2c1) == 1) {
      vl53_read(&hi2c1, &last_mm, &last_st);
      vl53_clear(&hi2c1);
    }

    int ax = 0, ay = 0, az = 0, mx = 0, my = 0, mz = 0, head = -1;
    if (lsm_ok && lsm_read(&ax, &ay, &az, &mx, &my, &mz) == 0) {
      head = (int)(atan2f((float)my, (float)mx) * 57.2958f);
      if (head < 0) head += 360;
    }

    if (tof_ok) printf("ToF %4u mm (%s)", last_mm, tof_status(last_st));
    else        printf("ToF  ---");
    if (lsm_ok) printf(" | accel mg X%5d Y%5d Z%5d | mag mG X%5d Y%5d Z%5d | heading ~%3d deg\r\n",
                       ax, ay, az, mx, my, mz, head);
    else        printf(" | LSM303 ---\r\n");

    /* blue LED: on when something is closer than 20 cm */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7,
                      (tof_ok && last_st == 0 && last_mm < 200) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_Delay(200);
#endif
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 16;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00B07CB4;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 115200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  hlpuart1.FifoMode = UART_FIFOMODE_DISABLE;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  HAL_PWREx_EnableVddIO2();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB7 */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
