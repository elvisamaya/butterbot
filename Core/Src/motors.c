#include "robot.h"

// DRV8833: forward = PWM on IN1 + IN2 low, reverse = IN1 low + PWM on IN2
// left  = AIN1 PE13 (TIM1 CH3), AIN2 PE11 (TIM1 CH2)
// right = BIN1 PE9  (TIM1 CH1), BIN2 PD15 (TIM4 CH4)

static int last_dir[2];
static uint32_t kick_until[2];

static TIM_HandleTypeDef htim3;
static uint32_t arm_now = ARMS_DOWN_US;
static uint32_t arm_target = ARMS_DOWN_US;

static int pct_to_pwm(int pct)
{
  int mag = pct < 0 ? -pct : pct;
  if (mag == 0) return 0;
  if (mag > 100) mag = 100;
  return MIN_PWM + mag * (PWM_MAX - MIN_PWM) / 100;   // skip the dead band
}

static void set_motor(int side, TIM_HandleTypeDef *h_in1, uint32_t ch_in1,
                      TIM_HandleTypeDef *h_in2, uint32_t ch_in2, int pct)
{
  int dir = (pct > 0) - (pct < 0);
  int pwm = pct_to_pwm(pct);

  if (dir != 0 && dir != last_dir[side])
    kick_until[side] = HAL_GetTick() + KICK_MS;
  last_dir[side] = dir;

  if (dir != 0 && HAL_GetTick() < kick_until[side])
    pwm = PWM_MAX;

  if (dir > 0) {
    __HAL_TIM_SET_COMPARE(h_in2, ch_in2, 0);
    __HAL_TIM_SET_COMPARE(h_in1, ch_in1, pwm);
  } else if (dir < 0) {
    __HAL_TIM_SET_COMPARE(h_in1, ch_in1, 0);
    __HAL_TIM_SET_COMPARE(h_in2, ch_in2, pwm);
  } else {
    __HAL_TIM_SET_COMPARE(h_in1, ch_in1, 0);
    __HAL_TIM_SET_COMPARE(h_in2, ch_in2, 0);
  }
}

void drive(int left, int right)
{
  if (INVERT_LEFT)  left = -left;
  if (INVERT_RIGHT) right = -right;
  set_motor(0, &htim1, TIM_CHANNEL_3, &htim1, TIM_CHANNEL_2, left);
  set_motor(1, &htim1, TIM_CHANNEL_1, &htim4, TIM_CHANNEL_4, right);
}

void motors_init(void)
{
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
  drive(0, 0);
}

// servo on PA6 (D12) = TIM3 CH1, 1 us per count, 20 ms period
void arms_init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();

  g.Pin = GPIO_PIN_6;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOA, &g);

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 32 - 1;          // 32 MHz / 32 = 1 MHz
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 20000 - 1;          // 20 ms -> 50 Hz
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(&htim3);

  TIM_OC_InitTypeDef oc = {0};
  oc.OCMode = TIM_OCMODE_PWM1;
  oc.Pulse = ARMS_DOWN_US;                // start at rest so it doesn't jump
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

  arm_now = arm_target = ARMS_DOWN_US;
}

void arms_set(uint32_t us)
{
  if (us < 1000) us = 1000;
  if (us > 2000) us = 2000;
  arm_target = us;
}

// called every tick, moves a few us at a time
void arms_update(void)
{
  if (arm_now < arm_target) {
    arm_now += ARMS_STEP_US;
    if (arm_now > arm_target) arm_now = arm_target;
  } else if (arm_now > arm_target) {
    arm_now -= ARMS_STEP_US;
    if (arm_now < arm_target) arm_now = arm_target;
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, arm_now);
}

int arms_done(void)
{
  return arm_now == arm_target;
}
