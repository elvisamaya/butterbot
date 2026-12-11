#include <stdio.h>
#include "robot.h"

// IDLE -> SEARCH -> APPROACH -> STOP -> CREEP -> LIFT -> DONE
// button = start / emergency stop

typedef enum { IDLE, SEARCH, APPROACH, STOP, BACKUP, CREEP, LIFT, DONE, FAULT } state_t;

static const char *names[] = {
  "IDLE", "SEARCH", "APPROACH", "STOP", "BACKUP", "CREEP", "LIFT", "DONE", "FAULT"
};

static state_t state = IDLE;
static uint32_t state_start = 0;
static uint32_t ticks = 0;
static volatile int button_flag = 0;
static int tof_ok = 0, accel_ok = 0;
static int tilt_count = 0;

static void go(state_t s)
{
  state = s;
  state_start = HAL_GetTick();
  printf("-> %s\r\n", names[s]);
}

static uint32_t time_in_state(void)
{
  return HAL_GetTick() - state_start;
}

// LD1 green PC7, LD2 blue PB7, LD3 red PB14
static void leds_init(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin = GPIO_PIN_7;
  HAL_GPIO_Init(GPIOC, &g);
  g.Pin = GPIO_PIN_7 | GPIO_PIN_14;
  HAL_GPIO_Init(GPIOB, &g);
}

static void leds_update(void)
{
  int slow = (ticks / 25) & 1;   // 1 Hz
  int fast = (ticks / 6) & 1;    // ~4 Hz
  int g = 0, b = 0, r = 0;

  switch (state) {
    case IDLE:     g = slow; break;
    case SEARCH:   b = fast; break;
    case APPROACH: b = 1; break;
    case STOP:
    case BACKUP:
    case CREEP:    b = 1; g = 1; break;
    case LIFT:     g = fast; break;
    case DONE:     g = 1; break;
    case FAULT:    r = fast; break;
  }

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, g ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, b ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, r ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void robot_init(void)
{
  leds_init();
  motors_init();
  arms_init();

  tof_ok = (tof_init() == 0);
  accel_ok = (accel_init() == 0);
  printf("ToF: %s   accel: %s\r\n", tof_ok ? "ok" : "FAIL", accel_ok ? "ok" : "FAIL");

  cam_init();
  printf("press the blue button to start\r\n");
  go(IDLE);
}

// from the EXTI callback, so just set a flag
void robot_button(void)
{
  button_flag = 1;
}

void robot_step(void)
{
  det_t d;
  int seen;
  uint16_t mm;

  ticks++;
  tof_update();
  arms_update();
  seen = cam_butter(&d);
  mm = tof_mm();

  // start / emergency stop
  if (button_flag) {
    button_flag = 0;
    if (state == IDLE || state == DONE || state == FAULT) {
      if (!tof_ok) {
        printf("no ToF sensor, not starting\r\n");
      } else {
        arms_set(ARMS_DOWN_US);
        go(SEARCH);
      }
    } else {
      drive(0, 0);
      go(IDLE);
    }
  }

  // tipping over -> stop everything
  if (accel_ok && state != IDLE && state != FAULT) {
    if (tilted()) tilt_count++;
    else tilt_count = 0;
    if (tilt_count > 15) {
      drive(0, 0);
      go(FAULT);
    }
  }

  // safety stop, checked before anything else
  if ((state == SEARCH || state == APPROACH) && mm < STOP_MM) {
    drive(0, 0);
    go(STOP);
  }

  switch (state) {
    case IDLE:
    case DONE:
    case FAULT:
      drive(0, 0);
      break;

    case SEARCH:
      if (seen) {
        go(APPROACH);
      } else if (time_in_state() > SEARCH_TIMEOUT) {
        printf("couldn't find the butter\r\n");
        go(FAULT);
      } else if (time_in_state() % (SPIN_MS + PAUSE_MS) < SPIN_MS) {
        drive(-SEARCH_SPEED, SEARCH_SPEED);   // spin left in place
      } else {
        drive(0, 0);                          // hold still so the camera can look
      }
      break;

    case APPROACH: {
      if (!seen) {
        drive(0, 0);
        go(SEARCH);
        break;
      }
      if (d.w >= NEAR_BOX_W) {   // butter is low, ToF may miss it, so use box size too
        drive(0, 0);
        go(STOP);
        break;
      }
      int err = d.x - cam_center();
      int turn = STEER_SIGN * err / STEER_DIV;
      int base = (d.w > SLOW_BOX_W) ? SLOW_SPEED : FAST_SPEED;
      if (turn > base) turn = base;     // inner track stops, never reverses
      if (turn < -base) turn = -base;
      drive(base + turn, base - turn);
      break;
    }

    case STOP:
      drive(0, 0);
      if (time_in_state() < 500) break;   // settle + let the camera look again
      if (seen) go(CREEP);
      else go(BACKUP);                     // something in the way that isn't butter
      break;

    case BACKUP:
      drive(-30, -30);
      if (time_in_state() > BACKUP_MS) {
        drive(0, 0);
        go(SEARCH);
      }
      break;

    case CREEP:
      // arms are already down, slide the scoop under the butter
      drive(CREEP_SPEED, CREEP_SPEED);
      if (mm < GRAB_MM || time_in_state() > CREEP_MS) {
        drive(0, 0);
        arms_set(ARMS_UP_US);
        go(LIFT);
      }
      break;

    case LIFT:
      drive(0, 0);
      if (arms_done()) {
        printf("got the butter\r\n");
        go(DONE);
      }
      break;
  }

  leds_update();

  // status every 0.5 s
  if (ticks % 25 == 0) {
    if (seen)
      printf("%-8s ToF %4u | butter x=%3d w=%3d conf=%d%%\r\n", names[state], (unsigned)mm, d.x, d.w, d.score);
    else
      printf("%-8s ToF %4u | no butter\r\n", names[state], (unsigned)mm);
  }
}
