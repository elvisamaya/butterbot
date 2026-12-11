#ifndef ROBOT_H
#define ROBOT_H

#include "main.h"

// ---------- tuning (test these on the real robot) ----------

// motors (TIM1/TIM4 period is 999)
#define PWM_MAX        999
#define MIN_PWM        700     // tracks only twitch below ~64% duty
#define KICK_MS        120     // full power for a moment when a track starts moving
#define INVERT_LEFT    0
#define INVERT_RIGHT   0

// search: spin a little, then stop so the camera (~3 fps) can catch up
#define SEARCH_SPEED   40      // percent
#define SPIN_MS        250
#define PAUSE_MS       400
#define SEARCH_TIMEOUT 30000

// approach
#define FAST_SPEED     60
#define SLOW_SPEED     30
#define SLOW_BOX_W     60      // box width (px) where we slow down
#define NEAR_BOX_W     110     // butter box this wide = close enough to scoop
#define STEER_DIV      3       // turn % = pixel error / STEER_DIV
#define STEER_SIGN     1       // flip to -1 if it steers away from the butter
#define LOST_MS        500     // keep the last detection this long (boxes flicker)

// stopping + grabbing
#define STOP_MM        300     // ToF safety stop
#define GRAB_MM        120     // TODO measure where the scoop is under the butter
#define CREEP_SPEED    20
#define CREEP_MS       1500
#define BACKUP_MS      600

// arms (servo pulse in us) - TODO calibrate slowly before running for real
#define ARMS_DOWN_US   1000
#define ARMS_UP_US     1800
#define ARMS_STEP_US   4       // per 20 ms tick so the lift is slow

#define CAM_MIN_CONF   60      // min butter confidence (%)
#define TILT_LIMIT_MG  450

// ---------- shared ----------
extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim4;

typedef struct {
  int x, y, w, h, score;
  uint32_t t;
} det_t;

// motors.c
void motors_init(void);
void drive(int left, int right);   // -100..100 %
void arms_init(void);
void arms_set(uint32_t us);
void arms_update(void);
int  arms_done(void);

// sensors.c
int  tof_init(void);
void tof_update(void);
uint16_t tof_mm(void);             // 9999 = nothing close / no reading
int  accel_init(void);
int  tilted(void);

// camera.c
void cam_init(void);
void cam_poll(void);
int  cam_butter(det_t *d);         // 1 if butter seen in the last LOST_MS
int  cam_center(void);

// behavior.c
void robot_init(void);
void robot_step(void);             // every 20 ms (TIM6)
void robot_button(void);

#endif
