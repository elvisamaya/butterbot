#include <string.h>
#include <stdlib.h>
#include "robot.h"

// XIAO ESP32S3 Sense running SenseCraft AI
// USART3: PD8 = TX -> XIAO RX (blue), PD9 = RX <- XIAO TX (green), 921600 8N1
// custom butter model (one class: 0 = butter)
// it sends lines like  ..."boxes":[[x, y, w, h, score, class], ...]...

#define RX_SIZE 2048

static UART_HandleTypeDef huart3;

static volatile uint8_t rx_buf[RX_SIZE];
static volatile uint16_t rx_head = 0, rx_tail = 0;

static char line[1024];
static int line_len = 0;

#define BUTTER_CLASS 0

static det_t last_seen;
static int img_w = 0;
static uint32_t last_msg = 0, last_ask = 0;

// byte by byte with registers - HAL_UART_Receive_IT is too slow at 921600 on a 32 MHz clock
void USART3_IRQHandler(void)
{
  if (USART3->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE))
    USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;

  while (USART3->ISR & UART_FLAG_RXNE) {
    uint8_t c = USART3->RDR;
    uint16_t next = (rx_head + 1) % RX_SIZE;
    if (next != rx_tail) {
      rx_buf[rx_head] = c;
      rx_head = next;
    }
  }
}

static void cam_send(const char *s)
{
  HAL_UART_Transmit(&huart3, (uint8_t *)s, strlen(s), 50);
}

void cam_init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_USART3_CLK_ENABLE();

  g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  g.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOD, &g);

  huart3.Instance = USART3;
  huart3.Init.BaudRate = 921600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_8;   // less baud error at 32 MHz
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  HAL_UART_Init(&huart3);

  __HAL_UART_ENABLE_IT(&huart3, UART_IT_RXNE);
  HAL_NVIC_SetPriority(USART3_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(USART3_IRQn);

  HAL_Delay(1500);                    // let the XIAO boot
  cam_send("AT+INVOKE=-1,0,1\r\n");   // run forever, results only
  last_ask = HAL_GetTick();
}

// pull up to n numbers out of the string, stop at ']'
static int read_ints(const char **pp, int *out, int n)
{
  const char *p = *pp;
  int k = 0;
  while (*p && *p != ']' && k < n) {
    if (*p == '-' || (*p >= '0' && *p <= '9'))
      out[k++] = strtol(p, (char **)&p, 10);
    else
      p++;
  }
  *pp = p;
  return k;
}

static void parse_line(const char *s)
{
  const char *p = strstr(s, "resolution");
  if (p && (p = strchr(p, '[')) != NULL) {
    int v[2];
    if (read_ints(&p, v, 2) == 2) img_w = v[0];
  }

  p = strstr(s, "boxes");
  if (!p) return;
  last_msg = HAL_GetTick();
  p = strchr(p, '[');
  if (!p) return;
  p++;

  // keep the most confident butter box
  int best_score = 0;
  det_t best = {0};
  while (*p) {
    while (*p == ' ' || *p == ',') p++;
    if (*p != '[') break;
    p++;
    int v[6];
    if (read_ints(&p, v, 6) == 6 && v[5] == BUTTER_CLASS &&
        v[4] >= CAM_MIN_CONF && v[4] > best_score) {
      best_score = v[4];
      best.x = v[0]; best.y = v[1]; best.w = v[2]; best.h = v[3]; best.score = v[4];
    }
    while (*p && *p != ']') p++;
    if (*p == ']') p++;
  }

  if (best_score > 0) {
    best.t = HAL_GetTick();
    last_seen = best;
  }
}

// call from the main loop as often as possible
void cam_poll(void)
{
  while (rx_tail != rx_head) {
    char c = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1) % RX_SIZE;

    if (c == '\n' || c == '\r') {
      if (line_len > 0) {
        line[line_len] = 0;
        parse_line(line);
        line_len = 0;
      }
    } else if (line_len < (int)sizeof(line) - 1) {
      line[line_len++] = c;
    } else {
      line_len = 0;   // too long, throw it out
    }
  }

  // camera went quiet, ask again
  if (HAL_GetTick() - last_msg > 3000 && HAL_GetTick() - last_ask > 3000) {
    cam_send("AT+INVOKE=-1,0,1\r\n");
    last_ask = HAL_GetTick();
  }
}

int cam_butter(det_t *d)
{
  if (last_seen.t == 0 || HAL_GetTick() - last_seen.t > LOST_MS) return 0;
  *d = last_seen;
  return 1;
}

int cam_center(void)
{
  return img_w ? img_w / 2 : 96;   // assume 192 px wide if it never told us
}
