/*
 * comms.c - UART link to the Orange Pi
 *
 *   "r\r"              -> "OK\r\n"           zero the encoder totals
 *   "e\r"              -> "fr br bl fl\r\n"  encoder totals
 *   "m fr br bl fl\r"  -> "OK\r\n"           targets, counts per 1/30 s
 */
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "comms.h"
#include "motors.h"
#include "encoders.h"

/* 70 rpm x 3436 counts/rev / 60 s / 30 loops = approx 134 */
#define COUNTS_AT_FULL_PWM 134.0f
#define CMD_TIMEOUT_MS     500

extern UART_HandleTypeDef huart6;

static uint8_t rx_byte;
static char cmd[48];
static volatile uint8_t cmd_ready;

static int32_t total[4];
static int16_t prev[4];
static uint32_t last_m;
static uint8_t driving;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  static char buf[48];
  static uint8_t len;
  if (huart->Instance != USART6) return;

  if (rx_byte == '\r') {
    if (!cmd_ready) { memcpy(cmd, buf, len); cmd[len] = '\0'; cmd_ready = 1; }
    len = 0;
  } else if (len < sizeof(buf) - 1) {
    buf[len++] = rx_byte;
  }
  HAL_UART_Receive_IT(huart, &rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6) HAL_UART_Receive_IT(huart, &rx_byte, 1);
}

static void uart_send(const char *s)
{
  HAL_UART_Transmit(&huart6, (uint8_t *)s, strlen(s), 100);
}


static void update_totals(void)
{
  int16_t now[4] = { getRightForwardCounts(), getRightBackCounts(),
                     getLeftBackCounts(), getLeftForwardCounts() };
  for (int i = 0; i < 4; i++) {
    total[i] += (int16_t)(now[i] - prev[i]);
    prev[i] = now[i];
  }
}

static void handle_command(const char *c)
{
  int t[4];
  char reply[64];

  if (c[0] == 'm' && sscanf(c + 1, "%d %d %d %d", &t[0], &t[1], &t[2], &t[3]) == 4) {
    /* open loop for now: replace with PID targets later */
    setMotors(t[0] / COUNTS_AT_FULL_PWM,
    		t[1] / COUNTS_AT_FULL_PWM,
            t[2] / COUNTS_AT_FULL_PWM,
			t[3] / COUNTS_AT_FULL_PWM);

    driving = t[0] || t[1] || t[2] || t[3];
    last_m = HAL_GetTick();
    uart_send("OK\r\n");
  } else if (c[0] == 'e') {
    update_totals();
    snprintf(reply, sizeof(reply), "%ld %ld %ld %ld\r\n",
             (long)total[0], (long)total[1], (long)total[2], (long)total[3]);
    uart_send(reply);
  } else if (c[0] == 'r') {
    resetEncoders();
    memset(total, 0, sizeof(total));
    memset(prev, 0, sizeof(prev));
    uart_send("OK\r\n");
  }
}

void comms_init(void)
{
  HAL_UART_Receive_IT(&huart6, &rx_byte, 1);
}

void comms_update(void)
{
  if (cmd_ready) {
    handle_command(cmd);
    cmd_ready = 0;
  }
  update_totals();
  if (driving && HAL_GetTick() - last_m > CMD_TIMEOUT_MS) {
    resetMotors();   /* the Pi went quiet */
    driving = 0;
  }
}
