#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "usbd_conf.h"
#include "usbd_cdc_if.h"

/* ---- распиновка ------------------------------------------------------------
   TFM13 (5В, через преобразователь уровней):
     PB10 = USART3_TX -> LV2, HV2 -> жёлтый RX дисплея
     PB11 = USART3_RX <- LV1, HV1 <- зелёный TX дисплея
   C3 (ESP32-C3, мост BLE<->UART к VESC): PC6 = USART6_TX, PC7 = USART6_RX, 115200
   DEBUG: PA9 = USART1_TX, 115200
   LED D2: PA1 (активный низкий)
   -------------------------------------------------------------------------- */

#define DISPLAY_USART   USART3
#define LINK_USART      USART6

#define FRAME_BUF       32
#define LEN_TFM13       21      /* 01 15 01 + 17 данных + XOR */
#define LEN_G2PRO       20      /* 01 14 01 + ... + CRC-16/MODBUS (LE) */

#define SPEED_RAW_IDLE  0x0DAC  /* 3500 -> ~0 км/ч */
#define SPEED_RAW_MIN   0x0008  /* нижняя граница raw */
#define CALC_HANDSHAKE  0xEC    /* статус при хэндшейке */
#define CALC_BRAKE      0x4C    /* статус при торможении */
#define CALC_KEY        0xCD    /* ключ динамической контрольной суммы */
#define HANDSHAKE_EVERY 50      /* период повторного хэндшейка, пакетов */
#define C3_STALE_FRAMES 50      /* сколько кадров дисплея живёт значение C3 */
#define VARIANTS        1       /* сколько форматов ответа перебираем */
#define PACKETS_PER_VARIANT 60000

typedef struct {
  uint8_t  valid;
  uint8_t  drive_mode;    /* 0x04: 0x05 / 0x0A / 0x0F */
  uint8_t  func_mask;     /* 0x05: 0x90 = база 0x80 + свет 0x10 */
  uint16_t poles;         /* 0x06-0x07: P04, LE */
  uint16_t wheel_cfg;     /* 0x08-0x09: P03, LE */
  uint8_t  recup;         /* 0x0A старший nibble */
  uint8_t  accel;         /* 0x0A младший nibble */
  uint16_t profile;       /* 0x0C-0x0D: 0x0C19 limited / 0x0C64 open */
  uint16_t batt_cfg;      /* 0x0E-0x0F: P02, LE */
  uint16_t throttle;      /* 0x10-0x11: BE */
  uint8_t  indicator_lo;  /* 0x12: бит 5 = тормоз */
  uint8_t  indicator_hi;  /* 0x13 */
  uint8_t  brake;
} tfm_tx_t;

static volatile uint8_t  rx_asm[FRAME_BUF];
static volatile uint16_t rx_idx;
static volatile uint16_t rx_need;
static volatile uint8_t  rx_ready;
static uint8_t  rx_frame[FRAME_BUF];
static uint16_t rx_frame_len;

static volatile uint8_t  c3_line[16];
static volatile uint16_t c3_idx;
static volatile float    g_speed_kmh;
static volatile uint8_t  g_c3_got;
static volatile uint16_t frames_since_c3;
static volatile uint32_t g_c3_lines = 0;
volatile uint32_t g_rx6_bytes = 0;
volatile uint32_t g_vesc_packets = 0;
volatile uint32_t g_vesc_bad = 0;
volatile int32_t  g_vesc_rpm = 0;
volatile int32_t  g_vesc_vin = 0;
volatile int32_t  g_vesc_duty = 0;
volatile int32_t  g_vesc_tfet = 0;
static volatile uint8_t  v_state = 0;
static volatile uint16_t v_len = 0, v_cnt = 0, v_crc_calc = 0, v_crc_rx = 0;
static volatile uint8_t  v_crc_hi = 0;
static volatile uint8_t  v_buf[128];
static volatile uint16_t g_last_poles = 24;
static volatile uint16_t g_last_wheel = 105;
volatile uint8_t  g_rx6_last[16];
static volatile uint32_t g_rx6_idx = 0;
static float g_speed_k = 0.92f;
static float g_vesc_k = 0.93f;
static float g_imax = 30.0f;      /* A, полный ток */
static float g_cscale = 1000.0f;  /* масштаб тока в пакете VESC */
static volatile uint16_t g_thr = 0;
static volatile uint16_t g_thr_max = 320;   /* полный ход: дисплей отдаёт 0..300 */
static volatile uint16_t g_thr_min = 5;     /* мёртвая зона */
static uint8_t thr_arm = 0;
static volatile float    g_thr_exp = 0.45f; /* кривая: <1 — резче в начале */
static float g_thr_f = 0.0f;
static float g_erpm_cur = 0.0f;
static float g_amps_f = 0.0f;
static volatile uint8_t  g_mode = 0x0F;
static volatile uint8_t  g_brk = 0;
static volatile uint32_t g_vesc_last = 0;
static volatile uint32_t g_disp_last = 0;
static float g_mcconf[10];
static volatile uint8_t g_mcconf_ok = 0;
static volatile uint8_t g_mcconf_req = 0;

/* маска кадра дисплея: K = байт[3] - 0x02 */
static uint8_t g_key = 0;

/* диагностика для OpenOCD */
volatile uint32_t g_packets = 0;
volatile uint32_t g_frames_bad = 0;
volatile uint8_t  g_last_tx[FRAME_BUF];
volatile uint16_t g_last_tx_len = 0;
volatile uint8_t  g_last_rx[FRAME_BUF];
volatile uint16_t g_last_rx_len = 0;
volatile uint16_t g_speed_raw = SPEED_RAW_IDLE;
volatile uint8_t  g_brake = 0;
volatile uint8_t  g_drive_mode = 0;
volatile uint8_t  g_handshake_pulse = 0;
volatile uint32_t g_found_baud = 0;
volatile uint8_t  g_variant = 2;

/* история последних различных кадров дисплея (для разбора через OpenOCD) */
volatile uint8_t  g_hist[8][24];
volatile uint8_t  g_hist_n = 0;

static void SystemClock_Config(void);
static void UART3_Init(void);
static void UART6_Init(void);
static void UART1_Init(void);
static void delay_ms(volatile uint32_t ms);
static void uart_send(USART_TypeDef *UARTx, const uint8_t *data, uint16_t len);
static void baud_scan(void);
static uint16_t crc16_modbus(const uint8_t *p, uint16_t n);
static uint8_t frame_ok(const uint8_t *f, uint16_t n);
static void parse_tx(const uint8_t *f, uint16_t n, tfm_tx_t *t);
static float model_speed_kmh(const tfm_tx_t *t);
static uint16_t speed_to_raw(float v, const tfm_tx_t *t);
static uint16_t build_response(uint8_t *rp, const tfm_tx_t *t, const uint8_t *req, uint16_t req_len);
static void hist_push(const uint8_t *f, uint16_t n);
static void handle_frame(void);
static void led_pulse(uint8_t n);
static void usb_log(const uint8_t *tx, uint16_t n, const uint8_t *rx, uint16_t m);
static void vesc_request(void);
static void vesc_control(void);
static void vesc_limits(void);
static uint16_t ui_u32(char *b, uint16_t p, uint32_t v);
static void vesc_get_mcconf(void);
static uint16_t vesc_crc16(uint16_t crc, uint8_t b);

int main(void) {
  HAL_Init();
  __disable_irq();
  SCB->VTOR = FLASH_BASE;
  __enable_irq();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();

  /* LED D2 = PA1 (sink: активный низкий) */
  GPIOA->MODER &= ~(3u << 2);
  GPIOA->MODER |= (1u << 2);
  GPIOA->BSRR = GPIO_BSRR_BS1;

  SystemClock_Config();
  SystemCoreClock = 168000000U;
  HAL_InitTick(0x0FU);
  MX_USB_DEVICE_Init();
  UART3_Init();
  UART6_Init();
  UART1_Init();

  USART3->CR1 |= USART_CR1_RXNEIE;
  NVIC_SetPriority(USART3_IRQn, 0);
  NVIC_EnableIRQ(USART3_IRQn);

  USART6->CR1 |= USART_CR1_RXNEIE;
  NVIC_SetPriority(USART6_IRQn, 1);
  NVIC_EnableIRQ(USART6_IRQn);

  delay_ms(50);
  baud_scan();
  led_pulse((uint8_t)(g_variant + 1));
  delay_ms(10);

  uint32_t last_log = 0;
  while (1) {
    if (rx_ready) {
      rx_ready = 0;
      handle_frame();
    }
    uint32_t now_ms = HAL_GetTick();
    static uint32_t last_req = 0;
    if ((uint32_t)(now_ms - last_req) >= 50u) {
      last_req = now_ms;
      vesc_request();
    }
    static uint32_t last_lim = 0;
    if ((uint32_t)(now_ms - last_lim) >= 50u) {
      last_lim = now_ms;
      vesc_limits();
    }
    static uint32_t last_tl = 0;
    if ((uint32_t)(now_ms - last_tl) >= 100u) {
      char tb[16];
      uint16_t tp = 0;
      last_tl = now_ms;
      tb[tp++] = 'T';
      tp = ui_u32(tb, tp, g_thr);
      tb[tp++] = '\r'; tb[tp++] = '\n';
      CDC_Transmit_FS((uint8_t *)tb, tp);
    }
    static uint32_t last_ctl = 0;
    if ((uint32_t)(now_ms - last_ctl) >= 20u) {
      last_ctl = now_ms;
      vesc_control();
    }
    if ((uint32_t)(now_ms - last_log) >= 1000u) {
      last_log = now_ms;
      usb_log((const uint8_t *)g_last_tx, g_last_tx_len, (const uint8_t *)g_last_rx, g_last_rx_len);
    }
    __asm volatile ("nop");
  }
}

static void vesc_request(void) {
  uint8_t buf[6];
  uint16_t c = vesc_crc16(0, 0x04);
  buf[0] = 0x02; buf[1] = 0x01; buf[2] = 0x04;
  buf[3] = (uint8_t)(c >> 8); buf[4] = (uint8_t)(c & 0xFF); buf[5] = 0x03;
  uart_send(LINK_USART, buf, 6);
}

static void vesc_send_cmd(uint8_t id, int32_t value) {
  uint8_t buf[10];
  buf[0] = 0x02;
  buf[1] = 5;                       /* id + 4 байта значения */
  buf[2] = id;
  buf[3] = (uint8_t)(value >> 24);
  buf[4] = (uint8_t)(value >> 16);
  buf[5] = (uint8_t)(value >> 8);
  buf[6] = (uint8_t)value;
  uint16_t c = vesc_crc16(0, id);
  for (uint8_t i = 0; i < 4; i++) c = vesc_crc16(c, buf[3 + i]);
  buf[7] = (uint8_t)(c >> 8);
  buf[8] = (uint8_t)(c & 0xFF);
  buf[9] = 0x03;
  uart_send(LINK_USART, buf, 10);
}

static float be_f(const uint8_t *p) {
  union { uint32_t u; float f; } cv;
  cv.u = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
  return cv.f;
}

static void app_f(uint8_t *b, uint16_t *n, float f) {
  union { uint32_t u; float f; } cv;
  cv.f = f;
  b[(*n)++] = (uint8_t)(cv.u >> 24);
  b[(*n)++] = (uint8_t)(cv.u >> 16);
  b[(*n)++] = (uint8_t)(cv.u >> 8);
  b[(*n)++] = (uint8_t)cv.u;
}

static void vesc_frame(uint8_t *pl, uint16_t n) {
  uint8_t f[100];
  uint16_t i;
  f[0] = 0x02;
  f[1] = (uint8_t)n;
  for (i = 0; i < n; i++) f[2 + i] = pl[i];
  uint16_t c = 0;
  for (i = 0; i < n; i++) c = vesc_crc16(c, pl[i]);
  f[2 + n] = (uint8_t)(c >> 8);
  f[3 + n] = (uint8_t)(c & 0xFF);
  f[4 + n] = 0x03;
  uart_send(LINK_USART, f, (uint16_t)(n + 5));
}

static void vesc_get_mcconf(void) {
  uint8_t pl[1] = { 91 };            /* COMM_GET_MCCONF_TEMP */
  vesc_frame(pl, 1);
}

static float thr_norm(void) {
  if (thr_arm < 3) return 0.0f;
  float tn = (float)g_thr_min;
  float tx = (float)g_thr_max;
  if (tx < tn + 50.0f) tx = tn + 50.0f;
  float n = (g_thr_f - tn) / (tx - tn);
  if (n < 0.0f) n = 0.0f;
  if (n > 1.0f) n = 1.0f;
  if (g_thr_exp != 1.0f) n = powf(n, g_thr_exp);
  return n;
}

static void vesc_limits(void) {
  if (!g_mcconf_ok) { vesc_get_mcconf(); return; }

  float mode_max;
  if (g_mode == 0x05) mode_max = 25.0f * 308.0f;
  else if (g_mode == 0x0A) mode_max = 45.0f * 308.0f;
  else mode_max = 66.0f * 308.0f;

  float nf = thr_norm();
  float target = (nf < 0.05f) ? mode_max : (nf * mode_max);
  if (nf > 0.0f && target < mode_max * 0.18f) target = mode_max * 0.18f;  /* минимальная тяга */

  float erpm_abs = (float)(g_vesc_rpm < 0 ? -g_vesc_rpm : g_vesc_rpm);
  if (nf > 0.0f && erpm_abs < 1000.0f && target < erpm_abs + 300.0f) target = erpm_abs + 300.0f;  /* ток на трогании */
  if (target < 250.0f) target = 250.0f;

  float step = g_erpm_cur * 0.25f;      /* мелкий шаг на низах, крупный на верхах */
  if (step < 120.0f) step = 120.0f;
  if (step > 4500.0f) step = 4500.0f;
  if (g_erpm_cur < 250.0f) g_erpm_cur = 250.0f;
  if (target > g_erpm_cur + step) g_erpm_cur += step;
  else if (target < g_erpm_cur - step) g_erpm_cur -= step;
  else g_erpm_cur = target;
  float erpm_cap = g_erpm_cur;

  uint8_t pl[80];
  uint16_t n = 0;
  pl[n++] = 48;                      /* COMM_SET_MCCONF_TEMP */
  pl[n++] = 0; pl[n++] = 0; pl[n++] = 0; pl[n++] = 0;

  app_f(pl, &n, 1.0f);               /* cur_min_scale  — без блокировки */
  app_f(pl, &n, 1.0f);               /* cur_max_scale */
  app_f(pl, &n, -erpm_cap);          /* min_erpm */
  app_f(pl, &n,  erpm_cap);          /* max_erpm */
  app_f(pl, &n, g_mcconf[4]);        /* min_duty */
  app_f(pl, &n, g_mcconf[5]);        /* max_duty */
  app_f(pl, &n, g_mcconf[6]);        /* watt_min */
  app_f(pl, &n, g_mcconf[7]);        /* watt_max */
  app_f(pl, &n, g_mcconf[8]);        /* in_curr_min */
  app_f(pl, &n, g_mcconf[9]);        /* in_curr_max */

  vesc_frame(pl, n);
}
static void vesc_control(void) {
  uint32_t now = HAL_GetTick();

  if ((float)g_thr > (float)g_thr_min + 4.0f) { if (thr_arm < 10) thr_arm++; } else thr_arm = 0;

  if ((float)g_thr < g_thr_f) g_thr_f += ((float)g_thr - g_thr_f) * 0.60f;  /* отпуск — быстро */
  else g_thr_f += ((float)g_thr - g_thr_f) * 0.12f;                          /* нажатие — плавно */

  /* защита: нет данных от VESC или от дисплея — ток 0 */
  if ((uint32_t)(now - g_vesc_last) > 300u) return;
  if ((uint32_t)(now - g_disp_last) > 300u) { vesc_send_cmd(6, 0); return; }

  float nf = thr_norm();

  if (g_brk) {
    vesc_send_cmd(7, (int32_t)(g_imax * 0.3f * g_cscale));
    return;
  }

  /* ограничение скорости делает сам VESC по ERPM (см. vesc_limits) */
  if (nf < 0.03f) {
    g_amps_f = 0.0f;
    vesc_send_cmd(6, 0);
    return;
  }

  float amps = nf * g_imax;
  if (amps < 6.0f) amps = 6.0f;          /* нижний порог: ровное трогание */
  g_amps_f += (amps - g_amps_f) * 0.10f;
  if (g_amps_f < 0.0f) g_amps_f = 0.0f;

  vesc_send_cmd(6, (int32_t)(g_amps_f * g_cscale));
}
/* ---- приём кадров дисплея ------------------------------------------------- */

void SysTick_Handler(void) {
  HAL_IncTick();
}

void USART3_IRQHandler(void) {
  uint32_t sr = USART3->SR;

  if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
    (void)USART3->DR;
    rx_idx = 0;
    return;
  }

  if (sr & USART_SR_RXNE) {
    uint8_t b = (uint8_t)(USART3->DR & 0xFF);

    if (rx_idx == 0) {
      if (b == 0x01) { rx_asm[0] = b; rx_idx = 1; }
      return;
    }

    if (rx_idx == 1) {
      if (b < 0x0E || b > FRAME_BUF) { rx_idx = 0; return; }
      rx_asm[1] = b;
      rx_need = b;
      rx_idx = 2;
      return;
    }

    if (rx_idx < FRAME_BUF) rx_asm[rx_idx] = b;
    rx_idx++;

    if (rx_idx >= rx_need) {
      uint8_t tmp[FRAME_BUF];
      uint16_t n = rx_need;
      for (uint16_t i = 0; i < n; i++) tmp[i] = rx_asm[i];
      if (frame_ok(tmp, n)) {
        for (uint16_t i = 0; i < n; i++) rx_frame[i] = tmp[i];
        rx_frame_len = n;
        rx_ready = 1;
      } else {
        g_frames_bad++;
      }
      rx_idx = 0;
    }
  }
}

static uint16_t vesc_crc16(uint16_t crc, uint8_t b) {
  crc ^= (uint16_t)((uint16_t)b << 8);
  for (uint8_t i = 0; i < 8; i++) {
    crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
  }
  return crc;
}

static void vesc_payload(void) {
  if (v_buf[0] == 91) {
    if (v_len >= 41) {
      for (uint8_t i = 0; i < 10; i++) g_mcconf[i] = be_f((const uint8_t *)&v_buf[1 + i * 4]);
      g_mcconf_ok = 1;
    }
    return;
  }
  if (v_len < 27) return;
  if (v_buf[0] != 0x04) return;

  int32_t rpm = ((int32_t)v_buf[23] << 24) | ((int32_t)v_buf[24] << 16) |
                ((int32_t)v_buf[25] << 8) | (int32_t)v_buf[26];
  g_vesc_rpm = rpm;
  g_vesc_tfet = (int16_t)(((uint16_t)v_buf[1] << 8) | v_buf[2]);
  g_vesc_duty = (int16_t)(((uint16_t)v_buf[21] << 8) | v_buf[22]);
  g_vesc_vin  = (int16_t)(((uint16_t)v_buf[27] << 8) | v_buf[28]);
  g_vesc_last = HAL_GetTick();
  g_vesc_packets++;

  float pairs = 15.0f;        /* 30 полюсов мотора */
  float circ_m = 0.8482f;     /* колесо 270 мм */
  float v = (float)(rpm < 0 ? -rpm : rpm) / pairs * circ_m * 0.06f * g_vesc_k;
  if (v > 250.0f) v = 250.0f;

  if (g_c3_got) v = g_speed_kmh + (v - g_speed_kmh) * 0.25f;   /* сглаживание */

  g_speed_kmh = v;
  g_c3_got = 1;
  frames_since_c3 = 0;
}

void USART6_IRQHandler(void) {
  uint32_t sr = USART6->SR;

  if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
    (void)USART6->DR;
    v_state = 0;
    return;
  }

  if (sr & USART_SR_RXNE) {
    uint8_t b = (uint8_t)(USART6->DR & 0xFF);
    g_rx6_bytes++;
    g_rx6_last[g_rx6_idx & 15] = b;
    g_rx6_idx++;

    switch (v_state) {
      case 0:
        if (b == 0x02) v_state = 1;
        break;
      case 1:
        if (b == 0 || b > 120) { v_state = 0; break; }
        v_len = b; v_cnt = 0; v_crc_calc = 0; v_state = 2;
        break;
      case 2:
        v_crc_calc = vesc_crc16(v_crc_calc, b);
        v_buf[v_cnt++] = b;
        if (v_cnt >= v_len) { v_cnt = 0; v_state = 3; }
        break;
      case 3:
        v_crc_hi = b; v_state = 4;
        break;
      case 4:
        v_crc_rx = (uint16_t)(((uint16_t)v_crc_hi << 8) | b);
        if (v_crc_rx == v_crc_calc) vesc_payload();
        else g_vesc_bad++;
        v_state = 5;
        break;
      default:
        v_state = 0;
        break;
    }
  }
}
/* ---- разбор кадра дисплея ------------------------------------------------- */

static uint16_t crc16_modbus(const uint8_t *p, uint16_t n) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < n; i++) {
    crc ^= p[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 1u) crc = (uint16_t)((crc >> 1) ^ 0xA001);
      else crc >>= 1;
    }
  }
  return crc;
}

static uint8_t frame_ok(const uint8_t *f, uint16_t n) {
  if (n == LEN_TFM13) {
    uint8_t x = 0;
    for (uint16_t i = 0; i + 1 < n; i++) x ^= f[i];
    return x == f[n - 1];
  }
  if (n == LEN_G2PRO) {
    uint16_t c = crc16_modbus(f, 18);
    return f[18] == (uint8_t)(c & 0xFF) && f[19] == (uint8_t)(c >> 8);
  }
  if (n >= 4) {
    uint8_t x = 0;
    for (uint16_t i = 0; i + 1 < n; i++) x ^= f[i];
    return x == f[n - 1];
  }
  return 0;
}

/* TFM13 маскирует нагрузку: каждый байт кадра сдвинут на K,
   а K = байт[3] - 0x02 (байт [3] — постоянная команда 0x02).
   Ответ контроллера маскируется тем же K. */
static void parse_tx(const uint8_t *f, uint16_t n, tfm_tx_t *t) {
  memset(t, 0, sizeof(*t));
  if (n < 0x14) return;

  uint8_t d[FRAME_BUF];
  uint8_t k = (uint8_t)(f[3] - 0x02);
  g_key = k;
  for (uint16_t i = 3; i < n; i++) d[i] = (uint8_t)(f[i] - k);
  d[0] = f[0]; d[1] = f[1]; d[2] = f[2];

  t->valid        = 1;
  t->drive_mode   = d[0x04];
  t->func_mask    = d[0x05];
  t->poles        = (uint16_t)d[0x06] | ((uint16_t)d[0x07] << 8);
  t->wheel_cfg    = (uint16_t)d[0x08] | ((uint16_t)d[0x09] << 8);
  t->recup        = (uint8_t)((d[0x0A] >> 4) & 0x0F);
  t->accel        = (uint8_t)(d[0x0A] & 0x0F);
  t->profile      = (uint16_t)d[0x0C] | ((uint16_t)d[0x0D] << 8);
  t->batt_cfg     = (uint16_t)d[0x0E] | ((uint16_t)d[0x0F] << 8);
  t->throttle     = ((uint16_t)d[0x10] << 8) | d[0x11];
  t->indicator_lo = d[0x12];
  t->indicator_hi = (n > 0x13) ? d[0x13] : 0;
  t->brake        = (t->indicator_lo & 0x20) != 0;

  g_thr = t->throttle;
  g_mode = t->drive_mode;
  g_brk = t->brake;
  g_disp_last = HAL_GetTick();

  if (t->poles >= 2 && t->poles <= 100) g_last_poles = t->poles;
  if (t->wheel_cfg > 658) {
    uint16_t w = (uint16_t)((t->wheel_cfg - 658) / 2);
    if (w >= 60 && w <= 170) g_last_wheel = w;
  }
}

/* ---- модель скорости (когда C3/VESC молчит) ------------------------------- */

static float model_speed_kmh(const tfm_tx_t *t) {
  if (!t->valid || t->throttle < 14) return 0.0f;

  float vmax;
  uint16_t max_thr;

  if (t->profile == 0x0C19) {           /* ограниченный профиль */
    switch (t->drive_mode) {
      case 0x05: vmax = 15.0f; max_thr = 360;  break;
      case 0x0A: vmax = 20.0f; max_thr = 680;  break;
      case 0x0F: vmax = 25.0f; max_thr = 1000; break;
      default:   vmax = 25.0f; max_thr = 1000; break;
    }
  } else {                              /* открытый профиль 0x0C64 */
    switch (t->drive_mode) {
      case 0x05: vmax = 19.0f; max_thr = 360;  break;
      case 0x0A: vmax = 38.0f; max_thr = 680;  break;
      case 0x0F: vmax = 53.0f; max_thr = 1000; break;
      default:   vmax = 53.0f; max_thr = 1000; break;
    }
  }

  uint16_t thr = (t->throttle > max_thr) ? max_thr : t->throttle;
  return ((float)thr / (float)max_thr) * vmax;
}

static uint16_t speed_to_raw(float v, const tfm_tx_t *t) {
  if (v < 0.5f) return SPEED_RAW_IDLE;

  float poles = (t->poles >= 1 && t->poles <= 100) ? (float)t->poles : 30.0f;
  float wheel = 100.0f;
  if (t->wheel_cfg > 658) {
    float w = ((float)t->wheel_cfg - 658.0f) / 2.0f;
    if (w >= 80.0f && w <= 160.0f) wheel = w;
  }

  /* калибровка под конкретный дисплей: он считает по ~2800 вместо 3035 */
  float k = 2550.0f * (30.0f / poles) * (100.0f / wheel) * g_speed_k;
  float raw = k / (v + 0.5f);   /* дисплей обрезает дробь -> смещаем на пол-км/ч */

  if (raw >= (float)SPEED_RAW_IDLE) return SPEED_RAW_IDLE;
  if (raw < (float)SPEED_RAW_MIN) return SPEED_RAW_MIN;
  return (uint16_t)raw;
}

/* ---- USB CDC: лог и команды ---------------------------------------------- */

static uint8_t g_ovr_val[24];
static uint8_t g_ovr_set[24];

static uint16_t ui_str(char *b, uint16_t p, const char *s) {
  while (*s) b[p++] = *s++;
  return p;
}

static uint16_t ui_hex8(char *b, uint16_t p, uint8_t v) {
  const char *h = "0123456789ABCDEF";
  b[p++] = h[(v >> 4) & 0x0F];
  b[p++] = h[v & 0x0F];
  return p;
}

static uint16_t ui_u32(char *b, uint16_t p, uint32_t v) {
  char t[12];
  uint8_t i = 0;
  if (v == 0) { b[p++] = '0'; return p; }
  while (v) { t[i++] = (char)('0' + (v % 10)); v /= 10; }
  while (i) b[p++] = t[--i];
  return p;
}

static uint16_t ui_bytes(char *b, uint16_t p, const uint8_t *d, uint16_t n) {
  for (uint16_t i = 0; i < n; i++) {
    p = ui_hex8(b, p, d[i]);
    b[p++] = ' ';
  }
  return p;
}

static float ui_float(const char *s) {
  float whole = 0.0f, frac = 0.0f, div = 1.0f;
  uint8_t dot = 0, neg = 0;
  if (*s == '-') { neg = 1; s++; }
  for (; *s; s++) {
    if (*s >= '0' && *s <= '9') {
      if (!dot) whole = whole * 10.0f + (float)(*s - '0');
      else { div *= 10.0f; frac += (float)(*s - '0') / div; }
    } else if (*s == '.' || *s == ',') dot = 1;
    else break;
  }
  float v = whole + frac;
  return neg ? -v : v;
}

void USB_Command_Handler(char *line) {
  if (line[0] == 'v' && line[1] == '=') {
    if (line[2] == 'o' && line[3] == 'f' && line[4] == 'f') {
      g_c3_got = 0;
    } else {
      float v = ui_float(&line[2]);
      if (v < 0.0f) v = 0.0f;
      if (v > 200.0f) v = 200.0f;
      g_speed_kmh = v;
      g_c3_got = 1;
      frames_since_c3 = 0;
    }
  } else if (line[0] == 't' && line[1] == 'x' && line[2] == '=') {
    float vv = ui_float(&line[3]);
    if (vv >= 100.0f && vv <= 1000.0f) g_thr_max = (uint16_t)vv;
  } else if (line[0] == 't' && line[1] == 'n' && line[2] == '=') {
    float vv = ui_float(&line[3]);
    if (vv >= 0.0f && vv <= 500.0f) g_thr_min = (uint16_t)vv;
  } else if (line[0] == 'e' && line[1] == '=') {
    float vv = ui_float(&line[2]);
    if (vv >= 0.3f && vv <= 3.0f) g_thr_exp = vv;
  } else if (line[0] == 'i' && line[1] == '=') {
    float ii = ui_float(&line[2]);
    if (ii > 0.0f && ii < 300.0f) g_imax = ii;
  } else if (line[0] == 'c' && line[1] == '=') {
    float cc = ui_float(&line[2]);
    if (cc > 1.0f && cc < 1000000.0f) g_cscale = cc;
  } else if (line[0] == 's' && line[1] == '=') {
    float ss = ui_float(&line[2]);
    if (ss > 0.01f && ss < 5.0f) g_vesc_k = ss;
  } else if (line[0] == 'k' && line[1] == '=') {
    float kk = ui_float(&line[2]);
    if (kk > 0.1f && kk < 5.0f) g_speed_k = kk;
  } else if (line[0] == 'b') {
    uint8_t idx = 0, i = 1, hex = 0;
    uint16_t val = 0;
    while (line[i] >= '0' && line[i] <= '9') { idx = (uint8_t)(idx * 10 + (line[i] - '0')); i++; }
    if (line[i] == '=') {
      i++;
      if (line[i] == '0' && (line[i + 1] == 'x' || line[i + 1] == 'X')) { hex = 1; i += 2; }
      for (; line[i]; i++) {
        char c = line[i];
        uint8_t d;
        if (c >= '0' && c <= '9') d = (uint8_t)(c - '0');
        else if (hex && c >= 'a' && c <= 'f') d = (uint8_t)(c - 'a' + 10);
        else if (hex && c >= 'A' && c <= 'F') d = (uint8_t)(c - 'A' + 10);
        else break;
        val = (uint16_t)((hex ? (val << 4) : val * 10) + d);
      }
      if (idx < 24) { g_ovr_val[idx] = (uint8_t)val; g_ovr_set[idx] = 1; }
    }
  } else if (line[0] == 'r') {
    for (uint8_t i = 0; i < 24; i++) g_ovr_set[i] = 0;
  }
}

static void usb_log(const uint8_t *tx, uint16_t n, const uint8_t *rx, uint16_t m) {
  char b[512];
  uint16_t p = 0;
  uint32_t vi = (uint32_t)g_speed_kmh;

  p = ui_str(b, p, "p=");
  p = ui_u32(b, p, g_packets);
  p = ui_str(b, p, " k=");
  p = ui_hex8(b, p, g_key);
  p = ui_str(b, p, " raw=");
  p = ui_hex8(b, p, (uint8_t)(g_speed_raw >> 8));
  p = ui_hex8(b, p, (uint8_t)(g_speed_raw & 0xFF));
  p = ui_str(b, p, " thr=");
  p = ui_u32(b, p, g_thr);
  p = ui_str(b, p, " md=");
  p = ui_hex8(b, p, g_mode);
  p = ui_str(b, p, " ln=");
  p = ui_u32(b, p, v_len);
  p = ui_str(b, p, " vp=");
  p = ui_u32(b, p, g_vesc_packets);
  p = ui_str(b, p, " bad=");
  p = ui_u32(b, p, g_vesc_bad);
  p = ui_str(b, p, " v=");
  p = ui_u32(b, p, vi);
  p = ui_str(b, p, ".");
  p = ui_u32(b, p, (uint32_t)((g_speed_kmh - (float)vi) * 10.0f));
  p = ui_str(b, p, " r6=");
  p = ui_u32(b, p, g_rx6_bytes);
  p = ui_str(b, p, " vin=");
  p = ui_u32(b, p, (uint32_t)g_vesc_vin);
  p = ui_str(b, p, " duty=");
  p = ui_u32(b, p, (uint32_t)(g_vesc_duty < 0 ? -g_vesc_duty : g_vesc_duty));
  p = ui_str(b, p, " rpm=");
  p = ui_u32(b, p, (uint32_t)(g_vesc_rpm < 0 ? -g_vesc_rpm : g_vesc_rpm));
  p = ui_str(b, p, " l6 ");
  for (uint8_t i = 0; i < 16; i++) p = ui_hex8(b, p, g_rx6_last[(g_rx6_idx + i) & 15]);
  p = ui_str(b, p, " pl ");
  for (uint8_t i = 0; i < 40 && i < v_len; i++) p = ui_hex8(b, p, v_buf[i]);
  p = ui_str(b, p, "\r\n tx ");
  p = ui_bytes(b, p, tx, n);
  p = ui_str(b, p, "\r\n rx ");
  p = ui_bytes(b, p, rx, m);
  b[p++] = '\r'; b[p++] = '\n';

  CDC_Transmit_FS((uint8_t *)b, p);
}

/* ---- ответ контроллера ---------------------------------------------------- */
static uint16_t build_response(uint8_t *rp, const tfm_tx_t *t, const uint8_t *req, uint16_t req_len) {
  (void)req_len;
  uint16_t raw;

  if (g_c3_got && frames_since_c3 <= C3_STALE_FRAMES) {
    raw = speed_to_raw(g_speed_kmh, t);
  } else {
    raw = speed_to_raw(model_speed_kmh(t), t);
  }
  g_speed_raw = raw;

  uint8_t flag = 0x00;
  uint8_t sys  = 0xC0;
  uint8_t calc;

  if ((g_packets % HANDSHAKE_EVERY) == 2) {
    flag = 0x80;
    calc = CALC_HANDSHAKE;
  } else if (t->brake) {
    sys = 0xE0;
    calc = CALC_BRAKE;
  } else {
    calc = (uint8_t)(((raw >> 8) ^ (raw & 0xFF)) ^ CALC_KEY);
  }

  if (g_variant == 2) {
    /* JX-168 (Kugoo M2/M4): 14 байт, XOR-сумма, 0x80 в [4] */
    rp[0] = 0x02; rp[1] = 0x0E; rp[2] = 0x01; rp[3] = 0x00; rp[4] = 0x80;
    if ((g_packets % HANDSHAKE_EVERY) == 2) rp[3] = 0x80;   /* периодический хэндшейк */
    rp[5] = 0x00; rp[6] = 0x00; rp[7] = 0x05;
    rp[8] = (uint8_t)(raw >> 8); rp[9] = (uint8_t)(raw & 0xFF);
    rp[10] = 0x00; rp[11] = 0x00; rp[12] = 0xFF;
    uint8_t ck14 = 0;
    for (uint8_t i = 0; i < 13; i++) ck14 ^= rp[i];
    rp[13] = ck14;
    return 14;
  }

  if (g_variant == 1) {
    /* 21 байт: структура кадра дисплея, XOR в конце */
    rp[0] = 0x02; rp[1] = 0x15; rp[2] = 0x01;
    rp[3] = flag; rp[4] = sys;
    rp[5] = rp[6] = rp[7] = 0;
    rp[8] = (uint8_t)(raw >> 8); rp[9] = (uint8_t)(raw & 0xFF);
    rp[10] = rp[11] = 0;
    rp[12] = calc;
    rp[13] = 0x00;
    rp[14] = 0x02; rp[15] = 0x0E;
    rp[16] = rp[17] = rp[18] = rp[19] = 0;
    uint8_t ck21 = 0;
    for (uint8_t i = 0; i < 20; i++) ck21 ^= rp[i];
    rp[20] = ck21;
    return LEN_TFM13;
  }

  /* ответ строго по репозиторию: 16 байт, эхо заголовка в конце */
  rp[0] = 0x02; rp[1] = 0x0E; rp[2] = 0x01;
  rp[3] = flag; rp[4] = sys;
  rp[5] = rp[6] = rp[7] = 0;
  rp[8] = (uint8_t)(raw >> 8); rp[9] = (uint8_t)(raw & 0xFF);
  rp[10] = rp[11] = 0;
  rp[12] = calc;
  rp[13] = 0x00;
  rp[14] = 0x02; rp[15] = 0x0E;

  for (uint8_t i = 0; i < 16; i++) {
    if (g_ovr_set[i]) rp[i] = g_ovr_val[i];
  }
  return 16;
}

static void led_pulse(uint8_t n) {
  for (uint8_t i = 0; i < n; i++) {
    GPIOA->BSRR = GPIO_BSRR_BR1;
    delay_ms(80);
    GPIOA->BSRR = GPIO_BSRR_BS1;
    delay_ms(140);
  }
}

static void hist_push(const uint8_t *f, uint16_t n) {
  if (n > 24) n = 24;

  if (g_hist_n > 0) {
    uint8_t last = (g_hist_n < 8) ? (uint8_t)(g_hist_n - 1) : 7;
    uint8_t same = 1;
    for (uint16_t i = 0; i < n; i++) {
      if (g_hist[last][i] != f[i]) { same = 0; break; }
    }
    if (same) return;
  }

  if (g_hist_n < 8) {
    for (uint16_t i = 0; i < n; i++) g_hist[g_hist_n][i] = f[i];
    g_hist_n++;
  } else {
    for (uint8_t r = 0; r < 7; r++) {
      for (uint16_t i = 0; i < 24; i++) g_hist[r][i] = g_hist[r + 1][i];
    }
    for (uint16_t i = 0; i < n; i++) g_hist[7][i] = f[i];
  }
}

static void handle_frame(void) {
  uint8_t tx[FRAME_BUF];
  uint16_t n;

  NVIC_DisableIRQ(USART3_IRQn);
  n = rx_frame_len;
  for (uint16_t i = 0; i < n; i++) tx[i] = rx_frame[i];
  NVIC_EnableIRQ(USART3_IRQn);

  for (uint16_t i = 0; i < n; i++) g_last_tx[i] = tx[i];
  g_last_tx_len = n;

  tfm_tx_t p;
  parse_tx(tx, n, &p);
  hist_push(tx, n);

  g_packets++;
  g_drive_mode = p.drive_mode;
  g_brake = p.brake;
  g_handshake_pulse = ((g_packets % HANDSHAKE_EVERY) == 2) ? 1 : 0;

  uint8_t rp[24];
  uint16_t rn = build_response(rp, &p, tx, n);

  for (uint16_t i = 0; i < rn; i++) g_last_rx[i] = rp[i];
  g_last_rx_len = rn;

  uart_send(DISPLAY_USART, rp, rn);


  if (frames_since_c3 < 60000) frames_since_c3++;

}

/* ---- периферия ------------------------------------------------------------ */

static void baud_scan(void) {
  static const uint32_t rates[] = { 9600, 19200, 38400, 57600, 115200, 4800, 2400 };
  uint32_t nr = sizeof(rates) / sizeof(rates[0]);

  for (uint32_t i = 0; i < nr; i++) {
    USART3->BRR = (42000000U + rates[i] / 2) / rates[i];
    rx_idx = 0;
    rx_ready = 0;
    for (uint32_t t = 0; t < 300 && !rx_ready; t++) delay_ms(1);
    if (rx_ready) {
      g_found_baud = rates[i];
      return;
    }
  }

  USART3->BRR = (42000000U + 4800U) / 9600U;
  g_found_baud = 0;
}

static void UART3_Init(void) {
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_USART3_CLK_ENABLE();
  GPIOB->MODER = (GPIOB->MODER & ~((3u << 20) | (3u << 22))) | (2u << 20) | (2u << 22);
  GPIOB->AFR[1] = (GPIOB->AFR[1] & ~((0xFu << 8) | (0xFu << 12))) | (7u << 8) | (7u << 12);
  USART3->BRR = (42000000U + 4800U) / 9600U;
  USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void UART6_Init(void) {
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_USART6_CLK_ENABLE();
  GPIOC->MODER = (GPIOC->MODER & ~((3u << 12) | (3u << 14))) | (2u << 12) | (2u << 14);
  GPIOC->AFR[0] = (GPIOC->AFR[0] & ~((0xFu << 24) | (0xFu << 28))) | (8u << 24) | (8u << 28);
  USART6->BRR = 84000000U / 115200U;
  USART6->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void UART1_Init(void) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();
  GPIOA->MODER = (GPIOA->MODER & ~(3u << 18)) | (2u << 18);
  GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0xFu << 4)) | (7u << 4);
  USART1->BRR = 84000000U / 115200U;
  USART1->CR1 = USART_CR1_UE | USART_CR1_TE;
}

static void SystemClock_Config(void) {
  RCC->CR |= RCC_CR_HSEON;
  while (!(RCC->CR & RCC_CR_HSERDY)) {}
  RCC->PLLCFGR = (8u << 0) | (336u << 6) | (0u << 16) | (7u << 24) | RCC_PLLCFGR_PLLSRC_HSE;
  RCC->CR |= RCC_CR_PLLON;
  while (!(RCC->CR & RCC_CR_PLLRDY)) {}
  FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_LATENCY_5WS;
  RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2 | RCC_CFGR_SW_PLL;
  while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}
}

static void uart_send(USART_TypeDef *UARTx, const uint8_t *data, uint16_t len) {
  for (uint16_t i = 0; i < len; i++) {
    while (!(UARTx->SR & USART_SR_TXE)) {}
    UARTx->DR = data[i];
  }
  while (!(UARTx->SR & USART_SR_TC)) {}
}

static void delay_ms(volatile uint32_t ms) {
  while (ms--) { for (volatile uint32_t i = 0; i < 4000; i++); }
}
