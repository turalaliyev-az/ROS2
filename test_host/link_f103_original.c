/*
 * link_f103.c - the two-wheel robot link to an ESP32 over USART2 (PA2 = TX, PA3 = RX, 3.3 V, 115200 8N1).
 *
 * Frame (same as the F030 boards, esc_f030/link.c):
 *     0xA5 | ID[7:0] | ID[10:8] | (len << 4) | data[len] | CRC-8 (poly 0x07, init 0, over the bytes after 0xA5)
 * A bad CRC drops the frame; the receiver searches the next 0xA5. All numbers little endian.
 *
 * ESP -> board
 *   0x7C1 DRIVE  8 B: mode u8, flags u8, left i16, right i16, seq u8, ttl u8
 *          mode 0 = off (wheels free), 1 = voltage (+-1000 = full battery), 2 = speed (mm/s, hold when 0)
 *          flags bit0 = odometry of both wheels back to 0
 *          ttl = how long the command holds, in 10 ms (0 = 25 -> 250 ms). No new DRIVE in time -> off.
 *          + = the robot moves forward (the wheel directions are set by SETUP)
 *   0x7C2 SETUP  8 B: wheel circumference u32 (0.1 mm), flags u8, 0, 0, 0
 *          flags bit0 = left wheel reversed, bit1 = right wheel reversed, bit7 = keep it in flash
 *          (circumference 0 = do not change it). Answer 0x7CB.
 *   0x7D4 DBG    8 B: offset, size (1 2 4 = write, 0 = read), seq, motor (0 left, 1 right), value u32
 *          the ST-Link monitor's dbg block of one motor. Answer 0x7D5.
 * board -> ESP, without being asked
 *   0x7C8 ODOM   8 B, 50 Hz: left i32, right i32, distance in 0.1 mm since power-up / last reset
 *   0x7C9 STATE  8 B, 50 Hz: left i16, right i16 speed in mm/s, battery u16 (0.01 V), flags u8, seq u8
 *          flags: bit0/1 left/right output on, bit2 command timed out, bit3 too hot, bit4/5 left/right error
 *          seq = the last DRIVE sequence number received
 *   0x7CA INFO   8 B, 5 Hz: temperature i16 (0.1 C), error left u8, error right u8, bad frames u16, uptime u16 (s)
 *   0x7CB SETUP answer 8 B: circumference u32, flags u8 (as in use), steps per turn u8, saved u8, 0
 *   0x7D5 DBG answer   8 B: offset, size, seq, 1 = done / 0 = refused, value u32
 *
 * Resolution: a hoverboard wheel has 90 hall steps per turn (5.8 mm on a 6.5" wheel). Each step edge is
 * exact; between edges the position is estimated from the time since the last edge while the wheel keeps
 * its speed. Errors never add up: every edge puts the count right again.
 */
#include <stdint.h>
#include "regs.h"
#include "esc_config.h"
#include "board.h"
#define dbg dbg0
#include "esc.h"
#undef dbg
extern volatile dbg_t dbg1;
void motors_off(void);

#define USART2_SR   REG(0x40004400u)
#define USART2_DR   REG(0x40004404u)
#define USART2_BRR  REG(0x40004408u)
#define USART2_CR1  REG(0x4000440Cu)
#define NVIC_ISER1  REG(0xE000E104u)
#define IRQ_USART2  38u
#define APB1_HZ     (SYSCLK_HZ / 2u)
#define BAUD        115200u

#define ROBOT_CFG_ADDR 0x0803E800u           /* page below the two motor setting pages */
#define ROBOT_MAGIC    0x0D0B07A1u
#define CIRC_DEFAULT   5184u                 /* 6.5" (165 mm) wheel: 518.4 mm */

typedef struct { uint32_t magic, circ; uint8_t inv, pad[3]; uint32_t check; } robot_cfg_t;
static robot_cfg_t rc = { ROBOT_MAGIC, CIRC_DEFAULT, 2u, {0, 0, 0}, 0 };   /* right wheel mirrored */

#define RXQ 256u
#define TXQ 512u
static volatile uint8_t rxq[RXQ], txq[TXQ];
static volatile uint16_t rx_w, rx_r, tx_w, tx_r;
static volatile uint32_t n_uart_err, n_rx_ovf, n_tx_ovf;
static uint32_t n_bad, n_frames;
static uint32_t ms;

static uint8_t  drv_mode, drv_seq, drv_timeout = 1;
static uint16_t drv_left_ms;
static int16_t  drv_l, drv_r;
static int32_t  odo_zero[2];
static int32_t  spd_f[2], last_odo[2];

void USART2_IRQHandler(void) {
  uint32_t sr = USART2_SR;
  if (sr & 0x0Fu) { (void)USART2_DR; n_uart_err++; return; }        /* ORE FE NE PE: cleared by SR+DR read */
  if (sr & (1u << 5)) {
    uint8_t b = (uint8_t)USART2_DR;
    uint16_t nw = (uint16_t)((rx_w + 1u) % RXQ);
    if (nw != rx_r) { rxq[rx_w] = b; rx_w = nw; } else n_rx_ovf++;
  }
  if ((USART2_CR1 & (1u << 7)) && (sr & (1u << 7))) {
    if (tx_r != tx_w) { USART2_DR = txq[tx_r]; tx_r = (uint16_t)((tx_r + 1u) % TXQ); }
    else USART2_CR1 &= ~(1u << 7);
  }
}

static uint8_t crc8(const uint8_t *p, unsigned n) {
  uint8_t c = 0;
  while (n--) { c ^= *p++; for (int i = 0; i < 8; i++) c = (uint8_t)((c & 0x80u) ? (c << 1) ^ 0x07u : c << 1); }
  return c;
}

static void send(uint16_t id, const uint8_t *d, unsigned len) {
  uint8_t b[12]; unsigned n = 0;
  b[n++] = 0xA5u; b[n++] = (uint8_t)id; b[n++] = (uint8_t)(((id >> 8) & 7u) | (len << 4));
  for (unsigned i = 0; i < len; i++) b[n++] = d[i];
  b[n] = crc8(&b[1], n - 1u); n++;
  uint16_t free_ = (uint16_t)((tx_r + TXQ - tx_w - 1u) % TXQ);
  if (free_ < n) { n_tx_ovf++; return; }
  uint16_t w = tx_w;
  for (unsigned i = 0; i < n; i++) { txq[w] = b[i]; w = (uint16_t)((w + 1u) % TXQ); }
  tx_w = w;                                         /* only the main loop writes tx_w */
  USART2_CR1 |= (1u << 7);                          /* TXEIE */
}

static void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, v); put16(p + 2, v >> 16); }
static int16_t get16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

static volatile dbg_t *motor(int i) { return i ? &dbg1 : &dbg0; }
static int wheel_sign(int i) { return (rc.inv >> i) & 1u ? -1 : 1; }
static int32_t steps_per_turn(void) { int32_t s = dbg0.pos_range; return (s >= 6 && s <= 600) ? s : 90; }

/* odometry in 0.1 mm, robot direction */
static int32_t odo_01mm(int i) {
  int32_t q8 = (i ? odo_q81 : odo_q80) - odo_zero[i];
  int64_t v = (int64_t)q8 * (int64_t)rc.circ / (256 * (int64_t)steps_per_turn());
  return (int32_t)v * wheel_sign(i);
}

/* ---------------- settings in flash ---------------- */
static uint32_t cfg_check(const robot_cfg_t *c) { return c->magic ^ c->circ * 2654435761u ^ c->inv ^ 0x5A5A5A5Au; }

static void cfg_load(void) {
  const robot_cfg_t *f = (const robot_cfg_t *)ROBOT_CFG_ADDR;
  if (f->magic == ROBOT_MAGIC && f->check == cfg_check(f) && f->circ >= 500u && f->circ <= 50000u) rc = *f;
}

static int cfg_store(void) {
  if (dbg0.enabled || dbg1.enabled) return 0;
  robot_cfg_t c = rc; c.check = cfg_check(&c);
  motors_off();
  __asm volatile ("cpsid i");
  FLASH_KEYR = 0x45670123u; FLASH_KEYR = 0xCDEF89ABu;
  while (FLASH_SR & 1u) {}
  FLASH_CR = 2u; FLASH_AR = ROBOT_CFG_ADDR; FLASH_CR = 2u | 0x40u;
  while (FLASH_SR & 1u) {}
  FLASH_SR = 0x34u; FLASH_CR = 1u;
  const uint16_t *src = (const uint16_t *)&c; volatile uint16_t *dst = (volatile uint16_t *)ROBOT_CFG_ADDR;
  for (unsigned i = 0; i < sizeof c / 2u; i++) { dst[i] = src[i]; while (FLASH_SR & 1u) {} }
  FLASH_CR = 0x80u;
  __asm volatile ("cpsie i");
  const robot_cfg_t *f = (const robot_cfg_t *)ROBOT_CFG_ADDR;
  return f->magic == c.magic && f->circ == c.circ && f->inv == c.inv && f->check == c.check;
}

/* ---------------- commands ---------------- */
static void drive_apply(void) {
  for (int i = 0; i < 2; i++) {
    volatile dbg_t *d = motor(i);
    int32_t v = (i ? drv_r : drv_l) * wheel_sign(i);
    if (drv_mode == 0 || drv_timeout) { if (d->test_en == 0xA5u) d->test_ms = 0; continue; }
    uint8_t m = (drv_mode == 1) ? 0u : 1u;                     /* firmware: 0 voltage, 1 speed (rpm) */
    if (d->ctrl_mode != m) d->ctrl_mode = m;
    if (drv_mode == 1) { if (v > 1000) v = 1000; if (v < -1000) v = -1000; }
    else {                                                     /* mm/s -> rpm, rounded */
      int32_t r = (v * 600 + (v >= 0 ? (int32_t)rc.circ / 2 : -(int32_t)rc.circ / 2)) / (int32_t)rc.circ;
      int32_t lim = d->n_max; if (r > lim) r = lim; if (r < -lim) r = -lim;
      v = r;
    }
    d->test_cmd = (int16_t)v;
    d->test_ms = drv_left_ms;
    d->test_en = 0xA5u;
  }
}

static void on_drive(const uint8_t *p) {
  uint8_t mode = p[0];
  if (mode > 2u) return;
  if (p[1] & 1u) { odo_zero[0] = odo_q80; odo_zero[1] = odo_q81; last_odo[0] = last_odo[1] = 0; }
  drv_mode = mode; drv_l = get16(&p[2]); drv_r = get16(&p[4]); drv_seq = p[6];
  drv_left_ms = (uint16_t)((p[7] ? p[7] : 25u) * 10u);
  drv_timeout = 0;
  drive_apply();
}

static void on_setup(const uint8_t *p) {
  uint32_t c = get32(p);
  uint8_t saved = 0;
  if (c >= 500u && c <= 50000u) {                               /* keep the distance where it is */
    int32_t now[2] = { odo_01mm(0), odo_01mm(1) };
    rc.circ = c;
    for (int i = 0; i < 2; i++) {                               /* new zero so that the distance stays */
      int64_t q = (int64_t)now[i] * wheel_sign(i) * 256 * steps_per_turn() / (int64_t)rc.circ;
      odo_zero[i] = (i ? odo_q81 : odo_q80) - (int32_t)q;
    }
  }
  rc.inv = p[4] & 3u;
  if (p[4] & 0x80u) saved = cfg_store() ? 1u : 2u;
  uint8_t a[8]; put32(a, rc.circ); a[4] = rc.inv; a[5] = (uint8_t)steps_per_turn(); a[6] = saved; a[7] = 0;
  send(0x7CBu, a, 8);
}

static void on_dbg(const uint8_t *p) {
  uint8_t ofs = p[0], size = p[1], ok = 0;
  uint32_t v = get32(&p[4]);
  volatile uint8_t *b = (volatile uint8_t *)motor(p[3] & 1u) + ofs;
  if (ofs + (size ? size : 4u) <= sizeof(dbg_t) && (ofs & ((size ? size : 4u) - 1u)) == 0u) {
    if (size == 0u)      { v = *(volatile uint32_t *)b; ok = 1; }
    else if (ofs >= 4u && (size == 1u || size == 2u || size == 4u)) {
      if (size == 1u)      { *b = (uint8_t)v; v = *b; }
      else if (size == 2u) { *(volatile uint16_t *)b = (uint16_t)v; v = *(volatile uint16_t *)b; }
      else                 { *(volatile uint32_t *)b = v; v = *(volatile uint32_t *)b; }
      ok = 1;
    }
  }
  uint8_t a[8] = { ofs, size, p[2], ok }; put32(&a[4], v);
  send(0x7D5u, a, 8);
}

/* ---------------- receiver ---------------- */
static uint8_t fb[12]; static uint8_t fn;

static void rx_byte(uint8_t c) {
  if (fn == 0) { if (c == 0xA5u) fb[fn++] = c; return; }
  fb[fn++] = c;
  if (fn < 3) return;
  uint8_t len = fb[2] >> 4;
  if (len > 8u) { fn = 0; return; }
  if (fn < (uint8_t)(len + 4u)) return;
  fn = 0;
  if (crc8(&fb[1], len + 2u) != fb[len + 3u]) { n_bad++; return; }
  n_frames++;
  uint16_t id = (uint16_t)(fb[1] | ((fb[2] & 7u) << 8));
  const uint8_t *d = &fb[3];
  if (id == 0x7C1u && len == 8u) on_drive(d);
  else if (id == 0x7C2u && len == 8u) on_setup(d);
  else if (id == 0x7D4u && len == 8u) on_dbg(d);
}

/* ---------------- interface ---------------- */
void link_init(void) {
  cfg_load();
  RCC_APB2ENR |= (1u << 2);                                     /* GPIOA */
  RCC_APB1ENR |= (1u << 17);                                    /* USART2 */
  GPIOA->BSRR = (1u << 3);                                      /* PA3 pull-up (ESP not connected: no noise) */
  GPIOA->CRL = (GPIOA->CRL & ~(0xFFu << 8)) | ((uint32_t)GP_AF << 8) | ((uint32_t)GP_IN_PULL << 12);
  USART2_BRR = (APB1_HZ + BAUD / 2u) / BAUD;
  USART2_CR1 = (1u << 13) | (1u << 5) | (1u << 3) | (1u << 2); /* UE RXNEIE TE RE */
  NVIC_IPR8(IRQ_USART2) = (uint8_t)(3u << 4);                  /* below the motor DMA interrupt */
  NVIC_ISER1 = 1u << (IRQ_USART2 - 32u);
}

void link_poll(void) {
  while (rx_r != rx_w) { uint8_t c = rxq[rx_r]; rx_r = (uint16_t)((rx_r + 1u) % RXQ); rx_byte(c); }
}

void link_1ms(void) {
  ms++;
  if (!drv_timeout) {
    if (drv_left_ms) drv_left_ms--;
    if (!drv_left_ms) { drv_timeout = 1; drive_apply(); }
  }
  if (ms % 20u) return;
  uint8_t a[8];
  int32_t o[2] = { odo_01mm(0), odo_01mm(1) };
  put32(&a[0], (uint32_t)o[0]); put32(&a[4], (uint32_t)o[1]);
  send(0x7C8u, a, 8);
  for (int i = 0; i < 2; i++) {                                 /* mm/s from 20 ms steps, smoothed */
    int32_t v = (o[i] - last_odo[i]) * 5;                       /* 0.1 mm / 20 ms -> mm/s */
    last_odo[i] = o[i];
    spd_f[i] += ((v << 4) - spd_f[i]) >> 2;
  }
  uint8_t fl = (uint8_t)((dbg0.enabled ? 1u : 0u) | (dbg1.enabled ? 2u : 0u) | (drv_timeout ? 4u : 0u) |
                         ((dbg0.overtemp || dbg1.overtemp) ? 8u : 0u) | (dbg0.err ? 16u : 0u) | (dbg1.err ? 32u : 0u));
  uint32_t bat = (uint32_t)dbg0.batt * 100u / BATT_ADC_PER_V;
  put16(&a[0], (uint32_t)(spd_f[0] >> 4)); put16(&a[2], (uint32_t)(spd_f[1] >> 4));
  put16(&a[4], bat); a[6] = fl; a[7] = drv_seq;
  send(0x7C9u, a, 8);
  if (ms % 200u) return;
  put16(&a[0], (uint32_t)dbg0.temp_c10); a[2] = dbg0.err; a[3] = dbg1.err;
  put16(&a[4], n_bad + n_uart_err); put16(&a[6], ms / 1000u);
  send(0x7CAu, a, 8);
}
