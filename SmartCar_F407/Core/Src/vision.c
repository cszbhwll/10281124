/**
 * vision.c —— 视觉串口协议解析
 */
#include "vision.h"
#include "port.h"
#include "sys.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>

static char     s_line[96];
static int      s_len;
static bool     s_discard_line;
static char     s_qr[24];
static uint32_t s_qr_t;
static bool     s_qr_valid;
static vision_tt_t   s_tt;   static vision_tt_status_t s_tt_state;
static vision_ring_t s_ring; static bool s_ring_valid;
static int      s_obs;  static uint32_t s_obs_t;
static uint32_t s_last_rx;
static bool s_idle_hb;

void vision_init(void) { vision_clear(); s_len = 0; s_discard_line = false; s_last_rx = 0; }

void vision_clear(void) { s_qr_valid = s_ring_valid = false; s_tt_state = VTT_MISSING; s_obs = 0; }

uint32_t vision_last_rx_ms(void) { return s_last_rx; }

void vision_set_mode(vision_mode_t m)
{
    /* 不用切换前留在串口缓冲区里的结果。 */
    port_uart_flush_rx(PORT_UART_VISION);
    vision_clear();
    s_len = 0;
    s_discard_line = false;
    char b[16];
    int n = snprintf(b, sizeof b, "$MODE,%d\n", (int)m);
    port_uart_write(PORT_UART_VISION, (const uint8_t *)b, (uint16_t)n);
}

bool vision_ping(void)
{
    static const uint8_t msg[] = "$PING\n";
    vision_set_mode(VMODE_IDLE);
    s_idle_hb = false;
    port_uart_write(PORT_UART_VISION, msg, sizeof msg-1);
    uint32_t t = sys_now();
    for (unsigned attempt=0; attempt<2; ++attempt) {
        while (!s_idle_hb && !sys_aborted() && sys_now()-t < 1200) sys_poll();
        if (s_idle_hb || sys_aborted() || attempt) break;
        vision_set_mode(VMODE_IDLE);
        port_uart_write(PORT_UART_VISION, msg, sizeof msg-1);
        t = sys_now();
    }
    LOG("camera: %s", s_idle_hb ? "OpenMV heartbeat OK" : "no idle heartbeat");
    return s_idle_hb && !sys_aborted();
}

void vision_target(unsigned color)
{
    if (color > 6) return;
    char b[] = "$TARGET,0\n";
    b[8] = (char)('0' + color);
    port_uart_write(PORT_UART_VISION, (const uint8_t *)b, sizeof b - 1);
}

static int hexv(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* 把 "a,b,c" 拆成字段 */
static int split(char *s, char *f[], int maxf)
{
    int n = 0;
    f[n++] = s;
    for (; *s && n < maxf; s++) if (*s == ',') { *s = 0; f[n++] = s + 1; }
    return n;
}

static bool is_tt_line(const char *line)
{
    return strncmp(line, "$TT", 3) == 0 && (line[3] == ',' || line[3] == '*' || line[3] == 0);
}

static bool parse_offset(const char *s, float *v)
{
    char *end;
    *v = strtof(s, &end);
    return end != s && *end == 0 && isfinite(*v);
}

static void handle_line(char *line)
{
    if (line[0] != '$') return;
    /* 转盘坏包不能让上一包成功数据继续被拿来抓取。 */
    if (is_tt_line(line)) s_tt_state = VTT_BAD_FRAME;
    if (!strncmp(line, "$RING", 5)) s_ring_valid = false;
    if (!strncmp(line, "$QR", 3)) s_qr_valid = false;
    char *star = strchr(line, '*');
    if (star) {                                   /* 有校验就校验 */
        uint8_t x = 0;
        for (char *p = line + 1; p < star; p++) x ^= (uint8_t)*p;
        int h1 = hexv(star[1]), h2 = star[1] ? hexv(star[2]) : -1;
        if (h1 < 0 || h2 < 0 || star[3] != 0 || x != (uint8_t)(h1 * 16 + h2)) return;
        *star = 0;
    }
    char *f[8];
    int n = split(line + 1, f, 8);
    uint32_t now = sys_now();
    s_last_rx = now;

    if (!strcmp(f[0],"HB") && n == 3 && !strcmp(f[1],"0") && *f[2] &&
        strspn(f[2],"0123456789") == strlen(f[2])) {
        s_idle_hb = true;
    } else if (strcmp(f[0], "QR") == 0 && n == 2 && *f[1] && strlen(f[1]) < sizeof s_qr) {
        strncpy(s_qr, f[1], sizeof s_qr - 1);
        s_qr[sizeof s_qr - 1] = 0;
        s_qr_t = now; s_qr_valid = true;
    } else if (strcmp(f[0], "TT") == 0) {
        if (n != 5 || f[1][0] < '0' || f[1][0] > '6' || f[1][1] != 0 ||
            (f[2][0] != '0' && f[2][0] != '1') || f[2][1] != 0) return;
        vision_tt_t t = { .color = f[1][0] - '0', .stable = f[2][0] == '1', .stamp = now };
        if (!parse_offset(f[3], &t.dx) || !parse_offset(f[4], &t.dy)) return;
        s_tt = t;
        s_tt_state = VTT_FRESH;
    } else if (strcmp(f[0], "RING") == 0) {
        if (n < 4 || n > 6 || (f[1][0] != '0' && f[1][0] != '1') || f[1][1]) return;
        vision_ring_t r = { .found = f[1][0] == '1', .has_dth = n >= 5, .stamp = now };
        if (!parse_offset(f[2], &r.dx) || !parse_offset(f[3], &r.dy) ||
            (n >= 5 && !parse_offset(f[4], &r.dth_deg))) return;
        if (n == 6) {
            if (f[5][0] < '0' || f[5][0] > '6' || f[5][1]) return;
            r.number = f[5][0] - '0';
        }
        s_ring = r;
        s_ring_valid = true;
    } else if (strcmp(f[0], "OBS") == 0 && n >= 2) {
        s_obs = atoi(f[1]); s_obs_t = now;
    }
}

void vision_poll(void)
{
    uint8_t c;
    while (port_uart_read_byte(PORT_UART_VISION, &c)) {
        if (c == '\r') continue;
        if (c == '\n') {
            s_line[s_len] = 0;
            if (!s_discard_line && s_len > 0) handle_line(s_line);
            else if (s_discard_line && is_tt_line(s_line)) s_tt_state = VTT_BAD_FRAME;
            else if (s_discard_line && !strncmp(s_line, "$RING", 5)) s_ring_valid = false;
            else if (s_discard_line && !strncmp(s_line, "$QR", 3)) s_qr_valid = false;
            s_len = 0;
            s_discard_line = false;
        } else if (s_discard_line) {
            continue;
        } else if (c && s_len < (int)sizeof s_line - 1) {
            s_line[s_len++] = (char)c;
        } else {
            s_discard_line = true;              /* 丢掉整行，不能把后半截当成新包 */
        }
    }
}

static bool fresh(bool valid, uint32_t stamp, uint32_t max_age)
{
    return valid && (uint32_t)(sys_now() - stamp) <= max_age;
}

bool vision_get_qr(char *out, int maxlen, uint32_t max_age)
{
    if (!fresh(s_qr_valid, s_qr_t, max_age)) return false;
    strncpy(out, s_qr, (size_t)maxlen - 1);
    out[maxlen - 1] = 0;
    return true;
}

bool vision_get_tt(vision_tt_t *out, uint32_t max_age)
{
    return vision_tt_status(out, max_age) == VTT_FRESH;
}

vision_tt_status_t vision_tt_status(vision_tt_t *out, uint32_t max_age)
{
    if (s_tt_state != VTT_FRESH) return s_tt_state;
    if (!fresh(true, s_tt.stamp, max_age)) return VTT_STALE;
    *out = s_tt;
    return VTT_FRESH;
}

bool vision_get_ring(vision_ring_t *out, uint32_t max_age)
{
    if (!fresh(s_ring_valid, s_ring.stamp, max_age)) return false;
    *out = s_ring;
    return true;
}

int vision_obstacle_mm(uint32_t max_age)
{
    if ((uint32_t)(sys_now() - s_obs_t) > max_age) return 0;
    return s_obs;
}
