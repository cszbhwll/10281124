/* port_sim.c —— 硬件抽象层的"模拟器版本"：把对硬件的操作转给 world.c */
#include "port.h"
#include "sim.h"
#include <string.h>

static struct { uint32_t first, end; } s_key[PORT_KEY_COUNT][3];
static unsigned s_key_count[PORT_KEY_COUNT];

void sim_keys_reset(void) { memset(s_key_count, 0, sizeof s_key_count); }

void sim_key_down_between(int key, uint32_t first_ms, uint32_t last_ms)
{
    if (key < 0 || key >= PORT_KEY_COUNT || s_key_count[key] >= 3) return;
    unsigned i = s_key_count[key]++;
    s_key[key][i].first = first_ms;
    s_key[key][i].end = last_ms;
}

void port_init(void) {}
uint32_t port_millis(void) { return sim_time_ms(); }
void port_idle(void) { sim_step_1ms(); }

int port_i2c_write(uint8_t a, uint8_t r, const uint8_t *d, uint16_t n) { sim_i2c_write(a, r, d, n); return a == 0x34 ? 0 : -1; }
int port_i2c_read(uint8_t a, uint8_t r, uint8_t *d, uint16_t n) { return sim_i2c_read(a, r, d, n); }
int port_i2c_probe(uint8_t a) { return a == 0x34 ? 0 : -1; }

void port_uart_write(port_uart_t ch, const uint8_t *d, uint16_t n) { sim_uart_tx((int)ch, d, n); }
bool port_uart_rx_fault(void) { return false; }
int port_uart_read_byte(port_uart_t ch, uint8_t *o) { return sim_uart_rx((int)ch, o); }
void port_uart_flush_rx(port_uart_t ch) { uint8_t c; while (sim_uart_rx((int)ch, &c)) {} }

bool port_key_down(port_key_t k)
{
    uint32_t now = sim_time_ms();
    for (unsigned i = 0; i < s_key_count[k]; i++)
        if (now >= s_key[k][i].first && now < s_key[k][i].end) return true;
    return false;
}
void port_led(int i, bool on) { (void)i; (void)on; }
void port_beep(bool on) { (void)on; }
