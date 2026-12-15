#include "sys.h"
#include "port.h"
#include "ground_drive.h"
#include <stdarg.h>
#include <stdio.h>

static volatile int s_abort;

uint32_t sys_now(void) { return port_millis(); }

void sys_set_abort(int abort) { s_abort = abort != 0; }
int sys_aborted(void) { return s_abort != 0; }

/* Arm-cycle waits also monitor KEY2 so the motor and arm stop together. */
void sys_poll(void)
{
    if (port_key_down(PORT_KEY_AUX) && !s_abort) {
        s_abort = 1;
        ground_drive_emergency_abort("KEY2 emergency stop during arm cycle");
    }
    port_idle();
}

void sys_wait_ms(uint32_t ms)
{
    uint32_t start = port_millis();
    while ((uint32_t)(port_millis() - start) < ms && !sys_aborted()) sys_poll();
}

void log_printf(const char *fmt, ...)
{
    char buf[240];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf) - 2, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof(buf) - 3) n = (int)sizeof(buf) - 3;
    buf[n++] = '\r'; buf[n++] = '\n';
    port_uart_write(PORT_UART_LOG, (const uint8_t *)buf, (uint16_t)n);
}
