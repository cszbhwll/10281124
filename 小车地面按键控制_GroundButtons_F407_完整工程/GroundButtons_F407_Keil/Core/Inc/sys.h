#ifndef DEBUG_SYS_H
#define DEBUG_SYS_H
#include <stdint.h>
void sys_wait_ms(uint32_t ms);
uint32_t sys_now(void);
void sys_poll(void);
void sys_set_abort(int abort);
int sys_aborted(void);
void log_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#define LOG(...) log_printf(__VA_ARGS__)
#endif
