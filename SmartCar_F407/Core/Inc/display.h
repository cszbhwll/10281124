/**
 * display.h —— 任务码显示屏
 *
 * 规则：屏幕在车体上部醒目处、发光、不被遮挡；字高 ≥12mm；显示全部任务码和完成情况。
 * 显示内容（4 行，等宽大字）：
 *   第1行  156+123+
 *   第2行  516+231
 *   第3行  G12 P12        （抓取正确次数、放置正确次数）
 *   第4行  状态（READY / RUN / DONE 等）
 *
 * 探索者直插 NT35510 使用板载 FSMC，具体硬件见 panel_bus.h。
 * 串口日志独立保留。
 */
#ifndef DISPLAY_H
#define DISPLAY_H

void display_voltage(unsigned mv);
void display_begin(int reset_code);
void display_note(const char *fmt, ...);
void display_finish(const char *result, int error);
void display_arm_done(int result, const char *step);

typedef struct {
    void (*init)(void);
    void (*clear)(void);
    void (*text)(int line, const char *s);   /* 在第 line 行（0~3）显示一串 ASCII 字符 */
} display_backend_t;

#include <stdbool.h>
const char *display_take_action(bool blocked);
void display_action_end(void);
void display_cancel_action(void);
void display_init(void);
void display_test(void);
void display_set_backend(const display_backend_t *b);
void display_set_task(const char *code);     /* "156+123+516+231" */
void display_set_counts(int grabs, int places);
void display_set_status(const char *s);
void display_poll(void);                     /* 由 sys_poll 调用，有变化才刷新 */

#endif
