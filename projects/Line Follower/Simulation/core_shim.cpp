// core_shim.cpp -- C ABI around arduino/bot/bot_core.h so tester.py (via bot_c.py)
// can run the exact code that goes on the Arduino Nano.
//   g++ -O2 -shared -fPIC -o libbotcore.so core_shim.cpp
#define BOT_DEBUG 1
#include "../arduino/bot/bot_core.h"

extern "C" {
void *bot_new() { return new BotCore(); }
void bot_free(void *b) { delete (BotCore *)b; }
void bot_set_log(void *b, void (*cb)(const char *)) { ((BotCore *)b)->logFn = cb; }
void bot_new_run(void *b) { ((BotCore *)b)->newRun(); }
int bot_led(void *b) { return ((BotCore *)b)->led ? 1 : 0; }
int bot_state(void *b) { return ((BotCore *)b)->state; }
int bot_nodes(void *b) { return ((BotCore *)b)->nNodes; }
int bot_edges(void *b) { return ((BotCore *)b)->nEdges; }
float bot_time(void *b) { return ((BotCore *)b)->t; }
void bot_update(void *b, const uint8_t *on, float dt, float *out) {
    bool s[7];
    for (int i = 0; i < 7; i++) s[i] = on[i] != 0;
    ((BotCore *)b)->update(s, dt, out[0], out[1]);
}
int bot_sizeof() { return (int)sizeof(BotCore); }
void bot_set_pivot_rates(void *b, const float *r) { ((BotCore *)b)->setPivotRates(r); }
void bot_get_pivot_rates(void *b, float *r) { const float *p = ((BotCore *)b)->pivotRates(); for (int i = 0; i < 4; i++) r[i] = p[i]; }
void bot_pivot_cal_start(void *b) { ((BotCore *)b)->pivotCalStart(); }
int bot_pivot_cal_step(void *b, int centre_on, float dt, float *out) {
    return ((BotCore *)b)->pivotCalStep(centre_on != 0, dt, out[0], out[1]) ? 1 : 0;
}
}
