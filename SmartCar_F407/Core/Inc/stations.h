#ifndef SMARTCAR_STATIONS_H
#define SMARTCAR_STATIONS_H
/* Each station is {low, above}. Record ID 1,2,3,5 at the aligned chassis
 * position. Leave unmeasured entries empty. "teach" reports these values.
 * Example syntax only: { {{yaw,shoulder,elbow,pitch}}, {{...}} }.
 * Never use the desktop or simulation fixtures as real field coordinates. */
#define SMARTCAR_STATIONS { \
    [SITE_TT]    = { .low = {{0}}, .above = {{0}} }, \
    [SITE_ROUGH] = { .low = {{0}}, .above = {{0}} }, \
    [SITE_STASH] = { .low = {{0}}, .above = {{0}} }, \
    [SITE_STACK] = { .low = {{1728, 3406, 1035, 525}}, .above = {{0}} }  \
}
#ifndef SMARTCAR_RING_OBSERVE_RAW
#define SMARTCAR_RING_OBSERVE_RAW {{ 1756, 3046, 1850, 288 }}
#endif
#endif
