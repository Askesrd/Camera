#ifndef Z_PULSE_HW_H
#define Z_PULSE_HW_H

#include <stdbool.h>
#include <stdint.h>

#define Z_TIMER_TICK_HZ 1000000U
#define Z_TIMER_PERIOD 1000U
#define Z_TIMER_EDGE 500U

typedef enum { Z_LOW, Z_HIGH, Z_COMPLETE, Z_UNCERTAIN } ZTimerPhase;

/* Target startup: hold the STEP pin low before Cube initializes TIM3. */
void z_hw_hold_step_low(void);
/* Single-pulse port. The core serializes these calls against its timer ISR. */
uint32_t z_hw_lock(void);
void z_hw_unlock(uint32_t mask);
bool z_hw_init(void);
bool z_hw_direction(bool negative);
bool z_hw_begin(void);
bool z_hw_update(void);
bool z_hw_complete(void);
ZTimerPhase z_hw_freeze(void);
bool z_hw_resume(void);
bool z_hw_discard(void);
void z_hw_force_low(void);
void z_hw_idle_evidence(bool *timer_stopped, bool *step_low);
bool z_hw_idle(void);

#endif
