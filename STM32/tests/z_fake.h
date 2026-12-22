#ifndef Z_FAKE_H
#define Z_FAKE_H

#include <stdbool.h>
#include <stdint.h>

void z_fake_set_tick(uint32_t ms);
uint32_t z_fake_tick(void);
void z_fake_advance_us(uint64_t us, bool service_irq);
void z_fake_service_irq(void);
unsigned z_fake_rises(void);
unsigned z_fake_complete_pulses(void);
bool z_fake_high(void);
bool z_fake_negative(void);
bool z_fake_timing_ok(void);
void z_fake_bad_completion(void);
void z_fake_idle_read_high(bool high);

#endif
