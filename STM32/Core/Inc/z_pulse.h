#ifndef Z_PULSE_H
#define Z_PULSE_H

#include <stdbool.h>
#include <stdint.h>

#define Z_STEP_HZ 1000U
#define Z_STEPS_REV 3200U
#define Z_MAX_STEPS 10000
#define Z_LEASE_MS 400U

typedef enum
{
  Z_IDLE, Z_ARMED, Z_RUNNING, Z_STOPPING, Z_DONE, Z_CANCELLED, Z_FAULT
} ZState;

typedef struct
{
  ZState state;
  int32_t requested;
  int32_t emitted;       // signed number of complete STEP pulses
  bool expired;
} ZSnapshot;

typedef struct
{
  ZState state;
  bool timer_stopped, step_low;
} ZIdleEvidence;

void z_pulse_init(void);
bool z_pulse_prepare(int32_t steps, uint32_t now);
bool z_pulse_start(uint32_t now);
void z_pulse_keep(uint32_t now);
void z_pulse_stop(uint32_t now);
void z_pulse_fault(void);
bool z_pulse_fault_if_active(void);
void z_pulse_irq(uint32_t now);
ZSnapshot z_pulse_read(void);
ZIdleEvidence z_pulse_idle_evidence(void);
bool z_pulse_forget(void);
bool z_pulse_idle(void);

static inline bool z_pulse_active(ZState state)
{
  return state == Z_ARMED || state == Z_RUNNING || state == Z_STOPPING;
}

static inline bool z_evidence_idle(ZIdleEvidence evidence)
{
  return !z_pulse_active(evidence.state) && evidence.timer_stopped && evidence.step_low;
}

#endif
