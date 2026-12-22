#include "z_pulse.h"
#include "z_fake.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>

static void state(ZState expected, int32_t req, int32_t emitted, bool expired)
{
  ZSnapshot p = z_pulse_read();
  assert(p.state == expected && p.requested == req && p.emitted == emitted && p.expired == expired);
}

static void start(int32_t steps)
{
  assert(z_pulse_prepare(steps, z_fake_tick()));
  assert(z_pulse_start(z_fake_tick()));
}

static void test_timing(void)
{
  z_pulse_init();
  state(Z_IDLE, 0, 0, false);
  assert(z_pulse_idle() && !z_fake_high() && !z_fake_rises());
  assert(!z_pulse_prepare(0, 0));
  assert(!z_pulse_prepare(10001, 0) && !z_pulse_prepare(-10001, 0));
  assert(!z_pulse_prepare(INT32_MIN, 0) && !z_pulse_start(0));

  assert(z_pulse_prepare(1, 0));
  z_fake_advance_us(2000, true);  // ARMED does not start the timer
  state(Z_ARMED, 1, 0, false);
  assert(!z_fake_rises());
  assert(z_pulse_start(z_fake_tick()) && !z_fake_negative());
  z_fake_advance_us(499, true);
  assert(!z_fake_high() && !z_fake_rises());
  z_fake_advance_us(1, true);
  assert(z_fake_high() && z_fake_rises() == 1);
  state(Z_RUNNING, 1, 0, false); // no complete pulse yet
  z_fake_advance_us(499, true);
  assert(z_fake_high() && !z_fake_complete_pulses());
  z_fake_advance_us(1, true);
  state(Z_DONE, 1, 1, false);
  assert(z_pulse_idle() && z_fake_complete_pulses() == 1 && !z_fake_high());
  z_fake_advance_us(5000, true);
  assert(z_fake_rises() == 1);

  start(-3);
  assert(z_fake_negative());
  z_fake_advance_us(3000, true);
  state(Z_DONE, -3, -3, false);
  assert(z_fake_rises() == 4 && z_fake_complete_pulses() == 4 && z_fake_timing_ok());
  assert(z_pulse_forget());
  state(Z_IDLE, 0, 0, false);
}

static void test_stop_edges(void)
{
  z_pulse_init();
  assert(z_pulse_prepare(4, 0));
  z_pulse_stop(0);
  state(Z_CANCELLED, 4, 0, false);
  z_fake_advance_us(2000, true);
  assert(!z_fake_rises());

  start(4);
  z_fake_advance_us(499, true);
  z_pulse_stop(z_fake_tick());
  state(Z_CANCELLED, 4, 0, false);
  z_fake_advance_us(3000, true);
  assert(!z_fake_rises() && z_pulse_idle());

  start(-4);
  z_fake_advance_us(1750, true); // one complete; next is high
  state(Z_RUNNING, -4, -1, false);
  z_pulse_stop(z_fake_tick());
  z_pulse_stop(z_fake_tick()); // idempotent while the high pulse finishes
  state(Z_STOPPING, -4, -1, false);
  assert(z_fake_high());
  z_fake_advance_us(250, true);
  state(Z_CANCELLED, -4, -2, false);
  z_fake_advance_us(2000, true);
  assert(z_fake_rises() == 2 && z_fake_complete_pulses() == 2 && z_pulse_idle() && z_fake_timing_ok());

  // Stop during the last high interval: cancellation wins, count is exact.
  start(1);
  z_fake_advance_us(500, true);
  z_pulse_stop(z_fake_tick());
  state(Z_STOPPING, 1, 0, false);
  z_fake_advance_us(500, true);
  state(Z_CANCELLED, 1, 1, false);
  assert(z_pulse_idle() && z_fake_rises() == 3);
}

static void test_pending_irq(void)
{
  z_pulse_init();
  start(2);
  z_fake_advance_us(1000, false); // full pulse, interrupt deliberately pending
  state(Z_RUNNING, 2, 0, false);
  assert(z_fake_complete_pulses() == 1);
  z_pulse_stop(z_fake_tick());
  state(Z_CANCELLED, 2, 1, false);
  z_fake_service_irq();
  z_fake_advance_us(2000, true);
  assert(z_fake_rises() == 1);

  start(1);
  z_fake_advance_us(1000, false);
  z_pulse_stop(z_fake_tick()); // the last pulse was already complete: DONE wins
  state(Z_DONE, 1, 1, false);
  z_fake_service_irq();
  assert(z_fake_rises() == 2 && z_pulse_idle());

  start(3);
  z_fake_advance_us(6000, false); // one shot, even with a long delayed service
  assert(z_fake_rises() == 3 && z_fake_complete_pulses() == 3);
  z_fake_service_irq();
  state(Z_RUNNING, 3, 1, false);
  z_fake_advance_us(2000, true);
  state(Z_DONE, 3, 3, false);
  assert(z_fake_rises() == 5 && z_fake_complete_pulses() == 5 && z_fake_timing_ok());
}

static void test_lease_limit(void)
{
  z_pulse_init();
  assert(z_pulse_prepare(1, 0));
  z_fake_advance_us(400000, true);
  assert(!z_pulse_start(z_fake_tick()));
  state(Z_CANCELLED, 1, 0, true);
  assert(!z_fake_rises());

  z_pulse_init();
  z_fake_set_tick(UINT32_MAX - 100U);
  start(1000);
  z_fake_advance_us(399000, true);
  state(Z_RUNNING, 1000, 399, false);
  z_fake_advance_us(1000, true); // watchdog in the timer ISR, no main-loop poll
  state(Z_CANCELLED, 1000, 400, true);
  z_pulse_keep(z_fake_tick());
  z_fake_advance_us(500000, true);
  assert(z_fake_rises() == 400 && z_pulse_idle());

  z_pulse_init();
  start(Z_MAX_STEPS);
  for (unsigned i = 0; i < 125; ++i)
  {
    z_fake_advance_us(80000, true);
    z_pulse_keep(z_fake_tick());
  }
  state(Z_DONE, Z_MAX_STEPS, Z_MAX_STEPS, false);
  assert(z_fake_rises() == (unsigned)Z_MAX_STEPS && z_fake_complete_pulses() == (unsigned)Z_MAX_STEPS);
  assert(z_pulse_idle() && z_fake_timing_ok());
  assert(!z_pulse_fault_if_active());
  state(Z_DONE, Z_MAX_STEPS, Z_MAX_STEPS, false);
}

static void test_unknown(void)
{
  z_pulse_init();
  start(3);
  z_fake_advance_us(1000, true);
  z_fake_bad_completion();
  z_fake_advance_us(1000, true);
  state(Z_FAULT, 3, 1, false); // only first full pulse is confirmed by the controller
  assert(z_fake_complete_pulses() == 2 && z_pulse_idle());
  assert(!z_pulse_prepare(1, z_fake_tick()) && !z_pulse_forget());
  z_fake_advance_us(5000, true);
  assert(z_fake_rises() == 2);
  z_pulse_init();
  state(Z_IDLE, 0, 0, false);
  assert(!z_fake_rises() && z_pulse_idle());
}

int main(void)
{
  test_timing(); puts("PASS startup, one and multiple pulses, direction, 500/500 us timing");
  test_stop_edges(); puts("PASS STOP before start, before edge, high phase and final high interval");
  test_pending_irq(); puts("PASS pending update, last-pulse race, delayed ISR without extra pulses");
  test_lease_limit(); puts("PASS armed timeout, lease and tick wrap, exact 10000-pulse boundary");
  test_unknown(); puts("PASS uncertain update, confirmed prefix, safe low and reset");
  return 0;
}
