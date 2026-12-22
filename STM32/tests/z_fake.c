#include "z_fake.h"
#include "z_pulse.h"
#include "z_pulse_hw.h"
#include <string.h>

static struct
{
  uint32_t tick;
  unsigned sub, count, rises, pulses;
  uint64_t time, dir_at, rise_at, fall_at;
  bool configured, running, high, compare, update, negative, timing_ok, bad_complete, read_high;
} t;

uint32_t z_hw_lock(void) { return 0; }
void z_hw_unlock(uint32_t mask) { (void)mask; }

bool z_hw_init(void)
{
  memset(&t, 0, sizeof(t));
  t.configured = t.timing_ok = true;
  return true;
}

void z_hw_idle_evidence(bool *timer_stopped, bool *step_low)
{
  *timer_stopped = !t.running;
  *step_low = !t.high && !t.read_high;
}

bool z_hw_idle(void) { return !t.running && !t.high && !t.read_high; }

bool z_hw_direction(bool negative)
{
  if (!t.configured || !z_hw_idle()) return false;
  t.negative = negative;
  t.dir_at = t.time;
  return true;
}

bool z_hw_begin(void)
{
  if (!t.configured || !z_hw_idle()) return false;
  t.count = 0;
  t.compare = t.update = false;
  t.running = true;
  return true;
}

bool z_hw_update(void) { return t.configured && t.update; }

bool z_hw_complete(void)
{
  if (t.bad_complete || !t.configured || !t.update || !t.compare || t.count || !z_hw_idle())
    return false;
  t.update = t.compare = false;
  return true;
}

ZTimerPhase z_hw_freeze(void)
{
  if (!t.configured) return Z_UNCERTAIN;
  t.running = false;
  if (t.update) return t.count == 0 && t.compare ? Z_COMPLETE : Z_UNCERTAIN;
  if (t.count < Z_TIMER_EDGE && !t.compare) return Z_LOW;
  if (t.count >= Z_TIMER_EDGE && t.count < Z_TIMER_PERIOD && t.compare) return Z_HIGH;
  return Z_UNCERTAIN;
}

bool z_hw_resume(void)
{
  if (!t.configured || !t.high || t.running || t.update) return false;
  t.running = true;
  return true;
}

bool z_hw_discard(void)
{
  if (!t.configured || t.count >= Z_TIMER_EDGE || t.compare || t.update || !z_hw_idle()) return false;
  t.count = 0;
  return true;
}

void z_hw_force_low(void)
{
  t.configured = t.running = t.high = t.compare = t.update = false;
  t.count = 0;
}

void z_fake_set_tick(uint32_t ms) { t.tick = ms; t.sub = 0; }
uint32_t z_fake_tick(void) { return t.tick; }
unsigned z_fake_rises(void) { return t.rises; }
unsigned z_fake_complete_pulses(void) { return t.pulses; }
bool z_fake_high(void) { return t.high; }
bool z_fake_negative(void) { return t.negative; }
bool z_fake_timing_ok(void) { return t.timing_ok; }
void z_fake_bad_completion(void) { t.bad_complete = true; }
void z_fake_idle_read_high(bool high) { t.read_high = high; }

static void elapse(uint64_t us)
{
  t.time += us;
  uint64_t sub = t.sub + us;
  t.tick += (uint32_t)(sub / 1000U);
  t.sub = (unsigned)(sub % 1000U);
}

void z_fake_service_irq(void)
{
  if (t.update) z_pulse_irq(t.tick);
}

void z_fake_advance_us(uint64_t us, bool service_irq)
{
  if (service_irq) z_fake_service_irq();
  while (us && t.running)
  {
    unsigned limit = t.high ? Z_TIMER_PERIOD : Z_TIMER_EDGE;
    unsigned delta = limit - t.count;
    if (us < delta)
    {
      t.count += (unsigned)us;
      elapse(us);
      return;
    }
    elapse(delta);
    us -= delta;
    t.count = limit;
    if (!t.high)
    {
      if (t.time - t.dir_at < Z_TIMER_EDGE ||
          (t.rises && t.time - t.fall_at < Z_TIMER_EDGE)) t.timing_ok = false;
      t.rise_at = t.time;
      t.high = t.compare = true;
      ++t.rises;
    }
    else
    {
      if (t.time - t.rise_at < Z_TIMER_PERIOD - Z_TIMER_EDGE) t.timing_ok = false;
      t.fall_at = t.time;
      t.high = t.running = false;
      t.count = 0;
      t.update = true;
      ++t.pulses;
      if (service_irq) z_fake_service_irq();
    }
  }
  elapse(us);
}
