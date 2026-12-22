#include "z_pulse.h"
#include "z_pulse_hw.h"

static volatile ZSnapshot p;
static volatile uint32_t kept;

static void fault(void)
{
  z_hw_force_low();
  p.state = Z_FAULT;
}

void z_pulse_init(void)
{
  uint32_t mask = z_hw_lock();
  p = (ZSnapshot){0};
  kept = 0;
  if (!z_hw_init()) fault();
  z_hw_unlock(mask);
}

bool z_pulse_prepare(int32_t steps, uint32_t now)
{
  uint32_t mask = z_hw_lock();
  bool ok = steps != 0 && steps >= -Z_MAX_STEPS && steps <= Z_MAX_STEPS &&
            !z_pulse_active(p.state) && p.state != Z_FAULT;
  if (ok)
  {
    p = (ZSnapshot){.state = Z_ARMED, .requested = steps};
    kept = now;
    if (!z_hw_idle()) { fault(); ok = false; }
  }
  z_hw_unlock(mask);
  return ok;
}

bool z_pulse_start(uint32_t now)
{
  uint32_t mask = z_hw_lock();
  if (p.state == Z_ARMED)
  {
    if (now - kept >= Z_LEASE_MS)
    {
      p.expired = true;
      p.state = Z_CANCELLED;
    }
    else if (z_hw_direction(p.requested < 0) && z_hw_begin())
      p.state = Z_RUNNING;
    else
      fault();
  }
  bool running = p.state == Z_RUNNING;
  z_hw_unlock(mask);
  return running;
}

void z_pulse_keep(uint32_t now)
{
  uint32_t mask = z_hw_lock();
  if ((p.state == Z_ARMED || p.state == Z_RUNNING) && now - kept < Z_LEASE_MS)
    kept = now;
  z_hw_unlock(mask);
}

/* One hardware update can represent only one pulse: OPM stops at the update. */
static void count_pulse(uint32_t now, bool rearm)
{
  if (!z_hw_complete()) { fault(); return; }
  p.emitted += p.requested < 0 ? -1 : 1;
  if (p.state == Z_STOPPING)
    p.state = Z_CANCELLED;
  else if (p.emitted == p.requested)
    p.state = Z_DONE;
  else if (!rearm)
    p.state = Z_CANCELLED;
  else if (now - kept >= Z_LEASE_MS)
  {
    p.expired = true;
    p.state = Z_CANCELLED;
  }
  else if (!z_hw_begin())
    fault();
}

void z_pulse_irq(uint32_t now)
{
  uint32_t mask = z_hw_lock();
  if (z_hw_update())
  {
    if (p.state == Z_RUNNING || p.state == Z_STOPPING)
      count_pulse(now, true);
    else
      fault();
  }
  z_hw_unlock(mask);
}

void z_pulse_stop(uint32_t now)
{
  uint32_t mask = z_hw_lock();
  if (p.state == Z_ARMED)
    p.state = Z_CANCELLED;
  else if (p.state == Z_RUNNING)
  {
    switch (z_hw_freeze())
    {
      case Z_COMPLETE: count_pulse(now, false); break;
      case Z_LOW:
        if (z_hw_discard()) p.state = Z_CANCELLED;
        else fault();
        break;
      case Z_HIGH:
        // A pulse that is already high must finish, but never start another.
        p.state = Z_STOPPING;
        if (!z_hw_resume()) fault();
        break;
      default: fault(); break;
    }
  }
  else if (p.state == Z_STOPPING && z_hw_update())
    count_pulse(now, false);
  z_hw_unlock(mask);
}

void z_pulse_fault(void)
{
  uint32_t mask = z_hw_lock();
  fault();
  z_hw_unlock(mask);
}

bool z_pulse_fault_if_active(void)
{
  uint32_t mask = z_hw_lock();
  bool active = z_pulse_active(p.state);
  if (active) fault();
  z_hw_unlock(mask);
  return active;
}

ZSnapshot z_pulse_read(void)
{
  uint32_t mask = z_hw_lock();
  ZSnapshot result = p;
  z_hw_unlock(mask);
  return result;
}

bool z_pulse_forget(void)
{
  uint32_t mask = z_hw_lock();
  bool ok = !z_pulse_active(p.state) && p.state != Z_FAULT && z_hw_idle();
  if (ok) p = (ZSnapshot){0};
  z_hw_unlock(mask);
  return ok;
}

ZIdleEvidence z_pulse_idle_evidence(void)
{
  uint32_t mask = z_hw_lock();
  ZIdleEvidence evidence = {.state = p.state};
  z_hw_idle_evidence(&evidence.timer_stopped, &evidence.step_low);
  z_hw_unlock(mask);
  return evidence;
}

bool z_pulse_idle(void)
{
  return z_evidence_idle(z_pulse_idle_evidence());
}
