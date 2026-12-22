#include "xy.h"
#include "z_pulse.h"

#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINE_SIZE 128U
#define ID_SIZE 28U
#define MODEL_SIZE 40U
#define ASI_MS 1000U
#define CHECK_MS 7500U
#define GET_MS 3500U
#define POLL_MS 20U
#define QUIET_MS 30U
#define STOP_MS 3500U
#define KEEP_MS 400U
#define JOG_MS 5000U
#define MAX_STEP 100000
#define JOG_STEP 50000
#define MIN_SPEED 1
#define MAX_SPEED 800000
#define DEFAULT_SPEED 500000
#define DEFAULT_ACCEL 100U
#define SPEED_READBACK_EPS 0.00093
#define TARGET_TOL 50 // 0.0050 mm, the recorded ASI finish error
#define RS_BUSY 0x01U
#define RS_ENABLED 0x02U
#define SESSION_COUNT 256U
#define STOP_COUNT 8U
#define TRACE_COUNT 96U
#define TRACE_BYTES 20U
#define TRACE_HEAD 32U
#define TRACE_BEFORE 12U

typedef enum
{
  JOB_NONE, JOB_CHECK, JOB_GET, JOB_SPEED, JOB_ABS, JOB_REL, JOB_JOG, JOB_Z,
  JOB_STATE, JOB_DEFAULTS
} JobKind;

typedef enum
{
  IDLE, SYNC, CHECK_NAME, CHECK_UM_X, CHECK_UM_Y,
  CHECK_SPEED_X, CHECK_SPEED_Y, CHECK_STATUS, CHECK_LAST_FENCE,
  PRE_STATUS, PRE_X, PRE_Y, PRE_FENCE, SPEED_SET, SPEED_GET,
  MOVE_SEND, MOVE_STATUS, FINAL_X, FINAL_Y, FINAL_FENCE, Z_RUN,
  STOP_HALT, STOP_GAP, STOP_FENCE, STOP_STATUS_GAP, STOP_STATUS,
  STOP_LAST_FENCE, STOP_WAIT_Z,
  PROFILE_SPEED, PROFILE_ACCEL, PROFILE_RS, PROFILE_FENCE,
  DEFAULT_SPEED_SET, DEFAULT_ACCEL_SET
} Phase;

typedef enum { PAIR_NONE, PAIR_AXES, PAIR_RS, PAIR_COUNT } Pair;
enum { HAVE_SPEED = 1U, HAVE_ACCEL = 2U, HAVE_RS = 4U };

typedef enum
{
  FENCE_NONE = 0, FENCE_NAME = 1, FENCE_X = 2, FENCE_Y = 4
} Fence;

typedef struct
{
  char text[LINE_SIZE];
  unsigned len;
  bool drop;
  bool reported;
} Line;

typedef struct
{
  JobKind kind;
  char id[ID_SIZE];
  uint64_t owner;
  int32_t input[2];
  unsigned axis;
  double raw_min[2], raw_max[2]; // ASI controller units before rounding
  int32_t pos[2];           // position in 0.0001 mm units for replies
  int32_t start_pos[2], target[2];
  double distance[2];
  unsigned pos_needed, pos_count, pos_mask, move_mask;
  int32_t pos_match;
  double pos_min, pos_max;
  uint32_t speed[2];        // 0.00001 mm/s
  double speed_mm[2];       // actual ASI readback for the movement deadline
  uint32_t before_speed[2], accel[2];
  uint8_t rs[2];
  unsigned profile_fields, pair_needed, pair_count;
  double pair_match[2];
  char model[MODEL_SIZE];
  unsigned status_needed, status_count;
  char check_status;
  bool sent_move, idle_seen, target_known, final_profile, was_unconfirmed, rs_conflict;
  uint32_t accepted_at;
  uint32_t kept_at;
  uint32_t move_at;
  uint32_t move_ms;
  uint32_t verify_at;
} Job;

typedef struct
{
  bool active;
  bool asi_confirmed;
  const char *reason;       // cancellation reason, or NULL for a failed move
  const char *error;
  const char *asi_why;
  Phase origin, asi_phase;
  uint32_t started;
  unsigned needed;
  unsigned idle_count;
  unsigned count;
  char ids[STOP_COUNT][ID_SIZE];
} Stop;

typedef struct
{
  bool checked, referenced;
  char anchor[ID_SIZE];
  int32_t total;
  uint32_t kept;
  const char *reason, *error;
} ZRef;

static struct
{
  Line pc, asi;
  Job job;
  Stop stop;
  ZRef z;
  bool hello, identified, checked, can_read_position, located, locked, profile_unconfirmed;
  uint64_t session;
  uint64_t seen[SESSION_COUNT];
  unsigned seen_count;
  uint32_t highest;
  Phase phase;
  bool waiting, dirty;
  uint32_t sent_at, due, asi_last, gap_at;
  unsigned lost_fences;
  unsigned status_pending, pos_pending;
  unsigned pair_pending[PAIR_COUNT];
  Fence fence;
} s;

/* RAM-only diagnostic journal. Only the main loop writes it. The STOP prefix
 * survives a long B-poll loop; the tail retains the phase that timed out. */
typedef struct
{
  uint32_t seq, at;
  uint8_t phase, kind, len;
  char data[TRACE_BYTES];
} Trace;

typedef struct
{
  uint32_t gen, at;
  const char *why;
  Phase phase;
  char asi;
  bool z_idle;
  ZState z_state;
  unsigned count;
  Trace entry[TRACE_COUNT];
} Diag;

enum { LAST_STOP, STOP_FAIL, XY_FAIL, DIAG_COUNT };
static Diag diag[DIAG_COUNT];
static struct
{
  Trace ring[TRACE_COUNT], prefix[TRACE_HEAD];
  uint32_t seq, gen, now;
  unsigned head, count, prefix_count;
} trace;

static const Trace *trace_last(unsigned back)
{
  return &trace.ring[(trace.head + TRACE_COUNT - 1U - back) % TRACE_COUNT];
}

static Trace *trace_new(char kind, uint32_t now)
{
  Trace *t = &trace.ring[trace.head];
  trace.head = (trace.head + 1U) % TRACE_COUNT;
  if (trace.count < TRACE_COUNT) ++trace.count;
  t->seq = ++trace.seq;
  t->at = now;
  t->phase = (uint8_t)s.phase;
  t->kind = (uint8_t)kind;
  t->len = 0;
  return t;
}

static void trace_prefix(const Trace *t)
{
  if (!s.stop.active) return;
  if (trace.prefix_count && trace.prefix[trace.prefix_count - 1U].seq == t->seq)
    trace.prefix[trace.prefix_count - 1U] = *t;
  else if (trace.prefix_count < TRACE_HEAD)
    trace.prefix[trace.prefix_count++] = *t;
}

static void trace_byte(char kind, uint8_t byte, uint32_t now)
{
  Trace *t = trace.count ? &trace.ring[(trace.head + TRACE_COUNT - 1U) % TRACE_COUNT] : NULL;
  if (!t || t->kind != (uint8_t)kind || t->at != now ||
      t->phase != (uint8_t)s.phase || t->len == TRACE_BYTES)
    t = trace_new(kind, now);
  t->data[t->len++] = (char)byte;
  trace_prefix(t);
}

static void trace_data(char kind, const char *data, size_t len, uint32_t now)
{
  while (len)
  {
    Trace *t = trace_new(kind, now);
    size_t n = len > TRACE_BYTES ? TRACE_BYTES : len;
    memcpy(t->data, data, n);
    t->len = (uint8_t)n;
    trace_prefix(t);
    data += n;
    len -= n;
  }
}

static void trace_note(char kind, const char *text, uint32_t now)
{
  trace_data(kind, text, strlen(text), now);
}

static void trace_begin_stop(void)
{
  trace.prefix_count = trace.count < TRACE_BEFORE ? trace.count : TRACE_BEFORE;
  for (unsigned i = 0; i < trace.prefix_count; ++i)
    trace.prefix[i] = *trace_last(trace.prefix_count - 1U - i);
}

static void diag_context(const char *detail, ZIdleEvidence z, uint32_t now)
{
  char text[150];
  snprintf(text, sizeof(text), "JOB=%s STOP=%s STOPS=%u ORIGIN=%u START=%lu\n",
           s.job.id[0] ? s.job.id : "-", s.stop.count ? s.stop.ids[0] : "-",
           s.stop.count, (unsigned)s.stop.origin, (unsigned long)s.stop.started);
  trace_note('M', text, now);
  snprintf(text, sizeof(text), "WAIT=%u LOST=%u S_PENDING=%u P_PENDING=%u NEED=%u N=%u FENCE=%u\n",
           (unsigned)s.waiting, s.lost_fences, s.status_pending, s.pos_pending,
           s.stop.needed, s.stop.idle_count, (unsigned)s.fence);
  trace_note('M', text, now);
  snprintf(text, sizeof(text), "REASON=%s DETAIL=%s\n",
           s.stop.reason ? s.stop.reason : "-", detail ? detail : "-");
  trace_note('M', text, now);
  snprintf(text, sizeof(text), "Z_TIMER=%u Z_STEP=%u\n", (unsigned)z.timer_stopped, (unsigned)z.step_low);
  trace_note('M', text, now);
  if (s.job.kind == JOB_ABS || s.job.kind == JOB_REL || s.job.kind == JOB_JOG)
  {
    snprintf(text, sizeof(text), "XY_KIND=%u INPUT_X=%ld INPUT_Y=%ld POS_MASK=%u POS_X=%ld POS_Y=%ld FINAL=%u\n",
             (unsigned)s.job.kind, (long)s.job.input[0], (long)s.job.input[1], s.job.pos_mask,
             (long)s.job.pos[0], (long)s.job.pos[1], (unsigned)s.job.final_profile);
    trace_note('M', text, now);
    if (s.job.target_known)
    {
      snprintf(text, sizeof(text), "START_X=%ld START_Y=%ld TARGET_X=%ld TARGET_Y=%ld MOVE_MASK=%u\n",
               (long)s.job.start_pos[0], (long)s.job.start_pos[1],
               (long)s.job.target[0], (long)s.job.target[1], s.job.move_mask);
      trace_note('M', text, now);
    }
  }
  if (s.job.profile_fields)
  {
    snprintf(text, sizeof(text), "PROFILE_FIELDS=%u RS_X=%u RS_Y=%u VX_1E5=%lu VY_1E5=%lu AC_X_MS=%lu AC_Y_MS=%lu\n",
             s.job.profile_fields, (unsigned)s.job.rs[0], (unsigned)s.job.rs[1],
             (unsigned long)s.job.speed[0], (unsigned long)s.job.speed[1],
             (unsigned long)s.job.accel[0], (unsigned long)s.job.accel[1]);
    trace_note('M', text, now);
  }
}

static void diag_save(unsigned slot, const char *why, Phase phase, char asi,
                      bool z_idle, ZState z_state, uint32_t now)
{
  if (++trace.gen == 0U)
  {
    memset(diag, 0, sizeof(diag));
    ++trace.gen;
  }
  Diag *d = &diag[slot];
  d->gen = trace.gen;
  d->at = now;
  d->why = why;
  d->phase = phase;
  d->asi = asi;
  d->z_idle = z_idle;
  d->z_state = z_state;
  d->count = 0;

  unsigned tail = trace.count;
  if (slot == LAST_STOP && tail > TRACE_COUNT - TRACE_HEAD - 1U)
  {
    tail = TRACE_COUNT - TRACE_HEAD - 1U;
    const Trace *first = trace_last(tail - 1U);
    for (unsigned i = 0; i < trace.prefix_count; ++i)
    {
      const Trace *t = &trace.prefix[i];
      if ((int32_t)(t->seq - first->seq) < 0) d->entry[d->count++] = *t;
    }
    if (d->count && first->seq - d->entry[d->count - 1U].seq > 1U)
    {
      unsigned long skipped = first->seq - d->entry[d->count - 1U].seq - 1U;
      Trace *t = &d->entry[d->count++];
      *t = (Trace){.at = first->at, .phase = first->phase, .kind = 'G'};
      t->len = (uint8_t)snprintf(t->data, sizeof(t->data), "%lu omitted", skipped);
    }
  }
  for (unsigned i = tail; i > 0U; --i)
    d->entry[d->count++] = *trace_last(i - 1U);
}

static void timers(uint32_t now);

static bool pc_reply(const char *fmt, ...)
{
  char line[LINE_SIZE + 2U];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(line, LINE_SIZE, fmt, args);
  va_end(args);
  if (n < 0 || n >= (int)LINE_SIZE)
  {
    trace_note('E', "PC_FORMAT_FAIL", trace.now);
    return false;
  }
  line[n++] = '\r';
  line[n++] = '\n';
  bool queued = xy_write_pc(line, (size_t)n);
  trace_data(queued ? 'O' : 'W', line, (size_t)n, trace.now);
  return queued;
}

static void pc_error(const char *id, const char *code)
{
  pc_reply("ERR %s CODE=%s", id, code);
}

static void fixed_text(char *out, int64_t value, unsigned digits)
{
  uint32_t scale = digits == 4U ? 10000U : digits == 5U ? 100000U : 1000000U;
  uint64_t mag = (uint64_t)(value < 0 ? -value : value);
  snprintf(out, 24, "%s%lu.%0*lu", value < 0 ? "-" : "",
           (unsigned long)(mag / scale), (int)digits, (unsigned long)(mag % scale));
}

static bool is_move(void)
{
  return s.job.kind == JOB_ABS || s.job.kind == JOB_REL || s.job.kind == JOB_JOG;
}

static bool is_setting(void)
{
  return s.job.kind == JOB_SPEED || s.job.kind == JOB_DEFAULTS;
}

static bool owner(void)
{
  return s.hello && s.job.owner == s.session;
}

static void invalidate(void)
{
  s.checked = false;
  s.located = false;
}

static void next(Phase phase, uint32_t now, uint32_t delay)
{
  s.phase = phase;
  s.waiting = false;
  s.due = now + delay;
}

static void clear_job(void)
{
  memset(&s.job, 0, sizeof(s.job));
  if (!s.stop.active)
  {
    s.phase = IDLE;
    s.waiting = false;
  }
}

static void job_error(const char *code)
{
  pc_error(s.job.id, code);
  clear_job();
}

static void coordinates(const char *verb)
{
  char x[24], y[24];
  fixed_text(x, s.job.pos[0], 4);
  fixed_text(y, s.job.pos[1], 4);
  if (owner() && s.checked)
    s.located = true;
  pc_reply("%s %s X_MM=%s Y_MM=%s", verb, s.job.id, x, y);
  clear_job();
}

static bool status_phase(Phase phase)
{
  return phase == CHECK_STATUS || phase == PRE_STATUS || phase == MOVE_STATUS ||
         phase == STOP_STATUS;
}

static Pair pair_phase(Phase phase)
{
  if (phase == PROFILE_RS) return PAIR_RS;
  if (phase == PROFILE_SPEED || phase == PROFILE_ACCEL) return PAIR_AXES;
  return PAIR_NONE;
}

static Fence phase_fence(void)
{
  switch (s.phase)
  {
    case CHECK_NAME: return FENCE_NAME;
    case CHECK_UM_X: case CHECK_SPEED_X: return FENCE_X;
    case CHECK_UM_Y: case CHECK_SPEED_Y: return FENCE_Y;
    case SPEED_GET: return s.job.axis == 0 ? FENCE_X : FENCE_Y;
    case SYNC: case CHECK_LAST_FENCE: case PRE_FENCE: case FINAL_FENCE:
    case STOP_FENCE: case STOP_LAST_FENCE: case PROFILE_FENCE: return s.fence;
    default: return FENCE_NONE;
  }
}

static void abandon(void)
{
  if (s.waiting)
    s.lost_fences |= (unsigned)phase_fence();
  s.waiting = false;
  s.dirty = true;
}

static void z_invalidate(void)
{
  s.z.referenced = false;
  s.z.anchor[0] = '\0';
}

static const char *z_state(ZSnapshot p)
{
  return p.state == Z_FAULT ? "FAULT" : z_pulse_active(p.state) ? "BUSY" : "IDLE";
}

static bool z_report(const char *verb, const char *id, const char *extra,
                     ZSnapshot p, bool progress)
{
  char total[24] = "UNKNOWN";
  if (s.z.referenced)
  {
    int64_t count = (int64_t)s.z.total + (progress && s.job.kind == JOB_Z ? p.emitted : 0);
    snprintf(total, sizeof(total), "%ld", (long)count);
  }
  return pc_reply("%s %s%s REQ=%ld EMITTED=%ld EXACT=%u REF=%s TOTAL=%s",
                  verb, id, extra, (long)p.requested, (long)p.emitted,
                  p.state == Z_FAULT ? 0U : 1U, s.z.referenced ? "VALID" : "INVALID", total);
}

static void z_finish(void)
{
  if (s.job.kind != JOB_Z) return;
  ZSnapshot p = z_pulse_read();
  if (z_pulse_active(p.state)) return;
  if (p.state == Z_FAULT || p.expired || !owner()) z_invalidate();
  if (s.z.referenced) s.z.total += p.emitted;

  bool sent = true;
  char field[32];
  if (!owner())
    // A legacy XY host parses replies before matching their IDs. Keep this
    // retired-session terminal in the original ERR schema.
    pc_error(s.job.id, "Z_SESSION_CHANGED");
  else if (p.state == Z_FAULT || s.z.error)
  {
    snprintf(field, sizeof(field), " CODE=%s", p.state == Z_FAULT ? "Z_PULSE_UNKNOWN" : s.z.error);
    sent = z_report("ERR", s.job.id, field, p, false);
  }
  else if (p.state == Z_DONE)
    sent = z_report("DONE", s.job.id, "", p, false);
  else
  {
    snprintf(field, sizeof(field), " REASON=%s",
             s.z.reason ? s.z.reason : p.expired ? "KEEP_TIMEOUT" : "STOP");
    sent = z_report("CANCELLED", s.job.id, field, p, false);
  }
  if (!sent) z_invalidate();
  clear_job();
}

static void z_cancel(const char *reason, const char *error, bool lose_ref, uint32_t now)
{
  if (lose_ref) z_invalidate();
  if (s.job.kind != JOB_Z) return;
  if (!s.z.reason && !s.z.error)
  {
    s.z.reason = reason;
    s.z.error = error;
  }
  if (!s.stop.active && s.phase == PRE_STATUS)
  {
    if (s.waiting) abandon(); // the abandoned ASI idle query may still reply
    next(Z_RUN, now, 0);
  }
  z_pulse_stop(now);
  z_finish();
}

static void z_tick(uint32_t now)
{
  ZSnapshot p = z_pulse_read();
  if (p.state == Z_FAULT) z_invalidate();
  if ((s.z.referenced && now - s.z.kept >= Z_LEASE_MS) ||
      (s.job.kind == JOB_Z && p.expired))
    z_cancel("KEEP_TIMEOUT", NULL, true, now);
  if (s.job.kind == JOB_Z && s.job.sent_move && z_pulse_active(p.state) &&
      now - s.job.move_at >= s.job.move_ms && z_pulse_fault_if_active())
  {
    z_invalidate();
  }
  z_finish();
}

static void start_stop(const char *reason, const char *error, uint32_t now)
{
  trace_begin_stop();
  s.stop.origin = s.phase;
  abandon();
  s.stop.active = true;
  s.stop.reason = reason;
  s.stop.error = error;
  s.stop.started = now;
  s.stop.needed = 0;
  s.stop.idle_count = 0;
  if (s.job.kind != JOB_NONE)
    s.located = false;
  if (s.job.kind == JOB_CHECK || is_setting() || error != NULL)
    invalidate();
  next(STOP_HALT, now, 0);
}

static void finish_stop(bool confirmed, const char *why, uint32_t now)
{
  bool asi_confirmed = confirmed, z_ok = true;
  ZIdleEvidence z_before_fault = {0};
  bool forced_active = false;
  Phase asi_phase = s.phase == STOP_WAIT_Z ? s.stop.asi_phase : s.phase;
  if (!confirmed) z_invalidate();
  if (s.job.kind == JOB_Z)
  {
    z_pulse_stop(now);
    z_finish();
    if (s.job.kind == JOB_Z && now - s.stop.started < STOP_MS)
    {
      // ASI transmit can fail immediately. Do not truncate a high STEP merely
      // because the independent XY part of STOP already has a result. Even if
      // the ISR just finished, let z_finish own the original Z terminal.
      s.stop.asi_confirmed = confirmed;
      s.stop.asi_phase = asi_phase;
      s.stop.asi_why = why;
      next(STOP_WAIT_Z, now, 0);
      return;
    }
    if (s.job.kind == JOB_Z)
    {
      z_before_fault = z_pulse_idle_evidence();
      if (z_pulse_fault_if_active())
      {
        confirmed = z_ok = false;
        forced_active = true;
      }
      z_finish();
    }
  }
  ZIdleEvidence z = z_pulse_idle_evidence();
  if (!z_evidence_idle(z))
  {
    z_pulse_fault();
    z_finish();
    confirmed = z_ok = false;
  }
  if (forced_active) z = z_before_fault;
  if (asi_confirmed && !z_ok) why = "Z_NOT_IDLE";
  diag_context(s.stop.error ? s.stop.error : why, z, now);
  if (!confirmed)
  {
    abandon();
    invalidate();
    z_invalidate();
  }
  else
  {
    s.dirty = false;
    s.lost_fences = 0U;
    s.status_pending = 0U;
  }

  if (s.job.kind != JOB_NONE)
  {
    if (!confirmed)
      pc_error(s.job.id, "STOP_UNCONFIRMED");
    else if (s.stop.error != NULL)
      pc_error(s.job.id, s.stop.error);
    else if (is_move())
      pc_reply("CANCELLED %s REASON=%s", s.job.id, s.stop.reason);
    else
      pc_error(s.job.id, "NOT_READY");
  }
  for (unsigned i = 0; i < s.stop.count; ++i)
  {
    if (confirmed)
      pc_reply("OK %s XY=IDLE", s.stop.ids[i]);
    else
      pc_error(s.stop.ids[i], "STOP_UNCONFIRMED");
  }
  diag_save(LAST_STOP, why, asi_confirmed ? s.phase : asi_phase,
            asi_confirmed ? '1' : '0', z_ok, z.state, now);
  if (!confirmed) diag[STOP_FAIL] = diag[LAST_STOP];
  memset(&s.stop, 0, sizeof(s.stop));
  clear_job();
}

static void request_stop(const char *id, uint32_t now)
{
  if (s.stop.count == STOP_COUNT)
  {
    pc_error(id, "BUSY");
    return;
  }
  strcpy(s.stop.ids[s.stop.count++], id);
  z_cancel("STOP", NULL, false, now);
  if (!s.stop.active)
    start_stop("STOP", NULL, now);
}

static bool readback_phase(void)
{
  return s.phase == PRE_X || s.phase == PRE_Y ||
         s.phase == PRE_FENCE || s.phase == FINAL_X || s.phase == FINAL_Y ||
         s.phase == FINAL_FENCE || s.phase == SPEED_GET ||
         (s.job.kind != JOB_STATE && (pair_phase(s.phase) || s.phase == PROFILE_FENCE));
}

static bool position_phase(Phase phase)
{
  return phase == PRE_X || phase == PRE_Y || phase == FINAL_X || phase == FINAL_Y;
}

static void normal_fail(const char *code, bool lost, uint32_t now)
{
  const char *detail = code;
  if (readback_phase() && (strcmp(code, "ASI_TIMEOUT") == 0 ||
                           strcmp(code, "ASI_REJECTED") == 0 || strcmp(code, "BAD_REPLY") == 0))
    code = "READBACK_FAILED";
  ZIdleEvidence z = z_pulse_idle_evidence();
  diag_context(detail, z, now);
  diag_save(XY_FAIL, code, s.phase, '-', z_evidence_idle(z), z.state, now);
  if (lost)
    abandon();
  else
    s.waiting = false;
  invalidate();
  if (s.job.kind == JOB_Z)
    z_cancel(NULL, code, true, now);
  else if (is_move() && s.job.sent_move && !s.job.idle_seen)
    start_stop(NULL, code, now);
  else
    job_error(code);
}

static void next_pair(Phase phase, uint32_t now)
{
  s.job.pair_needed = s.job.pair_count = 0;
  next(phase, now, 0);
}

static void read_profile(uint32_t now)
{
  s.job.profile_fields = 0;
  next_pair(PROFILE_SPEED, now);
}

/* PC frames and exact integer conversion. */
static char *token(char **rest)
{
  char *p = *rest;
  while (*p == ' ') ++p;
  if (*p == '\0')
  {
    *rest = p;
    return NULL;
  }
  char *start = p;
  while (*p && *p != ' ') ++p;
  if (*p) *p++ = '\0';
  *rest = p;
  return start;
}

static bool fields(char *rest, const char *key1, const char *key2,
                   char **v1, char **v2)
{
  char *part;
  *v1 = *v2 = NULL;
  while ((part = token(&rest)) != NULL)
  {
    char *eq = strchr(part, '=');
    if (eq == NULL || eq == part || !eq[1] || strchr(eq + 1, '=') != NULL)
      return false;
    *eq++ = '\0';
    if (key1 != NULL && *v1 == NULL && strcmp(part, key1) == 0)
      *v1 = eq;
    else if (key2 != NULL && *v2 == NULL && strcmp(part, key2) == 0)
      *v2 = eq;
    else
      return false;
  }
  return (key1 == NULL || *v1 != NULL) && (key2 == NULL || *v2 != NULL);
}

static bool digit(char c)
{
  return c >= '0' && c <= '9';
}

static bool uint_input(const char *p, uint32_t *value)
{
  if (!digit(*p)) return false;
  uint32_t n = 0;
  for (; *p; ++p)
  {
    if (!digit(*p) || n > (UINT32_MAX - (unsigned)(*p - '0')) / 10U) return false;
    n = 10U * n + (unsigned)(*p - '0');
  }
  *value = n;
  return true;
}

static bool parse_id(const char *id, uint64_t *session, uint32_t *seq)
{
  if (id == NULL || strlen(id) < 18U || strlen(id) >= ID_SIZE || id[16] != '.')
    return false;
  uint64_t sid = 0;
  for (unsigned i = 0; i < 16; ++i)
  {
    char c = id[i];
    if (!digit(c) && !(c >= 'a' && c <= 'f'))
      return false;
    sid = (sid << 4) | (unsigned)(digit(c) ? c - '0' : c - 'a' + 10);
  }
  const char *p = id + 17;
  if (*p == '0' && p[1])
    return false;
  uint32_t value = 0;
  for (; *p; ++p)
  {
    if (!digit(*p) || value > (UINT32_MAX - (unsigned)(*p - '0')) / 10U)
      return false;
    value = value * 10U + (unsigned)(*p - '0');
  }
  *session = sid;
  *seq = value;
  return true;
}

// Convert PC decimal text, without a floating point round-trip.
static const char *fixed_input(const char *p, unsigned digits, int32_t *out)
{
  bool neg = *p == '-';
  if (neg) ++p;
  if (!digit(*p))
    return "BAD_FRAME";
  uint64_t mag = 0;
  unsigned frac = 0;
  bool point = false, overflow = false;
  uint64_t limit = neg ? (uint64_t)INT32_MAX + 1U : INT32_MAX;
  for (; *p; ++p)
  {
    if (*p == '.' && !point && digits != 0U)
    {
      point = true;
      continue;
    }
    if (!digit(*p) || (point && ++frac > digits))
      return "BAD_FRAME";
    if (!overflow)
    {
      mag = mag * 10U + (unsigned)(*p - '0');
      overflow = mag > limit;
    }
  }
  if (point && frac == 0U)
    return "BAD_FRAME";
  while (!overflow && frac++ < digits)
  {
    mag *= 10U;
    overflow = mag > limit;
  }
  if (overflow)
    return "RANGE";
  *out = (int32_t)(neg ? -(int64_t)mag : (int64_t)mag);
  return NULL;
}

static bool diag_command(const char *verb, const char *id, char *rest)
{
  bool summary = strcmp(verb, "GET_DIAG") == 0;
  if (!summary && strcmp(verb, "GET_TRACE") != 0) return false;
  char *v1, *v2;
  if (!fields(rest, summary ? "KIND" : "GEN", summary ? NULL : "INDEX", &v1, &v2))
  {
    pc_error(id, "BAD_FRAME");
    return true;
  }
  if (s.stop.active || s.job.kind != JOB_NONE)
  {
    pc_error(id, "BUSY");
    return true;
  }
  const Diag *d = NULL;
  if (summary)
  {
    if (strcmp(v1, "STOP") == 0) d = &diag[LAST_STOP];
    else if (strcmp(v1, "STOP_FAIL") == 0) d = &diag[STOP_FAIL];
    else if (strcmp(v1, "XY_FAIL") == 0) d = &diag[XY_FAIL];
    if (!d) pc_error(id, "BAD_FRAME");
    else if (!d->gen) pc_reply("OK %s GEN=0 COUNT=0", id);
    else pc_reply("OK %s GEN=%lu COUNT=%u WHY=%s PH=%u T_MS=%lu ASI=%c Z=%u ZS=%u", id,
                  (unsigned long)d->gen, d->count, d->why, (unsigned)d->phase,
                  (unsigned long)d->at, d->asi, (unsigned)d->z_idle, (unsigned)d->z_state);
    return true;
  }

  uint32_t gen, index;
  if (!uint_input(v1, &gen) || !uint_input(v2, &index))
    pc_error(id, "BAD_FRAME");
  else
  {
    for (unsigned i = 0; gen && i < DIAG_COUNT; ++i)
      if (diag[i].gen == gen) { d = &diag[i]; break; }
    if (!d) pc_error(id, "NOT_READY");
    else if (index >= d->count) pc_error(id, "RANGE");
    else
    {
      const Trace *t = &d->entry[index];
      static const char digits[] = "0123456789ABCDEF";
      char hex[2U * TRACE_BYTES + 1U];
      for (unsigned i = 0; i < t->len; ++i)
      {
        uint8_t byte = (uint8_t)t->data[i];
        hex[2U * i] = digits[byte >> 4];
        hex[2U * i + 1U] = digits[byte & 15U];
      }
      hex[2U * t->len] = '\0';
      pc_reply("OK %s GEN=%lu INDEX=%lu T_MS=%lu PH=%u K=%c HEX=%s", id,
               (unsigned long)gen, (unsigned long)index, (unsigned long)t->at,
               (unsigned)t->phase, (int)t->kind, hex);
    }
  }
  return true;
}

static bool z_command(const char *verb, const char *id, uint64_t session,
                      char *rest, uint32_t now)
{
  bool check = strcmp(verb, "CHECK_Z") == 0;
  bool get = strcmp(verb, "GET_Z") == 0;
  bool ref = strcmp(verb, "REF_Z") == 0;
  bool move = strcmp(verb, "MOVE_Z") == 0;
  if (!check && !get && !ref && !move) return false;

  char *v1, *v2;
  if (!fields(rest, move ? "STEPS" : NULL, NULL, &v1, &v2))
  {
    pc_error(id, "BAD_FRAME");
    return true;
  }
  ZSnapshot p = z_pulse_read();
  if (check)
  {
    s.z.checked = p.state != Z_FAULT;
    pc_reply("OK %s Z=%s RATE_HZ=%u PPR=%u MAX_STEPS=%d LEASE_MS=%u REF=%s%s", id,
             z_state(p), Z_STEP_HZ, Z_STEPS_REV, Z_MAX_STEPS, Z_LEASE_MS,
             s.z.referenced ? "VALID" : "INVALID", s.locked ? " MOTION=LOCKED" : "");
    return true;
  }
  if (get)
  {
    char state[24];
    snprintf(state, sizeof(state), " Z=%s", z_state(p));
    z_report("OK", id, state, p, true);
    return true;
  }
  int32_t steps = 0;
  const char *error = move ? fixed_input(v1, 0, &steps) : NULL;
  if (!error && move && (!steps || steps < -Z_MAX_STEPS || steps > Z_MAX_STEPS)) error = "RANGE";
  if (!error && (s.job.kind != JOB_NONE || s.stop.active)) error = "BUSY";
  if (!error && (!s.z.checked || s.locked || p.state == Z_FAULT ||
      (move && (!s.z.referenced || !s.checked || s.dirty || s.status_pending))))
    error = "NOT_READY";
  int64_t target = (int64_t)s.z.total + steps;
  if (!error && move && (target < INT32_MIN || target > INT32_MAX)) error = "RANGE";
  if (error)
  {
    pc_error(id, error);
    return true;
  }
  if (ref)
  {
    if (!z_pulse_forget())
    {
      z_invalidate();
      pc_error(id, "NOT_READY");
      return true;
    }
    s.z.total = 0;
    s.z.referenced = true;
    s.z.kept = now;
    strcpy(s.z.anchor, id);
    if (!pc_reply("OK %s REF=VALID TOTAL=0", id)) z_invalidate();
    return true;
  }

  // No DIR/STEP output until the current request receives a fresh ASI idle reply.
  if (!z_pulse_prepare(steps, now))
  {
    z_invalidate();
    pc_error(id, "NOT_READY");
    return true;
  }
  if (!pc_reply("ACK %s", id))
  {
    z_invalidate();
    z_pulse_stop(now);
    return true;
  }
  memset(&s.job, 0, sizeof(s.job));
  s.job.kind = JOB_Z;
  s.job.owner = session;
  strcpy(s.job.id, id);
  s.job.input[0] = steps;
  s.job.accepted_at = s.z.kept = now;
  s.z.reason = s.z.error = NULL;
  next(PRE_STATUS, now, 0);
  return true;
}

static void hello(const char *id, uint64_t session, uint32_t seq, char *rest, uint32_t now)
{
  char *version, *unused;
  if (seq != 0U)
  {
    pc_error(id, "BAD_FRAME");
    return;
  }
  if (s.hello && session != s.session)
  {
    for (unsigned i = 0; i < s.seen_count; ++i)
      if (s.seen[i] == session)
        return; // a retired HELLO must not reactivate an old sequence
  }
  if (!fields(rest, "V", NULL, &version, &unused))
  {
    pc_error(id, "BAD_FRAME");
    return;
  }
  if (strcmp(version, "1") != 0)
  {
    pc_error(id, "VERSION");
    return;
  }
  if (!s.hello || s.session != session)
  {
    if (s.seen_count < SESSION_COUNT)
      s.seen[s.seen_count++] = session;
    else
      s.locked = true; // keep STOP and queries available, never evict old motion IDs
    s.hello = true;
    s.session = session;
    s.highest = 0;
    s.identified = false;
    s.can_read_position = false;
    invalidate();
    s.z.checked = false;
    z_cancel("SESSION_CHANGED", NULL, true, now);
  }
  else
    z_tick(now);
  pc_reply("OK %s V=1 CAPS=XY", id);
}

static void pc_frame(char *line, uint32_t now)
{
  char *rest = line;
  const char *verb = token(&rest);
  const char *id = token(&rest);
  uint64_t session;
  uint32_t seq;
  if (!parse_id(id, &session, &seq))
  {
    pc_error("-", "BAD_FRAME");
    return;
  }
  if (strcmp(verb, "HELLO") == 0)
  {
    hello(id, session, seq, rest, now);
    return;
  }
  if (!s.hello || session != s.session)
    return;
  z_tick(now);
  if (strcmp(verb, "KEEP_Z") == 0)
  {
    if (token(&rest) == NULL && s.z.referenced && strcmp(id, s.z.anchor) == 0 &&
        now - s.z.kept < Z_LEASE_MS)
    {
      s.z.kept = now;
      z_pulse_keep(now);
    }
    return;
  }
  if (strcmp(verb, "KEEP") == 0)
  {
    if (token(&rest) == NULL && s.job.kind == JOB_JOG && !s.stop.active &&
        strcmp(id, s.job.id) == 0 &&
        now - s.job.kept_at < KEEP_MS && now - s.job.accepted_at < JOG_MS)
      s.job.kept_at = now;
    return;
  }
  if (seq <= s.highest)
    return;
  s.highest = seq;

  char *v1, *v2;
  if (strcmp(verb, "STOP") == 0)
  {
    if (fields(rest, NULL, NULL, &v1, &v2))
      request_stop(id, now);
    else
      pc_error(id, "BAD_FRAME");
    return;
  }
  if (diag_command(verb, id, rest)) return;
  if (z_command(verb, id, session, rest, now)) return;
  JobKind kind;
  const char *key1 = NULL, *key2 = NULL;
  unsigned digits = 4;
  if (strcmp(verb, "CHECK_XY") == 0) kind = JOB_CHECK;
  else if (strcmp(verb, "GET_XY") == 0) kind = JOB_GET;
  else if (strcmp(verb, "GET_XY_STATE") == 0) kind = JOB_STATE;
  else if (strcmp(verb, "APPLY_XY_DEFAULTS") == 0) kind = JOB_DEFAULTS;
  else if (strcmp(verb, "SET_SPEED") == 0)
  {
    kind = JOB_SPEED; key1 = "AXIS"; key2 = "MM_S"; digits = 5;
  }
  else if (strcmp(verb, "MOVE_ABS") == 0)
  {
    kind = JOB_ABS; key1 = "X_MM"; key2 = "Y_MM";
  }
  else if (strcmp(verb, "MOVE_REL") == 0)
  {
    kind = JOB_REL; key1 = "DX_MM"; key2 = "DY_MM";
  }
  else if (strcmp(verb, "JOG") == 0)
  {
    kind = JOB_JOG; key1 = "DX"; key2 = "DY"; digits = 0;
  }
  else
  {
    pc_error(id, "BAD_FRAME");
    return;
  }
  if (!fields(rest, key1, key2, &v1, &v2))
  {
    pc_error(id, "BAD_FRAME");
    return;
  }

  int32_t input[2] = {0, 0};
  unsigned axis = 0;
  const char *error = NULL;
  if (kind == JOB_SPEED)
  {
    if (strcmp(v1, "X") != 0 && strcmp(v1, "Y") != 0)
      error = "BAD_FRAME";
    else
    {
      axis = v1[0] == 'Y';
      error = fixed_input(v2, digits, &input[axis]);
      if (!error && (input[axis] < MIN_SPEED || input[axis] > MAX_SPEED))
        error = "RANGE";
    }
  }
  else if (key1 != NULL)
  {
    error = fixed_input(v1, digits, &input[0]);
    if (!error) error = fixed_input(v2, digits, &input[1]);
    if (!error && (kind == JOB_REL || kind == JOB_JOG))
    {
      int32_t limit = kind == JOB_JOG ? 1 : MAX_STEP;
      if (input[0] < -limit || input[0] > limit ||
          input[1] < -limit || input[1] > limit ||
          (input[0] == 0 && input[1] == 0))
        error = "RANGE";
      else if (kind == JOB_JOG)
      {
        input[0] *= JOG_STEP;
        input[1] *= JOG_STEP;
      }
    }
  }
  bool moving = kind == JOB_ABS || kind == JOB_REL || kind == JOB_JOG;
  bool setting = kind == JOB_SPEED || kind == JOB_DEFAULTS;
  if (!error && (s.job.kind != JOB_NONE || s.stop.active))
    error = "BUSY";
  if (!error && ((setting && (!s.identified || s.locked)) ||
      (kind == JOB_GET && (!s.can_read_position || s.dirty)) ||
      (moving && (!s.checked || s.dirty || !s.located || s.locked || s.profile_unconfirmed))))
    error = "NOT_READY";
  if (error)
  {
    pc_error(id, error);
    return;
  }

  if (moving && !pc_reply("ACK %s", id))
  {
    invalidate();
    return;
  }
  memset(&s.job, 0, sizeof(s.job));
  s.job.kind = kind;
  strcpy(s.job.id, id);
  s.job.owner = session;
  s.job.input[0] = input[0];
  s.job.input[1] = input[1];
  s.job.axis = axis;
  s.job.accepted_at = s.job.kept_at = now;
  s.job.verify_at = now;
  if (kind == JOB_CHECK)
  {
    s.identified = false;
    s.can_read_position = false;
    invalidate();
    next(s.dirty ? SYNC : CHECK_NAME, now, 0);
  }
  else if (kind == JOB_STATE)
    read_profile(now);
  else if (setting && (s.dirty || s.status_pending))
    next(SYNC, now, 0); // re-identify and resolve old status before a write
  else
    next(PRE_STATUS, now, 0);
}

/* ASI's returned values may have more digits than the PC wire format. */
static bool space(char c)
{
  return c == ' ' || c == '\t';
}

static const char *skip(const char *p)
{
  while (space(*p)) ++p;
  return p;
}

static bool number(const char *p, const char **end, double *value)
{
  const char *start = p;
  if (*p == '-' || *p == '+') ++p;
  bool any = digit(*p);
  while (digit(*p)) ++p;
  if (*p == '.')
  {
    ++p;
    any = any || digit(*p);
    while (digit(*p)) ++p;
  }
  if (!any)
    return false;
  if (*p == 'e' || *p == 'E')
  {
    ++p;
    if (*p == '-' || *p == '+') ++p;
    if (!digit(*p)) return false;
    while (digit(*p)) ++p;
  }
  char *parsed;
  *value = strtod(start, &parsed);
  *end = p;
  return parsed == p && isfinite(*value);
}

static const char *axis_payload(const char *text)
{
  if (text[0] == ':' && text[1] == 'A' && space(text[2])) return skip(text + 2);
  return *text == ':' ? text + 1 : text;
}

static bool axis_value(const char *p, char axis, const char **end, double *value)
{
  if (*p++ != axis)
    return false;
  p = skip(p);
  if (*p++ != '=')
    return false;
  return number(skip(p), end, value);
}

static bool axis_end(const char *p)
{
  p = skip(p);
  return !*p || strcmp(p, "A") == 0 || strcmp(p, ":A") == 0;
}

static bool axis_reply(const char *text, char axis, double *value)
{
  const char *p;
  return axis_value(axis_payload(text), axis, &p, value) && axis_end(p);
}

static bool axis_pair(const char *text, double value[2])
{
  const char *p = axis_payload(text);
  char first = *p;
  if (first != 'X' && first != 'Y') return false;
  unsigned axis = first == 'Y';
  return axis_value(p, first, &p, &value[axis]) && space(*p) &&
         axis_value(skip(p), axis ? 'X' : 'Y', &p, &value[1U - axis]) && axis_end(p);
}

static bool status_pair(const char *text, double value[2])
{
  if (strncmp(text, ":A", 2) != 0 || !space(text[2])) return false;
  const char *p = skip(text + 2);
  for (unsigned axis = 0; axis < 2U; ++axis)
  {
    if (!digit(*p)) return false;
    unsigned byte = 0;
    for (; digit(*p); ++p)
    {
      byte = byte * 10U + (unsigned)(*p - '0');
      if (byte > UINT8_MAX) return false;
    }
    value[axis] = byte;
    if (!axis && !space(*p)) return false;
    p = skip(p);
  }
  return *p == '\0';
}

static Pair pair_reply(const char *text, double value[2])
{
  if (axis_pair(text, value)) return PAIR_AXES;
  if (status_pair(text, value)) return PAIR_RS;
  return PAIR_NONE;
}

static const char *model_reply(const char *text)
{
  if (strncmp(text, ":A", 2) != 0 || !space(text[2]))
    return NULL;
  const char *p = skip(text + 2);
  if (strncmp(p, "ASI-", 4) != 0 || !p[4] || strlen(p) >= MODEL_SIZE)
    return NULL;
  for (const char *q = p; *q; ++q)
    if (!digit(*q) && !(*q >= 'A' && *q <= 'Z') &&
        !(*q >= 'a' && *q <= 'z') && *q != '-' && *q != '_' && *q != '.')
      return NULL;
  return p;
}

static bool ms2000(const char *model)
{
  size_t n;
  if (strncmp(model, "ASI-MS2000", 10) == 0) n = 10;
  else if (strncmp(model, "ASI-MS-2000", 11) == 0) n = 11;
  else return false;
  return model[n] == '\0' || model[n] == '-';
}

static bool position_value(const char *text, double *value)
{
  const char *end;
  return strncmp(text, ":A", 2) == 0 && space(text[2]) &&
         number(skip(text + 2), &end, value) && !*skip(end);
}

static void next_position(Phase phase, uint32_t now)
{
  s.job.pos_needed = s.job.pos_count = 0U;
  if (phase == PRE_X || phase == FINAL_X) s.job.pos_mask = 0;
  next(phase, now, 0);
}

// If an old untagged WHERE reply is still possible, require more agreeing
// readings of this axis than the number of unresolved earlier requests.
static bool pos_reply(const char *text, unsigned axis, uint32_t now)
{
  double value;
  if (!position_value(text, &value) ||
      value < (double)INT32_MIN || value > (double)INT32_MAX)
    return false;
  int32_t units = (int32_t)round(value);
  if (!s.job.pos_count || units != s.job.pos_match)
  {
    s.job.pos_count = 1U;
    s.job.pos_match = units;
    s.job.pos_min = s.job.pos_max = value;
  }
  else
  {
    ++s.job.pos_count;
    if (value < s.job.pos_min) s.job.pos_min = value;
    if (value > s.job.pos_max) s.job.pos_max = value;
  }
  if (s.job.pos_count < s.job.pos_needed)
    next(s.phase, now, POLL_MS);
  else
  {
    s.job.raw_min[axis] = s.job.pos_min;
    s.job.raw_max[axis] = s.job.pos_max;
    s.job.pos[axis] = units;
    s.job.pos_mask |= 1U << axis;
  }
  return true;
}

static bool speed_units(double value, uint32_t *speed)
{
  double scaled = round(value * 100000.0);
  if (value < 0.0 || !isfinite(scaled) || scaled > (double)UINT32_MAX)
    return false;
  *speed = (uint32_t)scaled;
  return true;
}

static bool speed_reply(const char *text, unsigned axis, uint32_t *speed, double *raw)
{
  return axis_reply(text, axis ? 'Y' : 'X', raw) && speed_units(*raw, speed);
}

static bool rejected(const char *text)
{
  const char *p = text[0] == ':' ? text + 1 : text;
  if (*p != 'N') return false;
  ++p;
  if (*p != '-') return false;
  ++p;
  if (!digit(*p)) return false;
  while (digit(*p)) ++p;
  return *p == '\0';
}

static char status_reply(const char *text)
{
  return (text[0] == 'N' || text[0] == 'B') && text[1] == '\0' ? text[0] : '\0';
}

static const char *halt_token(const char *p)
{
  if (*p == ':') ++p;
  if (strncmp(p, "N-21", 4) == 0) return p + 4;
  if (*p == 'A') return p + 1;
  return NULL;
}

/* Accept a whole line of known HALT tokens and at most one bare status byte.
 * The status may precede or follow a notification; never infer an N from N-21. */
static bool halt_tokens(const char *text, bool *halt, char *status)
{
  *halt = false;
  *status = '\0';
  const char *p = text;
  while (*p)
  {
    const char *end = halt_token(p);
    if (end)
    {
      *halt = true;
      p = end;
    }
    else if (!*status && (*p == 'B' || *p == 'N'))
      *status = *p++;
    else return false;
    p = skip(p);
  }
  return *halt || *status;
}

static bool data_reply(const char *text)
{
  double value, values[2];
  return model_reply(text) != NULL || axis_reply(text, 'X', &value) ||
         axis_reply(text, 'Y', &value) || position_value(text, &value) || pair_reply(text, values);
}

/* Discard only complete leading HALT tokens before an intact data reply.
 * A glued or malformed suffix is not a data reply, nor is a naked ACK. */
static const char *stop_data_reply(const char *text, bool *halt)
{
  if (data_reply(text)) return text;
  const char *p = text, *end;
  while ((end = halt_token(p)) != NULL)
  {
    p = skip(end);
    if (data_reply(p))
    {
      *halt = true;
      return p;
    }
  }
  return text;
}

static Fence clean_fence(void)
{
  if (!(s.lost_fences & FENCE_NAME)) return FENCE_NAME;
  if (!(s.lost_fences & FENCE_X)) return FENCE_X;
  if (!(s.lost_fences & FENCE_Y)) return FENCE_Y;
  return FENCE_NONE;
}

static bool fence_reply(const char *text)
{
  double value;
  if (s.fence == FENCE_NAME)
    return model_reply(text) != NULL;
  return s.fence != FENCE_NONE &&
         axis_reply(text, s.fence == FENCE_X ? 'X' : 'Y', &value);
}

static void discard_reply(const char *text)
{
  double value;
  if (model_reply(text)) s.lost_fences &= ~(unsigned)FENCE_NAME;
  else if (axis_reply(text, 'X', &value)) s.lost_fences &= ~(unsigned)FENCE_X;
  else if (axis_reply(text, 'Y', &value)) s.lost_fences &= ~(unsigned)FENCE_Y;
}

static bool late_during_check(const char *text)
{
  bool halt;
  char status;
  return halt_tokens(text, &halt, &status) || data_reply(text);
}

static void check_done(char status)
{
  char x[24], y[24];
  fixed_text(x, s.job.speed[0], 5);
  fixed_text(y, s.job.speed[1], 5);
  s.dirty = false;
  s.lost_fences = s.status_pending = 0U;
  char line[LINE_SIZE];
  int n = snprintf(line, sizeof(line), "OK %s MODEL=%s XY=%s VX_MM_S=%s VY_MM_S=%s%s",
                   s.job.id, s.job.model, status == 'N' ? "IDLE" : "BUSY", x, y,
                   s.locked ? " MOTION=LOCKED" : "");
  if (n < 0 || n >= (int)sizeof(line))
  {
    // Never truncate a CHECK reply or hide the lock to make the line fit.
    if (owner()) invalidate();
    job_error("BAD_REPLY");
    return;
  }
  if (owner())
  {
    s.checked = true;
    s.can_read_position = true;
    s.located = false;
  }
  pc_reply("%s", line);
  clear_job();
}

static void prepare_move(uint32_t now)
{
  if (!owner() || s.locked)
  {
    job_error("NOT_READY"); // a new HELLO cannot start an unsent old move
    return;
  }
  for (unsigned i = 0; i < 2; ++i)
  {
    double distance, low, high;
    int64_t target;
    if (s.job.kind == JOB_ABS)
    {
      target = s.job.input[i];
      low = high = (double)target;
      distance = fmax(fabs(low - s.job.raw_min[i]), fabs(high - s.job.raw_max[i]));
    }
    else
    {
      target = (int64_t)s.job.pos[i] + s.job.input[i];
      distance = fabs((double)s.job.input[i]);
      low = s.job.raw_min[i] + s.job.input[i];
      high = s.job.raw_max[i] + s.job.input[i];
    }
    if (distance > (s.job.kind == JOB_JOG ? JOG_STEP : MAX_STEP) ||
        low < (double)INT32_MIN || high > (double)INT32_MAX ||
        target < INT32_MIN || target > INT32_MAX)
    {
      job_error("RANGE");
      return;
    }
    s.job.start_pos[i] = s.job.pos[i];
    s.job.target[i] = (int32_t)target;
    s.job.distance[i] = distance;
    if (s.job.start_pos[i] != target) s.job.move_mask |= 1U << i;
  }
  s.job.target_known = true;
  read_profile(now);
}

static bool speed_allowed(double actual)
{
  return actual >= MIN_SPEED / 100000.0 && actual <= MAX_SPEED / 100000.0;
}

static bool speed_matches(double actual, int32_t requested)
{
  // The recorded encoder scale and servo period give one ASI speed step
  // of about 0.000918 mm/s. Allow that step and the report's decimal rounding.
  return fabs(actual - requested / 100000.0) <= SPEED_READBACK_EPS + 1e-12;
}

static bool profile_allowed(void)
{
  for (unsigned i = 0; i < 2U; ++i)
    if (!speed_allowed(s.job.speed_mm[i]) || s.job.accel[i] != DEFAULT_ACCEL)
      return false;
  return true;
}

static bool target_reached(void)
{
  for (unsigned i = 0; i < 2U; ++i)
  {
    int32_t target = s.job.target[i], start = s.job.start_pos[i], actual = s.job.pos[i];
    if (s.job.raw_min[i] < (double)target - TARGET_TOL ||
        s.job.raw_max[i] > (double)target + TARGET_TOL ||
        (target > start && actual <= start) || (target < start && actual >= start))
      return false;
  }
  return true;
}

static void state_speed(char out[24], double actual)
{
  const int64_t lo = 10 * MIN_SPEED, hi = 10 * MAX_SPEED;
  int64_t units = (int64_t)round(actual * 1000000.0);
  // Keep a value outside the permitted range on that side of the wire boundary.
  if (actual > MAX_SPEED / 100000.0 && units == hi) ++units;
  if (actual < MIN_SPEED / 100000.0 && units == lo) --units;
  if (units % 10 == 0) fixed_text(out, units / 10, 5);
  else fixed_text(out, units, 6);
}

static void state_reply(uint32_t now)
{
  char x[24], y[24];
  state_speed(x, s.job.speed_mm[0]);
  state_speed(y, s.job.speed_mm[1]);
  if (!pc_reply("OK %s RS_X=%u RS_Y=%u VX_MM_S=%s VY_MM_S=%s AC_X_MS=%lu AC_Y_MS=%lu",
                s.job.id, (unsigned)s.job.rs[0], (unsigned)s.job.rs[1], x, y,
                (unsigned long)s.job.accel[0], (unsigned long)s.job.accel[1]))
  {
    normal_fail("BAD_REPLY", false, now);
    return;
  }
  s.profile_unconfirmed = false;
  clear_job();
}

static void profile_done(uint32_t now)
{
  bool busy = ((s.job.rs[0] | s.job.rs[1]) & RS_BUSY) != 0U;
  if (s.job.kind == JOB_STATE)
  {
    state_reply(now);
    return;
  }
  if (s.job.kind == JOB_DEFAULTS)
  {
    if (busy) normal_fail("BUSY", false, now);
    else if (!profile_allowed() || !speed_matches(s.job.speed_mm[0], DEFAULT_SPEED) ||
             !speed_matches(s.job.speed_mm[1], DEFAULT_SPEED))
      normal_fail("PROFILE_MISMATCH", false, now);
    else state_reply(now);
    return;
  }

  if (busy) s.job.idle_seen = false;
  unsigned required = s.job.kind == JOB_ABS ? 3U : s.job.move_mask;
  for (unsigned i = 0; i < 2U; ++i)
    if ((required & (1U << i)) && !(s.job.rs[i] & RS_ENABLED))
    {
      normal_fail("AXIS_DISABLED", false, now);
      return;
    }
  if (busy)
  {
    normal_fail("BUSY", false, now);
    return;
  }
  if (!profile_allowed() || (s.job.final_profile &&
      (s.job.before_speed[0] != s.job.speed[0] || s.job.before_speed[1] != s.job.speed[1])))
  {
    normal_fail("PROFILE_MISMATCH", false, now);
    return;
  }
  if (s.job.final_profile)
  {
    if (target_reached()) coordinates("DONE");
    else normal_fail("TARGET_MISMATCH", false, now);
    return;
  }
  if (!owner() || s.locked)
  {
    job_error("NOT_READY");
    return;
  }

  double max_ms = 10000.0;
  for (unsigned i = 0; i < 2U; ++i)
  {
    s.job.before_speed[i] = s.job.speed[i];
    if (s.job.kind != JOB_JOG && (s.job.move_mask & (1U << i)))
    {
      // ASI units -> mm, 1.5x allowance, using this move's unrounded speed.
      double ms = 2000.0 + ceil(0.15 * s.job.distance[i] / s.job.speed_mm[i]);
      if (ms > max_ms) max_ms = ms;
    }
  }
  if (max_ms > 600000.0)
  {
    job_error("RANGE");
    return;
  }
  s.job.move_ms = (uint32_t)max_ms;
  next(s.job.move_mask ? MOVE_SEND : MOVE_STATUS, now, 0);
}

static void profile_response(const double values[2], uint32_t now)
{
  if (!s.job.pair_count || values[0] != s.job.pair_match[0] || values[1] != s.job.pair_match[1])
  {
    s.job.pair_match[0] = values[0];
    s.job.pair_match[1] = values[1];
    s.job.pair_count = 1;
  }
  else ++s.job.pair_count;
  if (s.job.pair_count < s.job.pair_needed)
  {
    next(s.phase, now, POLL_MS);
    return;
  }

  if (s.phase == PROFILE_SPEED)
  {
    for (unsigned i = 0; i < 2U; ++i)
    {
      s.job.speed_mm[i] = values[i];
      if (!speed_units(values[i], &s.job.speed[i]))
      {
        s.job.speed[i] = 0;
        if (s.job.kind == JOB_STATE)
        {
          normal_fail("BAD_REPLY", true, now);
          return;
        }
      }
    }
    s.job.profile_fields |= HAVE_SPEED;
    next_pair(PROFILE_ACCEL, now);
  }
  else if (s.phase == PROFILE_ACCEL)
  {
    for (unsigned i = 0; i < 2U; ++i)
    {
      if (values[i] < 0 || values[i] > UINT32_MAX || floor(values[i]) != values[i])
      {
        normal_fail("BAD_REPLY", true, now);
        return;
      }
      s.job.accel[i] = (uint32_t)values[i];
    }
    s.job.profile_fields |= HAVE_ACCEL;
    next_pair(PROFILE_RS, now);
  }
  else
  {
    s.job.rs[0] = (uint8_t)values[0];
    s.job.rs[1] = (uint8_t)values[1];
    s.job.profile_fields |= HAVE_RS;
    if (s.pair_pending[PAIR_AXES] || s.pair_pending[PAIR_RS]) next(PROFILE_FENCE, now, 0);
    else profile_done(now);
  }
}

static void pre_status(char status, uint32_t now)
{
  if (s.job.kind == JOB_Z)
  {
    s.waiting = false; // the guard's status reply has been consumed
    if (status == 'B')
    {
      s.located = false;
      z_cancel(NULL, "BUSY", false, now);
    }
    else if (!owner() || s.locked || !s.z.referenced)
      z_cancel(NULL, "NOT_READY", true, now);
    else
    {
      next(Z_RUN, now, 0);
      unsigned steps = (unsigned)abs(s.job.input[0]);
      s.job.move_at = now;
      s.job.move_ms = 2U * steps + 1000U; // catch a stalled pulse engine
      s.job.sent_move = z_pulse_start(now);
      z_tick(now);
    }
  }
  else if (status == 'B')
  {
    s.located = false;
    job_error("BUSY");
  }
  else if (s.job.kind == JOB_SPEED)
    next(SPEED_SET, now, 0);
  else if (s.job.kind == JOB_DEFAULTS)
    next(DEFAULT_SPEED_SET, now, 0);
  else
    next_position(PRE_X, now);
}

static void status_checked(char status, uint32_t now)
{
  if (s.job.kind == JOB_CHECK) check_done(status);
  else
  {
    s.dirty = false;
    s.status_pending = 0;
    pre_status(status, now);
  }
}

static void normal_reply(const char *text, Pair pair, const double values[2], uint32_t now)
{
  if (s.phase == SYNC || s.phase == CHECK_LAST_FENCE ||
      s.phase == PRE_FENCE || s.phase == FINAL_FENCE || s.phase == PROFILE_FENCE)
  {
    if (fence_reply(text))
    {
      s.lost_fences = 0U;
      if (s.phase == PRE_FENCE || s.phase == FINAL_FENCE)
      {
        s.pos_pending = 0U;
        if (s.phase == FINAL_FENCE) read_profile(now);
        else if (s.job.kind == JOB_GET) coordinates("OK");
        else prepare_move(now);
      }
      else if (s.phase == CHECK_LAST_FENCE)
        status_checked(s.job.check_status, now);
      else if (s.phase == PROFILE_FENCE)
      {
        s.pair_pending[PAIR_AXES] = s.pair_pending[PAIR_RS] = 0;
        if (s.job.rs_conflict)
        {
          s.job.rs_conflict = false;
          next_pair(PROFILE_RS, now);
        }
        else profile_done(now);
      }
      else
        next(CHECK_NAME, now, 0);
    }
    else
    {
      if (s.phase == PROFILE_FENCE && is_move() && pair == PAIR_RS)
        for (unsigned i = 0; i < 2U; ++i)
          if ((((uint8_t)values[i] ^ s.job.rs[i]) & (RS_ENABLED | RS_BUSY)) != 0U)
            s.job.rs_conflict = true;
      discard_reply(text);
    }
    return;
  }
  if (rejected(text))
  {
    if (s.job.kind == JOB_CHECK && s.dirty &&
        (strcmp(text, ":N-21") == 0 || strcmp(text, "N-21") == 0))
      return;
    if (status_phase(s.phase) && s.status_pending)
      --s.status_pending;
    if (position_phase(s.phase) && s.pos_pending)
      --s.pos_pending;
    normal_fail("ASI_REJECTED", false, now);
    return;
  }

  char status = status_reply(text);
  double value;
  unsigned axis;
  switch (s.phase)
  {
    case CHECK_NAME:
    {
      const char *model = model_reply(text);
      if (!model) break;
      if (!ms2000(model))
      {
        normal_fail("NOT_READY", false, now);
        return;
      }
      strcpy(s.job.model, model);
      next(CHECK_UM_X, now, 0);
      return;
    }
    case CHECK_UM_X: case CHECK_UM_Y:
      axis = s.phase == CHECK_UM_Y;
      if (!axis_reply(text, axis ? 'Y' : 'X', &value)) break;
      if (value != 10000.0)
      {
        normal_fail("NOT_READY", false, now);
        return;
      }
      if (!axis) next(CHECK_UM_Y, now, 0);
      else
      {
        if (owner()) s.identified = true;
        next(s.job.kind == JOB_CHECK ? CHECK_SPEED_X : CHECK_STATUS, now, 0);
      }
      return;
    case CHECK_SPEED_X: case CHECK_SPEED_Y:
      axis = s.phase == CHECK_SPEED_Y;
      if (!speed_reply(text, axis, &s.job.speed[axis], &s.job.speed_mm[axis])) break;
      if (s.job.speed[axis] == 0U)
      {
        normal_fail("BAD_REPLY", false, now);
        return;
      }
      next(axis ? CHECK_STATUS : CHECK_SPEED_Y, now, 0);
      return;
    case CHECK_STATUS:
      if (!status) break;
      if (status == s.job.check_status) ++s.job.status_count;
      else
      {
        s.job.check_status = status;
        s.job.status_count = 1U;
      }
      if (s.job.status_count < s.job.status_needed)
        next(CHECK_STATUS, now, POLL_MS);
      else if (s.job.status_needed > 1U || s.status_pending != 0U)
        next(CHECK_LAST_FENCE, now, 0);
      else
        status_checked(status, now);
      return;
    case PRE_STATUS:
      if (!status) break;
      pre_status(status, now);
      return;
    case PRE_X: case PRE_Y:
      axis = s.phase == PRE_Y;
      if (!pos_reply(text, axis, now)) break;
      if (s.job.pos_count < s.job.pos_needed) return;
      if (!axis) next_position(PRE_Y, now);
      else if (s.pos_pending) next(PRE_FENCE, now, 0);
      else if (s.job.kind == JOB_GET) coordinates("OK");
      else prepare_move(now);
      return;
    case SPEED_SET:
      if (strcmp(text, ":A") != 0) break;
      next(SPEED_GET, now, 0);
      return;
    case SPEED_GET:
    {
      char speed[24];
      axis = s.job.axis;
      if (!axis_reply(text, axis ? 'Y' : 'X', &s.job.speed_mm[axis])) break;
      if (!speed_units(s.job.speed_mm[axis], &s.job.speed[axis]) ||
          !speed_allowed(s.job.speed_mm[axis]) ||
          !speed_matches(s.job.speed_mm[axis], s.job.input[axis]))
      {
        normal_fail("PROFILE_MISMATCH", false, now);
        return;
      }
      fixed_text(speed, s.job.speed[axis], 5);
      if (pc_reply("OK %s AXIS=%c MM_S=%s", s.job.id, axis ? 'Y' : 'X', speed))
        s.profile_unconfirmed = s.job.was_unconfirmed;
      clear_job();
      return;
    }
    case DEFAULT_SPEED_SET:
      if (strcmp(text, ":A") != 0) break;
      next(DEFAULT_ACCEL_SET, now, 0);
      return;
    case DEFAULT_ACCEL_SET:
      if (strcmp(text, ":A") != 0) break;
      read_profile(now);
      return;
    case PROFILE_SPEED: case PROFILE_ACCEL: case PROFILE_RS:
      if (pair != pair_phase(s.phase)) break;
      profile_response(values, now);
      return;
    case MOVE_SEND:
      if (strcmp(text, ":A") != 0) break;
      next(MOVE_STATUS, now, 0);
      return;
    case MOVE_STATUS:
      if (!status) break;
      if (status == 'B') next(MOVE_STATUS, now, POLL_MS);
      else
      {
        s.job.idle_seen = true;
        s.job.final_profile = true;
        s.job.verify_at = now;
        next_position(FINAL_X, now);
      }
      return;
    case FINAL_X: case FINAL_Y:
      axis = s.phase == FINAL_Y;
      if (!pos_reply(text, axis, now)) break;
      if (s.job.pos_count < s.job.pos_needed) return;
      if (!axis) next_position(FINAL_Y, now);
      else if (s.pos_pending) next(FINAL_FENCE, now, 0);
      else read_profile(now);
      return;
    default: break;
  }
  if (s.dirty && (s.job.kind == JOB_CHECK || is_setting() || s.job.kind == JOB_STATE) &&
      late_during_check(text))
  {
    discard_reply(text);
    return;
  }
  normal_fail("BAD_REPLY", true, now);
}

static void stop_reply(const char *text, bool halt, char status, uint32_t now)
{
  if (s.phase == STOP_LAST_FENCE &&
      (status == 'B' || (!status && !halt && !data_reply(text))))
    s.stop.idle_count = 0; // A later busy or corrupt reply vetoes earlier idle proof.

  if (!s.waiting)
  {
    discard_reply(text);
    return;
  }
  if (s.phase == STOP_HALT && halt)
  {
    discard_reply(text); // a HALT prefix may accompany an abandoned data reply
    s.gap_at = now;
    next(STOP_GAP, now, 0);
    return;
  }
  if (s.phase == STOP_FENCE || s.phase == STOP_LAST_FENCE)
  {
    if (fence_reply(text))
    {
      s.lost_fences = 0U;
      if (s.phase == STOP_LAST_FENCE && s.stop.idle_count >= s.stop.needed)
        finish_stop(true, "OK", now);
      else
      {
        s.gap_at = now;
        next(STOP_STATUS_GAP, now, 0);
      }
      return;
    }
  }
  if (s.phase == STOP_STATUS && status)
  {
    if (status == 'B')
      s.stop.idle_count = 0;
    else
      ++s.stop.idle_count;
    if (s.stop.idle_count >= s.stop.needed)
    {
      if (s.stop.needed > 1U || s.status_pending != 0U)
        next(STOP_LAST_FENCE, now, 0);
      else
        finish_stop(true, "OK", now);
    }
    else
      next(STOP_STATUS, now, POLL_MS);
    return;
  }
  discard_reply(text);
}

static void asi_frame(char *line, uint32_t now)
{
  char *text = (char *)skip(line);
  size_t n = strlen(text);
  while (n && space(text[n - 1])) text[--n] = '\0';
  if (!n) return;
  timers(now);

  bool halt = false;
  char status = status_reply(text);
  if (s.stop.active && !halt_tokens(text, &halt, &status))
  {
    halt = false;
    status = '\0';
    text = (char *)stop_data_reply(text, &halt);
  }
  if (status && s.status_pending) --s.status_pending;
  double value;
  bool old_position = s.pos_pending && position_value(text, &value);
  if (old_position) --s.pos_pending;
  double values[2];
  Pair pair = pair_reply(text, values);
  bool pending_pair = pair != PAIR_NONE && s.pair_pending[pair];
  if (pending_pair) --s.pair_pending[pair];
  if (s.stop.active)
    stop_reply(text, halt, status, now);
  else if (s.waiting && s.job.kind != JOB_NONE)
  {
    // Recognize a late reply of another shape without advancing this request.
    if (!(old_position && !position_phase(s.phase)) &&
        !(pending_pair && pair != pair_phase(s.phase) && s.phase != PROFILE_FENCE))
      normal_reply(text, pair, values, now);
  }
  else
    discard_reply(text);
}

static void bad_line(bool asi, uint32_t now)
{
  trace_note(asi ? 'E' : 'H', "BAD_LINE", now);
  if (!asi)
  {
    pc_error("-", "BAD_FRAME");
    z_cancel("LINK_ERROR", NULL, true, now);
  }
  else
  {
    timers(now);
    if (s.stop.active)
    {
      if (s.phase == STOP_LAST_FENCE) s.stop.idle_count = 0;
      return;
    }
    if (s.waiting)
      normal_fail("BAD_REPLY", true, now);
    else
    {
      s.dirty = true;
      invalidate();
      if (s.job.kind != JOB_NONE)
        normal_fail("BAD_REPLY", true, now);
    }
  }
}

static void feed(Line *line, uint8_t byte, bool asi, uint32_t now)
{
  if (byte == '\r' || byte == '\n')
  {
    if (line->drop)
    {
      if (!line->reported) bad_line(asi, now);
    }
    else if (line->len)
    {
      line->text[line->len] = '\0';
      if (asi) asi_frame(line->text, now);
      else pc_frame(line->text, now);
    }
    line->len = 0;
    line->drop = line->reported = false;
  }
  else if (!line->drop)
  {
    if (line->len >= LINE_SIZE - 1U ||
        ((byte < ' ' || byte > '~') && !(asi && byte == '\t')))
      line->drop = true;
    else
      line->text[line->len++] = (char)byte;
  }
}

void xy_pc_byte(uint8_t byte, uint32_t now)
{
  trace.now = now;
  trace_byte('P', byte, now);
  feed(&s.pc, byte, false, now);
}

void xy_asi_byte(uint8_t byte, uint32_t now)
{
  trace.now = now;
  trace_byte('R', byte, now);
  s.asi_last = now;
  feed(&s.asi, byte, true, now);
}

void xy_rx_error(bool asi, uint32_t now)
{
  trace.now = now;
  trace_note(asi ? 'E' : 'H', "RX_LOST", now);
  Line *line = asi ? &s.asi : &s.pc;
  line->len = 0;
  line->drop = line->reported = true;
  if (asi) s.asi_last = now;
  bad_line(asi, now);
}

static void timers(uint32_t now)
{
  z_tick(now);
  if (s.stop.active)
  {
    if (s.phase == STOP_WAIT_Z)
    {
      if (z_pulse_idle() || now - s.stop.started >= STOP_MS)
        finish_stop(s.stop.asi_confirmed, s.stop.asi_why, now);
      return;
    }
    if (now - s.stop.started >= STOP_MS)
      finish_stop(false, "STOP_DEADLINE", now);
    else if (s.waiting && now - s.sent_at >= ASI_MS)
    {
      // A missing HALT notification is not idle evidence. Still try to obtain
      // a fresh fence and status within the original stop deadline.
      if (s.phase == STOP_HALT)
      {
        trace_note('E', "HALT_TIMEOUT", now);
        s.gap_at = now;
        next(STOP_GAP, now, 0);
      }
      else
        finish_stop(false, "REPLY_TIMEOUT", now);
    }
    return;
  }
  if (s.job.kind == JOB_NONE)
    return;
  if (s.job.kind == JOB_CHECK && now - s.job.accepted_at >= CHECK_MS)
  {
    normal_fail("ASI_TIMEOUT", true, now);
    return;
  }
  if ((s.job.kind == JOB_GET || s.job.kind == JOB_STATE || is_setting()) &&
      now - s.job.accepted_at >= GET_MS)
  {
    normal_fail("ASI_TIMEOUT", true, now);
    return;
  }
  if (s.job.kind == JOB_JOG)
  {
    if (now - s.job.accepted_at >= JOG_MS)
      start_stop("JOG_LIMIT", NULL, now);
    else if (now - s.job.kept_at >= KEEP_MS)
      start_stop("KEEP_TIMEOUT", NULL, now);
    if (s.stop.active) return;
  }
  else if (is_move() && ((s.job.sent_move && !s.job.idle_seen) ?
           now - s.job.move_at >= s.job.move_ms : now - s.job.verify_at >= GET_MS))
  {
    normal_fail("ASI_TIMEOUT", true, now);
    return;
  }
  if (s.waiting && now - s.sent_at >= ASI_MS)
    normal_fail("ASI_TIMEOUT", true, now);
}

static bool quiet(uint32_t now)
{
  return now - s.gap_at >= QUIET_MS && now - s.asi_last >= QUIET_MS;
}

static void issue(uint32_t now)
{
  char cmd[64];
  char speed[24];
  const char *text = cmd;
  switch (s.phase)
  {
    case SYNC: case CHECK_LAST_FENCE: case PRE_FENCE: case FINAL_FENCE: case PROFILE_FENCE:
    case STOP_FENCE: case STOP_LAST_FENCE:
      s.fence = clean_fence();
      if (s.fence == FENCE_NONE)
      {
        if (s.stop.active) finish_stop(false, "NO_FENCE", now);
        else normal_fail("ASI_TIMEOUT", false, now);
        return;
      }
      text = s.fence == FENCE_NAME ? "N" : s.fence == FENCE_X ? "UM X?" : "UM Y?";
      break;
    case CHECK_NAME: text = "N"; break;
    case CHECK_UM_X: text = "UM X?"; break;
    case CHECK_UM_Y: text = "UM Y?"; break;
    case CHECK_SPEED_X: text = "S X?"; break;
    case CHECK_SPEED_Y: text = "S Y?"; break;
    case CHECK_STATUS:
      if (!s.job.status_needed)
      {
        if (s.status_pending == UINT_MAX)
        {
          normal_fail("ASI_TIMEOUT", true, now);
          return;
        }
        s.job.status_needed = s.status_pending + 1U;
      }
      /* Fall through: no old status is allowed to prove idle on its own. */
    case PRE_STATUS: case MOVE_STATUS: case STOP_STATUS:
      text = "/";
      if (s.status_pending < UINT_MAX) ++s.status_pending;
      break;
    case PRE_X: case PRE_Y: case FINAL_X: case FINAL_Y:
      if (!s.job.pos_needed)
      {
        if (s.pos_pending == UINT_MAX)
        {
          normal_fail("READBACK_FAILED", true, now);
          return;
        }
        s.job.pos_needed = s.pos_pending + 1U;
      }
      if (s.pos_pending < UINT_MAX) ++s.pos_pending;
      text = (s.phase == PRE_X || s.phase == FINAL_X) ? "W X" : "W Y";
      break;
    case SPEED_SET:
      if (!owner() || s.locked)
      {
        job_error("NOT_READY"); // do not start an unsent old speed write after HELLO
        return;
      }
      s.job.was_unconfirmed = s.profile_unconfirmed;
      s.profile_unconfirmed = true;
      fixed_text(speed, s.job.input[s.job.axis], 5);
      snprintf(cmd, sizeof(cmd), "S %c=%s", s.job.axis ? 'Y' : 'X', speed);
      break;
    case SPEED_GET: text = s.job.axis ? "S Y?" : "S X?"; break;
    case DEFAULT_SPEED_SET: case DEFAULT_ACCEL_SET:
      if (!owner() || s.locked)
      {
        job_error("NOT_READY");
        return;
      }
      s.profile_unconfirmed = true;
      if (s.phase == DEFAULT_SPEED_SET)
      {
        fixed_text(speed, DEFAULT_SPEED, 5);
        snprintf(cmd, sizeof(cmd), "S X=%s Y=%s", speed, speed);
      }
      else snprintf(cmd, sizeof(cmd), "AC X=%u Y=%u", DEFAULT_ACCEL, DEFAULT_ACCEL);
      break;
    case PROFILE_SPEED: case PROFILE_ACCEL: case PROFILE_RS:
    {
      Pair pair = pair_phase(s.phase);
      if (s.pair_pending[pair] == UINT_MAX)
      {
        normal_fail("ASI_TIMEOUT", false, now);
        return;
      }
      if (!s.job.pair_needed) s.job.pair_needed = s.pair_pending[pair] + 1U;
      ++s.pair_pending[pair];
      text = s.phase == PROFILE_SPEED ? "S X? Y?" : s.phase == PROFILE_ACCEL ? "AC X? Y?" : "RS X Y";
      break;
    }
    case MOVE_SEND:
      if (!owner() || s.locked)
      {
        job_error("NOT_READY");
        return;
      }
      if (s.job.kind == JOB_ABS || s.job.move_mask == 3U)
        snprintf(cmd, sizeof(cmd), "%c X=%ld Y=%ld", s.job.kind == JOB_ABS ? 'M' : 'R',
                 (long)s.job.input[0], (long)s.job.input[1]);
      else
      {
        unsigned axis = s.job.move_mask == 2U;
        snprintf(cmd, sizeof(cmd), "R %c=%ld", axis ? 'Y' : 'X', (long)s.job.input[axis]);
      }
      s.job.sent_move = true; // even a partial/failed write may have reached ASI
      s.job.move_at = now;
      s.located = false;
      break;
    case STOP_HALT: text = "\\"; break;
    default: return;
  }
  char wire[66];
  size_t len = strlen(text);
  memcpy(wire, text, len);
  wire[len++] = '\r';
  s.waiting = true;
  s.sent_at = now;
  trace_data('T', wire, len, now);
  if (!xy_write_asi(wire, len))
  {
    trace_note('E', "ASI_TX_FAIL", now);
    if (s.stop.active) finish_stop(false, "ASI_TX", now);
    else normal_fail("ASI_TIMEOUT", true, now);
  }
}

void xy_poll(uint32_t now)
{
  trace.now = now;
  timers(now);
  if (s.waiting || s.phase == IDLE || s.phase == Z_RUN)
    return;
  if (s.phase == STOP_GAP)
  {
    if (!quiet(now)) return;
    next(STOP_FENCE, now, 0);
  }
  else if (s.phase == STOP_STATUS_GAP)
  {
    if (!quiet(now)) return;
    // A preempted "/" may still reply; require more idle replies than old queries.
    if (s.status_pending == UINT_MAX)
    {
      finish_stop(false, "STATUS_OVERFLOW", now);
      return;
    }
    s.stop.needed = s.status_pending + 1U;
    next(STOP_STATUS, now, 0);
  }
  if ((int32_t)(now - s.due) >= 0)
    issue(now);
}

void xy_init(void)
{
  memset(&s, 0, sizeof(s));
  memset(&trace, 0, sizeof(trace));
  memset(diag, 0, sizeof(diag));
  z_pulse_init();
  pc_reply("BOOT V=1");
}
