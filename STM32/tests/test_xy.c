#include "xy.h"
#include "z_fake.h"
#include "z_pulse.h"

#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define S1 "a1b2c3d4e5f60718."
#define S2 "0102030405060708."
#define NAME ":A ASI-MS2000-XYCR-ZAR-USB \r\n"
#define MODEL "ASI-MS2000-XYCR-ZAR-USB"
#define COUNT 2048

static char pc_log[COUNT][132], asi_log[COUNT][132];
static unsigned pc_count, pc_read, asi_count, asi_read;
static uint32_t now;
static bool fail_tx, fail_move_tx, auto_profile, show_pc;
static double fake_speed[2];

static bool capture(char log[][132], unsigned *count, const char *text, size_t len)
{
  assert(*count < COUNT && len < 132);
  memcpy(log[*count], text, len);
  log[*count][len] = '\0';
  ++*count;
  return true;
}

bool xy_write_pc(const char *text, size_t len)
{
  return capture(pc_log, &pc_count, text, len);
}

bool xy_write_asi(const char *text, size_t len)
{
  capture(asi_log, &asi_count, text, len);
  if (fail_tx || (fail_move_tx && (text[0] == 'M' || text[0] == 'R') && text[1] == ' '))
  {
    fail_tx = false;
    fail_move_tx = false;
    return false;
  }
  return true;
}

static void expect(const char *port, char log[][132], unsigned count,
                   unsigned *read, const char *text)
{
  if (*read >= count || strcmp(log[*read], text) != 0)
  {
    fprintf(stderr, "%s: expected '%s', got '%s'\n", port, text,
            *read < count ? log[*read] : "(nothing)");
    assert(false);
  }
  ++*read;
}

static void expect_pc(const char *text)
{
  expect("PC", pc_log, pc_count, &pc_read, text);
  if (show_pc) fputs(pc_log[pc_read - 1U], stdout);
}

static void expect_asi(const char *text)
{
  expect("ASI", asi_log, asi_count, &asi_read, text);
}

static void drained(void)
{
  if (pc_read != pc_count)
    fprintf(stderr, "unexpected PC: %s\n", pc_log[pc_read]);
  if (asi_read != asi_count)
    fprintf(stderr, "unexpected ASI: %s\n", asi_log[asi_read]);
  assert(pc_read == pc_count && asi_read == asi_count);
}

static void raw_pc(const char *text)
{
  for (; *text; ++text) xy_pc_byte((uint8_t)*text, now);
}

static void raw_asi(const char *text)
{
  for (; *text; ++text) xy_asi_byte((uint8_t)*text, now);
}

// Existing UART cases focus on shutdown and framing. The fake stage supplies
// its normal profile there. Profile-specific cases drive every reply explicitly.
static void service_profile(void)
{
  while (auto_profile && asi_read < asi_count)
  {
    const char *cmd = asi_log[asi_read];
    const char *reply;
    char speed[100];
    if (strcmp(cmd, "S X? Y?\r") == 0)
    {
      snprintf(speed, sizeof(speed), ":X=%.9f Y=%.9f A\r", fake_speed[0], fake_speed[1]);
      reply = speed;
    }
    else if (strcmp(cmd, "AC X? Y?\r") == 0) reply = ":X=100 Y=100 A\r";
    else if (strcmp(cmd, "RS X Y\r") == 0) reply = ":A 2 2\r";
    else return;
    ++asi_read;
    raw_asi(reply);
    xy_poll(now);
  }
}

static void send_pc(const char *text)
{
  raw_pc(text);
  xy_poll(now);
  service_profile();
}

static void answer(const char *text)
{
  const char *equal = strchr(text, '=');
  if (auto_profile && equal && equal > text && asi_read)
  {
    const char *cmd = asi_log[asi_read - 1U];
    if (equal[-1] == 'X' && strcmp(cmd, "S X?\r") == 0) fake_speed[0] = strtod(equal + 1, NULL);
    if (equal[-1] == 'Y' && strcmp(cmd, "S Y?\r") == 0) fake_speed[1] = strtod(equal + 1, NULL);
  }
  raw_asi(text);
  xy_poll(now);
  service_profile();
}

static void advance(uint32_t ms)
{
  z_fake_advance_us((uint64_t)ms * 1000U, true);
  now = z_fake_tick();
  xy_poll(now);
  service_profile();
}

static void reset_at(uint32_t tick)
{
  now = tick;
  pc_count = pc_read = asi_count = asi_read = 0;
  fail_tx = fail_move_tx = false;
  auto_profile = true;
  fake_speed[0] = 1.0;
  fake_speed[1] = 2.0;
  xy_init();
  z_fake_set_tick(tick);
  expect_pc("BOOT V=1\r\n");
}

static void handshake(void)
{
  send_pc("HELLO " S1 "0 V=1\r\n");
  expect_pc("OK " S1 "0 V=1 CAPS=XY\r\n");
}

static void check_replies_for(const char *name, const char *speed_x,
                              const char *speed_y, const char *status)
{
  expect_asi("N\r");
  answer(name);
  expect_asi("UM X?\r");
  answer("X=10000.000000 A\r\n");
  expect_asi("UM Y?\r");
  answer(":Y=10000 A\r");
  expect_asi("S X?\r");
  answer(speed_x);
  expect_asi("S Y?\r");
  answer(speed_y);
  expect_asi("/\r");
  answer(status);
}

static void check_replies(void)
{
  check_replies_for(NAME, ":A X=1.000000\r", "Y=2.000000 A\r\n", "N\r\n");
}

static void idle_coords(const char *x, const char *y)
{
  expect_asi("/\r");
  answer("N\r\n");
  expect_asi("W X\r");
  answer(x);
  expect_asi("W Y\r");
  answer(y);
}

static void ready_speed_at(uint32_t tick, bool fast)
{
  reset_at(tick);
  handshake();
  send_pc("CHECK_XY " S1 "1\n");
  if (fast)
  {
    check_replies_for(NAME, "X=8 A\r", "Y=8 A\r", "N\r");
    expect_pc("OK " S1 "1 MODEL=" MODEL " XY=IDLE VX_MM_S=8.00000 VY_MM_S=8.00000\r\n");
  }
  else
  {
    check_replies();
    expect_pc("OK " S1 "1 MODEL=" MODEL " XY=IDLE VX_MM_S=1.00000 VY_MM_S=2.00000\r\n");
  }
  send_pc("GET_XY " S1 "2\r");
  idle_coords(":A 120000.0\r\n", ":A -32500\r\n");
  expect_pc("OK " S1 "2 X_MM=12.0000 Y_MM=-3.2500\r\n");
  drained();
}

static void ready_at(uint32_t tick) { ready_speed_at(tick, false); }

static void pre_move(const char *asi_command)
{
  idle_coords(":A 120000\r\n", ":A -32500\r\n");
  expect_asi(asi_command);
  answer(":A\r\n");
  expect_asi("/\r");
}

static void fresh_stop_status(void)
{
  advance(30);
  expect_asi("N\r");
  answer(NAME);
  advance(30);
  expect_asi("/\r");
}

static void test_normal(void)
{
  ready_at(0);
  send_pc("SET_SPEED " S1 "3 MM_S=1.23456 AXIS=Y\r\n");
  expect_asi("/\r");
  answer("N\r");
  expect_asi("S Y=1.23456\r");
  answer(":A\r\n");
  expect_asi("S Y?\r");
  answer("Y=1.234460 A\r\n");
  expect_pc("OK " S1 "3 AXIS=Y MM_S=1.23446\r\n");

  send_pc("MOVE_ABS " S1 "4 Y_MM=-3.2500 X_MM=12.5000\r\n");
  expect_pc("ACK " S1 "4\r\n");
  pre_move("M X=125000 Y=-32500\r");
  answer("B\r");
  advance(20);
  expect_asi("/\r");
  answer("N\r\n");
  expect_asi("W X\r");
  answer(":A 124997.6\r\n");
  expect_asi("W Y\r");
  drained();
  answer(":A -32501.1\r\n");
  expect_pc("DONE " S1 "4 X_MM=12.4998 Y_MM=-3.2501\r\n");

  send_pc("MOVE_REL " S1 "5 DX_MM=-0.0020 DY_MM=0.0000\r\n");
  expect_pc("ACK " S1 "5\r\n");
  idle_coords(":A 124998\r\n", ":A -32501\r\n");
  expect_asi("R X=-20\r");
  answer(":A\r");
  expect_asi("/\r");
  answer("N\r");
  expect_asi("W X\r");
  answer(":A 124978\r");
  expect_asi("W Y\r");
  answer(":A -32501\r");
  expect_pc("DONE " S1 "5 X_MM=12.4978 Y_MM=-3.2501\r\n");
  send_pc("MOVE_REL " S1 "5 DX_MM=-0.0020 DY_MM=0\r\n");
  handshake(); // same-session HELLO leaves sequence and readiness intact
  send_pc("MOVE_REL " S1 "5 DX_MM=-0.0020 DY_MM=0\r\n");
  drained();
  send_pc("STOP " S1 "6\r");
  expect_asi("\\\r");
  answer(":A\r");
  fresh_stop_status();
  answer("N\r");
  expect_pc("OK " S1 "6 XY=IDLE\r\n"); // DONE was already emitted
  drained();
}

static void test_cancel(void)
{
  ready_at(0);
  send_pc("JOG " S1 "3 DY=1 DX=-1\r\n");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=-50000 Y=50000\r");
  send_pc("MOVE_REL " S1 "4 DX_MM=0.1 DY_MM=0\r\n");
  expect_pc("ERR " S1 "4 CODE=BUSY\r\n");
  send_pc("STOP " S1 "5\r\n");
  expect_asi("\\\r");
  answer("N\r\nN-21:A\r\n:A\r\n"); // old status, glued HALT and a split acknowledgement
  drained();
  fresh_stop_status();
  answer(":A B\r\n");
  advance(20);
  expect_asi("/\r");
  answer(":N-21:AN\r\n");
  expect_pc("CANCELLED " S1 "3 REASON=STOP\r\n");
  expect_pc("OK " S1 "5 XY=IDLE\r\n");
  send_pc("KEEP " S1 "3\r\nSTOP " S1 "5\r\n");
  drained();
  send_pc("GET_XY " S1 "6\r\n");
  idle_coords(":A 119900\r", ":A -32490\r");
  expect_pc("OK " S1 "6 X_MM=11.9900 Y_MM=-3.2490\r\n");
  drained();
}

static void test_readback_failed(void)
{
  ready_at(0);
  send_pc("MOVE_ABS " S1 "3 X_MM=12.5 Y_MM=-3.25\r");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("M X=125000 Y=-32500\r");
  answer("N\r");
  expect_asi("W X\r");
  answer(":A 125000\r");
  expect_asi("W Y\r");
  advance(1000);
  expect_pc("ERR " S1 "3 CODE=READBACK_FAILED\r\n");
  send_pc("MOVE_REL " S1 "4 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ERR " S1 "4 CODE=NOT_READY\r\n");
  drained();

  send_pc("CHECK_XY " S1 "5\r");
  expect_asi("N\r"); // distinct reply fence, not a new WHERE
  answer(":A -9999\r\n"); // the old Y reply
  drained();
  answer(NAME);
  check_replies();
  expect_pc("OK " S1 "5 MODEL=" MODEL " XY=IDLE VX_MM_S=1.00000 VY_MM_S=2.00000\r\n");
  send_pc("GET_XY " S1 "6\r");
  idle_coords(":A 125100\r", ":A -33000\r");
  expect_pc("OK " S1 "6 X_MM=12.5100 Y_MM=-3.3000\r\n");
  drained();
}

static void test_old_idle_unconfirmed(void)
{
  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=1000\r");
  send_pc("STOP " S1 "4\r");
  expect_asi("\\\r");
  answer("N-21:A\r\n");
  fresh_stop_status();
  answer("N\r\n"); // old "/" was still outstanding; cannot confirm against one N
  drained();
  advance(20);
  expect_asi("/\r");
  answer("B\r\n");
  advance(20);
  expect_asi("/\r");
  advance(1000); // no fresh idle proof
  expect_pc("ERR " S1 "3 CODE=STOP_UNCONFIRMED\r\n");
  expect_pc("ERR " S1 "4 CODE=STOP_UNCONFIRMED\r\n");
  send_pc("MOVE_ABS " S1 "5 X_MM=12 Y_MM=-3.25\r");
  expect_pc("ERR " S1 "5 CODE=NOT_READY\r\n");
  drained();
}

static void test_old_idle_confirmed(void)
{
  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=1000\r");
  send_pc("STOP " S1 "4\r");
  expect_asi("\\\r");
  answer(":A\r\n");
  fresh_stop_status();
  answer("N\r\n");
  drained();
  advance(20);
  expect_asi("/\r");
  answer("N\r\n"); // more idle replies than the one possible old status
  expect_asi("N\r"); // flush any outstanding status behind a distinct fence
  answer("N\r\n");
  drained();
  answer(NAME);
  expect_pc("CANCELLED " S1 "3 REASON=STOP\r\n");
  expect_pc("OK " S1 "4 XY=IDLE\r\n");
  drained();
}

static void test_stop_glued_data(void)
{
  const char *replies[] = {":A:A ASI-MS2000-XYCR-ZAR-USB \r\n",
                          "N-21:A:A ASI-MS2000-XYCR-ZAR-USB \r\n"};
  for (unsigned i = 0; i < sizeof(replies) / sizeof(replies[0]); ++i)
  {
    ready_speed_at(0, true);
    send_pc("JOG " S1 "3 DX=1 DY=0\r");
    expect_pc("ACK " S1 "3\r\n");
    pre_move("R X=50000\r");
    answer("B\r");
    send_pc("STOP " S1 "4\r");
    expect_asi("\\\r"); answer(":A\r");
    advance(30); expect_asi("N\r");
    answer("N-210:A:A ASI-MS2000-XYCR-ZAR-USB\r"); // not a HALT token
    drained();
    answer(replies[i]); // intact new identity, with delayed HALT notification(s)
    advance(30); expect_asi("/\r");
    answer("N\r");
    expect_pc("CANCELLED " S1 "3 REASON=STOP\r\n");
    expect_pc("OK " S1 "4 XY=IDLE\r\n");
    send_pc("GET_XY " S1 "5\r");
    idle_coords(":A 120100\r", ":A -32500\r");
    expect_pc("OK " S1 "5 X_MM=12.0100 Y_MM=-3.2500\r\n");
    drained();
  }

  // If the abandoned fence was identity, only a distinct axis response can
  // satisfy the new fence. Strip a notification, not the data payload itself.
  reset_at(0); handshake();
  send_pc("CHECK_XY " S1 "1\r"); expect_asi("N\r");
  send_pc("STOP " S1 "2\r"); expect_asi("\\\r"); answer(":A\r");
  advance(30); expect_asi("UM X?\r");
  answer("N-21:A:A ASI-MS2000-XYCR-ZAR-USB\r");
  drained();
  answer("N-21:A:X=10000 A\r");
  advance(30); expect_asi("/\r"); answer("N\r");
  expect_pc("ERR " S1 "1 CODE=NOT_READY\r\n");
  expect_pc("OK " S1 "2 XY=IDLE\r\n");
  drained();
}

static void test_stop_glued_status(void)
{
  ready_speed_at(0, true);
  send_pc("JOG " S1 "3 DX=1 DY=0\r"); expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=50000\r");
  send_pc("STOP " S1 "4\r"); expect_asi("\\\r");
  answer("B:N-21:A\r\n"); // old busy response BEFORE the glued notifications
  fresh_stop_status();
  answer("N-210:N\r"); // malformed: neither an idle byte nor a valid HALT notification
  answer("N:B\r");     // ambiguous multiple status bytes: never use as idle
  drained();
  answer("N:N-21:A\r\n"); // one complete status byte, then a late notification
  expect_pc("CANCELLED " S1 "3 REASON=STOP\r\n");
  expect_pc("OK " S1 "4 XY=IDLE\r\n");
  drained();
}

static void test_stop_late_busy(void)
{
  for (unsigned scenario = 0; scenario < 3; ++scenario)
  {
    ready_speed_at(0, true);
    send_pc("JOG " S1 "3 DX=1 DY=0\r"); expect_pc("ACK " S1 "3\r\n");
    pre_move("R X=50000\r");
    send_pc("STOP " S1 "4\r"); expect_asi("\\\r"); answer(":A\r");
    fresh_stop_status();
    answer("N\r"); // possible old status
    advance(20); expect_asi("/\r"); answer("N\r");
    expect_asi("N\r"); // final fence, one status still unresolved
    if (scenario == 2)
    {
      xy_rx_error(true, now); // possible loss of a newer B
      answer("\r");
    }
    else answer("B\r"); // a later observation contradicts the idle evidence
    answer(NAME);
    drained(); // the identity fence alone must NOT re-establish idle
    advance(30); expect_asi("/\r");
    if (scenario == 2)
    {
      // RX error kept the unresolved status debt. Need both N and another fence.
      answer("N\r"); advance(20); expect_asi("/\r"); answer("N\r");
      expect_asi("N\r"); answer("N\r"); answer(NAME);
    }
    else if (scenario == 0) answer("N\r");
    else advance(1000);
    if (scenario == 1)
    {
      expect_pc("ERR " S1 "3 CODE=STOP_UNCONFIRMED\r\n");
      expect_pc("ERR " S1 "4 CODE=STOP_UNCONFIRMED\r\n");
    }
    else
    {
      expect_pc("CANCELLED " S1 "3 REASON=STOP\r\n");
      expect_pc("OK " S1 "4 XY=IDLE\r\n");
    }
    drained();
  }
}

static void jog_till_idle(const char *keep)
{
  // At 8 mm/s a nominal 5 mm segment lasts about 625 ms. The fake ASI says
  // B until 640 ms; this is test timing, not actual machinery's settling time.
  for (unsigned elapsed = 20; elapsed <= 640; elapsed += 20)
  {
    answer("B\r");
    advance(20); expect_asi("/\r");
    if (elapsed % 80 == 0) send_pc(keep);
  }
  answer("N\r"); expect_asi("W X\r");
}

static void test_late_position_after_stop(void)
{
  ready_speed_at(0, true);
  send_pc("JOG " S1 "3 DX=1 DY=0\r"); expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=50000\r");
  jog_till_idle("KEEP " S1 "3\r");
  answer(":A 170000\r"); expect_asi("W Y\r");
  send_pc("STOP " S1 "4\r"); expect_asi("\\\r"); answer(":A\r");
  fresh_stop_status(); answer("N\r");
  expect_pc("CANCELLED " S1 "3 REASON=STOP\r\n");
  expect_pc("OK " S1 "4 XY=IDLE\r\n");
  send_pc("GET_XY " S1 "5\r"); expect_asi("/\r");
  answer(":A -32501\r"); // old W Y after the fence, not the new status reply
  drained();
  answer("N\r"); expect_asi("W X\r"); answer(":A 170001\r");
  expect_asi("W Y\r"); answer(":A -32500\r");
  expect_pc("OK " S1 "5 X_MM=17.0001 Y_MM=-3.2500\r\n");
  drained();
}

static void test_jog_release_cycle(void)
{
  ready_speed_at(0, true);
  send_pc("JOG " S1 "3 DX=1 DY=0\r\nSTOP " S1 "4\r\n");
  expect_pc("ACK " S1 "3\r\n"); expect_asi("\\\r"); answer("A\r");
  fresh_stop_status(); answer("N\r");
  expect_pc("CANCELLED " S1 "3 REASON=STOP\r\n"); expect_pc("OK " S1 "4 XY=IDLE\r\n");
  send_pc("GET_XY " S1 "5\r"); idle_coords(":A 120000\r", ":A -32500\r");
  expect_pc("OK " S1 "5 X_MM=12.0000 Y_MM=-3.2500\r\n");

  send_pc("JOG " S1 "6 DX=1 DY=0\r"); expect_pc("ACK " S1 "6\r\n");
  pre_move("R X=50000\r"); answer("B\r");
  advance(20); expect_asi("/\r");
  send_pc("STOP " S1 "7\r"); expect_asi("\\\r"); answer("B\r\nN-21:A\r\n");
  fresh_stop_status(); answer("N\r");
  expect_pc("CANCELLED " S1 "6 REASON=STOP\r\n"); expect_pc("OK " S1 "7 XY=IDLE\r\n");
  send_pc("GET_XY " S1 "8\r"); idle_coords(":A 120100\r", ":A -32500\r");
  expect_pc("OK " S1 "8 X_MM=12.0100 Y_MM=-3.2500\r\n");

  send_pc("JOG " S1 "9 DX=1 DY=0\r"); expect_pc("ACK " S1 "9\r\n");
  idle_coords(":A 120100\r", ":A -32500\r"); expect_asi("R X=50000\r");
  answer(":A\r"); expect_asi("/\r"); jog_till_idle("KEEP " S1 "9\r");
  answer(":A 170100\r"); expect_asi("W Y\r"); answer(":A -32500\r");
  expect_pc("DONE " S1 "9 X_MM=17.0100 Y_MM=-3.2500\r\n");
  // Release after the finite segment is already DONE, not a second terminal.
  send_pc("STOP " S1 "10\r"); expect_asi("\\\r"); answer(":A\r");
  fresh_stop_status(); answer("N\r"); expect_pc("OK " S1 "10 XY=IDLE\r\n");
  send_pc("GET_XY " S1 "11\r"); idle_coords(":A 170100\r", ":A -32500\r");
  expect_pc("OK " S1 "11 X_MM=17.0100 Y_MM=-3.2500\r\n");
  drained();
}

static void test_stop_before_done(void)
{
  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=0.5 DY_MM=0\r");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=5000\r");
  answer("N\r");
  expect_asi("W X\r");
  answer(":A 125000\r");
  expect_asi("W Y\r");
  // The PC frame and final readback are buffered together. PC is serviced first.
  raw_pc("STOP " S1 "4\r\n");
  raw_asi(":A -32500\r\n");
  xy_poll(now);
  expect_asi("\\\r");
  answer(":A\r");
  fresh_stop_status();
  answer("N\r");
  expect_pc("CANCELLED " S1 "3 REASON=STOP\r\n");
  expect_pc("OK " S1 "4 XY=IDLE\r\n");
  drained();
}

static void test_keep_timeout(void)
{
  ready_at(UINT32_MAX - 100U); // timer wrap
  send_pc("JOG " S1 "3 DX=0 DY=-1\r");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("R Y=-50000\r");
  answer("B\r");
  advance(80);
  expect_asi("/\r");
  send_pc("KEEP " S1 "3\r");
  answer("B\r");
  advance(399);
  expect_asi("/\r");
  send_pc("KEEP " S1 "99\r");
  advance(1);
  expect_asi("\\\r");
  answer("B\r\n:N-21\r\n");
  fresh_stop_status();
  answer("N\r");
  expect_pc("CANCELLED " S1 "3 REASON=KEEP_TIMEOUT\r\n");
  drained();
}

static void test_jog_limit(void)
{
  ready_at(0);
  send_pc("JOG " S1 "3 DX=1 DY=1\r\n");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=50000 Y=50000\r");
  for (unsigned elapsed = 0; elapsed < 5000; elapsed += 20)
  {
    if (elapsed != 0 && elapsed % 80 == 0)
      send_pc("KEEP " S1 "3\r\n");
    answer("B\r");
    advance(20);
    if (elapsed + 20 < 5000) expect_asi("/\r");
  }
  expect_asi("\\\r");
  answer(":N-21:A\r");
  fresh_stop_status();
  answer("N\r");
  expect_pc("CANCELLED " S1 "3 REASON=JOG_LIMIT\r\n");
  drained();
}

static void test_reconnect(void)
{
  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=1000\r");
  send_pc("HELLO " S2 "0 V=1\r");
  expect_pc("OK " S2 "0 V=1 CAPS=XY\r\n");
  send_pc("HELLO " S1 "0 V=1\r\nSTOP " S1 "4\r\n");
  drained();
  send_pc("CHECK_XY " S2 "1\r");
  expect_pc("ERR " S2 "1 CODE=BUSY\r\n");
  send_pc("STOP " S2 "2\r");
  expect_asi("\\\r");
  answer("B\r\n:N-21:A\r\n");
  fresh_stop_status();
  answer("N\r");
  expect_pc("CANCELLED " S1 "3 REASON=STOP\r\n");
  expect_pc("OK " S2 "2 XY=IDLE\r\n");
  send_pc("MOVE_REL " S2 "3 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ERR " S2 "3 CODE=NOT_READY\r\n");
  drained();

  ready_at(0);
  send_pc("MOVE_ABS " S1 "3 X_MM=12.2 Y_MM=-3.25\r");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("M X=122000 Y=-32500\r");
  send_pc("HELLO " S2 "0 V=1\r");
  expect_pc("OK " S2 "0 V=1 CAPS=XY\r\n");
  answer("N\r");
  expect_asi("W X\r"); answer(":A 122000\r");
  expect_asi("W Y\r"); answer(":A -32500\r");
  expect_pc("DONE " S1 "3 X_MM=12.2000 Y_MM=-3.2500\r\n");
  send_pc("MOVE_REL " S2 "1 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ERR " S2 "1 CODE=NOT_READY\r\n");
  drained();

  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ACK " S1 "3\r\n");
  send_pc("HELLO " S2 "0 V=1\r");
  expect_pc("OK " S2 "0 V=1 CAPS=XY\r\n");
  idle_coords(":A 120000\r", ":A -32500\r");
  expect_pc("ERR " S1 "3 CODE=NOT_READY\r\n");
  drained(); // an accepted but not yet sent old move cannot start after HELLO
}

static void test_frames_ranges(void)
{
  reset_at(0);
  send_pc("N\r\nHELLO " S1 "0 V=2\r");
  expect_pc("ERR - CODE=BAD_FRAME\r\n");
  expect_pc("ERR " S1 "0 CODE=VERSION\r\n");
  raw_pc("HELLO " S1);
  drained();
  send_pc("0 V=1\r\n");
  expect_pc("OK " S1 "0 V=1 CAPS=XY\r\n");
  send_pc("MOVE_REL " S1 "1 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ERR " S1 "1 CODE=NOT_READY\r\n");
  drained();

  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=1 DX_MM=2\r");
  expect_pc("ERR " S1 "3 CODE=BAD_FRAME\r\n");
  send_pc("MOVE_REL " S1 "4 DX_MM=0.00001 DY_MM=0\r");
  expect_pc("ERR " S1 "4 CODE=BAD_FRAME\r\n");
  send_pc("MOVE_REL " S1 "5 DX_MM=1e-2 DY_MM=0\r");
  expect_pc("ERR " S1 "5 CODE=BAD_FRAME\r\n");
  send_pc("MOVE_REL " S1 "6 DX_MM=0 DY_MM=0\r");
  expect_pc("ERR " S1 "6 CODE=RANGE\r\n");
  send_pc("MOVE_REL " S1 "7 DX_MM=10.0001 DY_MM=0\r");
  expect_pc("ERR " S1 "7 CODE=RANGE\r\n");
  send_pc("MOVE_ABS " S1 "8 X_MM=214748.3648 Y_MM=0\r");
  expect_pc("ERR " S1 "8 CODE=RANGE\r\n");
  send_pc("SET_SPEED " S1 "9 AXIS=X MM_S=0\r");
  expect_pc("ERR " S1 "9 CODE=RANGE\r\n");
  raw_pc("MOVE_REL " S1 "10 DX_MM=0.1 DY_MM=0 ");
  for (unsigned i = 0; i < 128; ++i) xy_pc_byte('x', now);
  send_pc("MOVE_REL " S1 "11 DX_MM=0.1 DY_MM=0\r\n");
  expect_pc("ERR - CODE=BAD_FRAME\r\n");
  raw_pc("MOVE_REL " S1 "11 DX_MM=0.1");
  xy_pc_byte(0, now);
  send_pc(" DY_MM=0\r\n");
  expect_pc("ERR - CODE=BAD_FRAME\r\n");
  drained();
  send_pc("MOVE_ABS " S1 "12 X_MM=22.0000 Y_MM=-3.25\r");
  expect_pc("ACK " S1 "12\r\n");
  idle_coords(":A 119999.75\r", ":A -32500\r");
  expect_pc("ERR " S1 "12 CODE=RANGE\r\n");
  drained();

  send_pc("SET_SPEED " S1 "13 AXIS=X MM_S=0.00001\r");
  expect_asi("/\r"); answer("N\r");
  expect_asi("S X=0.00001\r"); answer(":A\r");
  expect_asi("S X?\r"); answer("X=0.000010 A\r");
  expect_pc("OK " S1 "13 AXIS=X MM_S=0.00001\r\n");
  send_pc("MOVE_REL " S1 "14 DX_MM=0.1000 DY_MM=0\r");
  expect_pc("ACK " S1 "14\r\n");
  idle_coords(":A 120000\r", ":A -32500\r");
  expect_pc("ERR " S1 "14 CODE=RANGE\r\n");
  send_pc("JOG " S1 "15 DX=1 DY=0\r");
  expect_pc("ACK " S1 "15\r\n");
  pre_move("R X=50000\r"); // jog uses its own time bound at very low speed
  drained();
}

static void test_timeout_and_recovery(void)
{
  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ACK " S1 "3\r\n");
  idle_coords(":A 120000\r", ":A -32500\r");
  expect_asi("R X=1000\r");
  advance(1000);
  expect_asi("\\\r");
  send_pc("STOP " S1 "4\r"); // joins an already started error-recovery HALT
  answer(":A\r\n:N-21:A\r\n"); // delayed movement acknowledgement
  fresh_stop_status();
  answer("N\r");
  expect_pc("ERR " S1 "3 CODE=ASI_TIMEOUT\r\n");
  expect_pc("OK " S1 "4 XY=IDLE\r\n");
  drained(); // no movement retransmission

  reset_at(0);
  handshake();
  send_pc("STOP " S1 "1\r");
  expect_asi("\\\r");
  advance(1000);
  fresh_stop_status(); // missing HALT acknowledgement, fresh idle proof still suffices
  answer("N\r");
  expect_pc("OK " S1 "1 XY=IDLE\r\n");
  drained();

  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ACK " S1 "3\r\n");
  expect_asi("/\r"); answer("N\r");
  expect_asi("W X\r"); answer(":A 120000\r");
  expect_asi("W Y\r");
  fail_move_tx = true;
  answer(":A -32500\r");
  expect_asi("R X=1000\r"); // possibly reached ASI despite failed write
  advance(0);
  expect_asi("\\\r");
  answer(":A\r");
  fresh_stop_status();
  answer("N\r");
  expect_pc("ERR " S1 "3 CODE=ASI_TIMEOUT\r\n");
  drained();
}

static void test_check_after_old_status(void)
{
  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=1000\r");
  send_pc("STOP " S1 "4\r");
  expect_asi("\\\r");
  answer(":A\r");
  fresh_stop_status();
  advance(1000); // old status and a newly requested status are both unresolved
  expect_pc("ERR " S1 "3 CODE=STOP_UNCONFIRMED\r\n");
  expect_pc("ERR " S1 "4 CODE=STOP_UNCONFIRMED\r\n");
  send_pc("CHECK_XY " S1 "5\r");
  expect_asi("N\r"); answer(NAME);
  expect_asi("N\r"); answer(NAME);
  expect_asi("UM X?\r"); answer("X=10000 A\r");
  expect_asi("UM Y?\r"); answer("Y=10000 A\r");
  expect_asi("S X?\r"); answer("X=1 A\r");
  expect_asi("S Y?\r"); answer("Y=1 A\r");
  expect_asi("/\r");
  answer("N\r"); // late old idle after the first fence
  drained();
  for (unsigned i = 0; i < 3; ++i)
  {
    advance(20);
    expect_asi("/\r");
    answer("B\r");
  }
  expect_asi("N\r");
  drained();
  answer(NAME);
  expect_pc("OK " S1 "5 MODEL=" MODEL " XY=BUSY VX_MM_S=1.00000 VY_MM_S=1.00000\r\n");
  send_pc("MOVE_REL " S1 "6 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ERR " S1 "6 CODE=NOT_READY\r\n");
  drained();
}

static void test_late_position_after_recheck(void)
{
  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=1000\r");
  answer("N\r");
  expect_asi("W X\r"); answer(":A 121000\r");
  expect_asi("W Y\r");
  advance(1000);
  expect_pc("ERR " S1 "3 CODE=READBACK_FAILED\r\n");
  send_pc("CHECK_XY " S1 "4\r");
  expect_asi("N\r"); answer(NAME);
  check_replies();
  expect_pc("OK " S1 "4 MODEL=" MODEL " XY=IDLE VX_MM_S=1.00000 VY_MM_S=2.00000\r\n");
  send_pc("GET_XY " S1 "5\r");
  expect_asi("/\r"); answer("N\r");

  expect_asi("W X\r");
  answer(":A -32500\r"); // old Y, only now delivered
  drained();
  advance(20); expect_asi("W X\r"); answer(":A 121100\r");
  advance(20); expect_asi("W X\r"); answer(":A 121100.2\r");

  expect_asi("W Y\r");
  answer(":A 121100\r"); // extra X reply cannot substitute for Y
  drained();
  advance(20); expect_asi("W Y\r"); answer(":A -32100\r");
  advance(20); expect_asi("W Y\r"); answer(":A -32099.9\r");
  expect_asi("N\r");
  answer(":A -32100\r"); // drain the residual WHERE reply
  drained();
  answer(NAME);
  expect_pc("OK " S1 "5 X_MM=12.1100 Y_MM=-3.2100\r\n");
  drained();
}

static void test_eight_directions(void)
{
  for (int dx = -1; dx <= 1; ++dx)
  {
    for (int dy = -1; dy <= 1; ++dy)
    {
      if (!dx && !dy) continue;
      ready_at(0);
      char command[100];
      snprintf(command, sizeof(command), "JOG " S1 "3 DX=%d DY=%d\r", dx, dy);
      send_pc(command);
      expect_pc("ACK " S1 "3\r\n");
      if (dx && dy) snprintf(command, sizeof(command), "R X=%d Y=%d\r", dx * 50000, dy * 50000);
      else snprintf(command, sizeof(command), "R %c=%d\r", dx ? 'X' : 'Y', (dx ? dx : dy) * 50000);
      pre_move(command);
      answer("N\r");
      expect_asi("W X\r");
      snprintf(command, sizeof(command), ":A %d\r", 120000 + dx * 50000);
      answer(command);
      expect_asi("W Y\r");
      snprintf(command, sizeof(command), ":A %d\r", -32500 + dy * 50000);
      answer(command);
      snprintf(command, sizeof(command), "DONE " S1 "3 X_MM=%.4f Y_MM=%.4f\r\n",
               12.0 + dx * 5.0, -3.25 + dy * 5.0);
      expect_pc(command);
      drained();
    }
  }
}

static void test_deadlines(void)
{
  ready_at(0);
  send_pc("SET_SPEED " S1 "3 AXIS=X MM_S=0.00001\r");
  expect_asi("/\r"); answer("N\r");
  expect_asi("S X=0.00001\r"); answer(":A\r");
  expect_asi("S X?\r"); answer("X=0.000010 A\r");
  expect_pc("OK " S1 "3 AXIS=X MM_S=0.00001\r\n");
  send_pc("MOVE_REL " S1 "4 DX_MM=0.0040 DY_MM=0\r");
  expect_pc("ACK " S1 "4\r\n");
  idle_coords(":A 120000\r", ":A -32500\r");
  expect_pc("ERR " S1 "4 CODE=RANGE\r\n"); // actual readback exceeds the 600 s estimate
  drained();

  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=1000\r");
  for (unsigned elapsed = 0; elapsed < 10000; elapsed += 20)
  {
    answer("B\r");
    advance(20);
    if (elapsed + 20 < 10000) expect_asi("/\r");
  }
  expect_asi("\\\r");
  answer(":N-21:A\r");
  fresh_stop_status();
  answer("N\r");
  expect_pc("ERR " S1 "3 CODE=ASI_TIMEOUT\r\n");
  drained();

  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=1000\r");
  send_pc("STOP " S1 "4\r");
  expect_asi("\\\r");
  answer("B\r\n:A\r\n");
  fresh_stop_status();
  for (unsigned elapsed = 60; elapsed < 3500; elapsed += 20)
  {
    answer("B\r");
    advance(20);
    if (elapsed + 20 < 3500) expect_asi("/\r");
  }
  expect_pc("ERR " S1 "3 CODE=STOP_UNCONFIRMED\r\n");
  expect_pc("ERR " S1 "4 CODE=STOP_UNCONFIRMED\r\n");
  drained();
}

static void test_preempt_and_validation(void)
{
  ready_at(0);
  // STOP in the same receive batch as an ACKed but unsent move.
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r\nSTOP " S1 "4\r\nSTOP " S1 "5\r\n");
  expect_pc("ACK " S1 "3\r\n");
  expect_asi("\\\r");
  answer(":A\r");
  fresh_stop_status();
  answer("N\r");
  expect_pc("CANCELLED " S1 "3 REASON=STOP\r\n");
  expect_pc("OK " S1 "4 XY=IDLE\r\n");
  expect_pc("OK " S1 "5 XY=IDLE\r\n");
  drained();

  reset_at(0); handshake();
  send_pc("CHECK_XY " S1 "1\r");
  expect_asi("N\r");
  send_pc("STOP " S1 "2\r");
  expect_asi("\\\r");
  answer(":A\r");
  advance(30);
  expect_asi("UM X?\r"); // the abandoned identity query must not be our fence
  answer(NAME);
  drained();
  answer("X=10000 A\r");
  advance(30);
  expect_asi("/\r");
  answer("N\r");
  expect_pc("ERR " S1 "1 CODE=NOT_READY\r\n");
  expect_pc("OK " S1 "2 XY=IDLE\r\n");
  drained();

  reset_at(0); handshake();
  send_pc("CHECK_XY " S1 "1\r");
  expect_asi("N\r"); answer(":A ASI-RM2000\r");
  expect_pc("ERR " S1 "1 CODE=NOT_READY\r\n");
  send_pc("CHECK_XY " S1 "2\r");
  expect_asi("N\r"); answer(NAME);
  expect_asi("UM X?\r"); answer("X=1000 A\r");
  expect_pc("ERR " S1 "2 CODE=NOT_READY\r\n");
  send_pc("CHECK_XY " S1 "3\r");
  expect_asi("N\r"); answer(NAME);
  expect_asi("UM X?\r"); answer("X=10000 A\r");
  expect_asi("UM Y?\r"); answer("Y=10000 A\r");
  expect_asi("S X?\r"); answer("X=0 A\r");
  expect_pc("ERR " S1 "3 CODE=BAD_REPLY\r\n");
  drained();

  ready_at(0);
  raw_pc("MOVE_REL " S1 "3 DX_MM=");
  xy_rx_error(false, now);
  send_pc("0.1 DY_MM=0\r\n");
  expect_pc("ERR - CODE=BAD_FRAME\r\n");
  drained();
  send_pc("GET_XY " S1 "4\r");
  expect_asi("/\r"); answer("N\r");
  expect_asi("W X\r"); answer(":A 125000\r");
  expect_asi("W Y\r"); answer(":A NaN\r");
  expect_pc("ERR " S1 "4 CODE=READBACK_FAILED\r\n");
  drained();
}

static void session_frame(void (*handle)(const char *), unsigned session, uint32_t seq,
                          const char *verb, const char *tail)
{
  char line[132];
  int n = snprintf(line, sizeof(line), "%s %016x.%lu%s\r\n",
                   verb, session, (unsigned long)seq, tail);
  assert(n > 0 && n < (int)sizeof(line));
  handle(line);
}

static void session_hello(unsigned session)
{
  session_frame(send_pc, session, 0, "HELLO", " V=1");
  session_frame(expect_pc, session, 0, "OK", " V=1 CAPS=XY");
}

static void session_check(unsigned session, uint32_t seq, bool busy, const char *suffix)
{
  session_frame(send_pc, session, seq, "CHECK_XY", "");
  check_replies_for(NAME, ":A X=1.000000\r", "Y=2.000000 A\r\n", busy ? "B\r" : "N\r");
  char tail[112];
  int n = snprintf(tail, sizeof(tail), " MODEL=" MODEL " XY=%s VX_MM_S=1.00000 VY_MM_S=2.00000%s",
                   busy ? "BUSY" : "IDLE", suffix);
  assert(n > 0 && n < (int)sizeof(tail));
  session_frame(expect_pc, session, seq, "OK", tail);
}

static void session_get(unsigned session, uint32_t seq)
{
  session_frame(send_pc, session, seq, "GET_XY", "");
  idle_coords(":A 120000\r", ":A -32500\r");
  session_frame(expect_pc, session, seq, "OK", " X_MM=12.0000 Y_MM=-3.2500");
}

static void session_speed(unsigned session, uint32_t seq)
{
  session_frame(send_pc, session, seq, "SET_SPEED", " AXIS=X MM_S=1.25000");
  expect_asi("/\r"); answer("N\r");
  expect_asi("S X=1.25000\r"); answer(":A\r");
  expect_asi("S X?\r"); answer("X=1.249980 A\r");
  session_frame(expect_pc, session, seq, "OK", " AXIS=X MM_S=1.24998");
}

static void session_move(unsigned session, uint32_t seq)
{
  session_frame(send_pc, session, seq, "MOVE_REL", " DX_MM=0.1 DY_MM=0");
  session_frame(expect_pc, session, seq, "ACK", "");
  pre_move("R X=1000\r");
  answer("N\r");
  expect_asi("W X\r"); answer(":A 121000\r");
  expect_asi("W Y\r"); answer(":A -32500\r");
  session_frame(expect_pc, session, seq, "DONE", " X_MM=12.1000 Y_MM=-3.2500");
}

static void session_stop(unsigned session, uint32_t seq)
{
  session_frame(send_pc, session, seq, "STOP", "");
  expect_asi("\\\r"); answer(":A\r");
  fresh_stop_status(); answer("N\r");
  session_frame(expect_pc, session, seq, "OK", " XY=IDLE");
}

static void session_refuse(unsigned session, uint32_t seq, const char *verb, const char *tail)
{
  session_frame(send_pc, session, seq, verb, tail);
  session_frame(expect_pc, session, seq, "ERR", " CODE=NOT_READY");
  drained(); // no ACK or ASI command may escape the lock
}

static void test_session_limit(void)
{
  reset_at(0);
  for (unsigned session = 1; session < 256; ++session)
  {
    session_hello(session);
    session_hello(session); // repeated HELLO must not use another slot
  }
  session_hello(256);
  session_hello(256);
  session_frame(send_pc, 255, 0, "HELLO", " V=1");
  session_frame(send_pc, 255, 1, "MOVE_REL", " DX_MM=0.1 DY_MM=0");
  drained();
  session_check(256, 1, false, "");
  session_get(256, 2);
  session_speed(256, 3);
  session_hello(256);
  session_frame(send_pc, 256, 3, "SET_SPEED", " AXIS=X MM_S=1.25000");
  drained(); // same-session HELLO did not reset the highest request number
  session_move(256, 4);
  session_frame(send_pc, 256, 4, "MOVE_REL", " DX_MM=0.1 DY_MM=0");
  drained();
  session_stop(256, 5);

  // Cross the capacity boundary with an already running 256th-session move.
  session_frame(send_pc, 256, 6, "MOVE_ABS", " X_MM=12.1 Y_MM=-3.25");
  session_frame(expect_pc, 256, 6, "ACK", "");
  pre_move("M X=121000 Y=-32500\r");
  session_hello(257);
  session_frame(send_pc, 256, 0, "HELLO", " V=1");
  session_frame(send_pc, 256, 7, "MOVE_REL", " DX_MM=0.1 DY_MM=0");
  drained();
  session_frame(send_pc, 257, 1, "STOP", ""); // accepted before CHECK_XY
  expect_asi("\\\r"); answer("B\r\n:N-21:A\r\n");
  fresh_stop_status(); answer("N\r");
  session_frame(expect_pc, 256, 6, "CANCELLED", " REASON=STOP");
  session_frame(expect_pc, 257, 1, "OK", " XY=IDLE");

  // Successful CHECK_XY reports the lock without changing other fields.
  session_check(257, 2, false, " MOTION=LOCKED");
  session_get(257, 3);
  session_refuse(257, 4, "MOVE_REL", " DX_MM=0.1 DY_MM=0");
  session_refuse(257, 5, "MOVE_ABS", " X_MM=12.1 Y_MM=-3.25");
  session_refuse(257, 6, "JOG", " DX=1 DY=0");
  session_refuse(257, 7, "SET_SPEED", " AXIS=X MM_S=1.25000");
  session_hello(257);
  session_frame(send_pc, 257, 7, "SET_SPEED", " AXIS=X MM_S=1.25000");
  session_frame(send_pc, 257, 1, "STOP", "");
  drained();
  session_get(257, 8);
  session_stop(257, 9);
  session_check(257, 10, true, " MOTION=LOCKED");
  session_frame(send_pc, 257, 11, "GET_XY", "");
  expect_asi("/\r"); answer("B\r");
  session_frame(expect_pc, 257, 11, "ERR", " CODE=BUSY");
  session_stop(257, 12);
  session_frame(send_pc, 257, 13, "GET_DIAG", " KIND=STOP_FAIL");
  session_frame(expect_pc, 257, 13, "OK", " GEN=0 COUNT=0");
  drained();

  session_hello(258);
  session_frame(send_pc, 1, 0, "HELLO", " V=1");
  session_frame(send_pc, 1, 100, "MOVE_REL", " DX_MM=0.1 DY_MM=0");
  drained();
  session_check(258, 1, false, " MOTION=LOCKED");
  session_get(258, 2);
  session_refuse(258, 3, "MOVE_REL", " DX_MM=0.1 DY_MM=0");
  session_refuse(258, 4, "SET_SPEED", " AXIS=X MM_S=1.25000");
  session_hello(257); // overflow sessions are not stored, but can never unlock movement
  session_check(257, 1, false, " MOTION=LOCKED");
  session_get(257, 2);
  session_refuse(257, 4, "MOVE_REL", " DX_MM=0.1 DY_MM=0");
  session_refuse(257, 7, "SET_SPEED", " AXIS=X MM_S=1.25000");
  session_stop(257, 8);
  drained();

  // Simulated reboot starts a new capacity epoch; readiness still needs CHECK and GET.
  reset_at(0);
  session_hello(1);
  session_refuse(1, 1, "MOVE_REL", " DX_MM=0.1 DY_MM=0");
  session_check(1, 2, false, "");
  session_get(1, 3);
  session_speed(1, 4);
  session_move(1, 5);
  drained();
}

static void test_locked_reply_length(void)
{
  // Both models pass the model check. With maximum wire values and request id,
  // their locked replies have 127 and 128 body bytes, respectively.
  const char *fit = "ASI-MS2000-12345678901234567";
  const char *longer = "ASI-MS2000-123456789012345678";
  const char *speed_x = "X=42949.672950 A\r";
  const char *speed_y = "Y=42949.672950 A\r";
  const char *speed_fields = " XY=IDLE VX_MM_S=42949.67295 VY_MM_S=42949.67295";
  char name[48], tail[112];

  reset_at(0);
  for (unsigned session = 1; session <= 256; ++session)
    session_hello(session);
  // No suffix before locking, including a long but valid identity.
  snprintf(name, sizeof(name), ":A %s\r", longer);
  session_frame(send_pc, 256, UINT32_MAX, "CHECK_XY", "");
  check_replies_for(name, speed_x, speed_y, "N\r");
  snprintf(tail, sizeof(tail), " MODEL=%s%s", longer, speed_fields);
  session_frame(expect_pc, 256, UINT32_MAX, "OK", tail);
  drained();

  session_hello(257);
  snprintf(name, sizeof(name), ":A %s\r", fit);
  session_frame(send_pc, 257, UINT32_MAX - 5U, "CHECK_XY", "");
  check_replies_for(name, speed_x, speed_y, "N\r");
  snprintf(tail, sizeof(tail), " MODEL=%s%s MOTION=LOCKED", fit, speed_fields);
  session_frame(expect_pc, 257, UINT32_MAX - 5U, "OK", tail);
  assert(strlen(pc_log[pc_read - 1]) == 129U); // 127 body bytes + CRLF
  session_get(257, UINT32_MAX - 4U);

  snprintf(name, sizeof(name), ":A %s\r", longer);
  session_frame(send_pc, 257, UINT32_MAX - 3U, "CHECK_XY", "");
  check_replies_for(name, speed_x, speed_y, "N\r");
  session_frame(expect_pc, 257, UINT32_MAX - 3U, "ERR", " CODE=BAD_REPLY");
  session_refuse(257, UINT32_MAX - 2U, "GET_XY", "");
  session_refuse(257, UINT32_MAX - 1U, "MOVE_REL", " DX_MM=0.1 DY_MM=0");
  session_stop(257, UINT32_MAX);
  drained();
}

static void speed_wait_at(unsigned session)
{
  reset_at(0);
  for (unsigned i = 1; i <= session; ++i)
    session_hello(i);
  session_check(session, 1, false, "");
  session_get(session, 2);
  session_frame(send_pc, session, 3, "SET_SPEED", " AXIS=X MM_S=1.25000");
  expect_asi("/\r"); // speed write is not yet sent
}

static void test_speed_session_switch(void)
{
  speed_wait_at(1);
  session_hello(1); // a repeated current HELLO must not interrupt the write
  answer("N\r");
  expect_asi("S X=1.25000\r"); answer(":A\r");
  expect_asi("S X?\r"); answer("X=1.249980 A\r");
  session_frame(expect_pc, 1, 3, "OK", " AXIS=X MM_S=1.24998");
  drained();

  speed_wait_at(1);
  session_hello(2);
  answer("N\r");
  session_frame(expect_pc, 1, 3, "ERR", " CODE=NOT_READY");
  drained();
  session_check(2, 1, false, "");
  session_get(2, 2);
  session_speed(2, 3);
  drained();

  speed_wait_at(256);
  session_hello(256);
  session_hello(257);
  answer("N\r");
  session_frame(expect_pc, 256, 3, "ERR", " CODE=NOT_READY");
  drained(); // the pending speed write must not reach ASI after lock
  session_refuse(257, 1, "GET_XY", "");
  session_check(257, 2, false, " MOTION=LOCKED");
  session_get(257, 3);
  session_refuse(257, 4, "SET_SPEED", " AXIS=X MM_S=1.25000");
  session_stop(257, 5);
  drained();

  // A speed write already sent before HELLO may finish its readback only.
  speed_wait_at(256);
  answer("N\r");
  expect_asi("S X=1.25000\r");
  session_hello(257);
  answer(":A\r");
  expect_asi("S X?\r"); answer("X=1.249980 A\r");
  session_frame(expect_pc, 256, 3, "OK", " AXIS=X MM_S=1.24998");
  session_refuse(257, 1, "GET_XY", "");
  session_frame(send_pc, 257, 2, "CHECK_XY", "");
  check_replies_for(NAME, "X=1.249980 A\r", "Y=2.000000 A\r", "N\r");
  session_frame(expect_pc, 257, 2, "OK", " MODEL=" MODEL " XY=IDLE VX_MM_S=1.24998 VY_MM_S=2.00000 MOTION=LOCKED");
  session_get(257, 3);
  session_refuse(257, 4, "SET_SPEED", " AXIS=X MM_S=1.25000");
  drained();
}

#define Z_SETTINGS " RATE_HZ=1000 PPR=3200 MAX_STEPS=10000 LEASE_MS=400"

static void timer_us(uint64_t us, bool irq, bool poll)
{
  z_fake_advance_us(us, irq);
  now = z_fake_tick();
  if (poll) xy_poll(now);
}

static void ready_z_at(uint32_t tick)
{
  ready_at(tick);
  send_pc("CHECK_Z " S1 "3\r");
  expect_pc("OK " S1 "3 Z=IDLE" Z_SETTINGS " REF=INVALID\r\n");
  send_pc("REF_Z " S1 "4\r");
  expect_pc("OK " S1 "4 REF=VALID TOTAL=0\r\n");
  drained();
}

static void z_pending(unsigned seq, int32_t steps)
{
  char line[80];
  snprintf(line, sizeof(line), "MOVE_Z " S1 "%u STEPS=%ld\r\n", seq, (long)steps);
  send_pc(line);
  snprintf(line, sizeof(line), "ACK " S1 "%u\r\n", seq);
  expect_pc(line);
  expect_asi("/\r");
}

static void z_running(unsigned seq, int32_t steps)
{
  z_pending(seq, steps);
  answer("N\r");
}

static void stop_idle(void)
{
  answer(":A\r");
  fresh_stop_status();
  answer("N\r");
}

static void test_z_normal(void)
{
  ready_at(0);
  send_pc("GET_Z " S1 "3\r");
  expect_pc("OK " S1 "3 Z=IDLE REQ=0 EMITTED=0 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  send_pc("CHECK_Z " S1 "4\r");
  expect_pc("OK " S1 "4 Z=IDLE" Z_SETTINGS " REF=INVALID\r\n");
  send_pc("MOVE_Z " S1 "5 STEPS=1\r");
  expect_pc("ERR " S1 "5 CODE=NOT_READY\r\n");
  send_pc("REF_Z " S1 "6\r");
  expect_pc("OK " S1 "6 REF=VALID TOTAL=0\r\n");
  z_pending(7, 1);
  send_pc("GET_Z " S1 "8\r");
  expect_pc("OK " S1 "8 Z=BUSY REQ=1 EMITTED=0 EXACT=1 REF=VALID TOTAL=0\r\n");
  assert(!z_fake_rises()); // the ASI idle guard has not replied yet
  answer("N\r");
  timer_us(499, true, true);
  assert(!z_fake_rises());
  timer_us(1, true, true);
  assert(z_fake_high() && z_fake_rises() == 1 && !z_fake_negative());
  send_pc("GET_Z " S1 "9\r");
  expect_pc("OK " S1 "9 Z=BUSY REQ=1 EMITTED=0 EXACT=1 REF=VALID TOTAL=0\r\n");
  timer_us(500, true, true);
  expect_pc("DONE " S1 "7 REQ=1 EMITTED=1 EXACT=1 REF=VALID TOTAL=1\r\n");
  send_pc("GET_Z " S1 "10\r");
  expect_pc("OK " S1 "10 Z=IDLE REQ=1 EMITTED=1 EXACT=1 REF=VALID TOTAL=1\r\n");

  z_running(11, -3);
  handshake(); // same-session HELLO cannot restart the sequence or cancel the move
  send_pc("MOVE_Z " S1 "11 STEPS=-3\r");
  send_pc("KEEP_Z " S1 "6\r"); // keep uses the REF_Z ID, not a new sequence
  timer_us(1000, true, true);
  send_pc("GET_Z " S1 "12\r");
  expect_pc("OK " S1 "12 Z=BUSY REQ=-3 EMITTED=-1 EXACT=1 REF=VALID TOTAL=0\r\n");
  timer_us(2000, true, true);
  expect_pc("DONE " S1 "11 REQ=-3 EMITTED=-3 EXACT=1 REF=VALID TOTAL=-2\r\n");
  assert(z_fake_negative() && z_fake_rises() == 4 && z_fake_complete_pulses() == 4 && z_fake_timing_ok());
  send_pc("MOVE_Z " S1 "11 STEPS=-3\r");
  send_pc("GET_Z " S1 "13\r");
  expect_pc("OK " S1 "13 Z=IDLE REQ=-3 EMITTED=-3 EXACT=1 REF=VALID TOTAL=-2\r\n");
  drained();
}

static void test_z_validation(void)
{
  reset_at(0); handshake();
  send_pc("CHECK_Z " S1 "1\r");
  expect_pc("OK " S1 "1 Z=IDLE" Z_SETTINGS " REF=INVALID\r\n");
  send_pc("REF_Z " S1 "2\r"); expect_pc("OK " S1 "2 REF=VALID TOTAL=0\r\n");
  send_pc("MOVE_Z " S1 "3 STEPS=1\r"); expect_pc("ERR " S1 "3 CODE=NOT_READY\r\n");
  drained(); // no ASI qualification in this session

  ready_z_at(0);
  send_pc("MOVE_Z " S1 "5 STEPS=0\r"); expect_pc("ERR " S1 "5 CODE=RANGE\r\n");
  send_pc("MOVE_Z " S1 "6 STEPS=10001\r"); expect_pc("ERR " S1 "6 CODE=RANGE\r\n");
  send_pc("MOVE_Z " S1 "7 STEPS=-10001\r"); expect_pc("ERR " S1 "7 CODE=RANGE\r\n");
  send_pc("MOVE_Z " S1 "8 STEPS=1.0\r"); expect_pc("ERR " S1 "8 CODE=BAD_FRAME\r\n");
  send_pc("MOVE_Z " S1 "9 STEPS=1 STEPS=2\r"); expect_pc("ERR " S1 "9 CODE=BAD_FRAME\r\n");
  send_pc("MOVE_Z " S1 "10 STEPS=2147483648\r"); expect_pc("ERR " S1 "10 CODE=RANGE\r\n");
  send_pc("MOVE_Z " S1 "11 STEPS=-2147483648\r"); expect_pc("ERR " S1 "11 CODE=RANGE\r\n");
  send_pc("MOVE_Z " S1 "12 DIR=1\r"); expect_pc("ERR " S1 "12 CODE=BAD_FRAME\r\n");
  assert(!z_fake_rises());
  drained();

  z_pending(13, 10000);
  answer("B\r"); // a real ASI busy reply prohibits the first pulse
  expect_pc("ERR " S1 "13 CODE=BUSY REQ=10000 EMITTED=0 EXACT=1 REF=VALID TOTAL=0\r\n");
  send_pc("GET_Z " S1 "14\r");
  expect_pc("OK " S1 "14 Z=IDLE REQ=10000 EMITTED=0 EXACT=1 REF=VALID TOTAL=0\r\n");
  assert(!z_fake_rises());
  drained();

  z_pending(15, 2);
  for (unsigned i = 0; i < 9; ++i)
  {
    advance(100);
    send_pc("KEEP_Z " S1 "4\r");
  }
  advance(100); // ASI status query timed out while Z link heartbeat remained valid
  expect_pc("ERR " S1 "15 CODE=ASI_TIMEOUT REQ=2 EMITTED=0 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  assert(!z_fake_rises());
  drained();
}

static void test_z_stop(void)
{
  ready_z_at(0);
  send_pc("MOVE_Z " S1 "5 STEPS=5\r\nSTOP " S1 "6\r\n");
  expect_pc("ACK " S1 "5\r\n");
  expect_pc("CANCELLED " S1 "5 REASON=STOP REQ=5 EMITTED=0 EXACT=1 REF=VALID TOTAL=0\r\n");
  expect_asi("\\\r"); // STOP before even the idle guard was dispatched
  stop_idle();
  expect_pc("OK " S1 "6 XY=IDLE\r\n");
  assert(!z_fake_rises());
  drained();

  ready_z_at(0);
  z_pending(5, 5);
  send_pc("STOP " S1 "6\r");
  expect_pc("CANCELLED " S1 "5 REASON=STOP REQ=5 EMITTED=0 EXACT=1 REF=VALID TOTAL=0\r\n");
  expect_asi("\\\r");
  answer("B\r\n:N-21:A\r\n"); // consume the old guard and the HALT notification
  fresh_stop_status(); answer("N\r");
  expect_pc("OK " S1 "6 XY=IDLE\r\n");
  assert(!z_fake_rises());
  drained();

  ready_z_at(0);
  z_running(5, -4);
  timer_us(1750, true, true);
  assert(z_fake_high());
  send_pc("STOP " S1 "6\r");
  expect_asi("\\\r");
  assert(z_pulse_read().state == Z_STOPPING && z_fake_high());
  stop_idle();
  expect_pc("CANCELLED " S1 "5 REASON=STOP REQ=-4 EMITTED=-2 EXACT=1 REF=VALID TOTAL=-2\r\n");
  expect_pc("OK " S1 "6 XY=IDLE\r\n");
  assert(z_fake_rises() == 2 && z_fake_complete_pulses() == 2 && z_fake_timing_ok());
  drained();

  ready_z_at(0);
  z_running(5, 1);
  timer_us(1000, false, false); // last pulse finished with its IRQ still pending
  send_pc("STOP " S1 "6\r");
  expect_pc("DONE " S1 "5 REQ=1 EMITTED=1 EXACT=1 REF=VALID TOTAL=1\r\n");
  expect_asi("\\\r");
  z_fake_service_irq();
  stop_idle();
  expect_pc("OK " S1 "6 XY=IDLE\r\n");
  assert(z_fake_rises() == 1);
  drained();
}

static void test_z_stop_asi_failure(void)
{
  ready_z_at(0);
  z_running(5, 4);
  timer_us(500, true, true);
  fail_tx = true;
  send_pc("STOP " S1 "6\r");
  expect_asi("\\\r");
  assert(z_fake_high() && z_pulse_read().state == Z_STOPPING); // do not cut it short
  drained();
  timer_us(500, true, true);
  expect_pc("CANCELLED " S1 "5 REASON=STOP REQ=4 EMITTED=1 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  expect_pc("ERR " S1 "6 CODE=STOP_UNCONFIRMED\r\n");
  assert(z_fake_rises() == 1 && z_fake_complete_pulses() == 1 && z_fake_timing_ok() && z_pulse_idle());
  send_pc("GET_Z " S1 "7\r");
  expect_pc("OK " S1 "7 Z=IDLE REQ=4 EMITTED=1 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  drained();
}

static void test_z_loss_and_fault(void)
{
  ready_z_at(UINT32_MAX - 100U);
  advance(399);
  send_pc("KEEP_Z " S1 "3\r"); // wrong reference ID
  advance(1);
  send_pc("KEEP_Z " S1 "4\r"); // too late; cannot revive expired reference
  send_pc("GET_Z " S1 "5\r");
  expect_pc("OK " S1 "5 Z=IDLE REQ=0 EMITTED=0 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  send_pc("MOVE_Z " S1 "6 STEPS=1\r"); expect_pc("ERR " S1 "6 CODE=NOT_READY\r\n");
  send_pc("REF_Z " S1 "7\r"); expect_pc("OK " S1 "7 REF=VALID TOTAL=0\r\n");
  drained();

  ready_z_at(0);
  z_running(5, 1000);
  advance(80); send_pc("KEEP_Z " S1 "4\r");
  advance(400);
  expect_pc("CANCELLED " S1 "5 REASON=KEEP_TIMEOUT REQ=1000 EMITTED=480 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  send_pc("KEEP_Z " S1 "4\r");
  send_pc("MOVE_Z " S1 "6 STEPS=1\r"); expect_pc("ERR " S1 "6 CODE=NOT_READY\r\n");
  advance(1000);
  assert(z_fake_rises() == 480);
  drained();

  ready_z_at(0);
  z_running(5, 10);
  timer_us(1500, true, true);
  xy_rx_error(false, now);
  expect_pc("ERR - CODE=BAD_FRAME\r\n");
  timer_us(500, true, true);
  expect_pc("CANCELLED " S1 "5 REASON=LINK_ERROR REQ=10 EMITTED=2 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  send_pc("\r\nGET_Z " S1 "6\r");
  expect_pc("OK " S1 "6 Z=IDLE REQ=10 EMITTED=2 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  assert(z_fake_rises() == 2);
  drained();

  ready_z_at(0);
  z_running(5, 3);
  advance(1); z_fake_bad_completion(); advance(1);
  expect_pc("ERR " S1 "5 CODE=Z_PULSE_UNKNOWN REQ=3 EMITTED=1 EXACT=0 REF=INVALID TOTAL=UNKNOWN\r\n");
  send_pc("GET_Z " S1 "6\r");
  expect_pc("OK " S1 "6 Z=FAULT REQ=3 EMITTED=1 EXACT=0 REF=INVALID TOTAL=UNKNOWN\r\n");
  send_pc("REF_Z " S1 "7\r"); expect_pc("ERR " S1 "7 CODE=NOT_READY\r\n");
  send_pc("STOP " S1 "8\r"); expect_asi("\\\r"); stop_idle();
  expect_pc("OK " S1 "8 XY=IDLE\r\n"); // stopped output, not a confirmation of the lost pulse count
  assert(z_fake_rises() == 2 && z_pulse_idle());
  drained();

  ready_z_at(0);
  z_running(5, 10); timer_us(500, true, true);
  reset_at(42); // simulated MCU reboot invalidates reference and does not restart the timer
  send_pc("MOVE_Z " S1 "5 STEPS=10\r");
  send_pc("HELLO " S2 "0 V=1\r"); expect_pc("OK " S2 "0 V=1 CAPS=XY\r\n");
  send_pc("GET_Z " S2 "1\r");
  expect_pc("OK " S2 "1 Z=IDLE REQ=0 EMITTED=0 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  assert(!z_fake_rises());
  drained();
}

static void test_z_session(void)
{
  ready_z_at(0);
  z_pending(5, 8);
  send_pc("HELLO " S2 "0 V=1\r");
  expect_pc("ERR " S1 "5 CODE=Z_SESSION_CHANGED\r\n");
  expect_pc("OK " S2 "0 V=1 CAPS=XY\r\n");
  answer("N\r"); // old guard cannot start the retired move
  send_pc("GET_Z " S2 "1\r");
  expect_pc("OK " S2 "1 Z=IDLE REQ=8 EMITTED=0 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  assert(!z_fake_rises());
  drained();

  ready_z_at(0);
  z_running(5, 8);
  timer_us(500, true, true);
  send_pc("HELLO " S2 "0 V=1\r"); expect_pc("OK " S2 "0 V=1 CAPS=XY\r\n");
  send_pc("HELLO " S1 "0 V=1\r\nKEEP_Z " S1 "4\r\nMOVE_Z " S1 "6 STEPS=8\r\n");
  timer_us(500, true, true);
  expect_pc("ERR " S1 "5 CODE=Z_SESSION_CHANGED\r\n"); // old-client-compatible envelope
  send_pc("GET_Z " S2 "1\r");
  expect_pc("OK " S2 "1 Z=IDLE REQ=8 EMITTED=1 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  send_pc("CHECK_Z " S2 "2\r"); expect_pc("OK " S2 "2 Z=IDLE" Z_SETTINGS " REF=INVALID\r\n");
  send_pc("MOVE_Z " S2 "3 STEPS=1\r"); expect_pc("ERR " S2 "3 CODE=NOT_READY\r\n");
  assert(z_fake_rises() == 1);
  drained();
}

static void test_z_locked(void)
{
  reset_at(0);
  for (unsigned i = 1; i <= 256; ++i) session_hello(i);
  session_check(256, 1, false, "");
  session_get(256, 2);
  session_frame(send_pc, 256, 3, "CHECK_Z", "");
  session_frame(expect_pc, 256, 3, "OK", " Z=IDLE" Z_SETTINGS " REF=INVALID");
  session_frame(send_pc, 256, 4, "REF_Z", "");
  session_frame(expect_pc, 256, 4, "OK", " REF=VALID TOTAL=0");
  session_frame(send_pc, 256, 5, "MOVE_Z", " STEPS=4");
  session_frame(expect_pc, 256, 5, "ACK", "");
  expect_asi("/\r"); answer("N\r");
  timer_us(500, true, true);
  session_hello(257);
  timer_us(500, true, true);
  session_frame(expect_pc, 256, 5, "ERR", " CODE=Z_SESSION_CHANGED");
  session_frame(send_pc, 257, 1, "CHECK_Z", "");
  session_frame(expect_pc, 257, 1, "OK", " Z=IDLE" Z_SETTINGS " REF=INVALID MOTION=LOCKED");
  session_frame(send_pc, 257, 2, "GET_Z", "");
  session_frame(expect_pc, 257, 2, "OK", " Z=IDLE REQ=4 EMITTED=1 EXACT=1 REF=INVALID TOTAL=UNKNOWN");
  session_refuse(257, 3, "REF_Z", "");
  session_refuse(257, 4, "MOVE_Z", " STEPS=5");
  session_hello(257);
  session_stop(257, 5);
  assert(z_fake_rises() == 1 && z_pulse_idle());
  drained();
}

static void test_xyz_exclusion(void)
{
  ready_z_at(0);
  z_running(5, 100);
  send_pc("MOVE_REL " S1 "6 DX_MM=0.1 DY_MM=0\r"); expect_pc("ERR " S1 "6 CODE=BUSY\r\n");
  send_pc("SET_SPEED " S1 "7 AXIS=X MM_S=1\r"); expect_pc("ERR " S1 "7 CODE=BUSY\r\n");
  send_pc("CHECK_XY " S1 "8\r"); expect_pc("ERR " S1 "8 CODE=BUSY\r\n");
  send_pc("GET_XY " S1 "9\r"); expect_pc("ERR " S1 "9 CODE=BUSY\r\n");
  send_pc("REF_Z " S1 "10\r"); expect_pc("ERR " S1 "10 CODE=BUSY\r\n");
  drained(); // no additional ASI command from an overlapping motion/query
  advance(100);
  expect_pc("DONE " S1 "5 REQ=100 EMITTED=100 EXACT=1 REF=VALID TOTAL=100\r\n");

  send_pc("MOVE_REL " S1 "11 DX_MM=0.1 DY_MM=0\r"); expect_pc("ACK " S1 "11\r\n");
  pre_move("R X=1000\r");
  send_pc("MOVE_Z " S1 "12 STEPS=1\r"); expect_pc("ERR " S1 "12 CODE=BUSY\r\n");
  send_pc("GET_Z " S1 "13\r");
  expect_pc("OK " S1 "13 Z=IDLE REQ=100 EMITTED=100 EXACT=1 REF=VALID TOTAL=100\r\n");
  answer("N\r");
  expect_asi("W X\r"); answer(":A 121000\r");
  expect_asi("W Y\r"); answer(":A -32500\r");
  expect_pc("DONE " S1 "11 X_MM=12.1000 Y_MM=-3.2500\r\n");
  assert(z_fake_rises() == 100);
  drained();
}

static void test_z_long_move(void)
{
  ready_z_at(0);
  z_running(5, -10000);
  for (unsigned i = 0; i < 125; ++i)
  {
    advance(80);
    send_pc("KEEP_Z " S1 "4\r");
  }
  expect_pc("DONE " S1 "5 REQ=-10000 EMITTED=-10000 EXACT=1 REF=VALID TOTAL=-10000\r\n");
  assert(z_fake_rises() == 10000 && z_fake_complete_pulses() == 10000 && z_fake_timing_ok());
  send_pc("STOP " S1 "6\r"); expect_asi("\\\r"); stop_idle();
  expect_pc("OK " S1 "6 XY=IDLE\r\n");
  assert(z_fake_rises() == 10000);
  drained();
}

typedef struct
{
  unsigned long gen, tick;
  unsigned count, phase, z_idle, z_state;
  char why[32], asi;
} DiagReply;

typedef struct
{
  char bytes[9][1921]; // 96 entries * 20 bytes per entry, plus terminator
  unsigned used[9], wide_index;
} TraceView;

static const char kinds[] = "RTPOWMEHG";
static bool show_diag;

static const char *take_pc(void)
{
  assert(pc_read < pc_count);
  const char *line = pc_log[pc_read++];
  assert(strlen(line) <= 129); // 127-byte body, CRLF
  if (show_diag) fputs(line, stdout);
  return line;
}

static DiagReply get_diag(const char *session, uint32_t *seq, const char *kind)
{
  char id[28], cmd[132], actual[28], no_record[132];
  DiagReply d = {0};
  snprintf(id, sizeof(id), "%s%lu", session, (unsigned long)++(*seq));
  snprintf(cmd, sizeof(cmd), "GET_DIAG %s KIND=%s\r", id, kind);
  send_pc(cmd);
  const char *line = take_pc();
  snprintf(no_record, sizeof(no_record), "OK %s GEN=0 COUNT=0\r\n", id);
  if (strcmp(line, no_record) != 0)
  {
    assert(sscanf(line, "OK %27s GEN=%lu COUNT=%u WHY=%31s PH=%u T_MS=%lu ASI=%c Z=%u ZS=%u",
                  actual, &d.gen, &d.count, d.why, &d.phase, &d.tick,
                  &d.asi, &d.z_idle, &d.z_state) == 9);
    assert(strcmp(actual, id) == 0 && d.gen && d.count > 0 && d.count <= 96 && d.phase <= 33);
  }
  drained(); // there must be no extra PC lines or any ASI command
  return d;
}

static unsigned hex_digit(char c)
{
  if (c >= '0' && c <= '9') return (unsigned)(c - '0');
  assert(c >= 'A' && c <= 'F');
  return (unsigned)(c - 'A' + 10);
}

static void trace_item(const char *session, uint32_t *seq, DiagReply d, unsigned index, TraceView *v)
{
  char id[28], actual[28], cmd[132], hex[41], kind;
  unsigned long gen, idx, tick;
  unsigned phase;
  snprintf(id, sizeof(id), "%s%lu", session, (unsigned long)++(*seq));
  snprintf(cmd, sizeof(cmd), "GET_TRACE %s GEN=%lu INDEX=%u\r", id, d.gen, index);
  send_pc(cmd);
  const char *line = take_pc();
  assert(sscanf(line, "OK %27s GEN=%lu INDEX=%lu T_MS=%lu PH=%u K=%c HEX=%40s",
                actual, &gen, &idx, &tick, &phase, &kind, hex) == 7);
  assert(strcmp(actual, id) == 0 && gen == d.gen && idx == index && phase <= 33);
  size_t n = strlen(hex);
  assert(n && n % 2U == 0U && n <= 40U);
  const char *found = strchr(kinds, kind);
  assert(found != NULL);
  unsigned k = (unsigned)(found - kinds);
  assert(v->used[k] + n / 2U <= 1920U);
  for (unsigned i = 0; i < n; i += 2U)
    v->bytes[k][v->used[k]++] = (char)((hex_digit(hex[i]) << 4) | hex_digit(hex[i + 1U]));
  if (n == 40U && tick > 4000000000UL) v->wide_index = index;
  drained();
}

static void get_trace(const char *session, uint32_t *seq, DiagReply d, TraceView *v)
{
  memset(v, 0, sizeof(*v));
  v->wide_index = UINT_MAX;
  for (unsigned i = 0; i < d.count; ++i) trace_item(session, seq, d, i, v);
}

static void need_bytes(const TraceView *v, char kind, const char *bytes)
{
  const char *found = strchr(kinds, kind);
  assert(found != NULL);
  unsigned k = (unsigned)(found - kinds);
  size_t n = strlen(bytes);
  for (unsigned i = 0; i + n <= v->used[k]; ++i)
    if (memcmp(v->bytes[k] + i, bytes, n) == 0) return;
  fprintf(stderr, "trace lacks K=%c: '%s'\n", kind, bytes);
  assert(false);
}

static void expect_diag(DiagReply d, const char *why, unsigned phase, char asi, unsigned z_idle)
{
  assert(d.gen && strcmp(d.why, why) == 0 && d.phase == phase && d.asi == asi && d.z_idle == z_idle);
}

static void test_stop_diag_recovery(void)
{
  TraceView v;
  ready_speed_at(0, true);
  uint32_t seq = 2;
  assert(!get_diag(S1, &seq, "STOP_FAIL").gen);
  send_pc("JOG " S1 "4 DX=1 DY=0\r"); expect_pc("ACK " S1 "4\r\n");
  pre_move("R X=50000\r"); answer("B\r\n");
  send_pc("GET_DIAG " S1 "5 KIND=STOP_FAIL\r");
  expect_pc("ERR " S1 "5 CODE=BUSY\r\n");
  send_pc("STOP " S1 "6\r"); expect_asi("\\\r"); answer("N-21:A\r\n");
  advance(30); expect_asi("N\r");
  raw_asi(":A:A ASI-M");
  advance(1);
  xy_asi_byte(1U, now); raw_asi("S2000"); // original bytes plus a non-printable byte, no CR/LF
  advance(999);
  expect_pc("ERR " S1 "4 CODE=STOP_UNCONFIRMED\r\n");
  expect_pc("ERR " S1 "6 CODE=STOP_UNCONFIRMED\r\n");
  send_pc("MOVE_REL " S1 "7 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ERR " S1 "7 CODE=NOT_READY\r\n");
  drained();

  // Recover normally before asking for the diagnostic. The partial ASI frame
  // is eventually terminated; switching host sessions must not erase evidence.
  answer("\r");
  send_pc("HELLO " S2 "0 V=1\r"); expect_pc("OK " S2 "0 V=1 CAPS=XY\r\n");
  send_pc("CHECK_XY " S2 "1\r"); expect_asi("UM X?\r"); answer("X=10000 A\r");
  check_replies_for(NAME, "X=12 A\r", "Y=12 A\r", "N\r");
  expect_pc("OK " S2 "1 MODEL=" MODEL " XY=IDLE VX_MM_S=12.00000 VY_MM_S=12.00000\r\n");
  send_pc("GET_XY " S2 "2\r"); idle_coords(":A 120101\r", ":A -32500\r");
  expect_pc("OK " S2 "2 X_MM=12.0101 Y_MM=-3.2500\r\n");

  seq = 2;
  DiagReply d = get_diag(S2, &seq, "STOP_FAIL");
  expect_diag(d, "REPLY_TIMEOUT", 23, '0', 1);
  assert(d.tick == 1030 && d.z_state == Z_IDLE && d.gen == 1U);
  get_trace(S2, &seq, d, &v);
  need_bytes(&v, 'T', "\\\rN\r");
  need_bytes(&v, 'R', "N-21:A\r\n:A:A ASI-M\x01" "S2000");
  need_bytes(&v, 'P', "STOP " S1 "6\r");
  need_bytes(&v, 'M', "JOB=" S1 "4 STOP=" S1 "6 STOPS=1 ORIGIN=16 START=0\n");
  need_bytes(&v, 'O', "ERR " S1 "6 CODE=STOP_UNCONFIRMED\r\n");

  char cmd[132], reply[132];
  snprintf(cmd, sizeof(cmd), "STOP " S2 "%lu\r", (unsigned long)++seq);
  send_pc(cmd); expect_asi("\\\r"); answer(":A\r"); fresh_stop_status(); answer("N\r");
  snprintf(reply, sizeof(reply), "OK " S2 "%lu XY=IDLE\r\n", (unsigned long)seq);
  expect_pc(reply);
  DiagReply latest = get_diag(S2, &seq, "STOP");
  expect_diag(latest, "OK", 25, '1', 1); assert(latest.gen != d.gen);
  assert(get_diag(S2, &seq, "STOP_FAIL").gen == d.gen); // a successful STOP never erases the failure
  memset(&v, 0, sizeof(v)); trace_item(S2, &seq, d, d.count - 1U, &v);

  snprintf(cmd, sizeof(cmd), "GET_TRACE " S2 "%lu GEN=%lu INDEX=999\r", (unsigned long)++seq, d.gen);
  send_pc(cmd); snprintf(reply, sizeof(reply), "ERR " S2 "%lu CODE=RANGE\r\n", (unsigned long)seq); expect_pc(reply);
  snprintf(cmd, sizeof(cmd), "GET_TRACE " S2 "%lu GEN=4294967296 INDEX=0\r", (unsigned long)++seq);
  send_pc(cmd); snprintf(reply, sizeof(reply), "ERR " S2 "%lu CODE=BAD_FRAME\r\n", (unsigned long)seq); expect_pc(reply);
  snprintf(cmd, sizeof(cmd), "GET_TRACE " S2 "%lu GEN=999 INDEX=0\r", (unsigned long)++seq);
  send_pc(cmd); snprintf(reply, sizeof(reply), "ERR " S2 "%lu CODE=NOT_READY\r\n", (unsigned long)seq); expect_pc(reply);
  send_pc(cmd); // duplicate request number
  send_pc("GET_DIAG " S1 "99 KIND=STOP_FAIL\r"); // retired session
  drained();
  reset_at(0); handshake(); seq = 0;
  assert(!get_diag(S1, &seq, "STOP_FAIL").gen);
}

static void test_stop_diag_phases(void)
{
  TraceView v;
  for (unsigned scenario = 0; scenario < 5; ++scenario)
  {
    ready_at(0);
    if (scenario == 1)
    {
      fail_tx = true;
      send_pc("STOP " S1 "3\r"); expect_asi("\\\r");
    }
    else
    {
      if (scenario == 2) // final fence after a preempted status request
      {
        send_pc("JOG " S1 "3 DX=1 DY=0\r"); expect_pc("ACK " S1 "3\r\n");
        pre_move("R X=50000\r");
        send_pc("STOP " S1 "4\r");
      }
      else send_pc("STOP " S1 "3\r");
      expect_asi("\\\r");
      if (scenario == 3) advance(1000); // missing HALT notification is not idle evidence
      else answer(":A\r\n");
      fresh_stop_status();
      if (scenario == 2)
      {
        answer("N\r"); advance(20); expect_asi("/\r"); answer("N\r");
        expect_asi("N\r"); advance(1000);
      }
      else if (scenario == 3) answer("N\r");
      else if (scenario == 4)
      {
        while (now < 3500U)
        {
          answer("B\r\n"); advance(20);
          if (now < 3500U) expect_asi("/\r");
        }
      }
      else advance(1000); // missing first post-fence /
    }
    if (scenario == 2) expect_pc("ERR " S1 "3 CODE=STOP_UNCONFIRMED\r\n");
    if (scenario == 3) expect_pc("OK " S1 "3 XY=IDLE\r\n");
    else if (scenario == 2) expect_pc("ERR " S1 "4 CODE=STOP_UNCONFIRMED\r\n");
    else expect_pc("ERR " S1 "3 CODE=STOP_UNCONFIRMED\r\n");
    uint32_t seq = scenario == 2 ? 4 : 3;
    DiagReply d = get_diag(S1, &seq, scenario == 3 ? "STOP" : "STOP_FAIL");
    expect_diag(d, scenario == 1 ? "ASI_TX" : scenario == 3 ? "OK" :
                   scenario == 4 ? "STOP_DEADLINE" : "REPLY_TIMEOUT",
                scenario == 1 ? 21 : scenario == 2 ? 26 : 25, scenario == 3 ? '1' : '0', 1);
    get_trace(S1, &seq, d, &v);
    need_bytes(&v, 'T', "\\\r");
    if (scenario == 1) need_bytes(&v, 'E', "ASI_TX_FAIL");
    if (scenario == 3) need_bytes(&v, 'E', "HALT_TIMEOUT");
    if (scenario == 4)
    {
      need_bytes(&v, 'G', " omitted");
      need_bytes(&v, 'R', ":A\r\n");
      need_bytes(&v, 'T', "\\\rN\r/\r");
      need_bytes(&v, 'M', "START=0\n");
      assert(d.tick == 3500U && d.count == 96U);
    }
  }
}

static void test_diag_z_and_xy(void)
{
  TraceView v;
  ready_at(0);
  send_pc("JOG " S1 "3 DX=1 DY=0\r"); expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=50000\r"); answer("B\r");
  send_pc("STOP " S1 "4\r"); expect_asi("\\\r"); answer(":A\r");
  fresh_stop_status();
  z_fake_idle_read_high(true); // XY idle, but PA6 idle evidence fails locally
  answer("N\r");
  expect_pc("ERR " S1 "3 CODE=STOP_UNCONFIRMED\r\n");
  expect_pc("ERR " S1 "4 CODE=STOP_UNCONFIRMED\r\n");
  assert(z_pulse_read().state == Z_FAULT && !z_pulse_idle());
  uint32_t seq = 4;
  DiagReply d = get_diag(S1, &seq, "STOP_FAIL");
  expect_diag(d, "Z_NOT_IDLE", 25, '1', 0); assert(d.z_state == Z_IDLE); // state before forcing low
  get_trace(S1, &seq, d, &v);
  need_bytes(&v, 'T', "\\\rN\r/\r");
  need_bytes(&v, 'O', "ERR " S1 "4 CODE=STOP_UNCONFIRMED\r\n");
  need_bytes(&v, 'M', "Z_TIMER=1 Z_STEP=0\n");

  ready_z_at(0);
  z_running(5, 4);
  timer_us(500, true, true);
  fail_tx = true;
  send_pc("STOP " S1 "6\r"); expect_asi("\\\r");
  assert(z_fake_high()); drained();
  timer_us(500, true, true); // global result deferred until normal pulse end
  expect_pc("CANCELLED " S1 "5 REASON=STOP REQ=4 EMITTED=1 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  expect_pc("ERR " S1 "6 CODE=STOP_UNCONFIRMED\r\n");
  seq = 6;
  d = get_diag(S1, &seq, "STOP_FAIL"); expect_diag(d, "ASI_TX", 21, '0', 1);
  assert(d.z_state == Z_CANCELLED && z_fake_complete_pulses() == 1);
  get_trace(S1, &seq, d, &v);
  need_bytes(&v, 'M', "Z_TIMER=1 Z_STEP=1\n");
  need_bytes(&v, 'E', "ASI_TX_FAIL");

  ready_at(0);
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r"); expect_pc("ACK " S1 "3\r\n");
  pre_move("R X=1000\r"); answer("N\r");
  expect_asi("W X\r"); answer(":A 121000\r"); expect_asi("W Y\r"); advance(1000);
  expect_pc("ERR " S1 "3 CODE=READBACK_FAILED\r\n");
  seq = 3;
  d = get_diag(S1, &seq, "XY_FAIL"); expect_diag(d, "READBACK_FAILED", 18, '-', 1);
  get_trace(S1, &seq, d, &v);
  need_bytes(&v, 'M', "DETAIL=ASI_TIMEOUT\n"); need_bytes(&v, 'T', "W Y\r");
  assert(!get_diag(S1, &seq, "STOP_FAIL").gen);

  // Tick and longest request-id still leave room for the full 20-byte trace chunk.
  ready_at(UINT32_MAX - 100U);
  send_pc("STOP " S1 "3\r"); expect_asi("\\\r"); answer(":A\r");
  fresh_stop_status(); answer("N\r"); expect_pc("OK " S1 "3 XY=IDLE\r\n");
  seq = 3; d = get_diag(S1, &seq, "STOP"); expect_diag(d, "OK", 25, '1', 1);
  get_trace(S1, &seq, d, &v); unsigned wide = v.wide_index; assert(wide != UINT_MAX);
  seq = UINT32_MAX - 2U;
  assert(get_diag(S1, &seq, "STOP").gen == d.gen);
  memset(&v, 0, sizeof(v)); trace_item(S1, &seq, d, wide, &v);
  assert(seq == UINT32_MAX);
}

static void profile_replies(const char *speed, const char *accel, const char *rs)
{
  expect_asi("S X? Y?\r"); answer(speed);
  expect_asi("AC X? Y?\r"); answer(accel);
  expect_asi("RS X Y\r"); answer(rs);
}

static void valid_profile(const char *rs)
{
  profile_replies(":X=5.000264 Y=5.000264 A\r", ":A X=100 Y=100\r", rs);
}

static void default_writes(void)
{
  expect_asi("/\r"); answer("N\r");
  expect_asi("S X=5.00000 Y=5.00000\r"); answer(":A\r");
  expect_asi("AC X=100 Y=100\r"); answer(":A\r");
}

static void test_profile_defaults_and_bounds(void)
{
  reset_at(0); handshake(); auto_profile = false;
  send_pc("GET_XY_STATE " S1 "1\r");
  profile_replies(":Y=19.199803 X=12.000451 A\r", ":A X=30 Y=40\r", ":A 48 0\r");
  expect_pc("OK " S1 "1 RS_X=48 RS_Y=0 VX_MM_S=12.000451 VY_MM_S=19.199803 AC_X_MS=30 AC_Y_MS=40\r\n");
  send_pc("APPLY_XY_DEFAULTS " S1 "2\r");
  expect_pc("ERR " S1 "2 CODE=NOT_READY\r\n");
  drained(); // HELLO and GET_XY_STATE have no ASI writes, even with a legacy profile.

  send_pc("CHECK_XY " S1 "3\r");
  check_replies_for(NAME, "X=12.000451 A\r", "Y=19.199803 A\r", "N\r");
  expect_pc("OK " S1 "3 MODEL=" MODEL " XY=IDLE VX_MM_S=12.00045 VY_MM_S=19.19980\r\n");
  send_pc("APPLY_XY_DEFAULTS " S1 "4\r"); expect_asi("/\r"); answer("B\r");
  expect_pc("ERR " S1 "4 CODE=BUSY\r\n"); drained();
  send_pc("APPLY_XY_DEFAULTS " S1 "5\r"); default_writes();
  profile_replies(":X=5.000264 Y=4.999347 A\r", ":X=100 Y=100 A\r", ":A 48 0\r");
  expect_pc("OK " S1 "5 RS_X=48 RS_Y=0 VX_MM_S=5.000264 VY_MM_S=4.999347 AC_X_MS=100 AC_Y_MS=100\r\n");
  drained(); // Parameters can be corrected while axes remain disabled.

  send_pc("SET_SPEED " S1 "6 AXIS=Y MM_S=1.25000\r");
  expect_asi("/\r"); answer("N\r"); expect_asi("S Y=1.25000\r"); answer(":A\r");
  expect_asi("S Y?\r"); answer(":Y=1.250066 A\r");
  expect_pc("OK " S1 "6 AXIS=Y MM_S=1.25007\r\n");
  send_pc("SET_SPEED " S1 "7 AXIS=X MM_S=8\r");
  expect_asi("/\r"); answer("N\r"); expect_asi("S X=8.00000\r"); answer(":A\r");
  expect_asi("S X?\r"); answer(":A X=7.999689\r");
  expect_pc("OK " S1 "7 AXIS=X MM_S=7.99969\r\n");
  send_pc("SET_SPEED " S1 "8 AXIS=X MM_S=8.00001\r");
  expect_pc("ERR " S1 "8 CODE=RANGE\r\n"); drained();

  send_pc("SET_SPEED " S1 "9 AXIS=X MM_S=8\r");
  expect_asi("/\r"); answer("N\r"); expect_asi("S X=8.00000\r"); answer(":A\r");
  expect_asi("S X?\r"); answer(":A X=8.000004\r"); // above 8 before wire rounding
  expect_pc("ERR " S1 "9 CODE=PROFILE_MISMATCH\r\n");
  send_pc("GET_XY_STATE " S1 "10\r");
  profile_replies(":X=8.000004 Y=1.250066 A\r", ":X=100 Y=100 A\r", ":A 0 48\r");
  expect_pc("OK " S1 "10 RS_X=0 RS_Y=48 VX_MM_S=8.000004 VY_MM_S=1.250066 AC_X_MS=100 AC_Y_MS=100\r\n");
  send_pc("GET_XY_STATE " S1 "11\r");
  profile_replies(":X=8.000001 Y=5.000000 A\r", ":X=100 Y=100 A\r", ":A 2 2\r");
  expect_pc("OK " S1 "11 RS_X=2 RS_Y=2 VX_MM_S=8.000001 VY_MM_S=5.00000 AC_X_MS=100 AC_Y_MS=100\r\n");
  send_pc("GET_XY_STATE " S1 "12\r");
  profile_replies(":X=8.0000001 Y=0.0000099 A\r", ":X=100 Y=100 A\r", ":A 2 2\r");
  expect_pc("OK " S1 "12 RS_X=2 RS_Y=2 VX_MM_S=8.000001 VY_MM_S=0.000009 AC_X_MS=100 AC_Y_MS=100\r\n");
  drained();
}

static void test_partial_profile_recovery(void)
{
  ready_at(0); auto_profile = false;
  send_pc("APPLY_XY_DEFAULTS " S1 "3\r");
  expect_asi("/\r"); answer("N\r");
  expect_asi("S X=5.00000 Y=5.00000\r"); answer(":A\r");
  expect_asi("AC X=100 Y=100\r"); answer(":N-4\r");
  expect_pc("ERR " S1 "3 CODE=ASI_REJECTED\r\n");
  send_pc("APPLY_XY_DEFAULTS " S1 "3\r"); drained(); // no replay of partial writes

  // CHECK/GET and even one correct manual write cannot confirm the other fields.
  send_pc("CHECK_XY " S1 "4\r");
  check_replies_for(NAME, "X=5 A\r", "Y=5 A\r", "N\r");
  expect_pc("OK " S1 "4 MODEL=" MODEL " XY=IDLE VX_MM_S=5.00000 VY_MM_S=5.00000\r\n");
  send_pc("GET_XY " S1 "5\r"); idle_coords(":A 120000\r", ":A -32500\r");
  expect_pc("OK " S1 "5 X_MM=12.0000 Y_MM=-3.2500\r\n");
  send_pc("SET_SPEED " S1 "6 AXIS=Y MM_S=2\r");
  expect_asi("/\r"); answer("N\r"); expect_asi("S Y=2.00000\r"); answer(":A\r");
  expect_asi("S Y?\r"); answer(":Y=1.999922 A\r");
  expect_pc("OK " S1 "6 AXIS=Y MM_S=1.99992\r\n");
  send_pc("MOVE_REL " S1 "7 DX_MM=0.1 DY_MM=0\r");
  expect_pc("ERR " S1 "7 CODE=NOT_READY\r\n"); drained();

  send_pc("GET_XY_STATE " S1 "8\r");
  profile_replies(":X=5 Y=1.999922 A\r", ":X=100 Y=30 A\r", ":A 2 2\r");
  expect_pc("OK " S1 "8 RS_X=2 RS_Y=2 VX_MM_S=5.00000 VY_MM_S=1.999922 AC_X_MS=100 AC_Y_MS=30\r\n");
  send_pc("MOVE_REL " S1 "9 DX_MM=0.1 DY_MM=0\r"); expect_pc("ACK " S1 "9\r\n");
  idle_coords(":A 120000\r", ":A -32500\r");
  profile_replies(":X=5 Y=1.999922 A\r", ":X=100 Y=30 A\r", ":A 2 2\r");
  expect_pc("ERR " S1 "9 CODE=PROFILE_MISMATCH\r\n"); drained();

  send_pc("APPLY_XY_DEFAULTS " S1 "10\r"); default_writes();
  profile_replies(":X=5 Y=5 A\r", ":X=100 Y=99 A\r", ":A 2 2\r");
  expect_pc("ERR " S1 "10 CODE=PROFILE_MISMATCH\r\n"); drained();
  send_pc("APPLY_XY_DEFAULTS " S1 "11\r"); default_writes(); valid_profile(":A 2 2\r");
  expect_pc("OK " S1 "11 RS_X=2 RS_Y=2 VX_MM_S=5.000264 VY_MM_S=5.000264 AC_X_MS=100 AC_Y_MS=100\r\n");
  drained();

  // The identity and units have been verified even when CHECK's speed is zero.
  reset_at(0); handshake(); auto_profile = false;
  send_pc("CHECK_XY " S1 "1\r"); expect_asi("N\r"); answer(NAME);
  expect_asi("UM X?\r"); answer("X=10000 A\r"); expect_asi("UM Y?\r"); answer("Y=10000 A\r");
  expect_asi("S X?\r"); answer("X=0 A\r"); expect_pc("ERR " S1 "1 CODE=BAD_REPLY\r\n");
  send_pc("GET_XY_STATE " S1 "2\r");
  profile_replies(":X=0 Y=5 A\r", ":X=100 Y=0 A\r", ":A 0 48\r");
  expect_pc("OK " S1 "2 RS_X=0 RS_Y=48 VX_MM_S=0.00000 VY_MM_S=5.00000 AC_X_MS=100 AC_Y_MS=0\r\n");
  send_pc("APPLY_XY_DEFAULTS " S1 "3\r"); default_writes(); valid_profile(":A 0 48\r");
  expect_pc("OK " S1 "3 RS_X=0 RS_Y=48 VX_MM_S=5.000264 VY_MM_S=5.000264 AC_X_MS=100 AC_Y_MS=100\r\n");
  drained();

  // An unconfirmed S query's late axis pair cannot stand in for newer speed or AC values.
  ready_at(0); auto_profile = false;
  send_pc("APPLY_XY_DEFAULTS " S1 "3\r"); default_writes(); expect_asi("S X? Y?\r");
  advance(1000); expect_pc("ERR " S1 "3 CODE=READBACK_FAILED\r\n"); drained();
  send_pc("GET_XY_STATE " S1 "4\r"); expect_asi("S X? Y?\r"); answer(":X=12 Y=19.1998 A\r");
  advance(20); expect_asi("S X? Y?\r"); answer(":X=5 Y=5 A\r");
  advance(20); expect_asi("S X? Y?\r"); answer(":X=5 Y=5 A\r");
  expect_asi("AC X? Y?\r"); answer(":X=5 Y=5 A\r");
  advance(20); expect_asi("AC X? Y?\r"); answer(":X=100 Y=100 A\r");
  advance(20); expect_asi("AC X? Y?\r"); answer(":X=100 Y=100 A\r");
  expect_asi("RS X Y\r"); answer(":A 2 2\r");
  expect_asi("N\r"); answer(":X=100 Y=100 A\r"); answer(NAME);
  expect_pc("OK " S1 "4 RS_X=2 RS_Y=2 VX_MM_S=5.00000 VY_MM_S=5.00000 AC_X_MS=100 AC_Y_MS=100\r\n");
  drained();
}

static void test_motion_profile_guards(void)
{
  static const struct { const char *speed, *ac, *rs, *error; } cases[] = {
    {"X=5 Y=5 A\r", "X=100 Y=100 A\r", ":A 0 2\r", "AXIS_DISABLED"},
    {"X=5 Y=5 A\r", "X=100 Y=100 A\r", ":A 48 2\r", "AXIS_DISABLED"},
    {"X=12 Y=19.1998 A\r", "X=100 Y=100 A\r", ":A 2 2\r", "PROFILE_MISMATCH"},
    {"X=0 Y=5 A\r", "X=100 Y=100 A\r", ":A 2 2\r", "PROFILE_MISMATCH"},
    {"X=-1 Y=5 A\r", "X=100 Y=100 A\r", ":A 2 2\r", "PROFILE_MISMATCH"},
    {"X=8.000004 Y=5 A\r", "X=100 Y=100 A\r", ":A 2 2\r", "PROFILE_MISMATCH"},
    {"X=5 Y=5 A\r", "X=100 Y=0 A\r", ":A 2 2\r", "PROFILE_MISMATCH"},
    {"X=5 Y=5 A\r", "X=100 Y=100 A\r", ":A 2 3\r", "BUSY"},
    {"X=5 Y=5 A\r", "X=100 Y=100 A\r", ":A 256 2\r", "READBACK_FAILED"},
  };
  for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
  {
    ready_at(0); auto_profile = false;
    send_pc("MOVE_REL " S1 "3 DX_MM=0.1000 DY_MM=0\r"); expect_pc("ACK " S1 "3\r\n");
    idle_coords(":A 120000\r", ":A -32500\r");
    profile_replies(cases[i].speed, cases[i].ac, cases[i].rs);
    char reply[132];
    snprintf(reply, sizeof(reply), "ERR " S1 "3 CODE=%s\r\n", cases[i].error);
    expect_pc(reply); drained(); // never write M, R, MC, S or AC
  }

  ready_at(0); auto_profile = false;
  send_pc("MOVE_REL " S1 "3 DX_MM=0.1 DY_MM=0\r"); expect_pc("ACK " S1 "3\r\n");
  idle_coords(":A 120000\r", ":A -32500\r"); valid_profile(":A 2 48\r");
  expect_asi("R X=1000\r"); answer(":A\r");
  idle_coords(":A 121002\r", ":A -32500\r"); valid_profile(":A 2 48\r");
  expect_pc("DONE " S1 "3 X_MM=12.1002 Y_MM=-3.2500\r\n");

  send_pc("MOVE_ABS " S1 "4 X_MM=12.2 Y_MM=-3.25\r"); expect_pc("ACK " S1 "4\r\n");
  idle_coords(":A 121002\r", ":A -32500\r"); valid_profile(":A 2 48\r");
  expect_pc("ERR " S1 "4 CODE=AXIS_DISABLED\r\n"); // absolute XY checks both, even along one axis
  drained();
}

static void test_motion_target_and_terminal_state(void)
{
  static const struct { const char *x, *y, *speed, *ac, *rs, *error; } cases[] = {
    {":A 120000\r", ":A -32500\r", NULL, NULL, ":A 2 2\r", "TARGET_MISMATCH"},
    {":A 119999\r", ":A -32500\r", NULL, NULL, ":A 2 2\r", "TARGET_MISMATCH"},
    {":A 120010\r", ":A -32449\r", NULL, NULL, ":A 2 2\r", "TARGET_MISMATCH"},
    {":A 120060.01\r", ":A -32500\r", NULL, NULL, ":A 2 2\r", "TARGET_MISMATCH"},
    {":A 120010\r", ":A -32500\r", NULL, NULL, ":A 48 2\r", "AXIS_DISABLED"},
    {":A 120010\r", ":A -32500\r", "X=4 Y=5.000264 A\r", NULL, ":A 2 2\r", "PROFILE_MISMATCH"},
    {":A 120010\r", ":A -32500\r", NULL, "X=30 Y=100 A\r", ":A 2 2\r", "PROFILE_MISMATCH"},
  };
  for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
  {
    ready_at(0); auto_profile = false;
    send_pc("MOVE_REL " S1 "3 DX_MM=0.0010 DY_MM=0\r"); expect_pc("ACK " S1 "3\r\n");
    idle_coords(":A 120000\r", ":A -32500\r"); valid_profile(":A 2 2\r");
    expect_asi("R X=10\r"); answer(":A\r");
    idle_coords(cases[i].x, cases[i].y);
    profile_replies(cases[i].speed ? cases[i].speed : "X=5.000264 Y=5.000264 A\r",
                    cases[i].ac ? cases[i].ac : "X=100 Y=100 A\r", cases[i].rs);
    char reply[132];
    snprintf(reply, sizeof(reply), "ERR " S1 "3 CODE=%s\r\n", cases[i].error);
    expect_pc(reply);
    if (i == 0U)
    {
      uint32_t seq = 3; TraceView v;
      DiagReply d = get_diag(S1, &seq, "XY_FAIL");
      expect_diag(d, "TARGET_MISMATCH", 30, '-', 1);
      get_trace(S1, &seq, d, &v);
      need_bytes(&v, 'M', "JOB=" S1 "3");
      need_bytes(&v, 'M', "POS_MASK=3 POS_X=120000 POS_Y=-32500 FINAL=1");
      need_bytes(&v, 'M', "START_X=120000 START_Y=-32500 TARGET_X=120010 TARGET_Y=-32500");
      need_bytes(&v, 'M', "PROFILE_FIELDS=7 RS_X=2 RS_Y=2");
      send_pc("GET_XY " S1 "200\r"); idle_coords(":A 120000\r", ":A -32500\r");
      expect_pc("OK " S1 "200 X_MM=12.0000 Y_MM=-3.2500\r\n");
      send_pc("MOVE_REL " S1 "201 DX_MM=0.1 DY_MM=0\r");
      expect_pc("ERR " S1 "201 CODE=NOT_READY\r\n");
    }
    drained();
  }

  ready_at(0); auto_profile = false;
  send_pc("MOVE_ABS " S1 "3 X_MM=12 Y_MM=-3.2500\r"); expect_pc("ACK " S1 "3\r\n");
  idle_coords(":A 120000\r", ":A -32500\r"); valid_profile(":A 2 2\r");
  idle_coords(":A 120000\r", ":A -32500\r"); valid_profile(":A 2 2\r");
  expect_pc("DONE " S1 "3 X_MM=12.0000 Y_MM=-3.2500\r\n"); drained(); // already at target, no M

  send_pc("JOG " S1 "4 DX=1 DY=0\r"); expect_pc("ACK " S1 "4\r\n");
  idle_coords(":A 120000\r", ":A -32500\r"); valid_profile(":A 2 2\r");
  expect_asi("R X=50000\r"); answer(":A\r");
  idle_coords(":A 120000\r", ":A -32500\r"); valid_profile(":A 0 2\r");
  expect_pc("ERR " S1 "4 CODE=AXIS_DISABLED\r\n"); drained();

  ready_at(0); auto_profile = false;
  send_pc("MOVE_ABS " S1 "3 X_MM=12.1000 Y_MM=-3.3500\r"); expect_pc("ACK " S1 "3\r\n");
  idle_coords(":A 120000\r", ":A -32500\r"); valid_profile(":A 2 2\r");
  expect_asi("M X=121000 Y=-33500\r"); answer(":A\r");
  idle_coords(":A 121000\r", ":A -33500\r"); valid_profile(":A 3 2\r");
  expect_asi("\\\r"); answer("N-21:A\r"); fresh_stop_status(); answer("N\r");
  expect_pc("ERR " S1 "3 CODE=BUSY\r\n"); drained(); // later RS busy vetoes an earlier N
}

static void test_profile_stop_and_late_rs(void)
{
  ready_at(0); auto_profile = false;
  send_pc("JOG " S1 "3 DX=1 DY=0\r"); expect_pc("ACK " S1 "3\r\n");
  idle_coords(":A 120000\r", ":A -32500\r");
  expect_asi("S X? Y?\r"); answer("X=5 Y=5 A\r");
  expect_asi("AC X? Y?\r"); answer("X=100 Y=100 A\r");
  expect_asi("RS X Y\r"); // in flight when release arrives
  send_pc("STOP " S1 "4\r"); expect_asi("\\\r"); answer(":A\r");
  fresh_stop_status(); answer("N\r");
  expect_pc("CANCELLED " S1 "3 REASON=STOP\r\n"); expect_pc("OK " S1 "4 XY=IDLE\r\n");

  send_pc("GET_XY " S1 "5\r"); idle_coords(":A 120000\r", ":A -32500\r");
  expect_pc("OK " S1 "5 X_MM=12.0000 Y_MM=-3.2500\r\n");
  send_pc("MOVE_REL " S1 "6 DX_MM=0.1 DY_MM=0\r"); expect_pc("ACK " S1 "6\r\n");
  idle_coords(":A 120000\r", ":A -32500\r"); valid_profile(":A 2 2\r"); // stale enable reply
  drained();
  advance(20); expect_asi("RS X Y\r"); answer(":A 48 2\r"); drained();
  advance(20); expect_asi("RS X Y\r"); answer(":A 48 2\r");
  expect_asi("N\r"); answer(":A 48 2\r"); answer(NAME);
  expect_pc("ERR " S1 "6 CODE=AXIS_DISABLED\r\n"); drained();

  ready_at(0); auto_profile = false;
  send_pc("JOG " S1 "3 DX=1 DY=0\r"); expect_pc("ACK " S1 "3\r\n");
  idle_coords(":A 120000\r", ":A -32500\r"); valid_profile(":A 2 2\r");
  expect_asi("R X=50000\r"); answer(":A\r"); expect_asi("/\r"); answer("B\r");
  send_pc("STOP " S1 "4\r"); expect_asi("\\\r"); answer("N-21:A\r");
  fresh_stop_status(); answer("N\r");
  expect_pc("CANCELLED " S1 "3 REASON=STOP\r\n"); expect_pc("OK " S1 "4 XY=IDLE\r\n");
  drained(); // cancellation has no requirement to travel the full 5 mm
}

static void test_profile_session_and_framing(void)
{
  reset_at(0); auto_profile = false;
  for (unsigned session = 1; session <= 256; ++session) session_hello(session);
  session_check(256, 1, false, "");
  session_frame(send_pc, 256, 2, "APPLY_XY_DEFAULTS", "");
  expect_asi("/\r"); answer("N\r"); expect_asi("S X=5.00000 Y=5.00000\r");
  session_hello(257);
  answer(":A\r"); session_frame(expect_pc, 256, 2, "ERR", " CODE=NOT_READY");
  drained(); // the old job may not send the pending AC write
  session_frame(send_pc, 257, 1, "GET_XY_STATE", ""); valid_profile(":A 2 2\r");
  session_frame(expect_pc, 257, 1, "OK", " RS_X=2 RS_Y=2 VX_MM_S=5.000264 VY_MM_S=5.000264 AC_X_MS=100 AC_Y_MS=100");
  session_check(257, 2, false, " MOTION=LOCKED");
  session_refuse(257, 3, "APPLY_XY_DEFAULTS", "");
  session_refuse(257, 4, "SET_SPEED", " AXIS=X MM_S=8");
  session_stop(257, 5); drained();

  reset_at(0); handshake(); auto_profile = false;
  send_pc("GET_XY_STATE " S1 "1 UNKNOWN=1\r"); expect_pc("ERR " S1 "1 CODE=BAD_FRAME\r\n");
  send_pc("GET_XY_STATE " S1 "2\r"); expect_asi("S X? Y?\r"); answer(":X=5 Y=5 A\r");
  expect_asi("AC X? Y?\r"); answer(":X=100.5 Y=100 A\r");
  expect_pc("ERR " S1 "2 CODE=BAD_REPLY\r\n"); drained();
  send_pc("GET_XY_STATE " S1 "4294967295\r");
  profile_replies(":X=42949.67295 Y=42949.67295 A\r", ":X=4294967295 Y=4294967295 A\r", ":A 255 255\r");
  expect_pc("OK " S1 "4294967295 RS_X=255 RS_Y=255 VX_MM_S=42949.67295 VY_MM_S=42949.67295 AC_X_MS=4294967295 AC_Y_MS=4294967295\r\n");
  assert(strlen(pc_log[pc_read - 1]) == 128U);
  drained();
}

// A point is accepted only from this GET_XY, after both WHERE replies.
static void test_pick_points(void)
{
  ready_z_at(0);
  send_pc("JOG " S1 "5 DX=-1 DY=0\r"); expect_pc("ACK " S1 "5\r\n");
  pre_move("R X=-50000\r");
  for (unsigned i = 0; i < 6; ++i)
  {
    answer("B\r");
    advance(80);
    send_pc("KEEP " S1 "5\rKEEP_Z " S1 "4\r");
    expect_asi("/\r");
  }
  send_pc("STOP " S1 "6\r"); expect_asi("\\\r"); answer("B\rN-21:A\r");
  fresh_stop_status(); answer("N\r");
  expect_pc("CANCELLED " S1 "5 REASON=STOP\r\n");
  expect_pc("OK " S1 "6 XY=IDLE\r\n");
  send_pc("GET_XY " S1 "7\r"); expect_asi("/\r"); answer("B\r");
  expect_pc("ERR " S1 "7 CODE=BUSY\r\n"); drained();
  advance(20);
  send_pc("GET_XY " S1 "7\r"); drained(); // never reuse the busy request
  send_pc("GET_XY " S1 "8\r"); idle_coords(":A 119000\r", ":A -32500\r");
  expect_pc("OK " S1 "8 X_MM=11.9000 Y_MM=-3.2500\r\n");
  send_pc("GET_XY_STATE " S1 "9\r");
  expect_pc("OK " S1 "9 RS_X=2 RS_Y=2 VX_MM_S=1.00000 VY_MM_S=2.00000 AC_X_MS=100 AC_Y_MS=100\r\n");
  send_pc("MOVE_REL " S1 "10 DX_MM=0 DY_MM=-0.0100\r"); expect_pc("ACK " S1 "10\r\n");
  idle_coords(":A 119000\r", ":A -32500\r"); expect_asi("R Y=-100\r"); answer(":A\r");
  idle_coords(":A 119000\r", ":A -32600\r");
  expect_pc("DONE " S1 "10 X_MM=11.9000 Y_MM=-3.2600\r\n");
  send_pc("GET_XY " S1 "11\r"); idle_coords(":A 119001\r", ":A -32601\r");
  expect_pc("OK " S1 "11 X_MM=11.9001 Y_MM=-3.2601\r\n");
  send_pc("GET_Z " S1 "12\r");
  expect_pc("OK " S1 "12 Z=IDLE REQ=0 EMITTED=0 EXACT=1 REF=VALID TOTAL=0\r\n");
  assert(!z_fake_rises()); drained();

  // Independent read-only record actions. The fixture supplies the position
  // after each manual alignment, without asking the firmware to plan a path.
  static const struct { const char *x, *y, *mm; } picks[] = {
    {":A -2000\r", ":A -1000\r", " X_MM=-0.2000 Y_MM=-0.1000"},
    {":A 2000\r",  ":A -1000\r", " X_MM=0.2000 Y_MM=-0.1000"},
    {":A 2000\r",  ":A 1000\r",  " X_MM=0.2000 Y_MM=0.1000"},
    {":A -2000\r", ":A 1000\r",  " X_MM=-0.2000 Y_MM=0.1000"},
    {":A -0.6\r",  ":A 1.6\r",   " X_MM=-0.0001 Y_MM=0.0002"}, // independent center
    {":A 0\r",     ":A -500\r",  " X_MM=0.0000 Y_MM=-0.0500"},
    {":A 0\r",     ":A 900\r",   " X_MM=0.0000 Y_MM=0.0900"},
    {":A -1001\r", ":A 900\r",   " X_MM=-0.1001 Y_MM=0.0900"},
    {":A -1001\r", ":A -500\r",  " X_MM=-0.1001 Y_MM=-0.0500"},
    {":A -1001\r", ":A -500\r",  " X_MM=-0.1001 Y_MM=-0.0500"} // preview
  };
  reset_at(0); session_hello(1); session_check(1, 1, false, "");
  auto_profile = false;
  for (unsigned i = 0; i < sizeof(picks) / sizeof(picks[0]); ++i)
  {
    session_frame(send_pc, 1, i + 2, "GET_XY", "");
    expect_asi("/\r"); answer("N\r");
    expect_asi("W X\r"); answer(picks[i].x);
    expect_asi("W Y\r"); drained(); // X alone cannot complete a record
    answer(picks[i].y);
    session_frame(expect_pc, 1, i + 2, "OK", picks[i].mm);
    drained();
  }
  session_frame(send_pc, 1, 12, "GET_XY", "");
  expect_asi("/\r"); answer("N\r");
  expect_asi("W X\r"); answer(":A 1234\r"); expect_asi("W Y\r");
  advance(1000);
  session_frame(expect_pc, 1, 12, "ERR", " CODE=READBACK_FAILED");
  answer(":A -500\r"); // late Y cannot complete the failed pair
  session_frame(send_pc, 1, 13, "GET_XY", "");
  session_frame(expect_pc, 1, 13, "ERR", " CODE=NOT_READY");
  drained();
  assert(!z_fake_rises());
}

static void test_fixed_z_grid(void)
{
  // PC supplies nine absolute targets, including a one-unit last X interval.
  static const struct { const char *mm, *cmd, *x, *y; } grid[] = {
    {" X_MM=-0.1001 Y_MM=-0.0500", NULL,                   ":A -1001\r", ":A -500\r"},
    {" X_MM=-0.0001 Y_MM=-0.0500", "M X=-1 Y=-500\r",     ":A -1\r",    ":A -500\r"},
    {" X_MM=0.0000 Y_MM=-0.0500",  "M X=0 Y=-500\r",      ":A 0\r",     ":A -500\r"},
    {" X_MM=0.0000 Y_MM=0.0500",   "M X=0 Y=500\r",       ":A 0\r",     ":A 500\r"},
    {" X_MM=-0.0001 Y_MM=0.0500",  "M X=-1 Y=500\r",      ":A -1\r",    ":A 500\r"},
    {" X_MM=-0.1001 Y_MM=0.0500",  "M X=-1001 Y=500\r",   ":A -1001\r", ":A 500\r"},
    {" X_MM=-0.1001 Y_MM=0.0900",  "M X=-1001 Y=900\r",   ":A -1001\r", ":A 900\r"},
    {" X_MM=-0.0001 Y_MM=0.0900",  "M X=-1 Y=900\r",      ":A -1\r",    ":A 900\r"},
    {" X_MM=0.0000 Y_MM=0.0900",   "M X=0 Y=900\r",       ":A 0\r",     ":A 900\r"}
  };
  reset_at(0); session_hello(1);
  auto_profile = false;
  session_frame(send_pc, 1, 1, "CHECK_XY", "");
  check_replies_for(NAME, "X=5 A\r", "Y=5 A\r", "N\r");
  session_frame(expect_pc, 1, 1, "OK", " MODEL=" MODEL " XY=IDLE VX_MM_S=5.00000 VY_MM_S=5.00000");
  session_frame(send_pc, 1, 2, "GET_XY", "");
  idle_coords(grid[0].x, grid[0].y); session_frame(expect_pc, 1, 2, "OK", grid[0].mm);
  session_frame(send_pc, 1, 3, "GET_XY_STATE", "");
  profile_replies(":A X=5 Y=5\r", ":X=100 Y=100 A\r", ":A 2 2\r");
  session_frame(expect_pc, 1, 3, "OK", " RS_X=2 RS_Y=2 VX_MM_S=5.00000 VY_MM_S=5.00000 AC_X_MS=100 AC_Y_MS=100");
  session_frame(send_pc, 1, 4, "CHECK_Z", "");
  session_frame(expect_pc, 1, 4, "OK", " Z=IDLE" Z_SETTINGS " REF=INVALID");
  session_frame(send_pc, 1, 5, "REF_Z", "");
  session_frame(expect_pc, 1, 5, "OK", " REF=VALID TOTAL=0");
  session_frame(send_pc, 1, 6, "MOVE_Z", " STEPS=-7"); // simulated focus before scan
  session_frame(expect_pc, 1, 6, "ACK", "");
  expect_asi("/\r"); answer("N\r"); advance(7);
  session_frame(expect_pc, 1, 6, "DONE", " REQ=-7 EMITTED=-7 EXACT=1 REF=VALID TOTAL=-7");
  unsigned seq = 6;
  for (unsigned i = 0; i < sizeof(grid) / sizeof(grid[0]); ++i)
  {
    unsigned prev = i ? i - 1 : 0;
    session_frame(send_pc, 1, ++seq, "GET_XY", "");
    idle_coords(grid[prev].x, grid[prev].y);
    session_frame(expect_pc, 1, seq, "OK", grid[prev].mm);
    session_frame(send_pc, 1, ++seq, "MOVE_ABS", grid[i].mm);
    session_frame(expect_pc, 1, seq, "ACK", "");
    idle_coords(grid[prev].x, grid[prev].y);
    profile_replies(":A X=5 Y=5\r", ":X=100 Y=100 A\r", ":A 2 2\r");
    if (grid[i].cmd)
    {
      expect_asi(grid[i].cmd); answer(":A\r");
      expect_asi("/\r"); answer("B\r");
      advance(80); session_frame(send_pc, 1, 5, "KEEP_Z", "");
    }
    idle_coords(grid[i].x, grid[i].y);
    profile_replies(":A X=5 Y=5\r", ":X=100 Y=100 A\r", ":A 2 2\r");
    session_frame(expect_pc, 1, seq, "DONE", grid[i].mm);
    session_frame(send_pc, 1, seq, "MOVE_ABS", grid[i].mm); // replay
    for (unsigned k = 0; k < 6; ++k) // settle/capture/commit wait exceeds lease
    {
      advance(80); session_frame(send_pc, 1, 5, "KEEP_Z", "");
      drained();
    }
    session_frame(send_pc, 1, ++seq, "GET_Z", "");
    session_frame(expect_pc, 1, seq, "OK", " Z=IDLE REQ=-7 EMITTED=-7 EXACT=1 REF=VALID TOTAL=-7");
    assert(z_fake_rises() == 7 && z_fake_complete_pulses() == 7 && !z_fake_high());
    drained();
  }
}

static void test_grid_limits(void)
{
  // A one-unit short segment still needs real progress. Raw position bounds
  // apply before rounding, on both axes, including an unchanged row target.
  static const struct { const char *x, *y, *terminal; } cases[] = {
    {":A 120051\r",    ":A -32550\r",    "DONE " S1 "3 X_MM=12.0051 Y_MM=-3.2550\r\n"},
    {":A 120051.01\r", ":A -32500\r",    "ERR " S1 "3 CODE=TARGET_MISMATCH\r\n"},
    {":A 120001\r",    ":A -32550.01\r", "ERR " S1 "3 CODE=TARGET_MISMATCH\r\n"},
    {":A 120000\r",    ":A -32500\r",    "ERR " S1 "3 CODE=TARGET_MISMATCH\r\n"}
  };
  for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
  {
    ready_at(0);
    send_pc("MOVE_ABS " S1 "3 X_MM=12.0001 Y_MM=-3.2500\r");
    expect_pc("ACK " S1 "3\r\n");
    pre_move("M X=120001 Y=-32500\r"); answer("N\r");
    expect_asi("W X\r"); answer(cases[i].x);
    expect_asi("W Y\r"); answer(cases[i].y);
    expect_pc(cases[i].terminal); drained();
  }

  // Same nominal Y row, but the new start readback differs by one unit.
  // Hitting X alone cannot count as a completed two-axis correction.
  ready_at(0);
  send_pc("MOVE_ABS " S1 "3 X_MM=12.1 Y_MM=-3.25\r"); expect_pc("ACK " S1 "3\r\n");
  idle_coords(":A 120000\r", ":A -32501\r");
  expect_asi("M X=121000 Y=-32500\r"); answer(":A\r");
  idle_coords(":A 121000\r", ":A -32501\r");
  expect_pc("ERR " S1 "3 CODE=TARGET_MISMATCH\r\n"); drained();

  ready_speed_at(0, true);
  send_pc("MOVE_ABS " S1 "3 X_MM=22 Y_MM=-13.25\r"); expect_pc("ACK " S1 "3\r\n");
  pre_move("M X=220000 Y=-132500\r"); answer("N\r");
  expect_asi("W X\r"); answer(":A 220000\r");
  expect_asi("W Y\r"); answer(":A -132500\r");
  expect_pc("DONE " S1 "3 X_MM=22.0000 Y_MM=-13.2500\r\n");
  send_pc("MOVE_ABS " S1 "4 X_MM=22 Y_MM=-3.2499\r"); expect_pc("ACK " S1 "4\r\n");
  idle_coords(":A 220000\r", ":A -132500\r");
  expect_pc("ERR " S1 "4 CODE=RANGE\r\n"); drained();
  fake_speed[1] = 8.000004;
  send_pc("MOVE_ABS " S1 "5 X_MM=21 Y_MM=-13.25\r"); expect_pc("ACK " S1 "5\r\n");
  idle_coords(":A 220000\r", ":A -132500\r");
  expect_pc("ERR " S1 "5 CODE=PROFILE_MISMATCH\r\n"); drained();
}

static void test_grid_interruptions(void)
{
  ready_z_at(0);
  send_pc("MOVE_ABS " S1 "5 X_MM=12.1 Y_MM=-3.25\r"); expect_pc("ACK " S1 "5\r\n");
  pre_move("M X=121000 Y=-32500\r");
  send_pc("GET_XY " S1 "6\r"); expect_pc("ERR " S1 "6 CODE=BUSY\r\n");
  send_pc("MOVE_ABS " S1 "7 X_MM=12.2 Y_MM=-3.25\r"); expect_pc("ERR " S1 "7 CODE=BUSY\r\n");
  send_pc("STOP " S1 "8\r"); expect_asi("\\\r"); answer("B\rN-21:A\r");
  advance(30); expect_asi("N\r");
  for (unsigned i = 0; i < 6; ++i)
  {
    advance(80); send_pc("KEEP_Z " S1 "4\r"); drained();
  }
  answer(NAME); advance(30); expect_asi("/\r"); answer("N\r");
  expect_pc("CANCELLED " S1 "5 REASON=STOP\r\n");
  expect_pc("OK " S1 "8 XY=IDLE\r\n");
  send_pc("GET_XY " S1 "9\r"); idle_coords(":A 120500\r", ":A -32500\r");
  expect_pc("OK " S1 "9 X_MM=12.0500 Y_MM=-3.2500\r\n");
  send_pc("GET_Z " S1 "10\r");
  expect_pc("OK " S1 "10 Z=IDLE REQ=0 EMITTED=0 EXACT=1 REF=VALID TOTAL=0\r\n");
  assert(!z_fake_rises()); drained();

  // A silent PC disconnect expires the Z reference, not a finite ASI move.
  ready_z_at(0);
  send_pc("MOVE_ABS " S1 "5 X_MM=12.1 Y_MM=-3.25\r"); expect_pc("ACK " S1 "5\r\n");
  pre_move("M X=121000 Y=-32500\r");
  advance(399); send_pc("GET_Z " S1 "6\r");
  expect_pc("OK " S1 "6 Z=IDLE REQ=0 EMITTED=0 EXACT=1 REF=VALID TOTAL=0\r\n");
  advance(1); send_pc("KEEP_Z " S1 "4\rGET_Z " S1 "7\r");
  expect_pc("OK " S1 "7 Z=IDLE REQ=0 EMITTED=0 EXACT=1 REF=INVALID TOTAL=UNKNOWN\r\n");
  answer("N\r"); expect_asi("W X\r"); answer(":A 121000\r");
  expect_asi("W Y\r"); answer(":A -32500\r");
  expect_pc("DONE " S1 "5 X_MM=12.1000 Y_MM=-3.2500\r\n");
  send_pc("MOVE_Z " S1 "8 STEPS=1\r"); expect_pc("ERR " S1 "8 CODE=NOT_READY\r\n");
  assert(!z_fake_rises()); drained();

  // An in-flight GET may finish under the retired ID. It cannot arm the new session.
  send_pc("GET_XY " S1 "9\r"); expect_asi("/\r"); answer("N\r");
  expect_asi("W X\r"); answer(":A 121000\r"); expect_asi("W Y\r");
  send_pc("HELLO " S2 "0 V=1\r"); expect_pc("OK " S2 "0 V=1 CAPS=XY\r\n");
  answer(":A -32501\r"); expect_pc("OK " S1 "9 X_MM=12.1000 Y_MM=-3.2501\r\n");
  send_pc("HELLO " S1 "0 V=1\rGET_XY " S1 "10\r"); drained();
  send_pc("GET_XY " S2 "1\r"); expect_pc("ERR " S2 "1 CODE=NOT_READY\r\n");
  xy_init(); expect_pc("BOOT V=1\r\n");
  send_pc("GET_XY " S2 "2\rMOVE_ABS " S2 "3 X_MM=12 Y_MM=0\r"); drained();
  session_hello(1); session_check(1, 1, false, ""); session_get(1, 2);
  session_frame(send_pc, 1, 3, "GET_Z", "");
  session_frame(expect_pc, 1, 3, "OK", " Z=IDLE REQ=0 EMITTED=0 EXACT=1 REF=INVALID TOTAL=UNKNOWN");
  drained();
}

static void grid_cases(void)
{
  test_pick_points();
  test_fixed_z_grid();
  test_grid_limits();
  test_grid_interruptions();
  puts("PASS manual picks, independent center, preview and fixed-Z 3x3 grid, limits, STOP and session loss");
}

int main(int argc, char **argv)
{
  if (argc == 2)
  {
    if (strcmp(argv[1], "--stop-glue-data") == 0) test_stop_glued_data();
    else if (strcmp(argv[1], "--stop-glue-status") == 0) test_stop_glued_status();
    else if (strcmp(argv[1], "--stop-late-busy") == 0) test_stop_late_busy();
    else if (strcmp(argv[1], "--stop-late-pos") == 0) test_late_position_after_stop();
    else if (strcmp(argv[1], "--jog-release-8") == 0) test_jog_release_cycle();
    else if (strcmp(argv[1], "--fixed-z-grid") == 0) { show_pc = true; grid_cases(); }
    else if (strcmp(argv[1], "--diag-sample") == 0) { show_diag = true; test_stop_diag_recovery(); }
    else if (strcmp(argv[1], "--xy-profile-sample") == 0)
    {
      show_pc = true;
      test_profile_defaults_and_bounds();
      test_motion_profile_guards();
      test_motion_target_and_terminal_state();
      test_profile_stop_and_late_rs();
    }
    else return 2;
    puts("PASS selected firmware cases");
    return 0;
  }
  test_normal();
  puts("PASS handshake, speed readback, normal absolute/relative moves");
  test_cancel();
  test_stop_before_done();
  puts("PASS prioritized STOP, glued/split HALT, final readback race");
  test_stop_glued_data();
  test_stop_glued_status();
  test_stop_late_busy();
  test_late_position_after_stop();
  test_jog_release_cycle();
  puts("PASS cross-command HALT glue, repeated JOG release, late busy/position and natural DONE");
  test_readback_failed();
  test_old_idle_unconfirmed();
  test_old_idle_confirmed();
  puts("PASS readback failure, late replies, STOP idle proof and unknown result");
  test_keep_timeout();
  test_jog_limit();
  puts("PASS jog heartbeat, 5 s limit, timer wrap");
  test_reconnect();
  test_frames_ranges();
  test_timeout_and_recovery();
  puts("PASS reconnect, duplicate/retired requests, framing, ranges and timeout recovery");
  test_check_after_old_status();
  test_late_position_after_recheck();
  test_eight_directions();
  test_deadlines();
  test_preempt_and_validation();
  puts("PASS recovery status quarantine, eight directions, actual deadlines and device validation");
  test_session_limit();
  puts("PASS session 256 normal, session 257 MOTION=LOCKED, duplicate HELLO, STOP and reboot");
  test_locked_reply_length();
  puts("PASS locked CHECK_XY exact 127-byte reply, explicit overflow error and STOP");
  test_speed_session_switch();
  puts("PASS duplicate/new HELLO during SET_SPEED, no unsent old speed write, old readback only");
  test_z_normal();
  test_z_validation();
  puts("PASS Z capability, reference, one/multiple signed pulses, readback, validation and ASI idle guard");
  test_z_stop();
  test_z_stop_asi_failure();
  puts("PASS global STOP before/during Z, final pulse race and independent Z stop on ASI failure");
  test_z_loss_and_fault();
  puts("PASS Z idle and motion lease, RX corruption, unknown pulse count and reset");
  test_z_session();
  test_z_locked();
  puts("PASS Z new/retired session, replay-safe reference, full session lock and STOP");
  test_xyz_exclusion();
  test_z_long_move();
  puts("PASS XYZ mutual exclusion and bounded 10000-pulse move with heartbeat");
  test_stop_diag_recovery();
  test_stop_diag_phases();
  test_diag_z_and_xy();
  puts("PASS STOP diagnostic raw bytes/phase/timing, recovery, long trace gap, Z evidence and read-only retrieval");
  test_profile_defaults_and_bounds();
  test_partial_profile_recovery();
  puts("PASS read-only profile, explicit defaults, partial writes, velocity quantization and 8 mm/s ceiling");
  test_motion_profile_guards();
  test_motion_target_and_terminal_state();
  puts("PASS pre/post enable and profile checks, no-op, final target and failure evidence");
  test_profile_stop_and_late_rs();
  test_profile_session_and_framing();
  puts("PASS STOP during fresh profile, old RS quarantine and locked read-only profile");
  grid_cases();
  return 0;
}
