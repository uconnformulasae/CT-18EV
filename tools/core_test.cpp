/* Host tests for core_step and the control/rtd/can_tx logic under it: behavior + FSAE rules. */

#ifndef CAN_TX_HOST
#error "build with -DCAN_TX_HOST"
#endif

#ifndef ADC_HOST
#error "build with -DADC_HOST"
#endif

#include "core.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "../Core/Src/core.cpp"
#include "../Core/Src/adc.c"
#include "../Core/Src/version.c"
#include "../Core/Src/control.c"
#include "../Core/Src/regen.c"
#include "../Core/Src/rtd.c"
#include "../Core/Src/can_tx.c"
#include "../Core/Src/soft_timer.c"

#define STEP_MS 5u
#define START_TICK 10000u
#define RPM 3000u

/* RULE_*: from the rulebook, verify per year */
#define RULE_BUZZER_MIN_MS 1000u    /* RTD sound: at least 1 s ... */
#define RULE_BUZZER_MAX_MS 3000u    /* ... and at most 3 s */
#define RULE_FAULT_MAX_MS 100u      /* implausibility must shut torque off after 100 ms */
#define RULE_BSE_TRIP_MAX 0.25f     /* brake + pedal > 25% => shut down (EV.4.7) */
#define RULE_BSE_CLEAR_MAX 0.05f    /* stay shut down until pedal < 5% */
#define RULE_APPS_DISAGREE_MAX 0.10f /* APPS implausibility: > 10% apart (T.4.2) */
#define RULE_POWER_LIMIT_W 80000u   /* 80 kW accumulator power limit */

static int failures = 0;
static int checks = 0;

static void check(int cond, const char *what)
{
    checks++;
    if (!cond) {
        failures++;
        printf("  FAIL: %s\n", what);
    }
}

static void check_eq(long got, long want, const char *what)
{
    checks++;
    if (got != want) {
        failures++;
        printf("  FAIL: %s (got %ld want %ld)\n", what, got, want);
    }
}

/* ---- simulation harness ---- */

struct sim_t {
    app_state_t app;
    step_inputs_t in;
    step_outputs_t out;
    uint32_t t;
    bool ready_pin_alive;
    bool speed_alive;

    can_tx_frame_t frames[CAN_TX_QUEUE_LEN]; /* frames sent in the last step */
    uint8_t frame_n;
};

static sim_t sim;
static control_state_t cs;
static rtd_state_t rs;

/* Invariants, counted over every step of every test */
static int mon_steps = 0;
static int mon_inverter_frame = 0;
static int mon_torque_mismatch = 0;
static int mon_enabled_outside_rtd = 0;
static int mon_torque_while_disabled = 0;
static int mon_dropped = 0;
static uint8_t mon_max_frames = 0;

static void set_limits(uint32_t dpl_w, uint32_t cpl_w, bool live)
{
    bms_limits_t l{};
    l.dpl_w = live ? dpl_w : CAR_LIMITS_LIMP_DPL_W;
    l.cpl_w = cpl_w;
    l.live = live ? 1u : 0u;
    l.limp = live ? 0u : 1u;
    l.why = live ? 0u : BMS_LIMITS_WHY_STALE;
    sim.in.lim = l;
}

static void sim_init(uint32_t start_tick)
{
    sim.app = app_state_t{};
    can_tx_init(&sim.app.can);
    rtd_init(&sim.app.rtd);
    control_init(&sim.app.control);
    regen_init(&sim.app.regen);

    sim.in = step_inputs_t{};
    sim.out = step_outputs_t{};
    sim.t = start_tick;
    sim.ready_pin_alive = true;
    sim.speed_alive = true;
    sim.frame_n = 0;

    sim.in.snap.motor_speed = RPM;
    sim.in.snap.inverter_lockout = false;
    sim.in.snap.inverter_enabled = true;
    set_limits(77000u, 40000u, true);
}

static uint16_t u16le(const uint8_t *d)
{
    return (uint16_t)(d[0] | (d[1] << 8));
}

static const can_tx_frame_t *frame_for(uint16_t id)
{
    for (uint8_t i = 0; i < sim.frame_n; i++) {
        if (sim.frames[i].std_id == id) {
            return &sim.frames[i];
        }
    }
    return nullptr;
}

/* What can_tx_pump would do each loop: take every queued frame */
static void drain_can(void)
{
    can_queue_t &q = sim.app.can;
    sim.frame_n = 0;
    while (q.q_count > 0u) {
        sim.frames[sim.frame_n++] = q.queue[q.q_tail];
        q.q_tail = (uint8_t)((q.q_tail + 1u) % CAN_TX_QUEUE_LEN);
        q.q_count--;
    }
    mon_dropped += q.q_dropped;
    q.q_dropped = 0u;
    if (sim.frame_n > mon_max_frames) {
        mon_max_frames = sim.frame_n;
    }
}

static void monitor(void)
{
    mon_steps++;

    const can_tx_frame_t *inv = nullptr;
    int n = 0;
    for (uint8_t i = 0; i < sim.frame_n; i++) {
        if (sim.frames[i].std_id == (uint16_t)CAN_ID_TX_INVERTER_CMD) {
            inv = &sim.frames[i];
            n++;
        }
    }
    if (n != 1) {
        mon_inverter_frame++;
        return;
    }

    const bool enabled = inv->data[5] & 0x01;
    if ((int16_t)u16le(inv->data) != sim.out.torque_request) {
        mon_torque_mismatch++;
    }
    if (enabled && !sim.out.rtd_outputs.light_on) {
        mon_enabled_outside_rtd++;
    }
    if (sim.out.torque_request != 0 && !enabled && !sim.in.snap.inverter_lockout) {
        mon_torque_while_disabled++;
    }
}

static void sim_step(void)
{
    sim.t += STEP_MS;
    sim.in.timing = loop_timing_t{sim.t, STEP_MS};
    if (sim.ready_pin_alive) {
        sim.in.snap.ready_pin_seen = true;
        sim.in.snap.last_ready_pin_ms = sim.t;
    }
    if (sim.speed_alive) {
        sim.in.snap.motor_speed_tick = sim.t;
    }
    sim.out = core_step(sim.app, sim.in);
    drain_can();
    monitor();
}

static void run(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i += STEP_MS) {
        sim_step();
    }
}

/* Steps until a frame with this id is sent, copies it out */
static bool wait_frame(uint16_t id, uint32_t max_ms, can_tx_frame_t *out)
{
    for (uint32_t ms = 0; ms <= max_ms; ms += STEP_MS) {
        sim_step();
        const can_tx_frame_t *f = frame_for(id);
        if (f) {
            *out = *f;
            return true;
        }
    }
    return false;
}

/* Inverter command sent in the last step */
static bool inv_enabled(void)
{
    const can_tx_frame_t *f = frame_for((uint16_t)CAN_ID_TX_INVERTER_CMD);
    return f && (f->data[5] & 0x01);
}

/* One step with a fresh print tick: the telemetry frames are in sim.frames afterwards */
static void print_step(void)
{
    sim.in.snap.print_ticks++;
    sim_step();
}

static void set_pedals(float tps, bool brake)
{
    sim.in.inputs.throttle.tps = tps;
    sim.in.inputs.brakes.brake_pressed = brake;
}

static int32_t settle(float tps, bool brake, uint32_t ms)
{
    set_pedals(tps, brake);
    run(ms);
    return sim.out.torque_request;
}

/* Brake + button until the light comes on, then release both and let the buzzer end */
static bool enter_rtd(void)
{
    set_pedals(0.0f, true);
    sim.in.rtd_button = true;
    for (uint32_t ms = 0; ms < 5000u && !sim.out.rtd_outputs.light_on; ms += STEP_MS) {
        sim_step();
    }
    sim.in.rtd_button = false;
    set_pedals(0.0f, false);
    run(RULE_BUZZER_MAX_MS + 500u);
    return sim.out.rtd_outputs.light_on;
}

static bool drive_ready(void)
{
    sim_init(START_TICK);
    return enter_rtd();
}

/* Steps until torque is zero, returns elapsed ms (max_ms + 1 if it never is) */
static uint32_t cut_time_ms(uint32_t max_ms)
{
    for (uint32_t ms = STEP_MS; ms <= max_ms; ms += STEP_MS) {
        sim_step();
        if (sim.out.torque_request == 0) {
            return ms;
        }
    }
    return max_ms + 1u;
}

/* Estimated accumulator power for a torque request (0.1 Nm) at an rpm */
static float accumulator_w(int32_t torque_x10, uint32_t rpm)
{
    return (float)torque_x10 / 10.0f * (float)rpm * RPM_TO_RAD_S / DRIVE_EFFICIENCY;
}

static float volts(float frac, float v0, float v100)
{
    return v0 + frac * (v100 - v0);
}

/* ---- the car's constants against the rules ---- */

static void test_config_vs_rules(void)
{
    printf("test_config_vs_rules\n");
    check(BSE_TRIP_TPS <= RULE_BSE_TRIP_MAX, "BSE trips at or below 25% pedal");
    check(BSE_CLEAR_TPS <= RULE_BSE_CLEAR_MAX, "BSE holds until pedal is below 5%");
    check(BSE_CLEAR_TPS < BSE_TRIP_TPS, "BSE has hysteresis");
    check(APPS_TRIP_PERCENT <= RULE_APPS_DISAGREE_MAX, "APPS disagreement flagged at or under 10%");
    check(DISABLE_DEBOUNCE_MS <= RULE_FAULT_MAX_MS, "fault debounce within 100 ms");
    check(RTD_BUZZER_MS >= RULE_BUZZER_MIN_MS && RTD_BUZZER_MS <= RULE_BUZZER_MAX_MS,
          "buzzer time within 1-3 s");
    check((uint32_t)CAR_LIMITS_LIMP_DPL_W <= RULE_POWER_LIMIT_W, "limp power limit under 80 kW");
}

/* ---- unit: sensors ---- */

static void test_apps_unit(void)
{
    printf("test_apps_unit\n");
    const float base = 0.4f;
    const float gap_over = APPS_TRIP_PERCENT + 0.02f;
    const float gap_under = APPS_TRIP_PERCENT - 0.02f;

    control_init(&cs);
    control_throttle_t p = control_throttle(&cs, volts(base, TPS1_0PER, TPS1_100PER),
                                            volts(base + gap_over, TPS2_0PER, TPS2_100PER));
    check_eq(p.tps_disagree, 1, "sensors further apart than the trip are flagged");
    check_eq(p.tps1_oor || p.tps2_oor, 0, "disagreement is not an OOR");

    control_init(&cs);
    p = control_throttle(&cs, volts(base, TPS1_0PER, TPS1_100PER),
                         volts(base + gap_under, TPS2_0PER, TPS2_100PER));
    check_eq(p.tps_disagree, 0, "sensors inside the trip are not flagged");
    check(fabsf(p.tps - (p.tps1 + p.tps2) / 2.0f) < 1e-6f, "tps is the average of both");

    /* Open / short on either sensor */
    const float mid1 = volts(0.5f, TPS1_0PER, TPS1_100PER);
    const float mid2 = volts(0.5f, TPS2_0PER, TPS2_100PER);

    control_init(&cs);
    p = control_throttle(&cs, mid1, mid2);
    check_eq(p.tps1_oor || p.tps2_oor, 0, "mid pedal is in range");

    control_init(&cs);
    p = control_throttle(&cs, TPS1_FAULT_LOW - 0.1f, mid2);
    check_eq(p.tps1_oor, 1, "TPS1 low flagged");
    check_eq(p.tps2_oor, 0, "TPS2 unaffected");

    control_init(&cs);
    p = control_throttle(&cs, TPS1_FAULT_HIGH + 0.1f, mid2);
    check_eq(p.tps1_oor, 1, "TPS1 high flagged");

    control_init(&cs);
    p = control_throttle(&cs, mid1, TPS2_FAULT_LOW - 0.1f);
    check_eq(p.tps2_oor, 1, "TPS2 low flagged");
    check_eq(p.tps1_oor, 0, "TPS1 unaffected");

    control_init(&cs);
    p = control_throttle(&cs, mid1, TPS2_FAULT_HIGH + 0.1f);
    check_eq(p.tps2_oor, 1, "TPS2 high flagged");
}

static void test_bps_unit(void)
{
    printf("test_bps_unit\n");
    const float pressed_v = (BPS_SETPOINT_V + BPS_FAULT_HIGH) / 2.0f;
    const float released_v = (BPS_FAULT_LOW + BPS_SETPOINT_V) / 2.0f;

    control_brakes_t b = control_brakes(pressed_v);
    check_eq(b.brake_pressed, 1, "pressed above the setpoint");
    check_eq(b.bps_oor, 0, "valid pressure is in range");

    b = control_brakes(released_v);
    check_eq(b.brake_pressed, 0, "released below the setpoint");
    check_eq(b.bps_oor, 0, "released is in range");

    b = control_brakes(BPS_FAULT_HIGH + 0.2f);
    check_eq(b.bps_oor, 1, "shorted-high sensor flagged");
    check_eq(b.brake_pressed, 0, "shorted sensor does not count as braking (RTD interlock)");

    b = control_brakes(BPS_FAULT_LOW - 0.1f);
    check_eq(b.bps_oor, 1, "open/low sensor flagged");
    check_eq(b.brake_pressed, 0, "open sensor does not count as braking");

    check(control_bps_psi(-5.0f) == 0.0f, "psi clamps at zero");
    check(control_bps_psi(BPS_FULL_V + 5.0f) == (float)BPS_FULL_PSI, "psi clamps at full scale");
}

static void test_bse_unit(void)
{
    printf("test_bse_unit\n");
    control_init(&cs);

    check_eq(control_bse(&cs, 0, 1.0f), 0, "full pedal without brake is fine");
    check_eq(control_bse(&cs, 1, BSE_TRIP_TPS - 0.02f), 0, "brake under the trip is fine");
    check_eq(control_bse(&cs, 1, BSE_TRIP_TPS + 0.02f), 1, "brake over the trip latches");
    check_eq(control_bse(&cs, 0, BSE_TRIP_TPS + 0.02f), 1, "brake released: still latched");
    check_eq(control_bse(&cs, 0, BSE_CLEAR_TPS + 0.02f), 1, "pedal above clear: still latched");
    check_eq(control_bse(&cs, 1, BSE_CLEAR_TPS + 0.02f), 1, "brake pressed again: still latched");
    check_eq(control_bse(&cs, 1, BSE_CLEAR_TPS * 0.5f), 0, "clears below clear, brake held");

    control_init(&cs);
    control_bse(&cs, 1, 1.0f);
    check_eq(control_bse(&cs, 0, BSE_CLEAR_TPS * 0.5f), 0, "clears below clear, brake released");
}

static void test_fault_debounce_unit(void)
{
    printf("test_fault_debounce_unit\n");
    control_init(&cs);
    check_eq(control_fault_debounce(&cs, 0, STEP_MS), 1, "starts tripped at boot");
    check_eq(control_fault_debounce(&cs, 0, STEP_MS), 0, "clears after a good step");

    uint32_t ms = 0;
    uint8_t trip = 0;
    while (!trip && ms < 1000u) {
        trip = control_fault_debounce(&cs, 1, STEP_MS);
        ms += STEP_MS;
    }
    check(trip, "persistent fault trips");
    check(ms > DISABLE_DEBOUNCE_MS, "not before the debounce time");
    check(ms <= DISABLE_DEBOUNCE_MS + 2u * STEP_MS, "within two steps of it");

    check_eq(control_fault_debounce(&cs, 0, STEP_MS), 1, "still tripped on the first good step");
    check_eq(control_fault_debounce(&cs, 0, STEP_MS), 0, "clears on the next");

    control_init(&cs);
    control_fault_debounce(&cs, 0, STEP_MS);
    control_fault_debounce(&cs, 0, STEP_MS);
    int tripped = 0;
    for (uint32_t t = 0; t < DISABLE_DEBOUNCE_MS / 2u; t += STEP_MS) {
        tripped += control_fault_debounce(&cs, 1, STEP_MS);
    }
    for (int i = 0; i < 100; i++) {
        tripped += control_fault_debounce(&cs, 0, STEP_MS);
    }
    check_eq(tripped, 0, "a fault shorter than the debounce never trips");
}

static void test_rtd_debounce_unit(void)
{
    printf("test_rtd_debounce_unit\n");

    rtd_init(&rs);
    int early = 0;
    for (uint32_t ms = 0; ms + STEP_MS <= RTD_DEBOUNCE_TRIP_MS; ms += STEP_MS) {
        early += rtd_debounce_update(&rs, 1, STEP_MS);
    }
    check_eq(early, 0, "no latch up to the trip time");

    uint32_t ms = RTD_DEBOUNCE_TRIP_MS - (RTD_DEBOUNCE_TRIP_MS % STEP_MS);
    uint8_t latched = 0;
    while (!latched && ms < 1000u) {
        latched = rtd_debounce_update(&rs, 1, STEP_MS);
        ms += STEP_MS;
    }
    check(latched, "latches when held");
    check(ms > RTD_DEBOUNCE_TRIP_MS && ms <= RTD_DEBOUNCE_TRIP_MS + 2u * STEP_MS,
          "latches just past the trip time");

    for (int i = 0; i < 1000; i++) {
        rtd_debounce_update(&rs, 1, STEP_MS);
    }
    check(rtd_hold_ms(&rs) <= RTD_DEBOUNCE_MAX_MS, "hold saturates at the ceiling");

    rtd_init(&rs);
    rtd_debounce_update(&rs, 1, 1000u);
    check_eq(rtd_hold_ms(&rs), RTD_DEBOUNCE_DT_MAX_MS, "one long dt is clamped");

    /* Contact chatter: 5 ms on, 5 ms off must never accumulate to a latch */
    rtd_init(&rs);
    int latches = 0;
    for (int i = 0; i < 2000; i++) {
        latches += rtd_debounce_update(&rs, (i & 1) == 0, STEP_MS);
    }
    check_eq(latches, 0, "chatter does not latch");

    /* Falls faster than it rises */
    rtd_init(&rs);
    for (uint32_t t = 0; t < 100u; t += STEP_MS) {
        rtd_debounce_update(&rs, 1, STEP_MS);
    }
    const uint32_t before = rtd_hold_ms(&rs);
    for (uint32_t t = 0; t < 50u; t += STEP_MS) {
        rtd_debounce_update(&rs, 0, STEP_MS);
    }
    check(before - rtd_hold_ms(&rs) > 50u, "hold falls faster than it rises");
}

static void test_pack_inverter(void)
{
    printf("test_pack_inverter\n");
    uint8_t d[8];

    check((CAN_HEARTBEAT_MASK & ~0x0Fu) == 0u, "heartbeat fits its 4 bits");

    control_pack_inverter(d, 437, 0, 0, 5);
    check_eq(d[0], 0xB5, "torque low byte");
    check_eq(d[1], 0x01, "torque high byte");
    check_eq(d[4], 0x01, "forward");
    check_eq(d[5] & 0x01, 1, "enabled");
    check_eq(d[5] >> 4, 5, "heartbeat in the high nibble");

    control_pack_inverter(d, -437, 0, 0, 0);
    check_eq(d[0], 0x4B, "negative torque low byte");
    check_eq(d[1], 0xFE, "negative torque high byte");

    control_pack_inverter(d, 0, 0, 1, 0);
    check_eq(d[5] & 0x01, 0, "disable command drops enable");

    control_pack_inverter(d, 0, 1, 0, 0);
    check_eq(d[5] & 0x01, 0, "lockout holds enable low");

    control_pack_inverter(d, 0, 0, 0, (uint8_t)CAN_HEARTBEAT_MASK);
    check_eq(d[5] >> 4, CAN_HEARTBEAT_MASK, "heartbeat at the mask");
}

static void test_torque_map(void)
{
    printf("test_torque_map\n");
    check(control_torque_map(-1.0f) == 0.0f, "negative pedal maps to 0");
    check(control_torque_map(TMAP_DRIVE_START) == 0.0f, "zero at drive start");
    check(fabsf(control_torque_map(TMAP_DEADBAND_HIGH) - 1.0f) < 1e-5f, "full at the high deadband");
    check(fabsf(control_torque_map(5.0f) - 1.0f) < 1e-5f, "clamped at full");

    int falling = 0;
    float last = 0.0f;
    for (int i = 0; i <= 100; i++) {
        const float x = control_torque_map((float)i / 100.0f);
        falling += x < last;
        last = x;
    }
    check_eq(falling, 0, "monotonic");
}

/* ---- unit: can_tx queue ---- */

static void test_can_tx_queue(void)
{
    printf("test_can_tx_queue\n");
    can_queue_t q;
    uint8_t d[8] = {1, 2, 3, 4, 5, 6, 7, 8};

    can_tx_init(&q);
    int accepted = 0;
    for (int i = 0; i < CAN_TX_QUEUE_LEN; i++) {
        accepted += can_tx_send(&q, (uint16_t)(0x100 + i), d, 8);
    }
    check_eq(accepted, CAN_TX_QUEUE_LEN, "queue accepts its full depth");
    check_eq(can_tx_send(&q, 0x1FF, d, 8), 0, "full queue refuses");
    check_eq(can_tx_dropped(&q), 1, "refusal counted as a drop");
    check_eq(can_tx_depth(&q), CAN_TX_QUEUE_LEN, "full depth");

    /* Pump: limited by free mailboxes, in order */
    can_tx_host_sent_count = 0;
    can_tx_host_refuse = 0;
    can_tx_host_free_mailboxes = 3;
    can_tx_pump(nullptr, &q);
    check_eq(can_tx_host_sent_count, 3, "pump sends only what the mailboxes take");
    check_eq(can_tx_depth(&q), CAN_TX_QUEUE_LEN - 3, "the rest stays queued");
    check_eq(can_tx_host_sent[0].std_id, 0x100, "oldest first");
    check_eq(can_tx_host_sent[2].std_id, 0x102, "in order");

    /* A refused send must not lose the frame */
    can_tx_host_free_mailboxes = 3;
    can_tx_host_refuse = 1;
    can_tx_pump(nullptr, &q);
    check_eq(can_tx_host_sent_count, 3, "refusing mailbox sends nothing");
    check_eq(can_tx_depth(&q), CAN_TX_QUEUE_LEN - 3, "refused frame stays queued");

    can_tx_host_refuse = 0;
    can_tx_host_free_mailboxes = 100;
    can_tx_pump(nullptr, &q);
    check_eq(can_tx_depth(&q), 0, "drains once the mailbox takes them");
    check_eq(can_tx_host_sent_count, CAN_TX_QUEUE_LEN, "every frame sent exactly once");
    check_eq(can_tx_host_sent[3].std_id, 0x103, "order kept across the refusal");
    check_eq(can_tx_host_sent[CAN_TX_QUEUE_LEN - 1].std_id, 0x100 + CAN_TX_QUEUE_LEN - 1, "to the end");

    check_eq(can_tx_send(&q, 0x200, d, 8), 1, "accepts again after draining");

    /* Frame contents */
    can_tx_init(&q);
    check_eq(can_tx_dropped(&q), 0, "init clears the drop count");
    can_tx_send(&q, 0x123, d, 12);
    check_eq(q.queue[0].dlc, 8, "dlc clamped to 8");
    can_tx_send(&q, 0x124, d, 3);
    check_eq(q.queue[1].dlc, 3, "short dlc kept");
    check_eq(q.queue[1].data[2], 3, "data copied");
    check_eq(q.queue[1].data[3] | q.queue[1].data[7], 0, "rest zero padded");
}

/* ---- core_step behavior ---- */

static void test_boot_safe(void)
{
    printf("test_boot_safe\n");
    sim_init(START_TICK);

    int torque_bad = 0, light_bad = 0, buzz_bad = 0, enable_bad = 0;
    const float tps_list[] = {0.0f, 0.3f, 0.6f, 1.0f};
    for (size_t k = 0; k < sizeof(tps_list) / sizeof(tps_list[0]); k++) {
        set_pedals(tps_list[k], false);
        for (int i = 0; i < 100; i++) {
            sim_step();
            torque_bad += sim.out.torque_request != 0;
            light_bad += sim.out.rtd_outputs.light_on;
            buzz_bad += sim.out.rtd_outputs.buzzer_on;
            enable_bad += inv_enabled();
        }
    }
    check_eq(torque_bad, 0, "no torque (drive or regen) before RTD");
    check_eq(light_bad, 0, "RTD light off before RTD");
    check_eq(buzz_bad, 0, "buzzer silent before RTD");
    check_eq(enable_bad, 0, "inverter command not enabled before RTD");
}

static void test_drive(void)
{
    printf("test_drive\n");
    check(drive_ready(), "reached RTD");

    check(settle(0.6f, false, 300) > 0, "positive torque with throttle");
    check(sim.out.torque_request <= static_cast<int32_t>(TORQUE_LIMIT_NM_X10), "within torque limit");
    check(inv_enabled(), "inverter enabled while driving");

    int32_t last = -1000000;
    int falling = 0;
    for (int i = 40; i <= 100; i += 5) {
        const int32_t t = settle((float)i / 100.0f, false, 200);
        if (t < last) {
            falling++;
        }
        last = t;
    }
    check_eq(falling, 0, "torque never falls as the pedal goes down");
    check(last > 0, "full pedal drives");
}

static void test_torque_envelope(void)
{
    printf("test_torque_envelope\n");
    check(drive_ready(), "reached RTD");

    const uint32_t rpms[] = {0u, 500u, 1000u, 3000u, 6000u, 9000u, 12000u};
    int bad = 0, cap_bad = 0;
    for (size_t r = 0; r < sizeof(rpms) / sizeof(rpms[0]); r++) {
        sim.in.snap.motor_speed = rpms[r];
        for (int i = 0; i <= 10; i++) {
            const int32_t t = settle((float)i / 10.0f, false, 100);
            if (t > static_cast<int32_t>(TORQUE_LIMIT_NM_X10) || t < -(int32_t)REGEN_PEAK_NM_X10) {
                bad++;
            }
            if (rpms[r] >= TORQUE_HIGH_SPEED_RPM && t > (int32_t)TORQUE_HIGH_SPEED_NM_X10) {
                cap_bad++;
            }
        }
    }
    check_eq(bad, 0, "torque stays in [-regen peak, torque limit]");
    check_eq(cap_bad, 0, "high-speed torque cap holds");
}

static void test_regen(void)
{
    printf("test_regen\n");
    check(drive_ready(), "reached RTD");

    if (!REGEN_ENABLE) {
        check(settle(0.0f, false, 300) >= 0, "no negative torque with regen disabled");
        return;
    }

    check(settle(0.0f, false, 500) < 0, "regen with foot off");
    check(inv_enabled(), "inverter stays enabled while regenerating");

    check_eq(settle(0.0f, true, 100), 0, "brake pressed cuts regen");
    check(settle(0.0f, false, 500) < 0, "regen returns when brake released");

    sim.speed_alive = false;
    check(settle(0.0f, false, MOTOR_SPEED_TIMEOUT_MS + 100u) >= 0, "stale motor speed cuts regen");
    sim.speed_alive = true;
    check(settle(0.0f, false, 500) < 0, "regen returns with fresh speed");

    set_limits(77000u, 40000u, false);
    check_eq(settle(0.0f, false, 300), 0, "no regen while BMS limits are not live");
    set_limits(77000u, 40000u, true);
    check(settle(0.0f, false, 500) < 0, "regen returns when limits are live");

    set_limits(77000u, 0u, true);
    check_eq(settle(0.0f, false, 300), 0, "no regen at CPL 0");
    set_limits(77000u, 40000u, true);

    /* A sensor fault cuts regen too, not just drive */
    sim.in.inputs.throttle.tps1_oor = 1;
    check_eq(settle(0.0f, false, DISABLE_DEBOUNCE_MS + 100u), 0, "fault: no regen either");
}

static void test_tick_wraparound(void)
{
    printf("test_tick_wraparound\n");
    /* tick_ms wraps (uint32) during RTD entry and the drive that follows */
    sim_init(0xFFFFFFFFu - 500u);
    check(enter_rtd(), "reached RTD across the wrap");

    int dropped = 0, no_torque = 0;
    set_pedals(0.6f, false);
    for (int i = 0; i < 3000 / (int)STEP_MS; i++) {
        sim_step();
        dropped += !sim.out.rtd_outputs.light_on;
        no_torque += i > 100 && sim.out.torque_request <= 0;
    }
    check(sim.t < 10000u, "tick counter actually wrapped");
    check_eq(dropped, 0, "RTD holds across the wrap");
    check_eq(no_torque, 0, "torque holds across the wrap");
}

/* ---- CAN frames from core_step ---- */

static void test_inverter_heartbeat(void)
{
    printf("test_inverter_heartbeat\n");
    sim_init(START_TICK);

    int bad = 0, state_bad = 0;
    uint8_t prev = 0;
    for (int i = 0; i < 3 * ((int)CAN_HEARTBEAT_MASK + 1) + 5; i++) {
        sim_step();
        const can_tx_frame_t *f = frame_for((uint16_t)CAN_ID_TX_INVERTER_CMD);
        if (!f) {
            bad++;
            continue;
        }
        const uint8_t hb = f->data[5] >> 4;
        if (i > 0 && hb != ((prev + 1u) & CAN_HEARTBEAT_MASK)) {
            bad++;
        }
        /* the app counter is bumped after the frame is packed */
        if (((hb + 1u) & CAN_HEARTBEAT_MASK) != sim.app.inverter.heartbeat_counter) {
            state_bad++;
        }
        prev = hb;
    }
    check_eq(bad, 0, "heartbeat in the frame counts up by one per step and wraps");
    check_eq(state_bad, 0, "frame matches the app counter");
}

static void test_inverter_command_follows_rtd(void)
{
    printf("test_inverter_command_follows_rtd\n");
    sim_init(START_TICK);

    /* Through the whole RTD entry the enable bit tracks the RTD light, never leads it */
    set_pedals(0.0f, true);
    sim.in.rtd_button = true;
    int mismatch = 0, steps = 0;
    for (uint32_t ms = 0; ms < 2000u; ms += STEP_MS) {
        sim_step();
        steps++;
        mismatch += inv_enabled() != sim.out.rtd_outputs.light_on;
    }
    check(sim.out.rtd_outputs.light_on, "entered RTD");
    check(steps > 10, "stepped through the entry");
    check_eq(mismatch, 0, "inverter enable == RTD state at every step");
}

static void test_inverter_lockout(void)
{
    printf("test_inverter_lockout\n");
    check(drive_ready(), "reached RTD");
    check(settle(0.6f, false, 300) > 0, "driving");
    check(inv_enabled(), "enabled");

    /* The inverter's lockout (cleared only by a disable command) holds enable low */
    sim.in.snap.inverter_lockout = true;
    run(STEP_MS * 3u);
    check(!inv_enabled(), "lockout holds the enable bit low");

    sim.in.snap.inverter_lockout = false;
    run(STEP_MS * 3u);
    check(inv_enabled(), "enable returns when lockout clears");
}

static void test_debug_frames(void)
{
    printf("test_debug_frames\n");
    sim_init(START_TICK);
    sim.in.reset_cause = 0x42;

    run(100);
    check(!frame_for((uint16_t)CAN_ID_TX_DEBUG) && !frame_for((uint16_t)CAN_ID_TX_RTD) &&
              !frame_for((uint16_t)CAN_ID_TX_LOOP) && !frame_for((uint16_t)CAN_ID_TX_LIMITS),
          "no telemetry without a print tick");

    /* Boot: not RTD, inverter held disabled */
    print_step();
    const can_tx_frame_t *dbg = frame_for((uint16_t)CAN_ID_TX_DEBUG);
    const can_tx_frame_t *rtdf = frame_for((uint16_t)CAN_ID_TX_RTD);
    check(dbg && rtdf, "telemetry frames on a print tick");
    if (dbg && rtdf) {
        check_eq(rtdf->dlc, 2, "RTD frame dlc");
        check_eq(rtdf->data[0], 0, "RTD frame: not ready");
        check_eq(rtdf->data[1], 0x42, "RTD frame: reset cause");
        check_eq((dbg->data[4] >> 1) & 1, 0, "debug: not ready to drive");
        check_eq(dbg->data[4] & 1, 1, "debug: inverter disabled");
    }

    /* Driving */
    check(drive_ready(), "reached RTD");
    sim.in.reset_cause = 0x42;
    settle(0.6f, false, 300);
    print_step();
    dbg = frame_for((uint16_t)CAN_ID_TX_DEBUG);
    rtdf = frame_for((uint16_t)CAN_ID_TX_RTD);
    if (dbg && rtdf) {
        check_eq(rtdf->data[0], 1, "RTD frame: ready");
        check_eq((dbg->data[4] >> 1) & 1, 1, "debug: ready to drive");
        check_eq(dbg->data[4] & 1, 0, "debug: inverter not disabled");
        check_eq((dbg->data[4] >> 2) & 1, 0, "debug: no BSE");
        check_eq(dbg->data[0], 0, "debug: ready pin fresh");
    } else {
        check(0, "telemetry frames while driving");
    }

    /* BSE */
    settle(0.6f, true, 200);
    print_step();
    dbg = frame_for((uint16_t)CAN_ID_TX_DEBUG);
    check(dbg && ((dbg->data[4] >> 2) & 1) == 1, "debug: BSE reported");
    check(dbg && (dbg->data[4] & 1) == 1, "debug: inverter disabled by BSE");

    /* Ready pin loss */
    check(drive_ready(), "reached RTD");
    sim.ready_pin_alive = false;
    run(RTD_TIMEOUT_MS + 100u);
    print_step();
    dbg = frame_for((uint16_t)CAN_ID_TX_DEBUG);
    check(dbg && dbg->data[0] == 1, "debug: ready pin timeout reported");
}

static void test_loop_frame(void)
{
    printf("test_loop_frame\n");
    sim_init(START_TICK);
    can_tx_frame_t f{};

    sim.app.loop.loop_dt_max_ms = 7;
    print_step();
    const can_tx_frame_t *p = frame_for((uint16_t)CAN_ID_TX_LOOP);
    check(p != nullptr, "loop frame sent");
    if (p) {
        f = *p;
        check_eq(f.data[7], 7, "worst loop dt in the last byte");
        check_eq(f.data[0] | f.data[1] | f.data[2] | f.data[3] | f.data[4] | f.data[5] | f.data[6], 0,
                 "rest zero");
    }

    sim.app.loop.loop_dt_max_ms = 1000;
    print_step();
    p = frame_for((uint16_t)CAN_ID_TX_LOOP);
    check(p && p->data[7] == 255, "worst loop dt saturates at 255");
}

static void test_limits_frame(void)
{
    printf("test_limits_frame\n");
    check(drive_ready(), "reached RTD");

    sim.in.snap.motor_speed = RPM;
    settle(1.0f, false, 300);
    print_step();
    const can_tx_frame_t *f = frame_for((uint16_t)CAN_ID_TX_LIMITS);
    check(f != nullptr, "limits frame sent");
    if (f) {
        check_eq(u16le(&f->data[4]), car_limits_0p1kw(77000u), "DPL in use, 0.1 kW");
        check((f->data[6] & CONTROL_LIMITS_LIVE) != 0, "flagged live");
        check((f->data[6] & CONTROL_LIMITS_LIMP) == 0, "not limp");
        check(sim.out.torque_request <= (int32_t)u16le(f->data), "torque within the drive limit it reports");
        if (!REGEN_ENABLE) {
            check_eq(u16le(&f->data[2]), 0, "no regen limit with regen disabled");
        } else {
            check(u16le(&f->data[2]) <= (uint16_t)REGEN_PEAK_NM_X10, "regen limit within the peak");
        }
    }

    set_limits(77000u, 40000u, false);
    run(100);
    print_step();
    f = frame_for((uint16_t)CAN_ID_TX_LIMITS);
    check(f && (f->data[6] & CONTROL_LIMITS_LIMP) && (f->data[6] & CONTROL_LIMITS_STALE) &&
              !(f->data[6] & CONTROL_LIMITS_LIVE),
          "stale BMS reported as limp + stale");
    check(f && u16le(&f->data[4]) == car_limits_0p1kw(CAR_LIMITS_LIMP_DPL_W), "limp DPL reported");
}

static void test_bps_frame(void)
{
    printf("test_bps_frame\n");
    sim_init(START_TICK);

    const float v = (BPS_SETPOINT_V + BPS_FAULT_HIGH) / 2.0f;
    sim.in.inputs.brakes.bps = v;
    sim.in.inputs.brakes.brake_pressed = 1;
    sim.in.inputs.brakes.bps_oor = 1;
    sim.in.inputs.adcs.bps_adc = 0x0ABC;

    can_tx_frame_t f{};
    check(wait_frame((uint16_t)CAN_ID_TX_BPS, BPS_TX_MS + STEP_MS, &f), "BPS frame sent");
    check_eq(f.dlc, CAN_BPS_DLC, "BPS dlc");
    check_eq(u16le(f.data), (uint16_t)(control_bps_psi(v) / BPS_CAN_PSI_PER_BIT + 0.5f), "psi");
    check_eq(f.data[2], 0xBC, "adc low byte");
    check_eq(f.data[3], 0x0A, "adc high byte");
    check_eq(f.data[4], 0x03, "pressed + oor bits");

    sim.in.inputs.brakes.brake_pressed = 0;
    sim.in.inputs.brakes.bps_oor = 0;
    check(wait_frame((uint16_t)CAN_ID_TX_BPS, BPS_TX_MS + STEP_MS, &f), "next BPS frame sent");
    check_eq(f.data[4], 0x00, "bits clear");
}

static void test_periodic_tx(void)
{
    printf("test_periodic_tx\n");
    sim_init(START_TICK);

    int bps = 0, ver = 0, bad_dlc = 0;
    for (int i = 0; i < 2000 / (int)STEP_MS; i++) {
        sim_step();
        const can_tx_frame_t *b = frame_for((uint16_t)CAN_ID_TX_BPS);
        const can_tx_frame_t *v = frame_for((uint16_t)VERSION_CAN_ID);
        bps += b != nullptr;
        ver += v != nullptr;
        bad_dlc += (b && b->dlc != CAN_BPS_DLC) || (v && v->dlc != VERSION_DLC);
    }
    check(abs(bps - 2000 / (int)BPS_TX_MS) <= 1, "BPS frame sent at its period");
    check(abs(ver - 2000 / (int)VERSION_TX_MS) <= 1, "version frame sent at its period");
    check_eq(bad_dlc, 0, "periodic frame dlc");
}

static void test_telemetry_gating(void)
{
    printf("test_telemetry_gating\n");
    sim_init(START_TICK);

    check_eq(sim.app.seen_print, 0, "starts unseen");
    int stray = 0;
    for (int i = 0; i < 100 / (int)STEP_MS; i++) {
        sim_step();
        stray += frame_for((uint16_t)CAN_ID_TX_DEBUG) != nullptr;
    }
    check_eq(stray, 0, "no telemetry without a print tick");
    check_eq(sim.app.seen_print, 0, "still unseen");

    print_step();
    check_eq(sim.app.seen_print, 1, "tick 1 consumed");
    check(frame_for((uint16_t)CAN_ID_TX_DEBUG) != nullptr, "telemetry sent on tick 1");

    sim_step();
    check(frame_for((uint16_t)CAN_ID_TX_DEBUG) == nullptr, "not resent on the same tick");

    print_step();
    check_eq(sim.app.seen_print, 2, "tick 2 consumed");
    check(frame_for((uint16_t)CAN_ID_TX_DEBUG) != nullptr, "telemetry sent on tick 2");
}

static void test_can_budget(void)
{
    printf("test_can_budget\n");
    sim_init(START_TICK);

    /* First step with a print tick is the worst case: every periodic frame is due too */
    print_step();
    const int expected = 7 + (REGEN_ENABLE ? 1 : 0);
    check_eq(sim.frame_n, expected, "frames in the worst-case step");
    check(sim.frame_n <= CAN_TX_QUEUE_LEN, "fits in the queue");

    int dup = 0;
    for (uint8_t i = 0; i < sim.frame_n; i++) {
        for (uint8_t j = (uint8_t)(i + 1); j < sim.frame_n; j++) {
            dup += sim.frames[i].std_id == sim.frames[j].std_id;
        }
    }
    check_eq(dup, 0, "no two frames share a CAN id");

    /* Sustained: a print tick every step must not drop anything */
    mon_max_frames = 0;
    const int dropped_before = mon_dropped;
    for (int i = 0; i < 1000; i++) {
        print_step();
    }
    check_eq(mon_dropped - dropped_before, 0, "no drops with telemetry every step");
    check(mon_max_frames <= CAN_TX_QUEUE_LEN / 2, "at least 2x headroom in the queue");
}

/* ---- FSAE rules through core_step ---- */

static void test_rtd_requires_brake(void)
{
    printf("test_rtd_requires_brake\n");
    sim_init(START_TICK);

    /* Button alone must not enable drive */
    set_pedals(0.0f, false);
    sim.in.rtd_button = true;
    int lit = 0;
    for (int i = 0; i < 3000 / (int)STEP_MS; i++) {
        sim_step();
        lit += sim.out.rtd_outputs.light_on;
    }
    check_eq(lit, 0, "RTD button without brake does nothing");
    sim.in.rtd_button = false;

    /* Brake alone must not either */
    set_pedals(0.0f, true);
    run(1000);
    check(!sim.out.rtd_outputs.light_on, "brake without button does nothing");

    /* Both do */
    sim.in.rtd_button = true;
    run(3000);
    check(sim.out.rtd_outputs.light_on, "brake + button enters RTD");
}

static void test_rtd_blocked_by_throttle()
{
    printf("test_rtd_blocked_by_throttle\n");
    sim_init(START_TICK);

    /* RTD not entered if throttle is held */
    sim.in.rtd_button = true;
    set_pedals(TMAP_DEADBAND_LOW + 0.01f, true);
    run(100);
    check(!sim.out.rtd_outputs.light_on, "RTD blocked while throttle active");
    run(2900);
    check(!sim.out.rtd_outputs.light_on, "RTD remains blocked while throttle held");
}

static void test_rtd_glitch(void)
{
    printf("test_rtd_glitch\n");
    sim_init(START_TICK);

    set_pedals(0.0f, true);
    sim.in.rtd_button = true;
    run(RTD_DEBOUNCE_TRIP_MS / 2u);
    sim.in.rtd_button = false;
    int lit = 0;
    for (int i = 0; i < 1000 / (int)STEP_MS; i++) {
        sim_step();
        lit += sim.out.rtd_outputs.light_on;
    }
    check_eq(lit, 0, "a short press does not enter RTD");
}

static void test_rtd_needs_ready_pin(void)
{
    printf("test_rtd_needs_ready_pin\n");
    sim_init(START_TICK);
    sim.ready_pin_alive = false;

    set_pedals(0.0f, true);
    sim.in.rtd_button = true;
    int lit = 0;
    for (int i = 0; i < 2000 / (int)STEP_MS; i++) {
        sim_step();
        lit += sim.out.rtd_outputs.light_on;
    }
    check_eq(lit, 0, "no RTD without the ready pin");

    sim.ready_pin_alive = true;
    run(1000);
    check(sim.out.rtd_outputs.light_on, "RTD once the ready pin is seen");
}

static void test_rtd_buzzer(void)
{
    printf("test_rtd_buzzer\n");
    sim_init(START_TICK);

    set_pedals(0.0f, true);
    sim.in.rtd_button = true;

    uint32_t buzz_ms = 0;
    bool started = false, restarted = false, ended = false;
    for (uint32_t ms = 0; ms < 8000u; ms += STEP_MS) {
        sim_step();
        if (ms == 4000u) {
            sim.in.rtd_button = false;
        }
        if (sim.out.rtd_outputs.buzzer_on) {
            if (ended) {
                restarted = true;
            }
            started = true;
            buzz_ms += STEP_MS;
        } else if (started) {
            ended = true;
        }
    }
    check(started, "buzzer sounds on entering RTD");
    check(buzz_ms >= RULE_BUZZER_MIN_MS, "buzzer sounds for at least 1 s");
    check(buzz_ms <= RULE_BUZZER_MAX_MS, "buzzer sounds for at most 3 s");
    check(!restarted, "buzzer sounds once per RTD entry");
    check(!sim.out.rtd_outputs.buzzer_on, "buzzer off afterwards");
}

static void test_bse_shutdown(void)
{
    printf("test_bse_shutdown\n");
    check(drive_ready(), "reached RTD");
    check(settle(0.6f, false, 300) > 0, "driving before the fault");
    check(0.6f >= BSE_TRIP_TPS, "test pedal is past the trip point");

    /* Brake + pedal past the trip: torque must stop within the fault budget */
    set_pedals(0.6f, true);
    const uint32_t t = cut_time_ms(RULE_FAULT_MAX_MS + 2u * STEP_MS);
    check(t <= DISABLE_DEBOUNCE_MS + 3u * STEP_MS, "brake + throttle shuts torque off in time");
    check_eq(sim.app.control.bse, 1, "BSE latched");
    check(!inv_enabled(), "inverter command disabled by BSE");

    /* Releasing the brake alone must not restore it */
    check_eq(settle(0.6f, false, 300), 0, "stays off with brake released, pedal still down");
    check(!inv_enabled(), "inverter still disabled");

    /* Lifting partway, still above the clear point, must not either */
    check_eq(settle(BSE_CLEAR_TPS + 0.03f, false, 300), 0, "stays off with pedal above the clear point");
    check_eq(settle(0.6f, false, 300), 0, "pressing again from there is still off");
    check_eq(sim.app.control.bse, 1, "BSE still latched");

    /* Below the clear point: reset, drive again */
    settle(BSE_CLEAR_TPS * 0.5f, false, 300);
    check_eq(sim.app.control.bse, 0, "BSE cleared below the clear point");
    check(settle(0.6f, false, 300) > 0, "drive returns once pedal went below it");
    check(inv_enabled(), "inverter enabled again");
}

static void test_bse_reset_with_brake(void)
{
    printf("test_bse_reset_with_brake\n");
    check(drive_ready(), "reached RTD");
    settle(0.6f, true, 200);
    check_eq(sim.out.torque_request, 0, "tripped");

    /* Reset is by pedal travel, with or without the brake held */
    settle(BSE_CLEAR_TPS * 0.5f, true, 300);
    check_eq(sim.app.control.bse, 0, "reset with the brake still held");
    settle(0.0f, false, 100);
    check(settle(0.6f, false, 300) > 0, "drive after releasing the brake");
}

static void test_bse_no_nuisance(void)
{
    printf("test_bse_no_nuisance\n");
    check(drive_ready(), "reached RTD");

    /* Braking with the pedal under the trip point is legal and must not latch */
    settle(BSE_TRIP_TPS - 0.05f, true, 500);
    check_eq(sim.app.control.bse, 0, "pedal under the trip + brake does not latch");
    check(settle(0.6f, false, 300) > 0, "and drive is unaffected");

    /* Brake stab with the pedal off is normal */
    settle(0.0f, true, 300);
    check_eq(sim.app.control.bse, 0, "brake with pedal off does not latch");
    check(settle(0.6f, false, 300) > 0, "drive after a brake stab");
}

typedef void (*fault_set_fn)(uint8_t on);
static void f_tps1_oor(uint8_t on) { sim.in.inputs.throttle.tps1_oor = on; }
static void f_tps2_oor(uint8_t on) { sim.in.inputs.throttle.tps2_oor = on; }
static void f_disagree(uint8_t on) { sim.in.inputs.throttle.tps_disagree = on; }
static void f_bps_oor(uint8_t on) { sim.in.inputs.brakes.bps_oor = on; }

static void test_sensor_faults_cut_torque(void)
{
    printf("test_sensor_faults_cut_torque\n");
    const struct {
        const char *name;
        fault_set_fn set;
    } faults[] = {
        {"TPS1 open/short", f_tps1_oor},
        {"TPS2 open/short", f_tps2_oor},
        {"APPS implausibility", f_disagree},
        {"brake sensor open/short", f_bps_oor},
    };

    char msg[96];
    for (size_t k = 0; k < sizeof(faults) / sizeof(faults[0]); k++) {
        check(drive_ready(), "reached RTD");
        check(settle(0.6f, false, 300) > 0, "driving before the fault");

        faults[k].set(1);
        const uint32_t t = cut_time_ms(RULE_FAULT_MAX_MS + 100u);
        snprintf(msg, sizeof(msg), "%s: torque off within the fault budget", faults[k].name);
        check(t <= DISABLE_DEBOUNCE_MS + 3u * STEP_MS, msg);
        snprintf(msg, sizeof(msg), "%s: inverter command disabled", faults[k].name);
        check(!inv_enabled(), msg);

        int back = 0, enabled = 0;
        for (int i = 0; i < 400 / (int)STEP_MS; i++) {
            sim_step();
            back += sim.out.torque_request != 0;
            enabled += inv_enabled();
        }
        snprintf(msg, sizeof(msg), "%s: torque stays off while the fault persists", faults[k].name);
        check_eq(back, 0, msg);
        snprintf(msg, sizeof(msg), "%s: inverter stays disabled while it persists", faults[k].name);
        check_eq(enabled, 0, msg);

        faults[k].set(0);
        snprintf(msg, sizeof(msg), "%s: drive returns when it clears", faults[k].name);
        check(settle(0.6f, false, 300) > 0, msg);
    }
}

static void test_fault_glitch_ignored(void)
{
    printf("test_fault_glitch_ignored\n");
    check(drive_ready(), "reached RTD");
    settle(0.6f, false, 300);

    /* A fault shorter than the debounce must not drop torque */
    sim.in.inputs.throttle.tps1_oor = 1;
    int dropped = 0;
    for (uint32_t ms = 0; ms < DISABLE_DEBOUNCE_MS / 2u; ms += STEP_MS) {
        sim_step();
        dropped += sim.out.torque_request <= 0 || !inv_enabled();
    }
    sim.in.inputs.throttle.tps1_oor = 0;
    for (int i = 0; i < 200 / (int)STEP_MS; i++) {
        sim_step();
        dropped += sim.out.torque_request <= 0 || !inv_enabled();
    }
    check_eq(dropped, 0, "a short sensor glitch does not cut torque");
}

static void test_power_limit(void)
{
    printf("test_power_limit\n");

    /* Accumulator power is estimated as shaft power / DRIVE_EFFICIENCY.
       0.5% slack for the x10 rounding. */
    const uint32_t dpls[] = {20000u, 40000u, RULE_POWER_LIMIT_W};
    int bad = 0;
    for (size_t k = 0; k < sizeof(dpls) / sizeof(dpls[0]); k++) {
        check(drive_ready(), "reached RTD");
        set_limits(dpls[k], 40000u, true);
        for (uint32_t rpm = 500; rpm <= 12000; rpm += 500) {
            sim.in.snap.motor_speed = rpm;
            const int32_t t = settle(1.0f, false, 100);
            if (t > 0 && accumulator_w(t, rpm) > 1.005f * (float)dpls[k]) {
                bad++;
            }
        }
    }
    check_eq(bad, 0, "drive power within the BMS discharge limit (up to 80 kW)");

    check(drive_ready(), "reached RTD");
    set_limits(RULE_POWER_LIMIT_W, 40000u, false);
    bad = 0;
    for (uint32_t rpm = 500; rpm <= 12000; rpm += 500) {
        sim.in.snap.motor_speed = rpm;
        const int32_t t = settle(1.0f, false, 100);
        if (t > 0 && accumulator_w(t, rpm) > 1.005f * (float)CAR_LIMITS_LIMP_DPL_W) {
            bad++;
        }
    }
    check_eq(bad, 0, "limp mode (stale BMS) uses the limp power limit");
}

static void test_ready_pin_loss(void)
{
    printf("test_ready_pin_loss\n");
    check(drive_ready(), "reached RTD");
    check(settle(0.6f, false, 300) > 0, "driving");

    /* Loss of the inverter ready signal must stop torque */
    sim.ready_pin_alive = false;
    check_eq(settle(0.6f, false, RTD_TIMEOUT_MS + 100u), 0, "torque off after ready pin goes stale");
    check(!sim.out.rtd_outputs.light_on, "RTD dropped after ready pin goes stale");
    check(!inv_enabled(), "inverter command disabled");

    /* ...and must not come back without a new RTD sequence */
    sim.ready_pin_alive = true;
    check_eq(settle(0.6f, false, 500), 0, "no torque after ready pin returns, until RTD again");
    check(!inv_enabled(), "inverter still disabled");
    check(enter_rtd(), "RTD sequence works again");
    check(settle(0.6f, false, 300) > 0, "driving after a new RTD");
}

static void test_invariants(void)
{
    printf("test_invariants (%d steps across all tests)\n", mon_steps);
    check_eq(mon_inverter_frame, 0, "exactly one inverter command every step");
    check_eq(mon_torque_mismatch, 0, "inverter frame torque == torque_request");
    check_eq(mon_enabled_outside_rtd, 0, "inverter never enabled outside RTD");
    check_eq(mon_torque_while_disabled, 0, "no torque with the inverter disabled");
    check_eq(mon_dropped, 0, "no CAN frame dropped");
}

int main(void)
{
    test_config_vs_rules();

    test_apps_unit();
    test_bps_unit();
    test_bse_unit();
    test_fault_debounce_unit();
    test_rtd_debounce_unit();
    test_pack_inverter();
    test_torque_map();
    test_can_tx_queue();

    test_boot_safe();
    test_drive();
    test_torque_envelope();
    test_regen();
    test_tick_wraparound();

    test_inverter_heartbeat();
    test_inverter_command_follows_rtd();
    test_inverter_lockout();
    test_debug_frames();
    test_loop_frame();
    test_limits_frame();
    test_bps_frame();
    test_periodic_tx();
    test_telemetry_gating();
    test_can_budget();

    test_rtd_requires_brake();
    test_rtd_glitch();
    test_rtd_needs_ready_pin();
    test_rtd_blocked_by_throttle();
    test_rtd_buzzer();
    test_bse_shutdown();
    test_bse_reset_with_brake();
    test_bse_no_nuisance();
    test_sensor_faults_cut_torque();
    test_fault_glitch_ignored();
    test_power_limit();
    test_ready_pin_loss();

    test_invariants();

    printf("\n%d checks, %d failures\n", checks, failures);
    return failures != 0;
}