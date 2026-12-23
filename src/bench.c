#include "app.h"
#include "config.h"
#if !MANUAL_THROTTLE
#include "adc.h"
#endif
#include "bench_debug.h"
#include "board.h"
#include "clock.h"
#include "i2c.h"
#include "mpu6500.h"
#include "pipeline.h"
#include "remote.h"
#include "spl06.h"
#include "main.h"
#if TOYFC_PID_CAPTURE
#include "pid_capture.h"
#endif
#if RF_TELEMETRY
#include "rf24.h"
#if RF_PID_TRACE
#include "pid_trace.h"
#endif
#endif

#if !TOYFC_BENCH || MOTOR_TEST || RC_SOURCE_UART
#error "Requires the v2 RC and estimator application."
#endif

volatile BenchDebug g_bench_debug;
static BenchDebug d = {.magic = BENCH_MAGIC,
                       .drive.live = MANUAL_THROTTLE   ? FW_MANUAL
                                     : PROPS_OFF_CHECK ? FW_MOTOR_CHECK
                                     : ENABLE_MOTORS   ? FW_AUTO
                                                       : FW_LOCKED};
static Pipeline pipeline;
static Remote rc;
#if ENABLE_MOTORS
#if !RF_TELEMETRY || !ENABLE_LEDS || !ENABLE_IWDG
#error "Drive requires RC, warning lights and watchdog."
#endif
#if !MANUAL_THROTTLE
static uint32_t battery_ms;
#endif
#if PROPS_OFF_CHECK
#include "props_check.h"
static PropsCheck props;
#define DUTY_LIMIT CHECK_CAP
#define OUTPUT_AGE_LIMIT CHECK_LINK_MS
#else
static Drive drive;
#define DUTY_LIMIT DRIVE_ceiling
#define OUTPUT_AGE_LIMIT (RX_TIMEOUT_US / 1000u)
#if !MANUAL_THROTTLE
static const DriveProfile profile = {
    .idle = DRIVE_idle, .ceiling = DRIVE_ceiling, .hover = DRIVE_hover,
    .cutoff_mv = DRIVE_cutoff_mv, .land_mv = DRIVE_land_mv,
    .arm_mv = DRIVE_arm_mv, .max_mv = DRIVE_max_mv
};
#endif
#endif

static void inhibit(uint32_t reason)
{
    motors_off();
#if PROPS_OFF_CHECK
    check_stop(&props, &d.drive, &rc, &pipeline, reason);
#else
    drive_stop(&drive, &rc, &pipeline, reason);
    d.drive = drive.report;
#endif
    d.mix = (Allocation){0};
}
#endif

#if !MANUAL_THROTTLE
// ADC is available only to the bench and calibrated automatic builds.
static BatteryFilter battery_filter;
static bool adc_ready, adc_pending;

static void battery_start(void)
{
    adc_pending = HAL_ADC_Start(&hadc1) == HAL_OK;
    if (!adc_pending) battery_push(&battery_filter, &d.battery, UINT32_MAX);
}

static void battery_tick(void)
{
    if (!adc_ready) return;
    if (adc_pending) {
        adc_pending = false;
        if (HAL_ADC_PollForConversion(&hadc1, 0) == HAL_OK) {
            battery_push(&battery_filter, &d.battery, HAL_ADC_GetValue(&hadc1));
#if ENABLE_MOTORS
            if (!battery_filter.count && d.battery.status == VBAT_MEASURED) {
                battery_ms = HAL_GetTick();
            }
#endif
        } else {
            battery_push(&battery_filter, &d.battery, UINT32_MAX);
        }
    }
    if (d.loops % 5u == 1u) battery_start();
}
#endif

static void publish_swd(void)
{
    d.att = pipeline.attitude;
    const Vertical *v = &pipeline.vertical;
    d.z = v->z;
    d.vz = v->vz;
    d.p0 = v->p0;
    d.az = v->az;
    d.bias = v->bias;
    d.baro_z = v->baro_z;
    d.age = v->age;
    d.rejected = v->rejected;
    d.control = pipeline.output;
    d.rc_state = rc.state;
    d.rc_valid = rc.valid;
    d.rc_rejected = rc.rejected;
    d.rc_age_ms = rc.valid ? d.uptime_ms - rc.last_ms : UINT32_MAX;
    d.rc_lift = rc.sticks.lift;
    d.rc_yaw = rc.sticks.yaw;
    d.rc_pitch = rc.sticks.pitch;
    d.rc_roll = rc.sticks.roll;
    d.rc_safety = rc.safety;
    d.rc_keys = rc.keys;
    d.rc_hold_ms = rc.pressing ? rc.last_ms - rc.press_ms : 0;
    d.target_q = rc.target.q;
    d.target_height_m = rc.target.height_m;
    // Invalidate first. A forward SWD read spanning publication sees
    // either seq=0 or a different end_seq and must retry.
    d.end_seq++;
    if (!d.end_seq) d.end_seq++;
    g_bench_debug.seq = 0;
    __DMB();
    g_bench_debug = d; // d.seq stays zero
    __DMB();
    g_bench_debug.seq = d.end_seq;
}

static void publish(void)
{
    d.uptime_ms = HAL_GetTick();
#if MANUAL_THROTTLE
    // One solid LED per permission. No flight phases or fault blink codes.
    leds_status_write(rc.safety == RC_LOCKED, rc.safety == RC_ARMED, rc.safety == RC_ESTOP, false);
#else
    static uint32_t last_baro_count, last_baro_ms;
    static bool baro_recent;
    if (d.baro_samples != last_baro_count) {
        last_baro_count = d.baro_samples;
        last_baro_ms = d.uptime_ms;
        baro_recent = true;
    }
    if (d.uptime_ms - last_baro_ms >= 500u) baro_recent = false;
    uint32_t blink_ms = rc.state == RC_ACTIVE ? 400u : 1000u;
    bool blink = d.uptime_ms % blink_ms < blink_ms / 2u;
    if (rc.safety == RC_ESTOP) {
        bool phase = d.uptime_ms % 400u < 200u;
        leds_status_write(phase, !phase, phase, !phase);
    } else if (d.drive.live == FW_MOTOR_CHECK && d.drive.reason == D_VBAT) {
        bool pulse = d.uptime_ms % 1000u < 300u;
        leds_status_write(pulse, pulse, pulse, pulse);
    } else if (d.drive.live == FW_MOTOR_CHECK && d.drive.phase >= 2 && d.drive.phase <= 5) {
        unsigned i = d.drive.phase - 2;
        bool on = !d.drive.duty[i] || d.uptime_ms % 400u < 200u;
        leds_status_write(on && i == 0, on && i == 1, on && i == 2, on && i == 3);
    } else if (d.drive.live == FW_AUTO && (d.drive.phase == DRIVE_LAND || d.drive.reason == D_LOW)) {
        bool phase = d.uptime_ms % 600u < 300u;
        leds_status_write(phase, phase, phase, phase);
    } else {
        if (rc.safety == RC_ARMED) blink = true;
        if (rc.pressing) blink = d.uptime_ms % 200u < 100u;
        leds_status_write(blink, (d.flags & BENCH_CALIBRATED) && pipeline.attitude_valid, baro_recent,
                          pipeline.height_valid && pipeline.control_valid);
    }
#endif
    publish_swd();
}

// On a failed start, retain read-only identification and configuration
// diagnostics from both possible addresses for inspection via SWD.
volatile uint32_t g_baro_probe[2][4];

static void probe_baro(void)
{
    for (uint32_t i = 0; i < 2; ++i) {
        uint8_t addr = 0x76 + i;
        uint8_t regs[] = {0x0d, 0x08, 0x06, 0x10};
        for (uint32_t j = 0; j < 4; ++j) {
            uint8_t b[4] = {0};
            bool ack = i2c_read_regs(addr, regs[j], b, j < 2 ? 1 : 4);
            g_baro_probe[i][j] =
                ack ? ((uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | b[3])
                    : 0xffffffffu;
        }
    }
}

static void init_sensors(void)
{
    for (;;) {
        i2c_init();
        if (!mpu6500_init()) {
            ++d.init_errors;
        } else if (!mpu6500_calibrate()) {
            ++d.cal_retries;
        } else {
            break;
        }
        publish();
        delay_ms(250);
    }
    d.flags = BENCH_CALIBRATED;
    d.gyro_bias_dps = mpu6500_gyro_bias_dps();
    if (spl06_init()) {
        d.flags |= BENCH_SPL06;
        d.baro_addr = spl06_address();
        d.baro_id = spl06_id();
    } else {
        ++d.baro_errors;
        probe_baro();
    }
    publish();
}

static bool read_imu(void)
{
    bool ok = mpu6500_read(&d.imu);
    if (!ok) {
        ++d.imu_errors;
        d.imu = (Sample){0};
        i2c_init();
    }
    return ok;
}

static bool read_pressure(void)
{
    int fresh = 0;
    if (d.baro_addr) {
        fresh = spl06_poll(&d.pressure_pa, &d.temp_c);
        if (fresh < 0) ++d.baro_errors;
        if (fresh > 0) ++d.baro_samples;
    }
    return fresh > 0;
}

#if ENABLE_MOTORS
static void write_motors(uint32_t start, uint32_t period)
{
    if (rc.safety != RC_ARMED
#if !MANUAL_THROTTLE
        || d.drive.phase < DRIVE_RAMP
#endif
    ) {
        motors_off();
    } else if (HAL_GetTick() - rc.last_ms >= OUTPUT_AGE_LIMIT) {
        inhibit(D_LINK);
    } else if (time_cycles() - start >= period) {
        inhibit(D_TIMING);
    } else if (!motors_apply(d.drive.duty, DUTY_LIMIT)) {
        inhibit(D_OUTPUT);
    }
}
#endif

static void run_control(uint32_t elapsed, bool imu_ok, bool baro_fresh)
{
    float dt = (float)elapsed / (float)SystemCoreClock;

#if MANUAL_THROTTLE
    d.mix = drive_tick(&drive, &rc, &pipeline, HAL_GetTick(), dt,
                       imu_ok ? &d.imu : NULL, baro_fresh, d.pressure_pa);
    d.drive = drive.report;
#elif ENABLE_MOTORS && !PROPS_OFF_CHECK
    d.mix = drive_tick(&drive, &profile, (DriveBattery){d.battery, battery_ms}, &rc, &pipeline,
                       HAL_GetTick(), dt, imu_ok ? &d.imu : NULL, baro_fresh, d.pressure_pa);
    d.drive = drive.report;
#else
    d.mix = control_tick(&rc, &pipeline, HAL_GetTick(), dt, imu_ok ? &d.imu : NULL, baro_fresh,
                         d.pressure_pa);
#if PROPS_OFF_CHECK
    check_step(&props, &d.drive, &rc, &pipeline, (DriveBattery){d.battery, battery_ms}, HAL_GetTick(),
               dt);
    if (rc.safety != RC_ARMED) d.mix = (Allocation){0};
#elif TOYFC_PID_CAPTURE
    pid_capture_tick(&pipeline, d.imu.g, d.dt_us,
                     rc.safety == RC_LOCKED && !rc.keys && d.battery.status == VBAT_NEAR_ZERO &&
                         d.battery.mv <= 50 && d.battery.raw <= 32 && imu_ok);
#endif
#endif
}

static void update_health(bool ok)
{
    if (pipeline.attitude_valid)
        d.flags |= BENCH_ATTITUDE;
    else if (ok)
        ++d.att_errors;
    if (pipeline.height_valid) {
        d.flags |= BENCH_HEIGHT;
        if (!pipeline.datum_frozen) d.flags |= BENCH_GROUND;
    }
    if (pipeline.control_valid) d.flags |= BENCH_CONTROL;
}

#if RF_TELEMETRY
static void service_radio(void)
{
    // Keep the original radio cadence independent of pressure readiness.
    if (d.loops % 3u == 0u) return;
    uint8_t packet[RC_PACKET_BYTES];
    if (!rf_bench_service(HAL_GetTick() * 1000u, packet)) return;

    remote_receive(&rc, packet, sizeof(packet), HAL_GetTick());
#if ENABLE_MOTORS
    // Apply a stop or link loss immediately, without waiting another control tick.
    if (d.drive.phase && (rc.safety != RC_ARMED || (PROPS_OFF_CHECK && rc.keys != KEY_ARM)))
        inhibit(rc.state == RC_ACTIVE ? D_ABORT : D_LINK);
#endif
}

#if !RF_PID_TRACE
static void queue_telemetry(void)
{
    // The same nRF must listen for STOP/ESTOP. In a flight build
    // drain queued CSV during the 2 s hold, then stay in PRX until
    // disarmed. Auto-ACK and the receiver service below stay active.
    bool rc_only =
        ENABLE_MOTORS && !PROPS_OFF_CHECK && (rc.pressing || rc.safety == RC_ARMED);
    if (!rc_only && pipeline.attitude_valid && pipeline.height_valid)
        rf_tx_send_estimate(d.att.q, d.z, d.vz);
}
#endif
#endif

static void init_board(void)
{
    motors_init();
    leds_init();
    time_init();
    pipeline_reset(&pipeline);
    remote_init(&rc);
    publish();
    init_sensors();
#if !MANUAL_THROTTLE
    adc_ready = HAL_ADCEx_Calibration_Start(&hadc1) == HAL_OK;
    if (!adc_ready) battery_push(&battery_filter, &d.battery, UINT32_MAX);
#endif
#if RF_TELEMETRY
    (void)rf_tx_init(); // Radio failure must not stop the estimators.
#endif
    watchdog_init();
}

// Common 250 Hz scheduler for the locked, motor-check and flight builds.
void toyfc_app_main(void)
{
    init_board();

    const uint32_t cycles_us = time_cycles_per_us();
    const uint32_t period = LOOP_US * cycles_us;
    uint32_t previous = time_cycles() - period;
    for (;;) {
        uint32_t start;
        do {
            start = time_cycles();
        } while ((uint32_t)(start - previous) < period);
        uint32_t elapsed = start - previous; // unsigned wrap is intentional
        previous = start;
        d.dt_us = elapsed / cycles_us;
        ++d.loops;

#if !MANUAL_THROTTLE
        battery_tick();
#endif
        d.flags &= BENCH_CALIBRATED | BENCH_SPL06;
        bool imu_ok = read_imu();
        bool baro_fresh = read_pressure();
        run_control(elapsed, imu_ok, baro_fresh);
#if ENABLE_MOTORS
        write_motors(start, period);
#endif
        update_health(imu_ok);
        watchdog_feed();

        if (d.loops % 25u == 0u) {
            publish();
#if RF_TELEMETRY && !RF_PID_TRACE
            queue_telemetry();
#endif
        }
#if RF_PID_TRACE
        // Same tick as the actuator write. Never use the slower SWD snapshot.
        uint8_t line[PID_TRACE_LINE];
        if (rc.pressing || rc.safety == RC_ARMED) rf_tx_drop_queued();
        if (pid_trace_tick(line, d.loops, d.dt_us, &drive, &rc, &pipeline, d.imu.g, d.mix.scale))
            rf_tx_send_trace(line, sizeof(line));
#endif
#if RF_TELEMETRY
        service_radio();
#endif

        uint32_t used = time_cycles() - start;
        d.work_us = used / cycles_us;
        if (d.work_us > d.max_us) d.max_us = d.work_us;
        if (used >= period) ++d.overruns;
    }
}
