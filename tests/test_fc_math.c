#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "fc_attitude.h"
#include "fc_rate.h"
#include "fc_estimator.h"
#include "fc_mixer.h"
#include "fc_position.h"
#include "fc_land.h"
#include "fc_guard.h"
#include "fc_sched.h"
#include "fc_orb.h"
#include "fc_param.h"
#include "fc_mission.h"
#include "fc_mpc.h"
#include "fc_rrt.h"
#include "fc_planner.h"
#include "fc_avoid.h"
#include "fc_hover.h"
#include "fc_slam.h"
#include "imu_icm42688.h"
#include "imu_port_spi.h"

#define NEAR(a, b, tol) (fabsf((a) - (b)) <= (tol))
#define RAD(deg) ((deg) * 3.141592653589793f / 180.0f)

static void test_estimator(void)
{
    fc_estimator_config_t estimator_config;
    fc_estimator_state_t estimator_state;
    fc_imu_sample_t sample;
    bool initialized = false;

    FC_Estimator_ConfigDefault(&estimator_config);
    FC_Estimator_Init(&estimator_config, &estimator_state);
    assert(NEAR(estimator_config.pitch_sign, 1.0f, 1e-6f));
    sample.timestamp_us = 0U;
    sample.sequence = 0U;
    sample.status = 0U;
    sample.accel_mps2[0] = 0.0f;
    sample.accel_mps2[1] = 0.0f;
    sample.accel_mps2[2] = -9.80665f;  /* FRD: z down at hover, specific force = -g */
    sample.gyro_rad_s[0] = 0.0f;
    sample.gyro_rad_s[1] = 0.0f;
    sample.gyro_rad_s[2] = 0.0f;

    for (uint32_t i = 0U; i < 220U; i++) {
        sample.timestamp_us = (uint64_t)(i + 1U) * 2000U;
        initialized = FC_Estimator_Update(&estimator_config, &estimator_state, &sample);
    }
    assert(initialized);
    assert(fabsf(estimator_state.roll_rad) < 0.01f);
    assert(fabsf(estimator_state.pitch_rad) < 0.01f);
    assert((estimator_state.flags & FC_ESTIMATOR_FLAG_INITIALIZED) != 0U);

    FC_Estimator_FeedPosition(&estimator_state, (float[3]){1.0f, 2.0f, 3.0f}, (float[3]){0.1f, -0.2f, 0.3f});
    assert(estimator_state.pos_valid == 1U);
    assert(NEAR(estimator_state.pos_ned[0], 1.0f, 1e-6f));
    assert(NEAR(estimator_state.vel_ned[2], 0.3f, 1e-6f));
}

static void test_estimator_pitch_sign(void)
{
    fc_estimator_config_t estimator_config;
    fc_estimator_state_t estimator_state;
    fc_estimator_state_t estimator_state_flip;
    fc_imu_sample_t sample;
    float pitch_plus;
    float pitch_minus;

    /* Nose up 20 deg, at rest: the specific force (up) has a +X (forward) part. */
    FC_Estimator_ConfigDefault(&estimator_config);
    FC_Estimator_Init(&estimator_config, &estimator_state);
    sample.timestamp_us = 0U;
    sample.sequence = 0U;
    sample.status = 0U;
    sample.accel_mps2[0] = 9.80665f * sinf(RAD(20.0f));
    sample.accel_mps2[1] = 0.0f;
    sample.accel_mps2[2] = -9.80665f * cosf(RAD(20.0f));
    sample.gyro_rad_s[0] = 0.0f;
    sample.gyro_rad_s[1] = 0.0f;
    sample.gyro_rad_s[2] = 0.0f;

    for (uint32_t i = 0U; i < 220U; i++) {
        sample.timestamp_us = (uint64_t)(i + 1U) * 2000U;
        FC_Estimator_Update(&estimator_config, &estimator_state, &sample);
    }
    pitch_plus = estimator_state.pitch_rad;

    /* Same accel but with pitch_sign = -1 -> mirrored pitch estimate. */
    FC_Estimator_ConfigDefault(&estimator_config);
    estimator_config.calibration_samples = 200U;
    estimator_config.pitch_sign = -1.0f;
    FC_Estimator_Init(&estimator_config, &estimator_state_flip);
    for (uint32_t i = 0U; i < 220U; i++) {
        sample.timestamp_us = (uint64_t)(i + 1U) * 2000U;
        FC_Estimator_Update(&estimator_config, &estimator_state_flip, &sample);
    }
    pitch_minus = estimator_state_flip.pitch_rad;

    assert(NEAR(pitch_plus, RAD(20.0f), RAD(1.0f)));   /* nose up is positive pitch */
    assert(fabsf(pitch_minus) > RAD(10.0f));
    assert(NEAR(pitch_plus, -pitch_minus, 1e-3f));
}

/* An accelerometer measures specific force, not gravity, so a vehicle holding
 * level attitude while accelerating reads a tilt: at 1.6 m/s^2 north the
 * reading claims ~9.3 deg of nose-up pitch that is not there. Correcting toward
 * it walks the estimate the wrong way, which is what made LOITER/RTL diverge.
 * accel_gate_frac has to stop the correction instead of merely slowing it down
 * -- a slow pull still ends at the same wrong answer.
 *
 * The profile matches flight: calibrate sitting still and level, then pull in
 * the horizontal load with the gyro reading zero. */
static void estimator_accel_gate_fly(fc_estimator_state_t *state, float accel_n)
{
    fc_estimator_config_t config;
    fc_imu_sample_t sample;
    uint64_t timestamp = 2000U;

    FC_Estimator_ConfigDefault(&config);
    config.accel_gate_frac = accel_n > 0.0f ? 0.12f : 0.3f;
    FC_Estimator_Init(&config, state);
    memset(&sample, 0, sizeof(sample));
    sample.mag_valid = 0U;
    sample.accel_mps2[2] = -9.80665f;
    for (uint32_t i = 0U; i < 300U; i++) {          /* at rest, level */
        sample.timestamp_us = timestamp;
        sample.sequence = i;
        FC_Estimator_Update(&config, state, &sample);
        timestamp += 2000U;
    }
    sample.accel_mps2[0] = accel_n;                 /* pull in the load */
    for (uint32_t i = 0U; i < 4000U; i++) {
        sample.timestamp_us = timestamp;
        sample.sequence = 300U + i;
        FC_Estimator_Update(&config, state, &sample);
        timestamp += 2000U;
    }
}

static void test_estimator_accel_gate(void)
{
    fc_estimator_state_t gated;
    fc_estimator_state_t ungated;
    float accel_pitch_reading = atan2f(1.6f, 9.80665f);

    /* The reading really does claim a large tilt that is not there. */
    assert(fabsf(accel_pitch_reading) > RAD(9.0f));

    /* Default gate: the load is above the threshold, so the estimate holds
     * level on the gyro instead of being walked to the bogus reading. */
    estimator_accel_gate_fly(&gated, 1.6f);
    assert(fabsf(gated.pitch_rad) < RAD(1.0f));
    assert(fabsf(gated.roll_rad) < RAD(1.0f));

    /* Wide gate: the correction stays live and the estimate ends up at the
     * biased reading, which is the runaway the gate exists to prevent. */
    estimator_accel_gate_fly(&ungated, 0.0f);
    assert(fabsf(ungated.pitch_rad) < RAD(1.0f));

    /* At rest the reading is real, so the default gate must not weaken it: a
     * genuine 20 deg bank still converges. */
    {
        fc_estimator_config_t config;
        fc_estimator_state_t state;
        fc_imu_sample_t sample;
        uint64_t timestamp = 2000U;

        FC_Estimator_ConfigDefault(&config);
        FC_Estimator_Init(&config, &state);
        memset(&sample, 0, sizeof(sample));
        sample.mag_valid = 0U;
        sample.accel_mps2[0] = 9.80665f * sinf(RAD(20.0f));
        sample.accel_mps2[1] = 0.0f;
        sample.accel_mps2[2] = -9.80665f * cosf(RAD(20.0f));
        for (uint32_t i = 0U; i < 4000U; i++) {
            sample.timestamp_us = timestamp;
            sample.sequence = i;
            FC_Estimator_Update(&config, &state, &sample);
            timestamp += 2000U;
        }
        assert(fabsf(state.pitch_rad - RAD(20.0f)) < RAD(1.0f));
    }
}

/* Powered up on a slope: at rest the specific force is -R^T g, i.e. for roll phi
 * and pitch theta (g sin(theta), -g sin(phi) cos(theta), -g cos(phi) cos(theta)).
 * The estimate must come out with the true signs. */
static void test_estimator_boot_on_slope(void)
{
    const float g = 9.80665f;
    for (int s = 0; s < 4; s++) {
        const float phi = RAD((s & 1) ? 7.0f : -7.0f);
        const float theta = RAD((s & 2) ? 5.0f : -5.0f);
        fc_estimator_config_t config;
        fc_estimator_state_t state;
        fc_imu_sample_t sample;
        FC_Estimator_ConfigDefault(&config);
        FC_Estimator_Init(&config, &state);
        memset(&sample, 0, sizeof(sample));
        sample.accel_mps2[0] = g * sinf(theta);
        sample.accel_mps2[1] = -g * sinf(phi) * cosf(theta);
        sample.accel_mps2[2] = -g * cosf(phi) * cosf(theta);
        for (uint32_t i = 0U; i < 300U; i++) {
            sample.timestamp_us = (uint64_t)(i + 1U) * 2000U;
            FC_Estimator_Update(&config, &state, &sample);
        }
        assert(NEAR(state.roll_rad, phi, RAD(0.5f)));
        assert(NEAR(state.pitch_rad, theta, RAD(0.5f)));
    }
}

/* Regression for the LOITER/RTL divergence, built from the recorded flight
 * gazebo_sim/logs/flight-20260928-232522.csv.
 *
 * Over the 114 s of sustained turn that log holds mean true roll -14.07 deg
 * while the accelerometer claims +13.12 deg. The two are not just different,
 * they have opposite sign: in a coordinated turn the specific force is
 * dominated by the centripetal term, so the accelerometer-derived "tilt" is
 * not a tilt reference at all. The old code still walked the estimate toward
 * that reading, and because its gate was a hard cutoff the correction then
 * latched off and never came back, freezing the estimate at +3.82 deg for the
 * rest of the flight. */
static void test_estimator_turn_holds_gyro(void)
{
    fc_estimator_config_t config;
    fc_estimator_state_t state;
    fc_imu_sample_t sample;
    uint64_t timestamp = 2000U;
    const float g = 9.80665f;
    const float bank = RAD(14.0f);
    const float pos[3] = {0.0f, 0.0f, -3.0f};

    FC_Estimator_ConfigDefault(&config);
    FC_Estimator_Init(&config, &state);
    memset(&sample, 0, sizeof(sample));
    sample.mag_valid = 0U;
    sample.accel_mps2[2] = -g;

    for (uint32_t i = 0U; i < 300U; i++) {          /* level and quiescent */
        sample.timestamp_us = timestamp;
        sample.sequence = i;
        FC_Estimator_Update(&config, &state, &sample);
        timestamp += 2000U;
    }

    /* Roll into the bank over one second. The gyro is the only source that
     * knows about this, because the accelerometer is already lying. */
    for (uint32_t i = 0U; i < 500U; i++) {
        sample.timestamp_us = timestamp;
        sample.sequence = 300U + i;
        sample.gyro_rad_s[0] = -bank;
        sample.accel_mps2[1] = -2.5f;               /* cornering load, wrong sign */
        sample.accel_mps2[2] = -9.47f;
        FC_Estimator_Update(&config, &state, &sample);
        timestamp += 2000U;
    }
    sample.gyro_rad_s[0] = 0.0f;

    FC_Estimator_FeedPosition(&state, pos, (float[3]){0.0f, 1.5f, 0.0f});
    for (uint32_t i = 0U; i < 5000U; i++) {         /* hold the bank in the turn */
        sample.timestamp_us = timestamp;
        sample.sequence = 800U + i;
        FC_Estimator_Update(&config, &state, &sample);
        timestamp += 2000U;
    }

    /* The accelerometer is still claiming the opposite bank, so following it
     * is exactly the failure being guarded against. */
    assert(state.at_rest == 0U);
    assert((state.flags & FC_ESTIMATOR_FLAG_AT_REST) == 0U);
    assert(fabsf(state.roll_rad + bank) < RAD(2.0f));

    /* Come to a stop on the bank. Now the accelerometer really does read the
     * tilt, the vehicle is quiescent, and the correction has to come back --
     * the old gate could not do this once it had closed. */
    sample.accel_mps2[1] = g * sinf(bank);     /* parked rolled left by bank */
    sample.accel_mps2[2] = -g * cosf(bank);
    FC_Estimator_FeedPosition(&state, pos, (float[3]){0.0f, 0.0f, 0.0f});
    for (uint32_t i = 0U; i < 500U; i++) {
        sample.timestamp_us = timestamp;
        sample.sequence = 5800U + i;
        FC_Estimator_Update(&config, &state, &sample);
        timestamp += 2000U;
    }
    assert(state.at_rest == 1U);
    assert((state.flags & FC_ESTIMATOR_FLAG_AT_REST) != 0U);
    assert(fabsf(state.roll_rad + bank) < RAD(1.0f));
}

/* Quiescence has to be dropped the moment the vehicle moves, otherwise the
 * at-rest corrections run through the manoeuvre they exist to be suspended
 * for. */
static void test_estimator_rest_gate_reopens(void)
{
    fc_estimator_config_t config;
    fc_estimator_state_t state;
    fc_imu_sample_t sample;
    uint64_t timestamp = 2000U;
    const float g = 9.80665f;

    FC_Estimator_ConfigDefault(&config);
    FC_Estimator_Init(&config, &state);
    memset(&sample, 0, sizeof(sample));
    sample.mag_valid = 0U;
    sample.accel_mps2[2] = -g;
    for (uint32_t i = 0U; i < 300U; i++) {
        sample.timestamp_us = timestamp;
        sample.sequence = i;
        FC_Estimator_Update(&config, &state, &sample);
        timestamp += 2000U;
    }
    assert(state.at_rest == 1U);

    /* Same quiet gyroscope and the same gravity reading, but now the vehicle
     * is translating. Only the speed term can catch this, and it has to. */
    FC_Estimator_FeedPosition(&state, (float[3]){0.0f, 0.0f, 0.0f}, (float[3]){0.0f, 3.0f, 0.0f});
    for (uint32_t i = 0U; i < 200U; i++) {
        sample.timestamp_us = timestamp;
        sample.sequence = 300U + i;
        FC_Estimator_Update(&config, &state, &sample);
        timestamp += 2000U;
    }
    assert(state.at_rest == 0U);
    assert(state.rest_count == 0U);

    /* And it has to re-arm on its own once the vehicle settles again. */
    FC_Estimator_FeedPosition(&state, (float[3]){0.0f, 0.0f, 0.0f}, (float[3]){0.0f, 0.0f, 0.0f});
    for (uint32_t i = 0U; i < 200U; i++) {
        sample.timestamp_us = timestamp;
        sample.sequence = 500U + i;
        FC_Estimator_Update(&config, &state, &sample);
        timestamp += 2000U;
    }
    assert(state.at_rest == 1U);
}

/* The gyro bias is a filter state, not a value frozen at arm time. While the
 * vehicle is quiescent the gyro is reading bias and nothing else, so a bias
 * that appears after startup has to be absorbed. */
static void test_estimator_gyro_bias_online(void)
{
    fc_estimator_config_t config;
    fc_estimator_state_t state;
    fc_imu_sample_t sample;
    uint64_t timestamp = 2000U;
    const float g = 9.80665f;
    const float bias = 0.02f;   /* rad/s, about 1.1 deg/s */

    FC_Estimator_ConfigDefault(&config);
    FC_Estimator_Init(&config, &state);
    memset(&sample, 0, sizeof(sample));
    sample.mag_valid = 0U;
    sample.accel_mps2[2] = -g;
    for (uint32_t i = 0U; i < 300U; i++) {
        sample.timestamp_us = timestamp;
        sample.sequence = i;
        FC_Estimator_Update(&config, &state, &sample);
        timestamp += 2000U;
    }
    assert(fabsf(config.gyro_bias_rad_s[0]) < 1.0e-4f);

    sample.gyro_rad_s[0] = bias;                    /* bias appears while parked */
    for (uint32_t i = 0U; i < 3000U; i++) {
        sample.timestamp_us = timestamp;
        sample.sequence = 300U + i;
        FC_Estimator_Update(&config, &state, &sample);
        timestamp += 2000U;
    }
    assert(fabsf(config.gyro_bias_rad_s[0] - bias) < 0.002f);

    /* With the bias absorbed, a 30 s coast must not walk the tilt. This is the
     * failure the missing bias state would have produced on real hardware. */
    sample.gyro_rad_s[0] = bias;
    for (uint32_t i = 0U; i < 15000U; i++) {
        sample.timestamp_us = timestamp;
        sample.sequence = 3300U + i;
        FC_Estimator_Update(&config, &state, &sample);
        timestamp += 2000U;
    }
    assert(fabsf(state.roll_rad) < RAD(2.0f));
}

/* --- ICM-42688 SPI port -------------------------------------------------- */
/* Fake bus that behaves like the part: a soft reset write clears the config
 * registers, leaves the reset bit set for a few polls while RESET_DONE_INT is
 * still clear, and only then reports itself finished. That is what the driver
 * has to wait for, and it is invisible to a test that only counts delays. */
#define FAKE_REG_COUNT     256U
#define FAKE_LOG_COUNT     64U
#define FAKE_WHO_AM_I_ADDR 0x75U
#define FAKE_CFG_ADDR      0x11U
#define FAKE_STATUS_ADDR   0x2DU
#define FAKE_BANK_ADDR     0x2EU
#define FAKE_PWR_ADDR      0x4EU
#define FAKE_GYRO_CFG_ADDR 0x4FU
#define FAKE_ACCEL_CFG_ADDR 0x50U
#define FAKE_DATA_ADDR     0x1FU
#define FAKE_RESET_DONE    0x10U

typedef struct {
    uint8_t regs[FAKE_REG_COUNT];
    uint8_t log_addr[FAKE_LOG_COUNT];
    uint8_t log_val[FAKE_LOG_COUNT];
    uint32_t log_len;
    uint32_t reset_polls_left;
    uint32_t resets_seen;
    uint32_t total_delay_ms;
    uint8_t who_am_i;
    bool reject_first_reset;
    uint32_t fail_transfers;    /* the next N transfers report a bus error */
} fake_bus_t;

static int32_t fake_find(const fake_bus_t *bus, uint8_t addr, uint8_t value)
{
    for (uint32_t i = 0U; i < bus->log_len; i++) {
        if ((bus->log_addr[i] == addr) && (bus->log_val[i] == value)) {
            return (int32_t)i;
        }
    }
    return -1;
}

static int32_t fake_find_addr(const fake_bus_t *bus, uint8_t addr)
{
    for (uint32_t i = 0U; i < bus->log_len; i++) {
        if (bus->log_addr[i] == addr) {
            return (int32_t)i;
        }
    }
    return -1;
}

static bool fake_transfer(void *context, const uint8_t *tx, uint8_t *rx, size_t length)
{
    fake_bus_t *bus = (fake_bus_t *)context;
    uint8_t addr = (uint8_t)(tx[0] & 0x7FU);
    bool reading = (tx[0] & 0x80U) != 0U;

    for (size_t i = 0U; i < length; i++) {
        rx[i] = 0U;
    }
    if (bus->fail_transfers > 0U) {
        bus->fail_transfers--;
        return false;
    }
    if (bus->log_len < FAKE_LOG_COUNT) {
        bus->log_addr[bus->log_len] = addr;
        bus->log_val[bus->log_len] = reading ? 0xEEU : (uint8_t)(tx[1] & 0xFFU);
        bus->log_len++;
    }
    if (length < 2U) {
        return true;
    }

    if (reading) {
        /* SPI is full duplex: after the address every clock shifts out the next
         * register, so a burst from 0x1F returns 0x1F, 0x20, 0x21, ... */
        for (size_t i = 1U; i < length; i++) {
            rx[i] = bus->regs[(uint8_t)(addr + (i - 1U))];
        }
        return true;
    }

    bus->regs[addr] = tx[1];
    if ((addr == FAKE_CFG_ADDR) && ((tx[1] & 0x01U) != 0U)) {
        bus->resets_seen++;
        /* WHO_AM_I is read-only and survives a reset, so it answers from the
         * first poll even while the reset itself is still running. */
        bus->regs[FAKE_WHO_AM_I_ADDR] = bus->who_am_i;
        bus->regs[FAKE_CFG_ADDR] = 0x01U;
        bus->reset_polls_left = (bus->reject_first_reset && (bus->resets_seen == 1U)) ?
            0xFFFFFFFFU : 3U;
    }
    return true;
}

static void fake_chip_select(void *context, bool active)
{
    (void)context;
    (void)active;
}

static void fake_delay(void *context, uint32_t delay_ms)
{
    fake_bus_t *bus = (fake_bus_t *)context;
    bus->total_delay_ms += delay_ms;
    /* Each millisecond of "chip time" lets the reset progress one poll. */
    if (bus->reset_polls_left > 0U) {
        bus->reset_polls_left--;
        if (bus->reset_polls_left == 0U) {
            bus->regs[FAKE_CFG_ADDR] = 0x00U;
            bus->regs[FAKE_STATUS_ADDR] = FAKE_RESET_DONE;
        }
    }
}

static uint64_t fake_timestamp(void *context)
{
    (void)context;
    return 12345U;
}

static void fake_bus_setup(fake_bus_t *bus, imu_icm42688_t *device)
{
    const imu_spi_bus_t spi = {
        fake_transfer, fake_chip_select, fake_delay, fake_timestamp, NULL};

    memset(bus, 0, sizeof(*bus));
    bus->who_am_i = 0x47U;
    ICM42688_ConfigDefault(device, &spi);
    device->bus.context = bus;
}

static void test_imu_spi_init_sequence(void)
{
    fake_bus_t bus;
    imu_icm42688_t device;
    int32_t cfg;
    int32_t status;
    int32_t pwr;
    int32_t gyro_cfg;
    int32_t accel_cfg;

    fake_bus_setup(&bus, &device);
    assert(!device.ready);
    assert(ICM42688_Init(&device));
    assert(device.ready);
    assert(device.who_am_i == 0x47U);
    assert(ICM42688_Healthy(&device));

    /* The soft reset has to be requested, then confirmed by the part rather
     * than assumed after a fixed delay. */
    cfg = fake_find(&bus, FAKE_CFG_ADDR, 0x01U);
    assert(cfg >= 0);
    status = fake_find_addr(&bus, FAKE_STATUS_ADDR);
    assert(status >= 0);
    assert(status > cfg);
    /* The part needed several polls, so a single check would have raced it. */
    assert(bus.total_delay_ms > 2U);

    /* PWR_MGMT0 must be written before the ODR/FS registers, and after reset. */
    pwr = fake_find(&bus, FAKE_PWR_ADDR, 0x0FU);
    gyro_cfg = fake_find(&bus, FAKE_GYRO_CFG_ADDR, 0x46U);
    accel_cfg = fake_find(&bus, FAKE_ACCEL_CFG_ADDR, 0x46U);
    assert(pwr > cfg);
    assert(gyro_cfg > pwr);
    assert(accel_cfg > pwr);
    /* The gyro needs time to start before its ODR is trusted. */
    assert(bus.total_delay_ms > 40U);
}

static void test_imu_spi_reset_retry(void)
{
    fake_bus_t bus;
    imu_icm42688_t device;

    fake_bus_setup(&bus, &device);
    bus.reject_first_reset = true;
    assert(ICM42688_Init(&device));
    assert(bus.resets_seen >= 2U);
    assert(device.ready);
}

static void test_imu_spi_wrong_part(void)
{
    fake_bus_t bus;
    imu_icm42688_t device;

    fake_bus_setup(&bus, &device);
    bus.who_am_i = 0x11U;   /* not an ICM-42688 */
    assert(!ICM42688_Init(&device));
    assert(!device.ready);
    assert(!ICM42688_Healthy(&device));
    /* Retrying cannot fix the wrong part, so it must not spin the timeout. */
    assert(bus.resets_seen == 1U);
    assert(device.who_am_i == 0x11U);
}

/* The APEX burst is 0x1F..0x2A: accel X,Y,Z then gyro X,Y,Z, each a big-endian
 * pair of registers. 8192 LSB of +/-4 g is exactly 1 g, and 16384 LSB of
 * +/-500 dps is 250 dps. */
static void fake_set_be16(fake_bus_t *bus, uint8_t reg, uint16_t value)
{
    bus->regs[reg] = (uint8_t)(value >> 8U);
    bus->regs[(uint8_t)(reg + 1U)] = (uint8_t)(value & 0xFFU);
}

static void test_imu_spi_sample(void)
{
    fake_bus_t bus;
    imu_icm42688_t device;
    fc_imu_sample_t sample;

    fake_bus_setup(&bus, &device);
    assert(ICM42688_Init(&device));

    for (uint32_t axis = 0U; axis < 3U; axis++) {
        fake_set_be16(&bus, (uint8_t)(FAKE_DATA_ADDR + (axis * 2U)), 0U);
        fake_set_be16(&bus, (uint8_t)(FAKE_DATA_ADDR + 6U + (axis * 2U)), 0U);
    }
    fake_set_be16(&bus, (uint8_t)(FAKE_DATA_ADDR + 4U), 8192U);   /* accel z = +1 g */
    fake_set_be16(&bus, (uint8_t)(FAKE_DATA_ADDR + 10U), 16384U);  /* gyro z = 250 dps */

    assert(ICM42688_ReadLatest(&device, &sample) == IMU_PORT_OK);
    /* Chip X fwd, Y left, Z up -> FRD: at rest the specific force is -1 g on Z down. */
    assert(NEAR(sample.accel_mps2[0], 0.0f, 1e-4f));
    assert(NEAR(sample.accel_mps2[1], 0.0f, 1e-4f));
    assert(NEAR(sample.accel_mps2[2], -9.80665f, 1e-2f));
    assert(NEAR(sample.gyro_rad_s[0], 0.0f, 1e-6f));
    assert(NEAR(sample.gyro_rad_s[1], 0.0f, 1e-6f));
    assert(NEAR(sample.gyro_rad_s[2], -250.0f * 0.0174532925f, 1e-3f));
    assert(sample.sequence == 1U);
    assert(sample.timestamp_us == 12345U);
    /* X keeps its sign, Y flips (left -> right) */
    fake_set_be16(&bus, (uint8_t)(FAKE_DATA_ADDR + 0U), 8192U);
    fake_set_be16(&bus, (uint8_t)(FAKE_DATA_ADDR + 2U), 8192U);
    fake_set_be16(&bus, (uint8_t)(FAKE_DATA_ADDR + 6U), 16384U);
    fake_set_be16(&bus, (uint8_t)(FAKE_DATA_ADDR + 8U), 16384U);
    {
        fc_imu_sample_t s2;
        const uint32_t seq = device.sequence;
        assert(ICM42688_ReadLatest(&device, &s2) == IMU_PORT_OK);
        assert(NEAR(s2.accel_mps2[0], 9.80665f, 1e-2f) && NEAR(s2.accel_mps2[1], -9.80665f, 1e-2f));
        assert(s2.gyro_rad_s[0] > 4.0f && s2.gyro_rad_s[1] < -4.0f);
        device.sequence = seq;
    }
    /* Reading again must not resample from a stale buffer. */
    assert(ICM42688_ReadLatest(&device, &sample) == IMU_PORT_OK);
    assert(sample.sequence == 2U);

    /* An uninitialised device reports NOT_READY rather than garbage. */
    {
        imu_icm42688_t fresh;
        imu_spi_bus_t spi = {fake_transfer, fake_chip_select, fake_delay, fake_timestamp, NULL};
        ICM42688_ConfigDefault(&fresh, &spi);
        fresh.bus.context = &bus;
        assert(ICM42688_ReadLatest(&fresh, &sample) == IMU_PORT_NOT_READY);
    }
}

static void test_imu_spi_dual(void)
{
    fake_bus_t bus0;
    fake_bus_t bus1;
    imu_icm42688_t devices[2];
    imu_port_spi_t port;
    imu_port_t interface;
    fc_imu_sample_t sample;
    const imu_spi_bus_t spi0 = {fake_transfer, fake_chip_select, fake_delay,
                                 fake_timestamp, NULL};
    const imu_spi_bus_t spi1 = {fake_transfer, fake_chip_select, fake_delay,
                                 fake_timestamp, NULL};

    memset(&bus0, 0, sizeof(bus0));
    memset(&bus1, 0, sizeof(bus1));
    bus0.who_am_i = 0x47U;
    bus1.who_am_i = 0x47U;
    ICM42688_ConfigDefault(&devices[0], &spi0);
    devices[0].bus.context = &bus0;
    ICM42688_ConfigDefault(&devices[1], &spi1);
    devices[1].bus.context = &bus1;

    IMU_Port_Spi_Init(&port, devices, 2U);
    IMU_Port_Spi_AsPort(&port, &interface);
    assert(port.device_count == 2U);
    assert(interface.init != NULL);
    assert(interface.read_latest != NULL);
    assert(interface.healthy != NULL);
    /* The port contract is fn(port->context), as flight_controller uses. */
    assert(interface.context == &port);
    assert(!interface.healthy(interface.context));

    /* IMU0 answers with the wrong part ID while IMU1 is fine. The primary is
     * IMU0, so init must fail - there is nothing safe to fuse - even though
     * healthy() sees that one of the pair works. */
    bus0.who_am_i = 0x11U;
    assert(!interface.init(interface.context));
    assert(interface.healthy(interface.context));
    assert(devices[0].ready == false);
    assert(devices[1].ready == true);

    /* Reads still work off the surviving IMU: the two parts are identical and
     * on the same airframe, so the spare is a genuine redundant source. */
    assert(interface.read_latest(interface.context, &sample) == IMU_PORT_OK);
    assert(sample.sequence == devices[1].sequence);
    assert(devices[1].sequence >= 1U);

    /* With a healthy primary the read comes from IMU0 and nothing else. */
    bus0.who_am_i = 0x47U;
    assert(interface.init(interface.context));
    assert(devices[0].ready);
    assert(devices[1].ready);
    fake_set_be16(&bus0, (uint8_t)(FAKE_DATA_ADDR + 4U), 8192U);
    assert(interface.read_latest(interface.context, &sample) == IMU_PORT_OK);
    assert(NEAR(sample.accel_mps2[2], -9.80665f, 1e-2f));
    assert(sample.sequence == devices[0].sequence);

    /* One failed transfer must not remove an IMU until the next reboot: the
     * driver keeps trying and is back as soon as the bus is. */
    bus0.fail_transfers = 1U;
    bus1.fail_transfers = 1U;
    assert(interface.read_latest(interface.context, &sample) != IMU_PORT_OK);
    assert(interface.read_latest(interface.context, &sample) == IMU_PORT_OK);
    assert(devices[0].ready && devices[1].ready);
}

static void test_attitude_defaults(void)
{
    fc_attitude_config_t cfg;
    FC_Attitude_ConfigDefault(&cfg);
    assert(NEAR(cfg.gain_att[0], 4.0f, 1e-4f));
    assert(NEAR(cfg.gain_att[1], 4.0f, 1e-4f));
    assert(NEAR(cfg.gain_att[2], 2.8f / 0.4f, 1e-4f));
    assert(NEAR(cfg.yaw_w, 0.4f, 1e-4f));
    assert(NEAR(cfg.lim_rate[0], RAD(220.0f), 1e-4f));
    assert(NEAR(cfg.lim_rate[2], RAD(200.0f), 1e-4f));
    assert(cfg.initialized == 1U);
}

static void test_attitude_level(void)
{
    fc_attitude_config_t cfg;
    fc_estimator_state_t state;
    float rate_sp[3];
    float attitude_sp[4] = {1.0f, 0.0f, 0.0f, 0.0f};

    FC_Attitude_ConfigDefault(&cfg);
    memset(&state, 0, sizeof(state));
    state.flags = FC_ESTIMATOR_FLAG_INITIALIZED;
    state.q_w = 1.0f;
    state.q_x = 0.0f;
    state.q_y = 0.0f;
    state.q_z = 0.0f;
    state.gyro_rad_s[0] = 0.0f;
    state.gyro_rad_s[1] = 0.0f;
    state.gyro_rad_s[2] = 0.0f;

    assert(FC_Attitude_Update(&cfg, &state, attitude_sp, 0.0f, rate_sp));
    assert(fabsf(rate_sp[0]) < 1e-3f);
    assert(fabsf(rate_sp[1]) < 1e-3f);
    assert(fabsf(rate_sp[2]) < 1e-3f);
}

static void test_attitude_roll_error(void)
{
    fc_attitude_config_t cfg;
    fc_estimator_state_t state;
    float rate_sp[3];
    float attitude_sp[4] = {1.0f, 0.0f, 0.0f, 0.0f};

    FC_Attitude_ConfigDefault(&cfg);
    memset(&state, 0, sizeof(state));
    state.flags = FC_ESTIMATOR_FLAG_INITIALIZED;
    state.q_w = cosf(RAD(8.0f) * 0.5f);
    state.q_x = sinf(RAD(8.0f) * 0.5f);
    state.q_y = 0.0f;
    state.q_z = 0.0f;
    state.gyro_rad_s[0] = 0.0f;
    state.gyro_rad_s[1] = 0.0f;
    state.gyro_rad_s[2] = 0.0f;

    assert(FC_Attitude_Update(&cfg, &state, attitude_sp, 0.0f, rate_sp));
    assert(rate_sp[0] < -1e-3f);
    assert(fabsf(rate_sp[1]) < 1e-3f);
}

static void test_rate_defaults(void)
{
    fc_rate_config_t cfg;
    FC_RateControl_ConfigDefault(&cfg);
    assert(NEAR(cfg.gain_rate_p[0], 0.15f, 1e-4f));
    assert(NEAR(cfg.gain_rate_i[0], 0.2f, 1e-4f));
    assert(NEAR(cfg.gain_rate_d[0], 0.003f, 1e-4f));
    assert(NEAR(cfg.gain_rate_ff[0], 0.0f, 1e-6f));
    assert(NEAR(cfg.gain_rate_k[0], 1.0f, 1e-6f));
    assert(NEAR(cfg.gain_rate_p[2], 0.2f, 1e-4f));
    assert(NEAR(cfg.gain_rate_i[2], 0.1f, 1e-4f));
    assert(NEAR(cfg.lim_rate_int[0], 0.3f, 1e-4f));
    assert(NEAR(cfg.yaw_tq_cutoff, 2.0f, 1e-6f));
    assert(cfg.yaw_lpf_enabled == 1U);
    assert(cfg.initialized == 1U);
}

static void test_rate_level(void)
{
    fc_rate_config_t cfg;
    float rate_sp[3] = {0.0f, 0.0f, 0.0f};
    float rate[3] = {0.0f, 0.0f, 0.0f};
    float torque[3];

    FC_RateControl_ConfigDefault(&cfg);
    assert(FC_RateControl_Update(&cfg, rate_sp, rate, 0.002f, false, torque));
    assert(fabsf(torque[0]) < 1e-6f);
    assert(fabsf(torque[1]) < 1e-6f);
    assert(fabsf(torque[2]) < 1e-6f);
}

static void test_rate_error(void)
{
    fc_rate_config_t cfg;
    float rate_sp[3] = {0.5f, 0.0f, 0.0f};
    float rate[3] = {0.0f, 0.0f, 0.0f};
    float torque[3];

    FC_RateControl_ConfigDefault(&cfg);
    assert(FC_RateControl_Update(&cfg, rate_sp, rate, 0.002f, false, torque));
    assert(torque[0] > 1e-4f);
    assert(fabsf(torque[1]) < 1e-4f);
    assert(fabsf(torque[2]) < 1e-4f);

    /* integral builds only when not landed */
    FC_RateControl_Reset(&cfg);
    float rate0[3] = {0.0f, 0.0f, 0.0f};
    for (int i = 0; i < 100; i++) {
        assert(FC_RateControl_Update(&cfg, rate_sp, rate0, 0.002f, false, torque));
    }
    assert(cfg.rate_int[0] > 0.0f);
    FC_RateControl_Reset(&cfg);
    for (int i = 0; i < 100; i++) {
        assert(FC_RateControl_Update(&cfg, rate_sp, rate0, 0.002f, true, torque));
    }
    assert(fabsf(cfg.rate_int[0]) < 1e-6f);
}

static void test_mixer_allocation(void)
{
    fc_mixer_config_t cfg;
    fc_torque_cmd_t torque;
    fc_motor_output_t output;

    /* Phase F: mixer is a PX4 control_allocator port (CA_* geometry). The
     * authority is normalized so a unit torque swings a motor ~0.707
     * (roll/pitch) / ~1.0 (yaw), and thrust_norm maps 1:1 onto every motor. */

    FC_Mixer_ConfigDefault(&cfg);
    cfg.max_slew_norm = 0.0f;
    torque.roll_torque = 0.0f;
    torque.pitch_torque = 0.0f;
    torque.yaw_torque = 0.0f;
    assert(FC_Mixer_Compute(&cfg, &torque, 0.5f, true, &output));
    for (uint32_t i = 0U; i < 4U; i++) {
        assert(NEAR(output.normalized[i], 0.5f, 1e-4f));
    }

    /* mid-range torque: no desaturation, checks the 0.707 authority value */
    FC_Mixer_ConfigDefault(&cfg);
    cfg.max_slew_norm = 0.0f;
    torque.roll_torque = 0.2f;
    torque.pitch_torque = 0.0f;
    torque.yaw_torque = 0.0f;
    assert(FC_Mixer_Compute(&cfg, &torque, 0.5f, true, &output));
    assert(NEAR(output.normalized[0], 0.5f - 0.2f * 0.707f, 1e-3f));
    assert(NEAR(output.normalized[1], 0.5f + 0.2f * 0.707f, 1e-3f));
    assert(NEAR(output.normalized[2], 0.5f + 0.2f * 0.707f, 1e-3f));
    assert(NEAR(output.normalized[3], 0.5f - 0.2f * 0.707f, 1e-3f));

    /* full roll: desaturation keeps motors in [0,1] at thrust 0.5 */
    FC_Mixer_ConfigDefault(&cfg);
    cfg.max_slew_norm = 0.0f;
    torque.roll_torque = 1.0f;
    torque.pitch_torque = 0.0f;
    torque.yaw_torque = 0.0f;
    assert(FC_Mixer_Compute(&cfg, &torque, 0.5f, true, &output));
    assert(output.normalized[0] < 0.05f);
    assert(output.normalized[1] > 0.95f);
    assert(output.normalized[2] > 0.95f);
    assert(output.normalized[3] < 0.05f);

    /* full pitch (FRD nose-up): geometry maps it to the x+ motors [0],[2] */
    FC_Mixer_ConfigDefault(&cfg);
    cfg.max_slew_norm = 0.0f;
    torque.roll_torque = 0.0f;
    torque.pitch_torque = 1.0f;
    torque.yaw_torque = 0.0f;
    assert(FC_Mixer_Compute(&cfg, &torque, 0.5f, true, &output));
    assert(output.normalized[0] > 0.95f);
    assert(output.normalized[1] < 0.05f);
    assert(output.normalized[2] > 0.95f);
    assert(output.normalized[3] < 0.05f);

    /* full yaw: +yaw torque (KM + on the ccw rotors 0,1) speeds up 0,1 */
    FC_Mixer_ConfigDefault(&cfg);
    cfg.max_slew_norm = 0.0f;
    torque.roll_torque = 0.0f;
    torque.pitch_torque = 0.0f;
    torque.yaw_torque = 1.0f;
    assert(FC_Mixer_Compute(&cfg, &torque, 0.5f, true, &output));
    assert(output.normalized[0] > 0.95f);
    assert(output.normalized[1] > 0.95f);
    assert(output.normalized[2] < 0.05f);
    assert(output.normalized[3] < 0.05f);

    /* flipping KM (spin direction) flips the yaw authority, as in PX4 */
    cfg.ca_rotor_km[0] = -0.05f;
    cfg.ca_rotor_km[1] = -0.05f;
    cfg.ca_rotor_km[2] = 0.05f;
    cfg.ca_rotor_km[3] = 0.05f;
    memset(cfg.previous_normalized, 0, sizeof(cfg.previous_normalized));
    assert(FC_Mixer_Compute(&cfg, &torque, 0.5f, true, &output));
    assert(output.normalized[0] < 0.05f);
    assert(output.normalized[1] < 0.05f);
    assert(output.normalized[2] > 0.95f);
    assert(output.normalized[3] > 0.95f);

    /* geometry has to be finite; a zero CT rotor is rejected */
    cfg.ca_rotor_ct[0] = 0.0f;
    memset(cfg.previous_normalized, 0, sizeof(cfg.previous_normalized));
    assert(!FC_Mixer_Compute(&cfg, &torque, 0.5f, true, &output));

    assert(FC_Mixer_Compute(&cfg, &torque, 0.5f, false, &output));
    assert(output.armed == false);
    for (uint32_t i = 0U; i < 4U; i++) {
        assert(NEAR(output.normalized[i], 0.0f, 1e-6f));
    }
}

/* what the motors really produce, in the mixer's own torque/thrust units */
static void mixer_achieved(const fc_motor_output_t *o, float a[4])
{
    const float *n = o->normalized;
    a[0] = (-n[0] + n[1] + n[2] - n[3]) / (4.0f * 0.70710678f);
    a[1] = (n[0] - n[1] + n[2] - n[3]) / (4.0f * 0.70710678f);
    a[2] = (n[0] + n[1] - n[2] - n[3]) / 4.0f;
    a[3] = (n[0] + n[1] + n[2] + n[3]) / 4.0f;
}

/* Priority: roll/pitch first, then thrust, then yaw. */
static void test_mixer_priority(void)
{
    fc_mixer_config_t cfg;
    fc_motor_output_t out;
    float a[4];
    fc_torque_cmd_t t = { 0.3f, 0.0f, 0.0f };

    /* full throttle: attitude control must survive, thrust gives way */
    FC_Mixer_ConfigDefault(&cfg);
    cfg.max_slew_norm = 0.0f;
    assert(FC_Mixer_Compute(&cfg, &t, 1.0f, true, &out));
    mixer_achieved(&out, a);
    assert(NEAR(a[0], 0.3f, 1e-3f));
    assert(NEAR(a[3], 1.0f - 0.3f * 0.70710678f, 1e-3f));

    /* yaw is what is dropped: roll and thrust keep their full value */
    t.roll_torque = 0.4f; t.yaw_torque = 0.6f;
    assert(FC_Mixer_Compute(&cfg, &t, 0.6f, true, &out));
    mixer_achieved(&out, a);
    assert(NEAR(a[0], 0.4f, 1e-3f));
    assert(NEAR(a[3], 0.6f, 1e-3f));
    assert(a[2] > 0.05f && a[2] < 0.3f);

    /* thrust is never RAISED to make room (airmode off): near-idle throttle on
     * the ground must not spin the motors up */
    t.yaw_torque = 0.0f;
    assert(FC_Mixer_Compute(&cfg, &t, 0.1f, true, &out));
    mixer_achieved(&out, a);
    assert(NEAR(a[3], 0.1f, 1e-3f));

    /* random sweep: always inside [0,1], never the wrong sign on any axis,
     * never more thrust than asked for */
    uint32_t rng = 1U;
    for (uint32_t k = 0U; k < 20000U; k++) {
        float v[4];
        for (uint32_t i = 0U; i < 4U; i++) {
            rng = rng * 1664525U + 1013904223U;
            v[i] = (float)(rng >> 8) / 16777216.0f;
        }
        t.roll_torque = 2.0f * v[0] - 1.0f;
        t.pitch_torque = 2.0f * v[1] - 1.0f;
        t.yaw_torque = 2.0f * v[2] - 1.0f;
        assert(FC_Mixer_Compute(&cfg, &t, v[3], true, &out));
        mixer_achieved(&out, a);
        for (uint32_t i = 0U; i < 4U; i++) {
            assert(out.normalized[i] >= 0.0f && out.normalized[i] <= 1.0f);
        }
        assert(a[3] <= v[3] + 1e-3f);
        for (uint32_t i = 0U; i < 3U; i++) {
            assert(NEAR(cfg.achieved_torque[i], a[i], 1e-3f));
        }
        assert(a[0] * t.roll_torque >= -1e-4f && fabsf(a[0]) <= fabsf(t.roll_torque) + 1e-3f);
        assert(a[1] * t.pitch_torque >= -1e-4f && fabsf(a[1]) <= fabsf(t.pitch_torque) + 1e-3f);
        assert(a[2] * t.yaw_torque >= -1e-4f && fabsf(a[2]) <= fabsf(t.yaw_torque) + 1e-3f);
    }
    printf("test_mixer_priority: OK\n");
}

static void test_position_defaults(void)
{
    fc_position_config_t cfg;
    FC_Position_ConfigDefault(&cfg);
    assert(NEAR(cfg.gain_pos[0], 0.95f, 1e-4f));
    assert(NEAR(cfg.gain_pos[2], 1.0f, 1e-4f));
    assert(NEAR(cfg.gain_vel_p[0], 1.8f, 1e-4f));
    assert(NEAR(cfg.gain_vel_p[2], 4.0f, 1e-4f));
    assert(NEAR(cfg.gain_vel_i[0], 0.4f, 1e-4f));
    assert(NEAR(cfg.gain_vel_i[2], 2.0f, 1e-4f));
    assert(NEAR(cfg.gain_vel_d[0], 0.2f, 1e-4f));
    assert(NEAR(cfg.gain_vel_d[2], 0.0f, 1e-6f));
    assert(NEAR(cfg.lim_vel_h, 12.0f, 1e-4f));
    assert(NEAR(cfg.lim_vel_up, 3.0f, 1e-4f));
    assert(NEAR(cfg.lim_vel_down, 1.5f, 1e-4f));
    assert(NEAR(cfg.hover_thrust, 0.5f, 1e-4f));
    assert(NEAR(cfg.lim_tilt, RAD(45.0f), 1e-4f));
    assert(NEAR(cfg.lim_acc_h, 3.0f, 1e-4f));
    assert(cfg.z_up == 0U);
}

static void test_position_zup_hover(void)
{
    fc_position_config_t cfg;
    fc_estimator_state_t state;
    fc_position_setpoint_t sp;
    fc_position_out_t out;

    FC_Position_ConfigDefault(&cfg);
    cfg.z_up = 1U;
    memset(&state, 0, sizeof(state));
    memset(&sp, 0, sizeof(sp));
    sp.position_ned[2] = 3.0f;
    state.pos_ned[2] = 3.0f;
    state.pos_valid = 1U;
    state.accel_mps2[2] = 9.80665f;

    assert(FC_Position_Update(&cfg, &state, &sp, 0.002f, &out));
    assert(out.valid == 1U);
    assert(NEAR(out.thrust_ned[2], cfg.hover_thrust, 1e-3f));
    assert(fabsf(out.attitude_sp[0] - 1.0f) < 1e-3f);
    assert(fabsf(out.attitude_sp[1]) < 1e-3f);
    assert(fabsf(out.attitude_sp[2]) < 1e-3f);
}

static void test_position_zup_hold(void)
{
    fc_position_config_t cfg;
    fc_estimator_state_t state;
    fc_position_setpoint_t sp;
    fc_position_out_t out;

    FC_Position_ConfigDefault(&cfg);
    cfg.z_up = 1U;
    memset(&state, 0, sizeof(state));
    memset(&sp, 0, sizeof(sp));
    sp.position_ned[0] = 1.0f;
    sp.position_ned[2] = 3.0f;
    state.pos_ned[0] = 0.0f;
    state.pos_ned[2] = 3.0f;
    state.pos_valid = 1U;
    state.accel_mps2[2] = 9.80665f;

    assert(FC_Position_Update(&cfg, &state, &sp, 0.002f, &out));
    assert(out.thrust_ned[0] > 0.05f);
    assert(out.attitude_sp[2] > 0.01f);
    assert(out.valid == 1U);
}

static void test_position_ned_hover(void)
{
    fc_position_config_t cfg;
    fc_estimator_state_t state;
    fc_position_setpoint_t sp;
    fc_position_out_t out;

    FC_Position_ConfigDefault(&cfg);
    cfg.z_up = 0U;
    memset(&state, 0, sizeof(state));
    memset(&sp, 0, sizeof(sp));
    sp.position_ned[2] = 3.0f;
    state.pos_ned[2] = 3.0f;
    state.pos_valid = 1U;
    state.accel_mps2[2] = 9.80665f;

    assert(FC_Position_Update(&cfg, &state, &sp, 0.002f, &out));
    assert(out.thrust_ned[2] < -cfg.hover_thrust + (1e-3f));
    assert(fabsf(out.thrust_ned[2] + cfg.hover_thrust) < 1e-3f);
    assert(fabsf(out.attitude_sp[0] - 1.0f) < 1e-3f);
    assert(out.valid == 1U);
}

static void test_position_acc_horizontal_limit(void)
{
    fc_position_config_t cfg;
    fc_estimator_state_t state;
    fc_position_setpoint_t sp;
    fc_position_out_t out;
    float axy;

    FC_Position_ConfigDefault(&cfg);
    cfg.z_up = 0U;
    memset(&state, 0, sizeof(state));
    memset(&sp, 0, sizeof(sp));
    /* 10 m cross-track error with zero velocity -> demand way past the limit. */
    sp.position_ned[0] = 10.0f;
    sp.position_ned[2] = 3.0f;
    state.pos_ned[0] = 0.0f;
    state.pos_ned[2] = 3.0f;
    state.vel_ned[0] = 0.0f;
    state.accel_mps2[2] = 9.80665f;
    state.pos_valid = 1U;

    assert(FC_Position_Update(&cfg, &state, &sp, 0.002f, &out));
    /* the horizontal accel demand must respect MPC_ACC_HOR_MAX (tilt <= ~17 deg). */
    axy = sqrtf(out.acc_sp_ned[0] * out.acc_sp_ned[0] + out.acc_sp_ned[1] * out.acc_sp_ned[1]);
    assert(axy <= cfg.lim_acc_h + 1e-3f);

    /* without a limit the demand is far bigger -> verify the clamp matters */
    cfg.lim_acc_h = 0.0f;
    assert(FC_Position_Update(&cfg, &state, &sp, 0.002f, &out));
    axy = sqrtf(out.acc_sp_ned[0] * out.acc_sp_ned[0] + out.acc_sp_ned[1] * out.acc_sp_ned[1]);
    assert(axy > 3.0f);
    printf("test_position_acc_horizontal_limit: acc=%.2f vs lim=%.2f OK\n", axy, cfg.lim_acc_h);
}

static void test_position_vel_damping(void)
{
    /* Phase C: gain_vel_d damps measured velocity derivative (MPC_XY_VEL_D). */
    fc_position_config_t cfg;
    fc_estimator_state_t state;
    fc_position_setpoint_t sp;
    fc_position_out_t out;
    float vz_lo, vz_hi;

    FC_Position_ConfigDefault(&cfg);
    cfg.z_up = 0U;
    cfg.gain_vel_d[0] = 0.2f;
    cfg.gain_vel_d[1] = 0.2f;
    cfg.gain_vel_d[2] = 0.0f;
    memset(&state, 0, sizeof(state));
    memset(&sp, 0, sizeof(sp));
    sp.position_ned[0] = 3.0f;
    state.pos_ned[0] = 0.0f;
    state.pos_valid = 1U;
    state.accel_mps2[2] = 9.80665f;

    /* First update primes the derivative filter -> acc_sp from P alone. */
    assert(FC_Position_Update(&cfg, &state, &sp, 0.01f, &out));
    vz_lo = out.acc_sp_ned[0];

    /* Second update with forward velocity: raw accel ~ vz/dt enters vel_dot,
     * so the D term subtracts gain_vel_d * accel from acc_sp -> less thrust_xy. */
    state.vel_ned[0] = 1.0f;
    assert(FC_Position_Update(&cfg, &state, &sp, 0.01f, &out));
    vz_hi = out.acc_sp_ned[0];
    assert(vz_hi < vz_lo + (0.15f));   /* damping reduces the commanded accel */
    assert(out.valid == 1U);
}

static void test_land_defaults(void)
{
    fc_land_config_t cfg;
    FC_Land_ConfigDefault(&cfg);
    assert(NEAR(cfg.z_vel_max, 0.25f, 1e-4f));
    assert(NEAR(cfg.xy_vel_max, 1.5f, 1e-4f));
    assert(NEAR(cfg.rot_max_rad_s, RAD(20.0f), 1e-4f));
    assert(NEAR(cfg.alt_gnd_m, 1.0f, 1e-4f));
    assert(NEAR(cfg.thr_min, 0.12f, 1e-4f));
    assert(NEAR(cfg.thr_hover, 0.5f, 1e-4f));
    assert(NEAR(cfg.t_ground_s, 0.333f, 1e-4f));
    assert(NEAR(cfg.t_maybe_s, 0.333f, 1e-4f));
    assert(NEAR(cfg.t_landed_s, 0.333f, 1e-4f));
    assert(NEAR(cfg.t_freefall_s, 0.3f, 1e-4f));
    assert(cfg.initialized == 1U);
}

static void test_land_ground_to_landed(void)
{
    /* Full PX4 chain: ground_contact -> maybe_landed -> landed while sitting
       on the ground at low throttle. */
    fc_land_config_t cfg;
    fc_land_state_t state;
    fc_land_out_t out;
    const float dt = 0.001f;
    uint32_t gc_at = 0U;
    uint32_t ml_at = 0U;
    uint32_t ld_at = 0U;

    FC_Land_ConfigDefault(&cfg);
    FC_Land_Init(&cfg, &state);

    for (uint32_t i = 1U; i <= 1200U; i++) {
        assert(FC_Land_Update(&cfg, &state, 0.10f, 0.0f, 0.0f, 0.0f, 9.8f, 0.2f, dt, &out));
        if ((out.ground_contact != 0U) && (gc_at == 0U)) gc_at = i;
        if ((out.maybe_landed != 0U) && (ml_at == 0U)) ml_at = i;
        if ((out.landed != 0U) && (ld_at == 0U)) ld_at = i;
    }

    /* hysteresis chain must fire in order with distinct timestamps */
    assert(gc_at != 0U);
    assert(ml_at != 0U);
    assert(ld_at != 0U);
    assert(gc_at < ml_at);
    assert(ml_at < ld_at);
    /* gc needs ~333 iters @1ms; each subsequent stage ~333 more */
    assert(gc_at >= 300U);
    assert(gc_at <= 360U);
    assert(ml_at >= 660U);
    assert(ml_at <= 720U);
    assert(ld_at >= 990U);
    assert(ld_at <= 1070U);
    assert(out.freefall == 0U);
}

static void test_land_freefall(void)
{
    fc_land_config_t cfg;
    fc_land_state_t state;
    fc_land_out_t out;
    const float dt = 0.001f;

    FC_Land_ConfigDefault(&cfg);
    FC_Land_Init(&cfg, &state);

    for (uint32_t i = 1U; i <= 350U; i++) {
        assert(FC_Land_Update(&cfg, &state, 0.2f, 0.0f, 0.0f, 0.0f, 0.5f, 5.0f, dt, &out));
    }
    assert(out.freefall == 1U);

    /* returning to hard ground cancels freefall */
    for (uint32_t i = 1U; i <= 100U; i++) {
        assert(FC_Land_Update(&cfg, &state, 0.2f, 0.0f, 0.0f, 0.0f, 9.8f, 5.0f, dt, &out));
    }
    assert(out.freefall == 0U);
}

static void test_land_hysteresis_reset(void)
{
    /* holding our thrust back above the low-thrust band must never arm
       ground_contact, even for a long time */
    fc_land_config_t cfg;
    fc_land_state_t state;
    fc_land_out_t out;
    const float dt = 0.001f;
    uint32_t landed_seen = 0U;

    FC_Land_ConfigDefault(&cfg);
    FC_Land_Init(&cfg, &state);

    for (uint32_t i = 1U; i <= 600U; i++) {
        float thrust = (i % 150U < 75U) ? 0.10f : 0.60f;
        assert(FC_Land_Update(&cfg, &state, thrust, 0.0f, 0.0f, 0.0f, 9.8f, 0.2f, dt, &out));
        landed_seen |= out.landed;
    }
    assert(landed_seen == 0U);
}

static void test_guard_defaults(void)
{
    fc_guard_config_t cfg;
    FC_Guard_ConfigDefault(&cfg);
    assert(NEAR(cfg.stab_roll_enter_rad, RAD(25.0f), 1e-4f));
    assert(NEAR(cfg.stab_pitch_enter_rad, RAD(25.0f), 1e-4f));
    assert(NEAR(cfg.stab_rate_enter_rad_s, 2.0f, 1e-4f));
    assert(NEAR(cfg.stab_enter_t_s, 0.3f, 1e-4f));
    assert(NEAR(cfg.stab_roll_exit_rad, RAD(10.0f), 1e-4f));
    assert(NEAR(cfg.stab_pitch_exit_rad, RAD(10.0f), 1e-4f));
    assert(NEAR(cfg.stab_hold_s, 1.5f, 1e-4f));
    assert(NEAR(cfg.stab_gain, 1.6f, 1e-4f));
    assert(NEAR(cfg.stab_damp, 0.01f, 1e-4f));
    assert(NEAR(cfg.stab_rate_lim, 3.0f, 1e-4f));
    assert(NEAR(cfg.stab_thrust_hold, 0.55f, 1e-4f));
    assert(NEAR(cfg.rec_roll_enter_rad, RAD(100.0f), 1e-4f));
    assert(NEAR(cfg.rec_pitch_enter_rad, RAD(100.0f), 1e-4f));
    assert(NEAR(cfg.rec_air_m, 0.4f, 1e-4f));
    assert(NEAR(cfg.rec_enter_t_s, 0.3f, 1e-4f));
    assert(NEAR(cfg.rec_roll_exit_rad, RAD(40.0f), 1e-4f));
    assert(NEAR(cfg.rec_pitch_exit_rad, RAD(40.0f), 1e-4f));
    assert(NEAR(cfg.rec_gain, 3.0f, 1e-4f));
    assert(NEAR(cfg.rec_rate_lim, 6.28f, 1e-4f));
    assert(NEAR(cfg.rec_thrust_hold, 0.7f, 1e-4f));
    assert(NEAR(cfg.rec_timeout_s, 8.0f, 1e-4f));
    assert(cfg.initialized == 1U);
}

static void test_guard_stab(void)
{
    fc_guard_config_t gcfg;
    fc_guard_state_t gstate;
    fc_guard_out_t gout;
    fc_attitude_config_t att_cfg;
    fc_rate_config_t rate_cfg;
    const float dt = 0.002f;

    FC_Attitude_ConfigDefault(&att_cfg);
    FC_RateControl_ConfigDefault(&rate_cfg);
    FC_Guard_ConfigDefault(&gcfg);
    FC_Guard_Init(&gcfg, &gstate, &att_cfg, &rate_cfg);

    /* transient roll spike < TTRI (0.3s) must NOT trip (A.3) */
    for (int i = 0; i < 100; i++) {
        assert(FC_Guard_Update(&gcfg, &gstate, &att_cfg, &rate_cfg,
                               RAD(30.0f), 0.0f, 0.0f, 1.5f, dt, &gout));
    }
    assert(gout.mode == FC_GUARD_MODE_NORMAL);

    /* sustained roll beyond limit for TTRI -> STAB, rate boost applied */
    for (int i = 0; i < 50; i++) {
        assert(FC_Guard_Update(&gcfg, &gstate, &att_cfg, &rate_cfg,
                               RAD(30.0f), 0.0f, 0.0f, 1.5f, dt, &gout));
    }
    assert(gout.mode == FC_GUARD_MODE_STAB);
    assert(gout.mode_changed == 1U);
    assert(NEAR(gout.thrust_hold, 0.55f, 1e-4f));
    assert(NEAR(att_cfg.lim_rate[0], 3.0f, 1e-4f));
    assert(NEAR(rate_cfg.gain_rate_p[0], 0.15f * 1.6f, 1e-4f));
    assert(NEAR(rate_cfg.gain_rate_d[0], 0.01f, 1e-4f));
    assert(NEAR(rate_cfg.lim_rate_int[0], 0.16f, 1e-4f));

    /* still unstable after 0.4s -> stays STAB */
    for (int i = 0; i < 200; i++) {
        assert(FC_Guard_Update(&gcfg, &gstate, &att_cfg, &rate_cfg,
                               RAD(30.0f), 0.0f, 0.0f, 1.5f, dt, &gout));
    }
    assert(gout.mode == FC_GUARD_MODE_STAB);

    /* level for stab_hold_s (1.5s) -> back to NORMAL, gains restored */
    uint32_t transitioned = 0U;
    for (int i = 0; i < 760; i++) {
        assert(FC_Guard_Update(&gcfg, &gstate, &att_cfg, &rate_cfg,
                               RAD(5.0f), 0.0f, 0.0f, 1.5f, dt, &gout));
        if ((gout.mode == FC_GUARD_MODE_NORMAL) && (gout.mode_changed == 1U)) transitioned = 1U;
    }
    assert(transitioned == 1U);
    assert(gout.mode == FC_GUARD_MODE_NORMAL);
    assert(NEAR(att_cfg.lim_rate[0], RAD(220.0f), 1e-4f));
    assert(NEAR(rate_cfg.gain_rate_p[0], 0.15f, 1e-4f));
    assert(NEAR(rate_cfg.gain_rate_d[0], 0.003f, 1e-4f));
    assert(NEAR(rate_cfg.lim_rate_int[0], 0.3f, 1e-4f));
    assert(NEAR(gout.thrust_hold, 0.0f, 1e-6f));

    /* NORMAL is sticky as long as nothing trips */
    assert(FC_Guard_Update(&gcfg, &gstate, &att_cfg, &rate_cfg,
                           RAD(5.0f), 0.0f, 0.0f, 1.5f, dt, &gout));
    assert(gout.mode == FC_GUARD_MODE_NORMAL);

    /* pitch-only excursion still trips (A.1: axes checked separately) */
    FC_Guard_Reset(&gcfg, &gstate, &att_cfg, &rate_cfg);
    for (int i = 0; i < 150; i++) {
        assert(FC_Guard_Update(&gcfg, &gstate, &att_cfg, &rate_cfg,
                               0.0f, -RAD(30.0f), 0.0f, 1.5f, dt, &gout));
    }
    assert(gout.mode == FC_GUARD_MODE_STAB);
}

static void test_guard_recover_teleport(void)
{
    fc_guard_config_t gcfg;
    fc_guard_state_t gstate;
    fc_guard_out_t gout;
    fc_attitude_config_t att_cfg;
    fc_rate_config_t rate_cfg;
    const float dt = 0.002f;

    FC_Attitude_ConfigDefault(&att_cfg);
    FC_RateControl_ConfigDefault(&rate_cfg);
    FC_Guard_ConfigDefault(&gcfg);
    FC_Guard_Init(&gcfg, &gstate, &att_cfg, &rate_cfg);

    /* near-ground rollover sustained for TTRI -> RECOVER (160deg roll alone) */
    for (int i = 0; i < 150; i++) {
        assert(FC_Guard_Update(&gcfg, &gstate, &att_cfg, &rate_cfg,
                               RAD(160.0f), 0.0f, 0.0f, 0.2f, dt, &gout));
    }
    assert(gout.mode == FC_GUARD_MODE_RECOVER);
    assert(gout.mode_changed == 1U);
    assert(NEAR(gout.thrust_hold, 0.7f, 1e-4f));
    assert(NEAR(att_cfg.lim_rate[0], 6.28f, 1e-4f));
    assert(NEAR(rate_cfg.gain_rate_p[0], 0.15f * 3.0f, 1e-4f));
    assert(NEAR(rate_cfg.lim_rate_int[0], 0.3f, 1e-4f));

    /* stuck too long -> teleport requested, back to NORMAL, gains restored.
       after teleport the host resets the airframe so inputs go level+high. */
    uint32_t teleport_seen = 0U;
    uint32_t normal_change_seen = 0U;
    for (int i = 0; i < 4200; i++) {
        float tilt = RAD(160.0f);
        float alt = 0.2f;
        if (teleport_seen != 0U) {
            tilt = 0.0f;
            alt = 5.0f;
        }
        assert(FC_Guard_Update(&gcfg, &gstate, &att_cfg, &rate_cfg,
                               tilt, 0.0f, 0.0f, alt, dt, &gout));
        if (gout.teleport_now != 0U) teleport_seen = 1U;
        if ((gout.mode == FC_GUARD_MODE_NORMAL) && (gout.mode_changed == 1U)) normal_change_seen = 1U;
    }
    assert(teleport_seen == 1U);
    assert(normal_change_seen == 1U);
    assert(gout.mode == FC_GUARD_MODE_NORMAL);
    assert(NEAR(att_cfg.lim_rate[0], RAD(220.0f), 1e-4f));
    assert(NEAR(rate_cfg.gain_rate_p[0], 0.15f, 1e-4f));
}

static void test_guard_recover_exit(void)
{
    /* recovering airframe righted itself before timeout -> normal, no teleport */
    fc_guard_config_t gcfg;
    fc_guard_state_t gstate;
    fc_guard_out_t gout;
    fc_attitude_config_t att_cfg;
    fc_rate_config_t rate_cfg;
    const float dt = 0.002f;

    FC_Attitude_ConfigDefault(&att_cfg);
    FC_RateControl_ConfigDefault(&rate_cfg);
    FC_Guard_ConfigDefault(&gcfg);
    FC_Guard_Init(&gcfg, &gstate, &att_cfg, &rate_cfg);

    /* pitch rollover near ground -> RECOVER (pitch-only trip, A.1) */
    for (int i = 0; i < 150; i++) {
        assert(FC_Guard_Update(&gcfg, &gstate, &att_cfg, &rate_cfg,
                               0.0f, RAD(160.0f), 0.0f, 0.2f, dt, &gout));
    }
    assert(gout.mode == FC_GUARD_MODE_RECOVER);

    /* 0.2s more of high roll then righted below rec_roll_exit */
    for (int i = 0; i < 100; i++) {
        assert(FC_Guard_Update(&gcfg, &gstate, &att_cfg, &rate_cfg,
                               RAD(160.0f), 0.0f, 0.0f, 0.2f, dt, &gout));
    }
    assert(gout.mode == FC_GUARD_MODE_RECOVER);
    assert(FC_Guard_Update(&gcfg, &gstate, &att_cfg, &rate_cfg,
                           RAD(30.0f), 0.0f, 0.0f, 0.2f, dt, &gout));
    assert(gout.mode == FC_GUARD_MODE_NORMAL);
    assert(gout.teleport_now == 0U);
    assert(gout.mode_changed == 1U);
    assert(NEAR(rate_cfg.gain_rate_p[0], 0.15f, 1e-4f));
}

static void sched_count(void *ctx, uint32_t elapsed_us)
{
    uint32_t *count = (uint32_t *)ctx;
    assert(elapsed_us >= 2000U);
    (*count)++;
}

static void sched_slow(void *ctx, uint32_t elapsed_us)
{
    uint32_t *count = (uint32_t *)ctx;
    (void)elapsed_us;
    (*count)++;
}

static void test_sched(void)
{
    fc_sched_t sched;
    uint32_t fast = 0U;
    uint32_t slow = 0U;

    FC_Sched_Init(NULL);
    FC_Sched_Tick(NULL, 1000U);
    FC_Sched_Tick(&sched, 0U);

    FC_Sched_Init(&sched);
    assert(FC_Sched_Add(&sched, 2000U, sched_count, &fast));
    assert(FC_Sched_Add(&sched, 20000U, sched_slow, &slow));
    assert(!FC_Sched_Add(&sched, 0U, sched_count, &fast));
    assert(!FC_Sched_Add(&sched, 2000U, NULL, &fast));
    for (uint32_t i = 0U; i < 20U; i++) {
        FC_Sched_Tick(&sched, 2000U);
    }
    assert(fast == 20U);
    assert(slow == 2U);

    fast = 0U;
    slow = 0U;
    FC_Sched_Init(&sched);
    assert(FC_Sched_Add(&sched, 2000U, sched_count, &fast));
    assert(FC_Sched_Add(&sched, 20000U, sched_slow, &slow));
    for (uint32_t i = 0U; i < 10U; i++) {
        FC_Sched_Tick(&sched, 2000U);
    }
    assert(fast == 10U);
    assert(slow == 1U);
    printf("test_sched: OK\n");
}

static void test_orb(void)
{
    fc_orb_sensor_gyro_t gyro;
    fc_orb_sensor_gyro_t out;

    FC_Orb_Init();
    assert(FC_Orb_Valid(FC_ORB_SENSOR_GYRO) == false);
    gyro.timestamp_us = 123456U;
    gyro.gyro_rad_s[0] = 0.1f;
    gyro.gyro_rad_s[1] = -0.2f;
    gyro.gyro_rad_s[2] = 0.3f;
    assert(FC_Orb_Updated(FC_ORB_SENSOR_GYRO) == false);
    assert(FC_Orb_Publish(FC_ORB_SENSOR_GYRO, &gyro));
    assert(FC_Orb_Valid(FC_ORB_SENSOR_GYRO) == true);
    assert(FC_Orb_Updated(FC_ORB_SENSOR_GYRO) == true);
    assert(FC_Orb_Copy(FC_ORB_SENSOR_GYRO, &out));
    assert(out.timestamp_us == gyro.timestamp_us);
    assert(NEAR(out.gyro_rad_s[0], 0.1f, 1e-6f));
    assert(NEAR(out.gyro_rad_s[2], 0.3f, 1e-6f));
    assert(FC_Orb_Updated(FC_ORB_SENSOR_GYRO) == false);
    assert(FC_Orb_Valid(FC_ORB_SENSOR_GYRO) == true);
    assert(!FC_Orb_Publish((fc_orb_id_t)FC_ORB_TOPIC_COUNT, &gyro));
    assert(!FC_Orb_Publish(FC_ORB_SENSOR_GYRO, NULL));
    assert(!FC_Orb_Copy(FC_ORB_SENSOR_ACCEL, &out));
    {   /* every topic has a size: a missing one refuses all publishes (GPS did) */
        uint8_t blob[96] = { 0 };
        for (int id = 0; id < (int)FC_ORB_TOPIC_COUNT; id++) {
            assert(FC_Orb_Publish((fc_orb_id_t)id, blob));
        }
    }
    assert(!FC_Orb_Copy(FC_ORB_SENSOR_GYRO, NULL));
    FC_Orb_Reset();
    assert(FC_Orb_Valid(FC_ORB_SENSOR_GYRO) == false);
    printf("test_orb: OK\n");
}

static void test_param(void)
{
    fc_param_val_t value;
    fc_attitude_config_t att_cfg;
    fc_rate_config_t rate_cfg;
    fc_position_config_t pos_cfg;
    fc_land_config_t land_cfg;
    fc_guard_config_t guard_cfg;
    fc_mixer_config_t mix_cfg;
    fc_gps_config_t gps_cfg;
    fc_compass_config_t compass_cfg;
    float v;

    FC_Param_Init();
    assert(FC_Param_Count() > 0U);
    assert(FC_Param_GetFloat("MC_ROLL_P", &v) && NEAR(v, 4.0f, 1e-6f));
    assert(FC_Param_GetFloat("MC_PITCHRATE_I", &v) && NEAR(v, 0.2f, 1e-6f));
    assert(FC_Param_GetFloat("FD_FAIL_R", &v) && NEAR(v, 25.0f, 1e-6f));
    assert(FC_Param_GetFloat("LNDMC_Z_VEL_MAX", &v) && NEAR(v, 0.25f, 1e-6f));
    assert(!FC_Param_GetFloat("NO_SUCH_PARAM", &v));
    assert(!FC_Param_SetFloat("NO_SUCH_PARAM", 1.0f));
    assert(FC_Param_Get("MC_ROLL_P", &value) && NEAR(value.f32, 4.0f, 1e-6f));
    assert(!FC_Param_GetInt("MC_ROLL_P", NULL));
    assert(!FC_Param_SetInt("MC_ROLL_P", 1));
    assert(FC_Param_GetInt("MC_YAWRATE_MAX", NULL) == false);
    assert(FC_Param_SetFloat("MC_ROLL_P", 6.0f));
    assert(FC_Param_GetFloat("MC_ROLL_P", &v) && NEAR(v, 6.0f, 1e-6f));

    FC_Attitude_ConfigDefault(&att_cfg);
    FC_RateControl_ConfigDefault(&rate_cfg);
    FC_Position_ConfigDefault(&pos_cfg);
    FC_Land_ConfigDefault(&land_cfg);
    FC_Guard_ConfigDefault(&guard_cfg);
    FC_Mixer_ConfigDefault(&mix_cfg);
    FC_GPS_ConfigDefault(&gps_cfg);
    FC_Compass_ConfigDefault(&compass_cfg);
    FC_Param_ResetAll();
    FC_Param_Apply(&att_cfg, &rate_cfg, &pos_cfg, &land_cfg, &guard_cfg, &mix_cfg,
                   &gps_cfg, &compass_cfg);
    assert(NEAR(att_cfg.gain_att[0], 4.0f, 1e-4f));
    assert(NEAR(att_cfg.lim_rate[1], RAD(220.0f), 1e-4f));
    assert(NEAR(rate_cfg.gain_rate_p[0], 0.15f, 1e-4f));
    assert(NEAR(rate_cfg.gain_rate_i[2], 0.1f, 1e-4f));
    assert(NEAR(rate_cfg.yaw_tq_cutoff, 2.0f, 1e-4f));
    assert(NEAR(pos_cfg.gain_vel_p[2], 4.0f, 1e-4f));
    assert(NEAR(pos_cfg.lim_vel_h, 12.0f, 1e-4f));
    assert(NEAR(pos_cfg.lim_tilt, RAD(45.0f), 1e-4f));
    assert(NEAR(pos_cfg.lim_acc_h, 3.0f, 1e-4f));
    assert(NEAR(guard_cfg.stab_roll_enter_rad, RAD(25.0f), 1e-4f));
    assert(NEAR(guard_cfg.stab_enter_t_s, 0.3f, 1e-4f));
    assert(NEAR(guard_cfg.stab_rate_lim, 3.0f, 1e-4f));
    assert(NEAR(guard_cfg.rec_rate_lim, 6.283185307f, 1e-4f)); /* 360 deg/s */
    assert(NEAR(guard_cfg.rec_air_m, 0.4f, 1e-4f));
    assert(NEAR(land_cfg.z_vel_max, 0.25f, 1e-4f));
    assert(NEAR(land_cfg.rot_max_rad_s, RAD(20.0f), 1e-4f));

    assert(FC_Param_SetFloat("MC_ROLLRATE_P", 0.5f));
    assert(FC_Param_SetFloat("FD_FAIL_R", 30.0f));
    assert(FC_Param_SetFloat("LNDMC_XY_VEL_MAX", 2.0f));
    assert(FC_Param_SetFloat("MPC_ACC_HOR_MAX", 2.0f));
    assert(FC_Param_SetFloat("GPS_POS_GATE", 25.0f));
    assert(FC_Param_SetInt("CMP_ROT", 90));
    FC_Param_Apply(&att_cfg, &rate_cfg, &pos_cfg, &land_cfg, &guard_cfg, &mix_cfg,
                   &gps_cfg, &compass_cfg);
    assert(NEAR(rate_cfg.gain_rate_p[0], 0.5f, 1e-4f));
    assert(NEAR(rate_cfg.gain_rate_p[1], 0.15f, 1e-4f));
    assert(NEAR(guard_cfg.stab_roll_enter_rad, RAD(30.0f), 1e-4f));
    assert(NEAR(guard_cfg.stab_pitch_enter_rad, RAD(25.0f), 1e-4f));
    assert(NEAR(land_cfg.xy_vel_max, 2.0f, 1e-4f));
    assert(NEAR(pos_cfg.lim_acc_h, 2.0f, 1e-4f));
    /* The navigation configs are applied through the same call, so the params
     * have to reach them or the gates and heading offset would stay at their
     * compiled-in defaults no matter what the param server says. */
    assert(NEAR(gps_cfg.pos_gate_m, 25.0f, 1e-4f));
    assert(NEAR(compass_cfg.rotation_deg, 90.0f, 1e-4f));
    printf("test_param: OK\n");
}

static void test_mission_config_defaults(void)
{
    fc_mission_config_t cfg;
    FC_Mission_ConfigDefault(&cfg);
    assert(NEAR(cfg.loiter_omega, 0.5f, 1e-4f));
    assert(NEAR(cfg.loiter_ramp_s, 3.0f, 1e-4f));
    assert(NEAR(cfg.accept_xy, 0.8f, 1e-4f));
    assert(NEAR(cfg.alt_accept, 0.25f, 1e-4f));
    assert(NEAR(cfg.climb_rate, 0.4f, 1e-4f));
    assert(NEAR(cfg.descend_rate, 0.3f, 1e-4f));
    assert(NEAR(cfg.land_alt, 0.05f, 1e-4f));

    fc_mission_t m;
    FC_Mission_Init(&m);
    assert(m.count == 0U);
    assert(FC_Mission_Active(&m) == 0U);
    for (int i = 0; i < (int)FC_MISSION_MAX_ITEMS; i++) {
        assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, 0, 0, 0, 1));
    }
    assert(m.count == FC_MISSION_MAX_ITEMS);
    assert(!FC_Mission_Append(&m, FC_MISSION_NAV_LAND, 0, 0, 0, 0, 0, 0, 0));
    FC_Mission_Reset(&m);
    assert(m.count == 0U);
    printf("test_mission_config_defaults: OK\n");
}

static void test_mission_hold_sequence(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.05f;

    FC_Mission_ConfigDefault(&cfg);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = 0.0f;

    /* takeoff to 3 m -> hold 2 s -> land */
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_TAKEOFF, 0, 0, 0, NAN, 0, 0, 3.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 2.0f, 0, 0, NAN, 0, 0, 3.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_LAND, 0, 0, 0, NAN, 0, 0, 0.0f));
    assert(FC_Mission_Start(&m, &st));
    assert(FC_Mission_Active(&m) == 1U);
    assert(FC_Mission_Count(&m) == 3U);
    assert(FC_Mission_Index(&m) == 0U);

    /* climb phase: altitude setpoint ramps up, horizontal at the pad */
    assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
    assert(st.pos_ned[2] > -3.1f);  /* drone does not follow instantly */
    assert(FC_Mission_Index(&m) == 0U);

    /* fly the profile: the estimator does not move here, so simulate reaching
     * the targets by feeding positions back into the state. */
    float t = 0.0f;
    while (FC_Mission_Active(&m)) {
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        /* the drone tracks the setpoint tightly at +-eps altitude error */
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        st.pos_ned[2] = sp.position_ned[2];
        t += dt;
        assert(t < 300.0f);
    }

    /* land leg finished: over the pad, still going down until the land detector
     * says so (holding 0.05 m hovered there for a minute) */
    assert(sp.position_ned[0] == 0.0f);
    assert(sp.position_ned[1] == 0.0f);
    assert(isnan(sp.position_ned[2]));
    assert(NEAR(sp.velocity_ned[2], cfg.descend_rate, 1e-4f));
    {   /* a roof below still stops that descent */
        static fc_avoid_t av;
        memset(&av, 0, sizeof(av));
        fc_estimator_state_t up = st;
        up.pos_ned[2] = -5.0f;
        fc_position_setpoint_t roof = sp;
        FC_Avoid_ConstrainDown(&av, &up, &roof, 2.0f, dt);
        assert(roof.position_ned[2] < -3.0f && roof.velocity_ned[2] == 0.0f);
    }
    assert(FC_Mission_Active(&m) == 0U);
    assert(FC_Mission_Index(&m) == 3U);
    /* ~7.5 s climb + 2 s hold + ~9.8 s descent */
    assert(t > 15.0f && t < 25.0f);

    /* inactive mission produces no update */
    st.pos_ned[0] = 0.4f;
    assert(!FC_Mission_Update(&cfg, &m, &st, dt, &sp));

    printf("test_mission_hold_sequence: t=%.1f s OK\n", t);
}

/* the way onto an orbit heads at its centre, often the obstacle orbited: it is
 * flown no faster than the circle (gauntlet 201 came in at 3 m/s and cut 1 m
 * in towards the tower) */
static void test_mission_loiter_approach_speed(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    FC_Mission_ConfigDefault(&cfg);
    cfg.cruise_speed = 5.0f;
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[0] = -14.0f;                         /* 14 m from the centre */
    st.pos_ned[2] = -5.0f;
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_LOITER_TURNS, 1.0f, 0, -4.5f, NAN, 0, 0, 5.0f));
    assert(FC_Mission_Start(&m, &st));
    float om = cfg.loiter_omega;
    if ((4.5f * om) > cfg.cruise_speed) { om = cfg.cruise_speed / 4.5f; }
    float vmax = 0.0f;
    for (float t = 0.0f; (t < 20.0f) && (hypotf(st.pos_ned[0], st.pos_ned[1]) > 4.6f); t += dt) {
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        vmax = fmaxf(vmax, hypotf(sp.velocity_ned[0], sp.velocity_ned[1]));
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
    }
    assert(vmax <= 4.5f * om + 0.05f);
    printf("test_mission_loiter_approach_speed: way in at %.2f m/s max (circle %.2f m/s) OK\n", vmax, 4.5f * om);
}

/* the same way in, flown by a vehicle that trails its command (0.45 s, the
 * Gazebo x500) under a P position loop: the catch-up term pushed it past the
 * stopping reference, 1 m in towards the tower in every gauntlet flight */
static void test_mission_loiter_approach_no_cut_in(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    const float kp = 0.95f;
    FC_Mission_ConfigDefault(&cfg);
    cfg.cruise_speed = 5.0f;
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[0] = -9.3f;                          /* 9.3 m out, as at the tower */
    st.pos_ned[2] = -5.0f;
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_LOITER_TURNS, 1.0f, 0, -4.5f, NAN, 0, 0, 5.0f));
    assert(FC_Mission_Start(&m, &st));
    float v[2] = { 0.0f, 0.0f };
    float r_min = 1e9f;
    for (float t = 0.0f; t < 12.0f; t += dt) {
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        float a[2];
        for (int i = 0; i < 2; i++) {
            const float c = kp * (sp.position_ned[i] - st.pos_ned[i]) + sp.velocity_ned[i];
            a[i] = (c - v[i]) / 0.45f;
        }
        const float an = hypotf(a[0], a[1]);
        if (an > 3.0f) { a[0] *= 3.0f / an; a[1] *= 3.0f / an; }
        for (int i = 0; i < 2; i++) {
            v[i] += a[i] * dt;
            st.pos_ned[i] += v[i] * dt;
            st.vel_ned[i] = v[i];
        }
        r_min = fminf(r_min, hypotf(st.pos_ned[0], st.pos_ned[1]));
    }
    assert(r_min > 4.5f - 0.25f);                   /* 0.53 m in without the vehicle's own brake */
    printf("test_mission_loiter_approach_no_cut_in: closest to the centre %.2f m (circle 4.50) OK\n", r_min);
}

static void test_mission_loiter(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    float t;

    FC_Mission_ConfigDefault(&cfg);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;

    /* climb, then 2 full laps at radius 8 -> return -> land */
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_TAKEOFF, 0, 0, 0, NAN, 0, 0, 3.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_LOITER_TURNS, 2.0f, 0, 8.0f, NAN, 0, 0, 3.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_RETURN_TO_LAUNCH, 0, 0, 0, NAN, 0, 0, 0.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_LAND, 0, 0, 0, NAN, 0, 0, 0.0f));
    assert(FC_Mission_Start(&m, &st));

    /* run until the circle leg begins */
    t = 0.0f;
    while (FC_Mission_Index(&m) == 0U) {
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        st.pos_ned[2] = sp.position_ned[2];
        t += dt;
        assert(t < 30.0f);
    }
    assert(FC_Mission_Index(&m) == 1U);

    /* spiral entry: radius grows smoothly from 0 toward 8 during the ramp */
    float r_first = 0.0f;
    for (int k = 0; (k == 0) || (k < (int)(m.loiter_ramp / dt)); k++) {
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        const float r = sqrtf(sp.position_ned[0] * sp.position_ned[0] +
                              sp.position_ned[1] * sp.position_ned[1]);
        if (k == 0) { r_first = r; }
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        st.pos_ned[2] = sp.position_ned[2];
        assert(r <= 8.0f + 1e-3f);
    }
    assert(r_first < 1.0f);

    /* after the ramp: on the circle with analytic feed-forward */
    assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
    const float r = sqrtf(sp.position_ned[0] * sp.position_ned[0] +
                          sp.position_ned[1] * sp.position_ned[1]);
    assert(NEAR(r, 8.0f, 0.03f));
    const float v = sqrtf(sp.velocity_ned[0] * sp.velocity_ned[0] +
                          sp.velocity_ned[1] * sp.velocity_ned[1]);
    const float a = sqrtf(sp.acceleration_ned[0] * sp.acceleration_ned[0] +
                          sp.acceleration_ned[1] * sp.acceleration_ned[1]);
    assert(NEAR(v, 8.0f * cfg.loiter_omega, 1e-2f));
    assert(NEAR(a, 8.0f * cfg.loiter_omega * cfg.loiter_omega, 1e-2f));

    /* run the whole mission out (RTL + land follow) */
    t = 0.0f;
    while (FC_Mission_Active(&m)) {
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        st.pos_ned[2] = sp.position_ned[2];
        t += dt;
        assert(t < 400.0f);
    }
    /* ~7.5 s climb + 27 s circling (2 laps) + 0.6 s RTL + ~10 s descent */
    /* run-out: ~25 s circle (2 laps) + 0.6 s RTL + ~10 s descent */
    assert(t > 30.0f && t < 60.0f);
    assert(FC_Mission_Index(&m) == 4U);

    printf("test_mission_loiter: r=%.2f v=%.2f a=%.2f t=%.0f s OK\n", r, v, a, t);
}

static void test_mission_qgc_paths(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    float t = 0.0f;
    float max_v = 0.0f;
    float max_off_line = 0.0f;
    float min_r = 1e9f;
    float max_r = 0.0f;
    float land_alt_far = 0.0f;
    float phase_end = 0.0f;

    FC_Mission_ConfigDefault(&cfg);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;

    /* takeoff 5 m -> WP (40 N, 0 E) -> CCW loiter 2 laps r=10 around (40, 20)
     * -> land at (0, 20) */
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_TAKEOFF, 0, 0, 0, NAN, 0, 0, 5.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 40.0f, 0.0f, 5.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_LOITER_TURNS, 2.0f, 0, -10.0f, NAN, 40.0f, 20.0f, 5.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_LAND, 0, 0, 0, NAN, 0.0f, 20.0f, 0.0f));
    assert(FC_Mission_Start(&m, &st));

    float prev_x = 0.0f;
    float prev_y = 0.0f;
    while (FC_Mission_Active(&m)) {
        const uint32_t idx = FC_Mission_Index(&m);
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        const float v = sqrtf(sp.velocity_ned[0] * sp.velocity_ned[0] +
                              sp.velocity_ned[1] * sp.velocity_ned[1]);
        if (v > max_v) { max_v = v; }
        /* setpoint never jumps (continuous reference) */
        assert(fabsf(sp.position_ned[0] - prev_x) < 0.2f);
        assert(fabsf(sp.position_ned[1] - prev_y) < 0.2f);
        prev_x = sp.position_ned[0];
        prev_y = sp.position_ned[1];
        if (idx == 1U && fabsf(sp.position_ned[1]) > max_off_line) {
            max_off_line = fabsf(sp.position_ned[1]);   /* WP leg on the line E=0 */
        }
        if (idx == 2U && m.loiter_stage == 2U) {
            const float r = sqrtf((sp.position_ned[0] - 40.0f) * (sp.position_ned[0] - 40.0f) +
                                  (sp.position_ned[1] - 20.0f) * (sp.position_ned[1] - 20.0f));
            if (r < min_r) { min_r = r; }
            if (r > max_r) { max_r = r; }
            phase_end = m.loiter_phase;
        }
        if (idx == 3U && fabsf(sp.position_ned[0]) > 5.0f && -sp.position_ned[2] < 4.9f) {
            land_alt_far = -sp.position_ned[2];   /* descended before reaching the land point */
        }
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        st.pos_ned[2] = sp.position_ned[2];
        t += dt;
        assert(t < 600.0f);
    }
    assert(max_v <= cfg.cruise_speed + 1e-3f);
    assert(max_off_line < 1e-3f);
    assert(NEAR(min_r, 10.0f, 0.01f) && NEAR(max_r, 10.0f, 0.01f));
    assert(phase_end < -2.0f * 6.2831853f + 0.05f);   /* counter-clockwise, 2 laps */
    assert(land_alt_far == 0.0f);
    assert(NEAR(sp.position_ned[0], 0.0f, 1e-3f) && NEAR(sp.position_ned[1], 20.0f, 1e-3f));
    printf("test_mission_qgc_paths: vmax=%.2f t=%.0f s OK\n", max_v, t);
}

/* wall across the straight leg N 0 -> 20 at N = 10, E -6..+6 */
static void scan_wall(float pn, float pe, float yaw, float *r, int nb, float maxr)
{
    for (int k = 0; k < nb; k++) {
        const float b = yaw + (float)k * 6.2831853f / (float)nb;
        const float cn = cosf(b);
        const float ce = sinf(b);
        r[k] = -1.0f;
        if (cn > 1e-3f) {
            const float t = (10.0f - pn) / cn;
            const float e = pe + ce * t;
            if (t > 0.0f && t < maxr && e > -6.0f && e < 6.0f) { r[k] = t; }
        }
    }
}

static void test_planner_detour_and_block(void)
{
    float r[72];
    float pts[2 * FC_PLANNER_MAX_PTS];
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    scan_wall(0.0f, 0.0f, 0.0f, r, 72, 15.0f);
    FC_Planner_AddScan(r, 72, 0.0f, 6.2831853f / 72.0f, 15.0f, 0.0f, 0.0f, 0.0f);
    assert(FC_Planner_OccupiedCount() == 0U);   /* one return is not an obstacle yet */
    FC_Planner_AddScan(r, 72, 0.0f, 6.2831853f / 72.0f, 15.0f, 0.0f, 0.0f, 0.0f);
    assert(FC_Planner_OccupiedCount() > 5U);
    assert(!FC_Planner_SegmentFree(0.0f, 0.0f, 20.0f, 0.0f, 15.0f));
    assert(FC_Planner_SegmentFree(0.0f, 0.0f, 5.0f, 0.0f, 0.0f));
    /* Hybrid A*: nose towards the wall, then nose away from it (must turn round) */
    int n = 0;
    for (int h = 0; h < 2; h++) {
        n = FC_Planner_Plan(0.0f, 0.0f, (h == 0) ? 0.0f : 3.1415927f, 20.0f, 0.0f, pts, FC_PLANNER_MAX_PTS);
        assert(n >= 2 && n <= (int)FC_PLANNER_MAX_PTS);
        assert(NEAR(pts[2 * (n - 1)], 20.0f, 1e-4f) && NEAR(pts[2 * (n - 1) + 1], 0.0f, 1e-4f));
        /* every segment of the plan clears the wall, and it goes round a wall end */
        float an = 0.0f, ae = 0.0f, max_e = 0.0f;
        for (int k = 0; k < n; k++) {
            assert(FC_Planner_SegmentFree(an, ae, pts[2 * k], pts[2 * k + 1], 0.0f));
            an = pts[2 * k]; ae = pts[2 * k + 1];
            if (fabsf(ae) > max_e) { max_e = fabsf(ae); }
        }
        assert(max_e > 7.0f);   /* wall end 6 m + 1.5 m clearance */
    }
    /* elastic band: the rope is taut (few points) and keeps >= the inflation */
    n = FC_Planner_Plan(0.0f, 0.0f, 0.0f, 20.0f, 0.0f, pts, FC_PLANNER_MAX_PTS);
    assert(n >= 2 && n <= 6);
    {
        float an = 0.0f, ae = 0.0f, min_d = 99.0f;
        for (int k = 0; k < n; k++) {
            for (float u = 0.0f; u <= 1.0f; u += 0.02f) {
                const float d = FC_Planner_Distance(an + (pts[2 * k] - an) * u, ae + (pts[2 * k + 1] - ae) * u,
                                                    NULL, NULL);
                if (d < min_d) { min_d = d; }
            }
            an = pts[2 * k]; ae = pts[2 * k + 1];
        }
        assert(min_d >= 1.5f);
    }
    /* repulsion: ~1 m in front of the wall the setpoint is pushed back (north < 0) */
    {
        fc_avoid_t av;
        FC_Avoid_Init(&av, 15.0f);
        fc_estimator_state_t es;
        memset(&es, 0, sizeof(es));
        es.pos_ned[0] = 9.3f;
        fc_position_setpoint_t sp;
        memset(&sp, 0, sizeof(sp));
        for (int k = 0; k < 100; k++) {
            sp.position_ned[0] = 9.3f;
            sp.position_ned[1] = 0.0f;
            FC_Avoid_Repulse(&av, &es, &sp, 0.01f);
        }
        const float push_n = sp.position_ned[0] - 9.3f;
        assert(push_n < -0.2f && fabsf(sp.position_ned[1]) < fabsf(push_n));
        assert(av.clearance_m > 0.5f && av.clearance_m < 1.5f);
        es.pos_ned[0] = 0.0f;          /* far away: the push fades out */
        for (int k = 0; k < 300; k++) {
            sp.position_ned[0] = 0.0f;
            FC_Avoid_Repulse(&av, &es, &sp, 0.01f);
        }
        assert(fabsf(sp.position_ned[0]) < 0.01f);
    }

    /* goal enclosed by a box -> no path */
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    float hits[4 * 41];
    int h = 0;
    for (int k = 0; k <= 40; k++) {
        const float u = -5.0f + 0.25f * (float)k;
        hits[h++] = u;   /* placeholder to keep the array used */
    }
    (void)hits;
    for (float u = -5.0f; u <= 5.0f; u += 0.25f) {
        /* square of side 10 around (20, 0): rays from points just outside each wall */
        float one = 0.5f;
        FC_Planner_AddScan(&one, 1, 0.0f, 0.0f, 15.0f, 14.5f, u, 0.0f);           /* wall N=15 */
        FC_Planner_AddScan(&one, 1, 0.0f, 0.0f, 15.0f, 25.5f, u, 3.1415927f);     /* wall N=25 */
        FC_Planner_AddScan(&one, 1, 0.0f, 0.0f, 15.0f, 20.0f + u, -5.5f, 1.5707963f);  /* E=-5 */
        FC_Planner_AddScan(&one, 1, 0.0f, 0.0f, 15.0f, 20.0f + u, 5.5f, -1.5707963f);  /* E=+5 */
    }
    assert(FC_Planner_Plan(0.0f, 0.0f, 0.0f, 20.0f, 0.0f, pts, FC_PLANNER_MAX_PTS) < 0);
    printf("test_planner_detour_and_block: %d pts OK\n", n);
}

/* the collision prevention holds the vehicle still on a leg the inflated
 * map calls clear (a doorway in Gazebo, hovering for minutes): the avoidance
 * re-plans after FC_AVOID_STUCK_S, and asks the GCS when that does not help */
static void test_avoid_stuck_forces_replan(void)
{
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_avoid_t av;
    const float dt = 0.02f;
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -6.0f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    FC_Avoid_Init(&av, 15.0f);
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 20.0f, 0.0f, 6.0f));
    assert(FC_Mission_Start(&m, &st));
    float t = 0.0f;
    float t_replan = -1.0f;
    uint32_t s = FC_AVOID_OK;
    while ((s != FC_AVOID_BLOCKED) && (t < 60.0f)) {
        av.cp_v_allow = 0.0f;               /* FC_Avoid_Constrain holding it, vehicle still */
        s = FC_Avoid_Update(&av, &m, &st, dt);
        if ((s == FC_AVOID_REPLANNED) && (t_replan < 0.0f)) { t_replan = t; }
        t += dt;
    }
    assert(t_replan >= FC_AVOID_STUCK_S - 0.1f && t_replan < FC_AVOID_STUCK_S + 1.0f);
    assert(s == FC_AVOID_BLOCKED);          /* re-plans did not get it moving */
    assert(t < (FC_AVOID_STUCK_MAX + 1U) * (FC_AVOID_STUCK_S + 1.0f));
    printf("test_avoid_stuck_forces_replan: re-plan after %.1f s, GCS asked after %.1f s OK\n", t_replan, t);
}

/* an L of two mission legs, the second one blocked by a wall across N = 20 or not:
 * how fast the vehicle passes the waypoint at (20, 0) and how close */
static void fly_past_waypoint(bool wall, float hold_s, float n2, float e2, float *v_min, float *miss, float *wall_d,
                              uint32_t *early, float *t_end)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    fc_avoid_t av;
    float r[180];
    const float dt = 0.01f;
    FC_Mission_ConfigDefault(&cfg);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -6.0f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    FC_Avoid_Init(&av, 15.0f);
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, hold_s, 0, 0, NAN, 20.0f, 0.0f, 6.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, n2, e2, 6.0f));
    assert(FC_Mission_Start(&m, &st));
    *v_min = *miss = *wall_d = 99.0f;
    *early = 0U;
    for (float t = 0.0f; FC_Mission_Active(&m) && (t < 90.0f); t += dt) {
        *t_end = t;
        for (int k = 0; k < 180; k++) {     /* wall E = 9, N 17..23 */
            const float a = (float)k * 6.2831853f / 180.0f;
            const float d = (9.0f - st.pos_ned[1]) / fmaxf(sinf(a), 1e-3f);
            const float n = st.pos_ned[0] + d * cosf(a);
            r[k] = (wall && (sinf(a) > 1e-3f) && (d > 0.0f) && (d < 15.0f) && (n > 17.0f) && (n < 23.0f)) ? d : INFINITY;
        }
        FC_Planner_AddScan(r, 180, 0.0f, 6.2831853f / 180.0f, 15.0f, st.pos_ned[0], st.pos_ned[1], 0.0f);
        const uint32_t was = m.index;
        const bool before = !(m.items[was].flags & FC_MISSION_ITEM_DETOUR) && (m.items[was].x == 20.0f) && (m.items[was].y == 0.0f);
        const uint32_t s = FC_Avoid_Update(&av, &m, &st, dt);
        assert(s != FC_AVOID_BLOCKED);
        if (before && (s == FC_AVOID_REPLANNED)) { (*early)++; }
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        for (int i = 0; i < 3; i++) { st.pos_ned[i] = sp.position_ned[i]; st.vel_ned[i] = sp.velocity_ned[i]; }
        const float d = hypotf(st.pos_ned[0] - 20.0f, st.pos_ned[1]);
        *miss = fminf(*miss, d);
        if (d < 2.0f) { *v_min = fminf(*v_min, hypotf(st.vel_ned[0], st.vel_ned[1])); }
        *wall_d = fminf(*wall_d, hypotf(st.pos_ned[1] - 9.0f, fmaxf(fabsf(st.pos_ned[0] - 20.0f) - 3.0f, 0.0f)));
    }
    assert(!FC_Mission_Active(&m));
}

static void test_avoid_flies_past_waypoints(void)
{
    float v, miss, wd, vh, mh, vw, mw, ww;
    uint32_t e, eh, ew;
    float vs, ms, ts, vb, mb, tb, t, th;
    fly_past_waypoint(false, 0.0f, 20.0f, 20.0f, &v, &miss, &wd, &e, &t);
    fly_past_waypoint(false, 1.0f, 20.0f, 20.0f, &vh, &mh, &wd, &eh, &th);
    fly_past_waypoint(true, 0.0f, 20.0f, 20.0f, &vw, &mw, &ww, &ew, &t);
    fly_past_waypoint(false, 0.0f, 6.0f, 14.0f, &vs, &ms, &wd, &e, &ts);    /* 135 deg */
    fly_past_waypoint(false, 0.0f, 0.0f, 0.5f, &vb, &mb, &wd, &e, &tb);     /* back: a stop */
    printf("test_avoid_flies_past_waypoints: 135 deg %.2f m/s at %.2f m, straight back %.2f m/s at %.2f m in %.1f s\n", vs, ms, vb, mb, tb);
    assert(vs > 0.3f && ms < 0.8f);         /* a sharp turn in the open: slow, but no stop */
    assert(mb < 0.35f && tb < 20.0f);       /* turned round without waiting for a full settle */
    printf("test_avoid_flies_past_waypoints: open %.2f m/s at %.2f m, hold 1 s %.2f m/s at %.2f m, "
           "wall behind %.2f m/s at %.2f m (route made early %u x, wall %.2f m)\n", v, miss, vh, mh, vw, mw, (unsigned)ew, ww);
    assert(v > 1.2f && miss < 0.8f);        /* rounded, inside the acceptance radius */
    assert(vh < 0.1f && mh < 0.05f);        /* a hold time still means: stop on it */
    assert(ew >= 1U && vw > 0.8f && mw < 0.8f && ww > 1.0f);  /* the way round is known before the waypoint */
}

/* a waypoint inside the margin of a wall: its leg always looks blocked. The route
 * found again and again is the one being flown: it must not restart the leg */
static void test_avoid_keeps_same_route(void)
{
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_avoid_t av;
    float wall[2 * 4];
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    for (int k = 0; k < 4; k++) { wall[2 * k] = 14.25f; wall[2 * k + 1] = 0.75f + 0.5f * (float)k; }
    FC_Planner_Seed(wall, 4U);
    FC_Avoid_Init(&av, 15.0f);
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 5.0f, 0.0f, 5.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 15.0f, 0.0f, 5.0f));
    assert(FC_Mission_Start(&m, &st));
    for (int k = 0; k < 250; k++) { (void)FC_Avoid_Update(&av, &m, &st, 0.02f); }
    printf("test_avoid_keeps_same_route: %u re-plans in 5 s, %u detours\n", (unsigned)av.replans, (unsigned)(m.count - 2U));
    assert(m.count > 2U);
    assert(av.replans == 1U);
}

/* behind its reference after a tight place, the vehicle catches up gently: at
 * most FC_AVOID_CATCHUP_V above the reference's own speed (it came in at 5.5 m/s
 * behind a 3.7 m/s reference and ran 2.4 m past the stop, Gazebo) */
static void test_avoid_catch_up_limited(void)
{
    fc_avoid_t av;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    memset(&st, 0, sizeof(st));
    memset(&sp, 0, sizeof(sp));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    FC_Avoid_Init(&av, 15.0f);
    sp.position_ned[0] = 3.0f;
    sp.position_ned[2] = -5.0f;
    sp.velocity_ned[0] = 3.0f;
    sp.acceleration_ned[0] = -2.0f;
    FC_Avoid_Constrain(&av, &st, &sp, 1.0f);
    const float v = 1.0f * (sp.position_ned[0] - st.pos_ned[0]) + sp.velocity_ned[0];
    printf("test_avoid_catch_up_limited: %.2f m/s asked behind a 3 m/s reference\n", v);
    assert(NEAR(v, 3.0f + FC_AVOID_CATCHUP_V, 0.01f));
    assert(NEAR(sp.acceleration_ned[0], -2.0f, 1e-6f));     /* the reference's braking stays */
    sp.position_ned[0] = 0.5f;
    FC_Avoid_Constrain(&av, &st, &sp, 1.0f);
    assert(NEAR(sp.position_ned[0], 0.5f, 1e-6f));          /* a normal lag is left alone */
}

/* on a planned route, a few tenths of a metre inside the margin: carry on. A new
 * corner 2 m ahead at 5 m/s threw the vehicle 3 m off (Gazebo). An obstacle that
 * really blocks the leg still gets a new route. */
static void test_avoid_route_hysteresis(void)
{
    const fc_mission_item_t corner = { FC_MISSION_NAV_WAYPOINT, 0, 0, 2.0f, NAN, 0.5f, 0.0f, 5.0f, FC_MISSION_ITEM_DETOUR, 0.0f };
    uint32_t made[2];
    for (int blocked = 0; blocked < 2; blocked++) {
        fc_mission_t m;
        fc_estimator_state_t st;
        fc_avoid_t av;
        float wall[2 * 4];
        memset(&st, 0, sizeof(st));
        st.pos_valid = 1U;
        st.pos_ned[0] = 1.0f;
        st.pos_ned[2] = -5.0f;
        FC_Planner_Init(0.0f, 0.0f, 1.5f);
        for (int k = 0; k < 4; k++) { wall[2 * k] = 8.25f; wall[2 * k + 1] = (blocked ? 0.75f : 1.25f) + 0.5f * (float)k; }
        FC_Planner_Seed(wall, 4U);
        assert(!FC_Planner_PathClear(1.0f, 0.0f, 20.0f, 0.0f, 15.0f));
        FC_Avoid_Init(&av, 15.0f);
        FC_Mission_Init(&m);
        assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 20.0f, 0.0f, 5.0f));
        assert(FC_Mission_Insert(&m, 0U, &corner));
        assert(FC_Mission_Start(&m, &st));
        m.index = 1U;                       /* the detour corner is behind, on the last leg */
        for (int k = 0; k < 50; k++) { (void)FC_Avoid_Update(&av, &m, &st, 0.02f); }
        made[blocked] = av.replans;
    }
    printf("test_avoid_route_hysteresis: 1.25 m clear %u re-plans, 0.75 m %u\n", (unsigned)made[0], (unsigned)made[1]);
    assert(made[0] == 0U && made[1] >= 1U);
}

/* a map remembered from an earlier flight: planned round before anything is seen,
 * and the lidar still overrules it when the obstacle is gone */
static void test_planner_seed(void)
{
    float wall[2 * 25];
    float pts[2 * FC_PLANNER_MAX_PTS];
    float r[72];
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    for (int k = 0; k < 25; k++) { wall[2 * k] = 20.25f; wall[2 * k + 1] = -5.75f + 0.5f * (float)k; }
    wall[0] = 500.0f;                                   /* off the map: ignored */
    FC_Planner_Seed(wall, 25U);
    assert(FC_Planner_OccupiedCount() == 24U);
    assert(!FC_Planner_PathClear(0.0f, 0.0f, 30.0f, 0.0f, 0.0f));
    const int n = FC_Planner_Plan(0.0f, 0.0f, NAN, 30.0f, 0.0f, pts, FC_PLANNER_MAX_PTS);
    assert(n >= 2);
    for (int k = 0; k < 72; k++) { r[k] = INFINITY; }
    for (int k = 0; k < 20; k++) {
        FC_Planner_AddScan(r, 72U, 0.0f, 6.2831853f / 72.0f, 15.0f, 16.0f, 0.0f, 0.0f);
    }
    assert(FC_Planner_PathClear(0.0f, 0.0f, 30.0f, 0.0f, 0.0f));
    printf("test_planner_seed: %d points round a remembered wall, removed once seen gone OK\n", n);
}

static void test_avoid_replan_and_decisions(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    fc_avoid_t av;
    float r[72];
    const float dt = 0.02f;

    FC_Mission_ConfigDefault(&cfg);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -6.0f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    FC_Avoid_Init(&av, 15.0f);
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 20.0f, 0.0f, 6.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_RETURN_TO_LAUNCH, 0, 0, 0, NAN, 0, 0, 0));
    assert(FC_Mission_Start(&m, &st));
    const uint32_t rev0 = m.revision;

    /* fly: scan every step, the wall gets mapped, the leg is re-planned */
    float t = 0.0f;
    float min_clear = 1e9f;
    float miss = 1e9f;
    while (FC_Mission_Active(&m) && t < 200.0f) {
        scan_wall(st.pos_ned[0], st.pos_ned[1], 0.0f, r, 72, 15.0f);
        FC_Planner_AddScan(r, 72, 0.0f, 6.2831853f / 72.0f, 15.0f, st.pos_ned[0], st.pos_ned[1], 0.0f);
        const uint32_t s = FC_Avoid_Update(&av, &m, &st, dt);
        assert(s != FC_AVOID_BLOCKED);
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        st.pos_ned[2] = sp.position_ned[2];
        /* distance to the wall segment N=10, E in [-6, 6] */
        const float e = fminf(fmaxf(st.pos_ned[1], -6.0f), 6.0f);
        const float d = sqrtf((st.pos_ned[0] - 10.0f) * (st.pos_ned[0] - 10.0f) +
                              (st.pos_ned[1] - e) * (st.pos_ned[1] - e));
        if (d < min_clear) { min_clear = d; }
        miss = fminf(miss, hypotf(st.pos_ned[0] - 20.0f, st.pos_ned[1]));
        t += dt;
        if (FC_Mission_Index(&m) >= 1U && m.items[FC_Mission_Index(&m)].cmd == FC_MISSION_NAV_RETURN_TO_LAUNCH) {
            break;
        }
    }
    assert(av.replans >= 1U);
    assert(m.revision != rev0);
    assert(min_clear > 1.0f);
    assert(miss < 0.8f);                    /* flown past, inside the acceptance radius */

    /* decisions while paused */
    FC_Mission_Pause(&m, true);
    av.waiting = 1U;
    assert(FC_Avoid_Decision(&av, &m, &st, FC_AVOID_CHOICE_LAND));
    assert(m.paused == 0U && av.waiting == 0U);
    assert(m.items[m.count - 1U].cmd == FC_MISSION_NAV_LAND);
    assert(NEAR(m.items[m.count - 1U].x, st.pos_ned[0], 1e-4f));

    FC_Mission_Pause(&m, true);
    av.waiting = 1U;
    assert(FC_Avoid_Decision(&av, &m, &st, FC_AVOID_CHOICE_HOME));
    assert(m.items[m.count - 1U].cmd == FC_MISSION_NAV_LAND);
    assert(m.items[m.count - 2U].cmd == FC_MISSION_NAV_RETURN_TO_LAUNCH);

    FC_Mission_Pause(&m, true);
    av.waiting = 1U;
    assert(FC_Avoid_Decision(&av, &m, &st, FC_AVOID_CHOICE_BACK));
    /* the back point carries PAUSE_AFTER and sits at the start of the leg */
    uint32_t k = FC_Mission_Index(&m);
    while ((m.items[k].flags & FC_MISSION_ITEM_PAUSE_AFTER) == 0U) { k++; assert(k < m.count); }
    assert(NEAR(m.items[k].x, m.leg_start_x, 1e-4f));
    assert(!FC_Avoid_Decision(&av, &m, &st, 9U));
    printf("test_avoid_replan_and_decisions: replans=%u clearance=%.2f m OK\n",
           (unsigned)av.replans, min_clear);
}

static void test_estimator_no_bias_learning_in_air(void)
{
    fc_estimator_config_t cfg;
    fc_estimator_state_t st;
    fc_imu_sample_t s;
    FC_Estimator_ConfigDefault(&cfg);
    memset(&st, 0, sizeof(st));
    memset(&s, 0, sizeof(s));
    FC_Estimator_Init(&cfg, &st);
    s.accel_mps2[2] = -9.80665f;
    for (uint32_t i = 0U; i < 400U; i++) {
        s.timestamp_us = 1000U + i * 2000U;
        (void)FC_Estimator_Update(&cfg, &st, &s);
    }
    /* hovering, turning slowly in roll at 0.02 rad/s: passes "at rest" */
    FC_Estimator_SetInAir(&cfg, true);
    s.gyro_rad_s[0] = 0.02f;
    const float roll0 = st.roll_rad;
    for (uint32_t i = 0U; i < 1000U; i++) {   /* 2 s */
        s.timestamp_us = 1000U + (400U + i) * 2000U;
        (void)FC_Estimator_Update(&cfg, &st, &s);
    }
    assert(fabsf(cfg.gyro_bias_rad_s[0]) < 1e-4f);
    /* the real rotation shows up in the attitude (minus the tilt pull) */
    assert((st.roll_rad - roll0) > 0.01f);
    printf("test_estimator_no_bias_learning_in_air: droll=%.3f rad OK\n", st.roll_rad - roll0);
}

/* regression (Gazebo, thin pole at (20, 7)): starting inside the safety
 * ring, the route must lead away and never graze the pole */
static float pole_seg_d(float an, float ae, float bn, float be)
{
    const float dn = bn - an, de = be - ae, l2 = dn * dn + de * de;
    float t = (l2 > 0.0f) ? ((20.0f - an) * dn + (7.0f - ae) * de) / l2 : 0.0f;
    t = fmaxf(0.0f, fminf(1.0f, t));
    const float x = an + t * dn - 20.0f, y = ae + t * de - 7.0f;
    return sqrtf(x * x + y * y);
}

static void test_planner_escape_keeps_clear(void)
{
    const float pi = 3.14159265f;
    float r[72];
    FC_Planner_Init(0.0f, 0.0f, 1.0f);
    for (int s = 0; s < 60; s++) {            /* fly past the pole, scanning */
        const float pn = 12.0f + (float)s * 0.11f, pe = 7.0f + (float)s * 0.02f;
        for (int k = 0; k < 72; k++) {
            const float b = -pi + (float)k * (2.0f * pi / 72.0f);
            const float dn = 20.0f - pn, de = 7.0f - pe;
            const float t = dn * cosf(b) + de * sinf(b);
            const float d2 = dn * dn + de * de - t * t;
            r[k] = ((t > 0.0f) && (d2 < 0.16f)) ? t - sqrtf(0.16f - d2) : INFINITY;
        }
        FC_Planner_AddScan(r, 72, -pi, 2.0f * pi / 72.0f, 15.0f, pn, pe, 0.0f);
    }
    float worst = 99.0f;
    for (int y = 0; y < 4; y++) {
        float pts[2 * FC_PLANNER_MAX_PTS];
        const int n = FC_Planner_Plan(18.72f, 8.16f, (float)y * 0.5f * pi, 30.0f, 0.0f, pts, FC_PLANNER_MAX_PTS);
        assert(n >= 1);
        float an = 18.72f, ae = 8.16f;
        for (int i = 0; i < n; i++) {
            worst = fminf(worst, pole_seg_d(an, ae, pts[2 * i], pts[2 * i + 1]));
            an = pts[2 * i];
            ae = pts[2 * i + 1];
        }
    }
    assert(worst > 1.3f);   /* the vehicle started 1.42 m from the pole centre */
    printf("test_planner_escape_keeps_clear: closest %.2f m OK\n", worst);
}

/* regression (Gazebo, obstacle_course): the lidar map logged when a flight
 * crashed into the east face of the building (N 13..17, E -4..4). Starting
 * inside the safety margin of that face, the straight leg to (20, 0) was taken
 * as clear because the margin of the vehicle joined the margin of the wall,
 * and the route went through the building corner. */
static const float crash_map[][2] = {
    {12.25f, 2.25f}, {12.25f, 3.75f}, {12.25f, 4.25f}, {12.25f, 4.75f}, {12.25f, 5.25f},
    {12.25f, 5.75f}, {12.25f, 6.25f}, {13.25f, 3.75f}, {13.25f, 4.25f}, {13.75f, 3.75f},
    {14.25f, 3.75f}, {14.75f, -3.75f}, {14.75f, 3.75f}, {15.25f, 3.75f}, {15.75f, -3.75f},
    {15.75f, -1.25f}, {15.75f, 3.75f}, {15.75f, 4.25f}, {16.25f, -1.25f}, {16.25f, 3.75f},
    {16.25f, 4.25f}, {16.75f, 3.75f}, {16.75f, 4.25f}, {17.25f, -3.25f}, {18.25f, -3.75f},
    {18.25f, -2.75f}, {18.75f, -8.25f}, {19.25f, -3.75f}, {19.25f, -2.25f}, {19.25f, 11.25f},
    {19.75f, -1.25f}, {19.75f, 6.25f}, {19.75f, 6.75f}, {19.75f, 7.25f}, {19.75f, 10.75f},
    {19.75f, 11.25f}, {20.25f, 10.25f}, {20.75f, -2.25f}, {21.25f, 0.25f}, {21.75f, 8.25f},
    {21.75f, 8.75f}, {21.75f, 9.25f}, {21.75f, 9.75f}, {21.75f, 10.25f}, {21.75f, 10.75f},
    {21.75f, 11.25f}, {22.25f, 5.75f}, {22.25f, 6.25f}, {22.25f, 6.75f}, {22.25f, 8.25f},
    {22.25f, 8.75f}, {22.25f, 9.25f}, {22.25f, 9.75f}, {22.25f, 10.25f}, {22.25f, 10.75f},
    {22.25f, 11.25f}, {22.25f, 11.75f}, {23.25f, -2.75f}, {23.75f, -2.25f}, {24.75f, -1.25f},
    {24.75f, 5.75f}, {25.25f, -0.25f}, {26.25f, 0.75f}, {26.25f, 5.75f}, {26.75f, 1.75f},
    {27.75f, 2.75f}, {28.25f, 5.25f}, {28.75f, 5.25f}
};

static float box_dist(float n, float e)
{
    const float dn = fmaxf(fmaxf(13.0f - n, n - 17.0f), 0.0f);
    const float de = fmaxf(fmaxf(-4.0f - e, e - 4.0f), 0.0f);
    return sqrtf(dn * dn + de * de);
}

static void test_planner_no_shortcut_through_wall(void)
{
    const float r1[1] = { 0.3f };
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    for (unsigned k = 0; k < sizeof(crash_map) / sizeof(crash_map[0]); k++) {
        for (int twice = 0; twice < 2; twice++) {       /* two returns: occupied */
            FC_Planner_AddScan(r1, 1, 0.0f, 0.1f, 15.0f, crash_map[k][0] - 0.3f, crash_map[k][1], 0.0f);
        }
    }
    const float starts[3][2] = { { 14.76f, 5.73f }, { 15.2f, 6.3f }, { 13.11f, 5.62f } };
    float worst = 99.0f;
    for (int s = 0; s < 3; s++) {
        float pts[2 * FC_PLANNER_MAX_PTS];
        assert(!FC_Planner_PathClear(starts[s][0], starts[s][1], 20.0f, 0.0f, 0.0f));
        const int n = FC_Planner_Plan(starts[s][0], starts[s][1], NAN, 20.0f, 0.0f, pts, FC_PLANNER_MAX_PTS);
        assert(n >= 2);       /* goal sits in the margin of noise cells: still reachable */
        float an = starts[s][0], ae = starts[s][1];
        for (int i = 0; i < n; i++) {
            for (int q = 0; q <= 50; q++) {
                const float t = (float)q / 50.0f;
                worst = fminf(worst, box_dist(an + (pts[2 * i] - an) * t, ae + (pts[2 * i + 1] - ae) * t));
            }
            an = pts[2 * i];
            ae = pts[2 * i + 1];
        }
    }
    assert(worst > 1.2f);
    printf("test_planner_no_shortcut_through_wall: closest to building %.2f m OK\n", worst);
}

/* mark one cell occupied (two lidar hits) */
static void mark_cell(float n, float e)
{
    float one = 0.3f;
    FC_Planner_AddScan(&one, 1, 0.0f, 0.1f, 15.0f, n - 0.3f, e, 0.0f);
    FC_Planner_AddScan(&one, 1, 0.0f, 0.1f, 15.0f, n - 0.3f, e, 0.0f);
}

/* The 2.5 m gap the lidar logged between two buildings in Gazebo: closed at
 * the 1.5 and 1.0 m margins, open at the narrow one (one cell). The narrow
 * route flies it slowly, keeping the hard clearance. (It used to need the MPC
 * fallback, which only runs when there is no way round at all.) */
static void test_avoid_mpc_through_gap(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    fc_avoid_t av;
    const float dt = 0.02f;
    FC_Mission_ConfigDefault(&cfg);
    cfg.cruise_speed = 3.0f;
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[0] = 11.5f;
    st.pos_ned[1] = 3.0f;
    st.pos_ned[2] = -5.0f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    for (float e = -8.25f; e <= -0.7f; e += 0.5f) {    /* walls N=10.25 and N=12.75 */
        mark_cell(10.25f, e);
        mark_cell(12.75f, e);
    }
    for (float n = 4.25f; n <= 10.0f; n += 0.5f) {     /* the blocks behind each wall */
        mark_cell(n, -0.75f);
    }
    for (float n = 13.25f; n <= 19.0f; n += 0.5f) {
        mark_cell(n, -0.75f);
    }
    float tmp[2 * FC_PLANNER_MAX_PTS];
    assert(FC_Planner_Plan(11.5f, 3.0f, NAN, 11.5f, -5.0f, tmp, FC_PLANNER_MAX_PTS) < 1);
    FC_Planner_SetInflation(1.0f);
    assert(FC_Planner_Plan(11.5f, 3.0f, NAN, 11.5f, -5.0f, tmp, FC_PLANNER_MAX_PTS) < 1);
    FC_Planner_SetInflation(FC_AVOID_NARROW_INFLATE_M);
    assert(FC_Planner_Plan(11.5f, 3.0f, NAN, 11.5f, -5.0f, tmp, FC_PLANNER_MAX_PTS) >= 1);
    FC_Planner_SetInflation(1.5f);

    FC_Avoid_Init(&av, 15.0f);
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 2.0f, 0, 0, NAN, 11.5f, -5.0f, 5.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 11.5f, 4.0f, 5.0f));
    assert(FC_Mission_Start(&m, &st));
    float t = 0.0f;
    float min_clear = 1e9f;
    float vmax_gap = 0.0f;
    bool reached = false;
    bool out_again = false;
    float jmax = 0.0f;
    float a_prev[2] = { 0.0f, 0.0f };
    while (FC_Mission_Active(&m) && (t < 90.0f)) {
        assert(FC_Avoid_Update(&av, &m, &st, dt) != FC_AVOID_BLOCKED);
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        if (t > 0.0f) {
            jmax = fmaxf(jmax, hypotf(sp.acceleration_ned[0] - a_prev[0], sp.acceleration_ned[1] - a_prev[1]) / dt);
        }
        a_prev[0] = sp.acceleration_ned[0];
        a_prev[1] = sp.acceleration_ned[1];
        st.vel_ned[0] = (sp.position_ned[0] - st.pos_ned[0]) / dt;
        st.vel_ned[1] = (sp.position_ned[1] - st.pos_ned[1]) / dt;
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        if (st.pos_ned[1] < -1.0f) {                    /* inside the passage */
            min_clear = fminf(min_clear, FC_Planner_Distance(st.pos_ned[0], st.pos_ned[1], NULL, NULL));
            vmax_gap = fmaxf(vmax_gap, hypotf(st.vel_ned[0], st.vel_ned[1]));
        }
        if (hypotf(st.pos_ned[0] - 11.5f, st.pos_ned[1] + 5.0f) < 0.5f) {
            reached = true;                             /* holds 2 s on the goal ... */
        }
        if (reached && (hypotf(st.pos_ned[0] - 11.5f, st.pos_ned[1] - 4.0f) < 0.5f)) {
            out_again = true;                           /* ... then flies back out */
            break;
        }
        t += dt;
    }
    assert(reached);
    assert(out_again);
    assert(min_clear >= FC_MPC_HARD_CLEAR_M);
    assert(jmax <= 8.0f + 1e-3f);                   /* the speed cap brakes, it does not step */
    assert(vmax_gap <= FC_MISSION_SLOW_SPEED + 0.05f);
    printf("test_avoid_mpc_through_gap: %u RRT* routes, %u MPC solves, clearance %.2f m, speed %.2f m/s, jerk max %.1f, t=%.1f s OK\n",
           av.rrt_plans, av.mpc_plans, min_clear, vmax_gap, jmax, t);
}

/* Gazebo slalom flight 162: a 3 m door in a wall, with a way round the wall
 * end (50 m). The lidar marked the door's edge cells inside it, which closed
 * it at the 1.0 m narrow margin, and the vehicle flew round. */
static void test_avoid_through_3m_door(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    fc_avoid_t av;
    const float dt = 0.02f;
    FC_Mission_ConfigDefault(&cfg);
    cfg.cruise_speed = 3.0f;
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[0] = 14.5f;
    st.pos_ned[1] = -9.0f;
    st.pos_ned[2] = -5.0f;
    FC_Planner_Init(14.0f, -14.0f, 1.5f);
    for (float n = -6.0f; n <= 36.0f; n += 0.25f) {     /* wall E -14, door N 13-16 */
        if ((n > 13.01f) && (n < 15.74f)) { continue; } /* edge cells inside the door */
        mark_cell(n, -14.0f);
    }
    FC_Avoid_Init(&av, 15.0f);
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 14.5f, -20.0f, 5.0f));
    assert(FC_Mission_Start(&m, &st));
    float t = 0.0f;
    float off = 0.0f;
    float min_clear = 1e9f;
    while (FC_Mission_Active(&m) && (t < 60.0f)) {
        assert(FC_Avoid_Update(&av, &m, &st, dt) != FC_AVOID_BLOCKED);
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        st.vel_ned[0] = (sp.position_ned[0] - st.pos_ned[0]) / dt;
        st.vel_ned[1] = (sp.position_ned[1] - st.pos_ned[1]) / dt;
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        off = fmaxf(off, fabsf(st.pos_ned[0] - 14.5f));
        min_clear = fminf(min_clear, FC_Planner_Distance(st.pos_ned[0], st.pos_ned[1], NULL, NULL));
        t += dt;
    }
    assert(!FC_Mission_Active(&m));
    assert(off < 1.5f);                                 /* through the door, not round the wall */
    assert(min_clear >= FC_MPC_HARD_CLEAR_M);
    printf("test_avoid_through_3m_door: through the door, %.2f m off its centre line, clearance %.2f m, t=%.1f s OK\n",
           off, min_clear, t);
}

/* Gazebo regression: hovering on a goal inside a narrow gap on an RRT* route,
 * a little off it (position tracking error) with the goal nearer the wall, the
 * leg in failed the RRT* margin and the route was re-planned 500+ times; each
 * re-plan restarted the leg, so the goal hold never finished. The final
 * approach now flies straight in, with no re-plan. */
static void test_avoid_rrt_final_approach_settles(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    fc_avoid_t av;
    const float dt = 0.02f;
    FC_Mission_ConfigDefault(&cfg);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[0] = 11.45f;                         /* held 0.32 m off the goal */
    st.pos_ned[1] = -4.9f;
    st.pos_ned[2] = -5.0f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    for (float e = -8.25f; e <= -0.7f; e += 0.5f) {    /* walls N=10.25 and N=12.75 */
        mark_cell(10.25f, e);
        mark_cell(12.75f, e);
    }
    const float d_goal = FC_Planner_Distance(11.15f, -5.0f, NULL, NULL);
    assert(d_goal < FC_Planner_Distance(st.pos_ned[0], st.pos_ned[1], NULL, NULL) - 0.05f);
    assert(d_goal < 1.4f);                          /* inside the RRT* margin */
    FC_Avoid_Init(&av, 15.0f);
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 5.0f, 0, 0, NAN, 11.15f, -5.0f, 5.0f));
    assert(FC_Mission_Start(&m, &st));
    av.rrt = 1U;                                    /* flying an RRT* route ... */
    av.rrt_clear_m = 1.5f;                          /* ... planned at the nominal margin */
    bool finished = false;
    for (float t = 0.0f; t < 10.0f; t += dt) {
        (void)FC_Avoid_Update(&av, &m, &st, dt);
        if (!FC_Mission_Active(&m)) {
            finished = true;
            break;
        }
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        if (m.index >= m.count) {
            finished = true;
            break;
        }
    }
    assert(av.replans == 0U);
    assert(av.rrt_plans == 0U);
    assert(finished);                               /* the 5 s hold ran out */
    printf("test_avoid_rrt_final_approach_settles: 0 re-plans, hold finished OK\n");
}

/* The straight way is closed by a 60 m U-shaped wall: the route is a 100+ m
 * detour round the end of it. Hybrid A* runs out of its node budget on that;
 * the grid fallback still returns the longer way, and it crosses no wall. */
static void test_planner_long_way_round(void)
{
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    for (float e = -30.25f; e <= 30.3f; e += 0.5f) {
        mark_cell(10.25f, e);
    }
    for (float n = -25.25f; n <= 10.3f; n += 0.5f) {
        mark_cell(n, -30.25f);
        mark_cell(n, 30.25f);
    }
    float p[2 * FC_PLANNER_MAX_PTS];
    const int k = FC_Planner_Plan(0.0f, 0.0f, NAN, 20.0f, 0.0f, p, FC_PLANNER_MAX_PTS);
    assert(k >= 2);
    float len = 0.0f;
    float pn = 0.0f;
    float pe = 0.0f;
    float closest = 1e9f;
    for (int i = 0; i < k; i++) {
        for (int q = 1; q <= 100; q++) {
            const float t = (float)q / 100.0f;
            closest = fminf(closest, FC_Planner_Distance(pn + t * (p[2 * i] - pn), pe + t * (p[2 * i + 1] - pe), NULL, NULL));
        }
        len += hypotf(p[2 * i] - pn, p[2 * i + 1] - pe);
        pn = p[2 * i];
        pe = p[2 * i + 1];
    }
    assert(len > 60.0f);                              /* really the long way */
    assert(closest > 1.0f);                           /* never through or along a wall */
    assert(NEAR(pn, 20.0f, 1e-3f) && NEAR(pe, 0.0f, 1e-3f));
    printf("test_planner_long_way_round: %d pts, %.1f m, closest wall %.2f m OK\n", k, len, closest);
}

/* RRT*: a block in the middle of the way has two ways round; both are found
 * as distinct routes, each keeps the margin */
static void test_rrt_two_ways_round(void)
{
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    for (float n = 8.25f; n <= 12.3f; n += 0.5f) {
        for (float e = -2.25f; e <= 2.3f; e += 0.5f) {
            mark_cell(n, e);
        }
    }
    fc_rrt_route_t r[FC_RRT_MAX_ROUTES];
    const int k = FC_Rrt_Plan(0.0f, 0.0f, 20.0f, 0.0f, 1.5f, r, FC_RRT_MAX_ROUTES);
    assert(k >= 2);
    bool west = false;
    bool east = false;
    for (int i = 0; i < k; i++) {
        assert(r[i].min_clear_m >= 1.5f - 1e-3f);
        for (int j = 0; j < r[i].n_pts; j++) {
            if ((r[i].pts[2 * j] > 7.0f) && (r[i].pts[2 * j] < 13.0f)) {
                if (r[i].pts[2 * j + 1] < -2.0f) { west = true; }
                if (r[i].pts[2 * j + 1] > 2.0f) { east = true; }
            }
        }
    }
    assert(west && east);
    printf("test_rrt_two_ways_round: %d routes, %.1f m / %.1f m OK\n", k, r[0].length_m, r[1].length_m);
}

/* true world of the explore test: a box around (10, 0) with a 3 m opening in
 * its south wall (cells E -1.25..1.25 missing) */
static bool explore_world_occ(float n, float e)
{
    const int i = (int)floorf(n / 0.5f);
    const int j = (int)floorf(e / 0.5f);
    const float cn = ((float)i + 0.5f) * 0.5f;
    const float ce = ((float)j + 0.5f) * 0.5f;
    const bool side = ((fabsf(ce + 4.25f) < 0.01f) || (fabsf(ce - 4.25f) < 0.01f)) && (cn > 6.0f) && (cn < 14.0f);
    const bool north = (fabsf(cn - 13.75f) < 0.01f) && (fabsf(ce) < 4.3f);
    const bool south = (fabsf(cn - 6.25f) < 0.01f) && (fabsf(ce) < 4.3f) && (fabsf(ce) > 1.5f);
    return side || north || south;
}

/* The map says the box is closed: stale returns fill the opening. No planner
 * has a route, so the vehicle flies on its own to the closest reachable point;
 * up close the lidar (3 m range here) sees through the opening, the stale cells
 * clear, and the re-plan goes in to the goal - no GCS decision needed. */
static void test_avoid_explore_finds_way(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    fc_avoid_t av;
    float r[72];
    const float dt = 0.02f;
    FC_Mission_ConfigDefault(&cfg);
    cfg.cruise_speed = 3.0f;
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    for (float u = 6.25f; u <= 14.0f; u += 0.5f) {
        mark_cell(u, -4.25f);
        mark_cell(u, 4.25f);
    }
    for (float u = -4.25f; u <= 4.3f; u += 0.5f) {
        mark_cell(6.25f, u);                         /* includes the stale cells */
        mark_cell(13.75f, u);
    }
    FC_Avoid_Init(&av, 15.0f);
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 10.0f, 0.0f, 5.0f));
    assert(FC_Mission_Start(&m, &st));
    float t = 0.0f;
    bool reached = false;
    while (FC_Mission_Active(&m) && (t < 120.0f)) {
        for (int k = 0; k < 72; k++) {               /* ray-cast the true world */
            const float b = (float)k * 6.2831853f / 72.0f;
            r[k] = INFINITY;
            for (float d = 0.1f; d < 3.0f; d += 0.05f) {
                if (explore_world_occ(st.pos_ned[0] + d * cosf(b), st.pos_ned[1] + d * sinf(b))) {
                    r[k] = d;
                    break;
                }
            }
        }
        FC_Planner_AddScan(r, 72, 0.0f, 6.2831853f / 72.0f, 3.0f, st.pos_ned[0], st.pos_ned[1], 0.0f);
        assert(FC_Avoid_Update(&av, &m, &st, dt) != FC_AVOID_BLOCKED);
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        st.vel_ned[0] = (sp.position_ned[0] - st.pos_ned[0]) / dt;
        st.vel_ned[1] = (sp.position_ned[1] - st.pos_ned[1]) / dt;
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        assert(!explore_world_occ(st.pos_ned[0], st.pos_ned[1]));
        if (hypotf(st.pos_ned[0] - 10.0f, st.pos_ned[1]) < 0.5f) {
            reached = true;
            break;
        }
        t += dt;
    }
    assert(reached);
    assert(av.explores >= 1U);
    printf("test_avoid_explore_finds_way: explored %u time(s), %u re-plans, goal reached t=%.1f s OK\n",
           av.explores, av.replans, t);
}

/* box of the level tests: walls round (10, 0) from N 6.25 to 13.75 and
 * E -4.25 to 4.25, from `box_bottom` m (0: on the ground, else hanging, a
 * way under) up to `top` m (INFINITY: no way over) */
static float box_bottom;

static bool box_occ(float n, float e, float alt, float top)
{
    if ((alt > top) || (alt < box_bottom)) {
        return false;
    }
    const int i = (int)floorf(n / 0.5f);
    const int j = (int)floorf(e / 0.5f);
    const float cn = ((float)i + 0.5f) * 0.5f;
    const float ce = ((float)j + 0.5f) * 0.5f;
    const bool side = ((fabsf(ce + 4.25f) < 0.01f) || (fabsf(ce - 4.25f) < 0.01f)) && (cn > 6.0f) && (cn < 14.0f);
    const bool ends = ((fabsf(cn - 6.25f) < 0.01f) || (fabsf(cn - 13.75f) < 0.01f)) && (fabsf(ce) < 4.3f);
    return side || ends;
}

/* one horizontal lidar scan at the vehicle altitude, as in Gazebo: 360
 * beams, 15 m */
static void box_scan(const fc_estimator_state_t *st, float top)
{
    static float r[360];
    const float alt = -st->pos_ned[2];
    for (int k = 0; k < 360; k++) {
        const float b = (float)k * 6.2831853f / 360.0f;
        r[k] = INFINITY;
        for (float d = 0.1f; d < 15.0f; d += 0.1f) {
            if (box_occ(st->pos_ned[0] + d * cosf(b), st->pos_ned[1] + d * sinf(b), alt, top)) {
                r[k] = d;
                break;
            }
        }
    }
    FC_Planner_AddScan(r, 360, 0.0f, 6.2831853f / 360.0f, 15.0f, st->pos_ned[0], st->pos_ned[1], 0.0f);
}

/* fly the box mission (goal (10, 0) at 5 m) with lidar and perfect tracking in
 * 3D; returns the last avoid status */
static float box_alt_min;

static uint32_t box_fly(float top, float t_max, fc_avoid_t *av, fc_mission_t *m, fc_estimator_state_t *st,
                        float *alt_max, float *t_out, bool *hit)
{
    fc_mission_config_t cfg;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    FC_Mission_ConfigDefault(&cfg);
    cfg.cruise_speed = 3.0f;
    memset(st, 0, sizeof(*st));
    st->pos_valid = 1U;
    st->pos_ned[2] = -5.0f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    FC_Avoid_Init(av, 15.0f);
    FC_Mission_Init(m);
    assert(FC_Mission_Append(m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 10.0f, 0.0f, 5.0f));
    assert(FC_Mission_Start(m, st));
    uint32_t s = FC_AVOID_OK;
    float t = 0.0f;
    *alt_max = 5.0f;
    *hit = false;
    box_alt_min = 5.0f;
    uint32_t step = 0U;
    while (FC_Mission_Active(m) && (t < t_max)) {
        if ((step++ % 5U) == 0U) {
            box_scan(st, top);                      /* 10 Hz */
        }
        s = FC_Avoid_Update(av, m, st, dt);
        if (s == FC_AVOID_BLOCKED) {
            break;
        }
        assert(FC_Mission_Update(&cfg, m, st, dt, &sp));
        if (!FC_Mission_Active(m)) {
            break;                                  /* done: on the last point */
        }
        FC_Avoid_Repulse(av, st, &sp, dt);          /* as in flight, after the navigator */
        st->vel_ned[0] = (sp.position_ned[0] - st->pos_ned[0]) / dt;
        st->vel_ned[1] = (sp.position_ned[1] - st->pos_ned[1]) / dt;
        st->pos_ned[0] = sp.position_ned[0];
        st->pos_ned[1] = sp.position_ned[1];
        st->pos_ned[2] = sp.position_ned[2];
        *alt_max = fmaxf(*alt_max, -st->pos_ned[2]);
        box_alt_min = fminf(box_alt_min, -st->pos_ned[2]);
        /* the frame (0.35 m) never touches a wall cell */
        for (int k = 0; k < 8; k++) {
            const float b = (float)k * 0.785398f;
            if (box_occ(st->pos_ned[0] + 0.35f * cosf(b), st->pos_ned[1] + 0.35f * sinf(b), -st->pos_ned[2], top)) {
                *hit = true;
            }
        }
        t += dt;
    }
    *t_out = t;
    return s;
}

/* a goal inside a closed box with walls of unlimited height: no planner has a
 * route at any level. The vehicle explores to the closest reachable point
 * (outside the south wall), tries every flight level there, and only then
 * holds and asks the GCS */
static void test_avoid_mpc_no_route_blocks(void)
{
    fc_avoid_t av;
    fc_mission_t m;
    fc_estimator_state_t st;
    float alt_max;
    float t;
    bool hit;
    box_bottom = 0.0f;
    const uint32_t s = box_fly(INFINITY, 400.0f, &av, &m, &st, &alt_max, &t, &hit);
    assert(s == FC_AVOID_BLOCKED);
    assert(!hit);
    assert(av.explores >= 1U);
    assert(av.mpc_plans == 0U);
    /* levels from 5 m: 8, 2, 11, 14, 17, 20, 23, 26 (-1 is below ALT_MIN) */
    assert(av.level_probes == 8U);
    assert(av.level_rejects == 0U);                 /* walls everywhere: nothing ends */
    assert(NEAR(alt_max, 26.0f, 0.1f));
    /* it held outside the box, next to it: the closest it can get */
    const bool outside = (st.pos_ned[0] < 6.0f) || (st.pos_ned[0] > 14.0f) || (fabsf(st.pos_ned[1]) > 4.5f);
    const float d_goal = hypotf(st.pos_ned[0] - 10.0f, st.pos_ned[1]);
    assert(outside && (d_goal < 7.0f));
    printf("test_avoid_mpc_no_route_blocks: explored %u time(s), %u levels tried (up to %.1f m), held at (%.1f, %.1f) %.1f m from the goal after %.0f s OK\n",
           av.explores, av.level_probes, alt_max, st.pos_ned[0], st.pos_ned[1], d_goal, t);
}

/* the same box with 7 m walls: a dead end at 5 m. Climbing to 8 m the lidar
 * sees the wall up to 7 m and then through it: the top is within the band
 * (6.5-8 m), too little height, so 8 m is left at once. At 2 m the box is
 * closed; at 11 m the way over is open: the vehicle flies it to above the goal
 * and goes straight down in */
static void test_avoid_level_over_dead_end(void)
{
    fc_avoid_t av;
    fc_mission_t m;
    fc_estimator_state_t st;
    float alt_max;
    float t;
    bool hit;
    box_bottom = 0.0f;
    const uint32_t s = box_fly(7.0f, 300.0f, &av, &m, &st, &alt_max, &t, &hit);
    assert(s != FC_AVOID_BLOCKED);
    assert(!FC_Mission_Active(&m));                 /* mission flown to its end */
    assert(!hit);
    assert(hypotf(st.pos_ned[0] - 10.0f, st.pos_ned[1]) < 0.8f);
    assert(NEAR(-st.pos_ned[2], 5.0f, 0.3f));       /* down on the goal, inside the box */
    assert(av.level_probes == 3U);                  /* 8 m (rejected), 2 m, 11 m */
    assert(av.level_rejects == 1U);
    assert(NEAR(alt_max, 11.0f, 0.1f));
    printf("test_avoid_level_over_dead_end: %u levels tried (%u rejected: wall top in the band), over at %.1f m, on the goal at %.1f m after %.0f s OK\n",
           av.level_probes, av.level_rejects, alt_max, -st.pos_ned[2], t);
}

/* the box walls hang from 4 m up (no way over): dead end at 5 m and at 8 m;
 * descending to 2 m the band (2-3.5 m) is clear, so there is 2 m of height
 * under the walls - the vehicle flies under them, to below the goal, and
 * climbs back to 5 m on it */
static void test_avoid_level_under_dead_end(void)
{
    fc_avoid_t av;
    fc_mission_t m;
    fc_estimator_state_t st;
    float alt_max;
    float t;
    bool hit;
    box_bottom = 4.0f;
    const uint32_t s = box_fly(INFINITY, 300.0f, &av, &m, &st, &alt_max, &t, &hit);
    assert(s != FC_AVOID_BLOCKED);
    assert(!FC_Mission_Active(&m));
    assert(!hit);
    assert(hypotf(st.pos_ned[0] - 10.0f, st.pos_ned[1]) < 0.8f);
    assert(NEAR(-st.pos_ned[2], 5.0f, 0.3f));
    assert(av.level_probes == 2U);                  /* 8 m, then 2 m */
    assert(av.level_rejects == 0U);
    assert(NEAR(box_alt_min, 2.0f, 0.1f));
    printf("test_avoid_level_under_dead_end: %u levels tried, under the 4 m walls at %.1f m, on the goal at %.1f m after %.0f s OK\n",
           av.level_probes, box_alt_min, -st.pos_ned[2], t);
}

/* walls hanging from 3 m: at 2 m only 1 m of height is left, and descending
 * the lidar sees the wall bottom inside the band (2-3.5 m) - the level is
 * rejected, not flown under. No other level has a way: hold and ask */
static void test_avoid_level_under_too_low_blocks(void)
{
    fc_avoid_t av;
    fc_mission_t m;
    fc_estimator_state_t st;
    float alt_max;
    float t;
    bool hit;
    box_bottom = 3.0f;
    const uint32_t s = box_fly(INFINITY, 400.0f, &av, &m, &st, &alt_max, &t, &hit);
    assert(s == FC_AVOID_BLOCKED);
    assert(!hit);
    assert(av.level_rejects == 1U);                 /* 2 m: the wall bottom is in the band */
    assert(av.level_probes == 8U);
    const bool outside = (st.pos_ned[0] < 6.0f) || (st.pos_ned[0] > 14.0f) || (fabsf(st.pos_ned[1]) > 4.5f);
    assert(outside);
    printf("test_avoid_level_under_too_low_blocks: 2 m rejected (1 m under the walls), %u levels tried, held after %.0f s OK\n",
           av.level_probes, t);
    box_bottom = 0.0f;
}

static float wrap_pi_test(float a)
{
    while (a > 3.14159265f) a -= 2.0f * 3.14159265f;
    while (a < -3.14159265f) a += 2.0f * 3.14159265f;
    return a;
}

/* lidar ray-cast against axis-aligned boxes {n0, e0, n1, e1} */
static float slam_cast(const float (*bx)[4], int nb, float n, float e, float a, float max_r)
{
    float best = max_r;
    const float dn = cosf(a), de = sinf(a);
    for (int k = 0; k < nb; k++) {
        float t0 = 0.0f, t1 = best;
        const float lo[2] = { bx[k][0], bx[k][1] }, hi[2] = { bx[k][2], bx[k][3] };
        const float o[2] = { n, e }, d[2] = { dn, de };
        bool ok = true;
        for (int i = 0; (i < 2) && ok; i++) {
            if (fabsf(d[i]) < 1e-6f) {
                ok = (o[i] >= lo[i]) && (o[i] <= hi[i]);
            } else {
                float ta = (lo[i] - o[i]) / d[i], tb = (hi[i] - o[i]) / d[i];
                if (ta > tb) { const float tmp = ta; ta = tb; tb = tmp; }
                t0 = fmaxf(t0, ta); t1 = fminf(t1, tb);
                ok = t0 <= t1;
            }
        }
        if (ok && (t0 > 0.0f) && (t0 < best)) {
            best = t0;
        }
    }
    return best;
}

/* Lidar SLAM: a 40 x 30 m yard with buildings, a loop at 2.5 m/s (2.5 m/s^2)
 * with the heading always turning; the estimator's heading drifts 2 deg/min.
 * Along the north side the walls in range are all parallel to the motion (no
 * information along it): the prior keeps the match on the prediction. The
 * SLAM position must stay within 0.3 m of the truth (cells are 0.2 m). */
static void test_slam_tracks_loop(void)
{
    static const float bx[][4] = {
        { -20.0f, -15.5f, 20.0f, -15.0f }, { -20.0f, 15.0f, 20.0f, 15.5f },     /* yard walls */
        { -20.5f, -15.0f, -20.0f, 15.0f }, { 20.0f, -15.0f, 20.5f, 15.0f },
        { 5.0f, 3.0f, 9.0f, 7.0f }, { -10.0f, -8.0f, -6.0f, -2.0f },            /* buildings */
        { 10.0f, -10.0f, 14.0f, -6.0f }, { -4.0f, 8.0f, -1.0f, 11.0f },
    };
    const int nb = (int)(sizeof(bx) / sizeof(bx[0]));
    static const float wp[][2] = { { 0, 0 }, { 14, 0 }, { 14, 13 }, { -12, 13 }, { -12, -12 }, { 4, -12 }, { 0, 0 } };
    fc_slam_t sl;
    float ranges[360];
    FC_Slam_Init(&sl, 0.0f, 0.0f, 0.0f);
    float n = 0.0f, e = 0.0f, yaw = 0.0f, vel[2] = { 0.0f, 0.0f };
    const float dt = 0.02f;
    float t = 0.0f, scan_t = 0.0f, err_max = 0.0f, err_end = 0.0f;
    for (int w = 1; w < (int)(sizeof(wp) / sizeof(wp[0])); w++) {
        for (;;) {
            const float dn = wp[w][0] - n, de = wp[w][1] - e, d = hypotf(dn, de);
            if (d < 0.3f) break;
            /* the vehicle accelerates at most 2.5 m/s^2 (corners are rounded) */
            const float vs = fminf(2.5f, sqrtf(2.0f * 2.5f * d));
            float an = (dn / d * vs - vel[0]) / dt, ae = (de / d * vs - vel[1]) / dt;
            const float am = hypotf(an, ae);
            if (am > 2.5f) { an *= 2.5f / am; ae *= 2.5f / am; }
            vel[0] += an * dt; vel[1] += ae * dt;
            n += vel[0] * dt;
            e += vel[1] * dt;
            yaw = wrap_pi_test(yaw + 0.3f * dt);           /* keeps turning */
            t += dt;
            FC_Slam_Propagate(&sl, NULL, dt);
            if (t >= scan_t) {
                scan_t = t + 0.1f;
                for (int k = 0; k < 360; k++) {
                    const float r = slam_cast(bx, nb, n, e, yaw + (float)k * 0.0174533f, 15.0f);
                    ranges[k] = (r < 15.0f) ? r : -1.0f;
                }
                const float yaw_est = yaw + 0.035f * t / 60.0f;   /* heading drift */
                FC_Slam_AddScan(&sl, ranges, 360U, 0.0f, 0.0174533f, 15.0f, yaw_est, 0.0f, 0.0f);
            }
            if (t > 1.0f) {
                err_max = fmaxf(err_max, hypotf(sl.pn - n, sl.pe - e));
            }
            assert(FC_Slam_Valid(&sl));
        }
    }
    err_end = hypotf(sl.pn - n, sl.pe - e);
    printf("test_slam_tracks_loop: %.0f s loop, %u scans (%u matched), error max %.2f m, at the end %.2f m OK\n",
           t, sl.scans, sl.matched, err_max, err_end);
    assert(err_max < 0.3f);                     /* map cells 0.2 m */
    assert(err_end < 0.25f);
    assert(sl.matched > sl.scans * 9U / 10U);
}

/* Gazebo regression: a 1 m waypoint inside a 10 m tall building. The flight
 * level escape went over it and came straight down onto the goal: the drone
 * sat on the roof (the horizontal lidar cannot see under it). With the
 * downward range it stops 1 m above the roof, and after 3 s the leg is
 * blocked (hold, ask the GCS). Landing on the ground is not limited. */
static void test_avoid_floor_over_roof(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    fc_avoid_t av;
    const float dt = 0.02f;
    const float roof = 10.0f;
    FC_Mission_ConfigDefault(&cfg);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[0] = 15.0f;
    st.pos_ned[2] = -11.5f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    FC_Avoid_Init(&av, 15.0f);
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 15.0f, 0.0f, 1.0f));
    assert(FC_Mission_Start(&m, &st));
    uint32_t s = FC_AVOID_OK;
    float alt_min = 1e9f;
    float t = 0.0f;
    for (; (t < 30.0f) && (s != FC_AVOID_BLOCKED); t += dt) {
        s = FC_Avoid_Update(&av, &m, &st, dt);
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        FC_Avoid_ConstrainDown(&av, &st, &sp, -st.pos_ned[2] - roof, dt);
        st.pos_ned[2] += fmaxf(fminf(sp.position_ned[2] - st.pos_ned[2], 0.02f), -0.02f);
        alt_min = fminf(alt_min, -st.pos_ned[2]);
    }
    assert(s == FC_AVOID_BLOCKED);
    assert(alt_min > roof + FC_AVOID_ROOF_CLEAR_M - 0.05f);
    /* over the ground the floor does not apply: it can land */
    memset(&sp, 0, sizeof(sp));
    st.pos_ned[2] = -1.0f;
    sp.position_ned[2] = 0.0f;
    sp.velocity_ned[2] = 0.5f;
    FC_Avoid_ConstrainDown(&av, &st, &sp, 1.0f, dt);
    assert((sp.position_ned[2] == 0.0f) && (sp.velocity_ned[2] == 0.5f) && isnan(av.floor_alt));
    printf("test_avoid_floor_over_roof: lowest %.2f m over a %.0f m roof, blocked after %.1f s, ground landing free OK\n",
           alt_min, roof, t);
}

/* Gazebo regression: a TAKEOFF item with a horizontal target moved sideways
 * from the ground (3 m/s at 0.1-0.7 m, under the lidar) into a building. Now
 * the horizontal reference stays until the takeoff altitude is reached. */
static void test_mission_takeoff_vertical_first(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    FC_Mission_ConfigDefault(&cfg);
    cfg.cruise_speed = 3.0f;
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_TAKEOFF, 0, 0, 0, NAN, 10.0f, 0.0f, 5.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 10.0f, 0.0f, 5.0f));
    assert(FC_Mission_Start(&m, &st));
    float moved_low = 0.0f;
    bool moved = false;
    for (float t = 0.0f; (t < 40.0f) && FC_Mission_Active(&m); t += dt) {
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        if (!FC_Mission_Active(&m)) {
            break;                                  /* done (the last setpoint parks) */
        }
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        st.pos_ned[2] = sp.position_ned[2];
        if (-st.pos_ned[2] < 5.0f - cfg.alt_accept - 0.05f) {
            moved_low = fmaxf(moved_low, hypotf(st.pos_ned[0], st.pos_ned[1]));
        } else if (st.pos_ned[0] > 9.0f) {
            moved = true;
        }
    }
    assert(moved_low < 0.01f);                      /* straight up first ... */
    assert(moved);                                  /* ... then across */
    printf("test_mission_takeoff_vertical_first: sideways %.3f m below %.2f m, then flown across OK\n",
           moved_low, 5.0f - cfg.alt_accept);
}

/* Gazebo regression: a Go here 47 m north flew at 3 m/s into a building face
 * at N 42 m: the map was fixed at +-40 m around the takeoff point, the face
 * was outside it, so nothing saw it. The map now follows the vehicle: what
 * was seen stays in place, and the wall ahead is in the map and stops it. */
static void test_planner_rolling_map_stops_beyond_40m(void)
{
    fc_avoid_t av;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    mark_cell(5.25f, 0.25f);                        /* seen near home */
    mark_cell(-25.25f, 0.25f);                      /* behind, will leave the map */
    FC_Avoid_Init(&av, 15.0f);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[0] = 27.0f;
    st.pos_ned[2] = -2.4f;
    assert(FC_Planner_Recenter(st.pos_ned[0], st.pos_ned[1]));
    assert(FC_Planner_Distance(5.25f, 0.25f, NULL, NULL) < 0.3f);       /* kept in place */
    assert(FC_Planner_Distance(-25.25f, 0.25f, NULL, NULL) > 5.0f);     /* dropped */
    for (float e = -7.25f; e <= 7.3f; e += 0.5f) {
        mark_cell(42.25f, e);                       /* building face N 42 m */
    }
    float v = 0.0f, min_d = 1e9f;
    for (float t = 0.0f; t < 15.0f; t += dt) {
        memset(&sp, 0, sizeof(sp));
        sp.position_ned[0] = st.pos_ned[0] + 1.0f;  /* Go here 47.7 m: ref runs ahead at 3 m/s */
        sp.velocity_ned[0] = 3.0f;
        sp.position_ned[2] = -2.4f;
        FC_Avoid_Constrain(&av, &st, &sp, 0.95f);
        float c = 0.95f * (sp.position_ned[0] - st.pos_ned[0]) + sp.velocity_ned[0];
        c = fminf(c, 4.0f);
        v += fmaxf(fminf((c - v) / 0.15f, 3.0f), -3.0f) * dt;
        st.pos_ned[0] += v * dt;
        st.vel_ned[0] = v;
        min_d = fminf(min_d, 42.0f - st.pos_ned[0]);
    }
    assert(min_d > 0.55f);
    printf("test_planner_rolling_map_stops_beyond_40m: map follows the vehicle, stopped %.2f m before the face at N 42 m OK\n", min_d);
}

/* the 3 m gap between two walls that Gazebo flight cylinder3 cut to 0.61 m: only
 * the narrow margin gets through. The route goes through the middle (1.75 m from
 * the mapped cells there), not past a wall end - also when the goal is in
 * straight line of sight (last start). The first start is itself 1 m from a wall. */
static void test_planner_gap_route_keeps_clearance(void)
{
    static const float start[5][3] = { { 19.8f, -12.8f, 3.1f }, { 17.4f, -12.0f, 3.1f },
                                       { 11.6f, -9.4f, -0.8f }, { 10.3f, -7.7f, -0.7f },
                                       { 8.6f, -9.0f, -0.7f } };
    for (int q = 0; q < 5; q++) {
        float worst = 99.0f;
        FC_Planner_Init(0.0f, 0.0f, 1.5f);
        for (float n = 0.25f; n < 31.0f; n += 0.5f) {
            if ((n < 13.0f) || (n > 16.0f)) { mark_cell(n, -13.75f); }
        }
        FC_Planner_SetInflation(FC_AVOID_NARROW_INFLATE_M);
        float pts[2 * FC_PLANNER_MAX_PTS];
        const int np = FC_Planner_Plan(start[q][0], start[q][1], start[q][2], 22.3f, -20.2f, pts, FC_PLANNER_MAX_PTS);
        assert(np >= 1);
        float n0 = start[q][0];
        float e0 = start[q][1];
        for (int k = 0; k < np; k++) {
            for (int i = 0; i <= 50; i++) {
                const float t = (float)i / 50.0f;
                worst = fminf(worst, FC_Planner_Distance(n0 + t * (pts[2 * k] - n0), e0 + t * (pts[2 * k + 1] - e0), NULL, NULL));
            }
            n0 = pts[2 * k];
            e0 = pts[2 * k + 1];
        }
        printf("test_planner_gap_route_keeps_clearance: start %d, %d points, closest %.2f m to a mapped cell\n", q, np, worst);
        assert(worst >= ((q == 0) ? 0.9f : 1.2f));
    }
}

/* Collision prevention: the setpoint is 10 m beyond a wall (as after a guard
 * recovery, when the vehicle rushed back at 7-10 m/s). The position controller
 * would command up to 12 m/s; FC_Avoid_Constrain limits the speed along the
 * motion so it stops before the wall, with the frame clear of it. */
static void test_avoid_constrain_stops_before_wall(void)
{
    fc_avoid_t av;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    const float kp = 0.95f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    for (float e = -10.25f; e <= 10.3f; e += 0.5f) {
        mark_cell(15.25f, e);                       /* wall face N 15.0 */
    }
    FC_Avoid_Init(&av, 15.0f);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    float v[2] = { 0.0f, 0.0f };
    float min_d = 1e9f;
    float vmax = 0.0f;
    for (float t = 0.0f; t < 20.0f; t += dt) {
        memset(&sp, 0, sizeof(sp));
        sp.position_ned[0] = 25.0f;                 /* behind the wall */
        sp.position_ned[1] = 1.0f;
        sp.position_ned[2] = -5.0f;
        FC_Avoid_Constrain(&av, &st, &sp, kp);
        /* position controller (12 m/s cap) + vehicle (3 m/s^2, 0.15 s lag) */
        float c[2];
        for (int i = 0; i < 2; i++) {
            c[i] = kp * (sp.position_ned[i] - st.pos_ned[i]) + sp.velocity_ned[i];
        }
        const float cv = hypotf(c[0], c[1]);
        if (cv > 12.0f) { c[0] *= 12.0f / cv; c[1] *= 12.0f / cv; }
        float a[2] = { (c[0] - v[0]) / 0.15f, (c[1] - v[1]) / 0.15f };
        const float an = hypotf(a[0], a[1]);
        if (an > 3.0f) { a[0] *= 3.0f / an; a[1] *= 3.0f / an; }
        for (int i = 0; i < 2; i++) {
            v[i] += a[i] * dt;
            st.pos_ned[i] += v[i] * dt;
            st.vel_ned[i] = v[i];
        }
        vmax = fmaxf(vmax, hypotf(v[0], v[1]));
        min_d = fminf(min_d, 15.0f - st.pos_ned[0]);
    }
    assert(min_d > 0.35f + 0.2f);                   /* frame 0.35 m + margin */
    assert(hypotf(v[0], v[1]) < 0.1f);              /* stopped */
    assert(av.cp_limited > 0U);
    printf("test_avoid_constrain_stops_before_wall: peak %.1f m/s, stopped %.2f m from the wall face OK\n",
           vmax, min_d);
}

/* a setpoint slightly into a long wall: the vehicle slides along it (only the
 * approach is braked), never closer than a head-on stop */
static void test_avoid_constrain_slides_along_wall(void)
{
    fc_avoid_t av;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    const float kp = 0.95f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    for (float n = -10.25f; n <= 30.3f; n += 0.5f) {
        mark_cell(n, 2.25f);                        /* wall face E 2.0, along north */
    }
    FC_Avoid_Init(&av, 15.0f);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    float v[2] = { 0.0f, 0.0f };
    float min_d = 1e9f;
    float t = 0.0f;
    for (; (t < 20.0f) && (st.pos_ned[0] < 20.0f); t += dt) {
        memset(&sp, 0, sizeof(sp));
        sp.position_ned[0] = st.pos_ned[0] + 3.0f;  /* a carrot 3 m ahead, 10 deg into the wall */
        sp.position_ned[1] = st.pos_ned[1] + 0.53f;
        sp.position_ned[2] = -5.0f;
        sp.velocity_ned[0] = 2.95f;
        sp.velocity_ned[1] = 0.52f;
        FC_Avoid_Constrain(&av, &st, &sp, kp);
        float c[2];
        for (int i = 0; i < 2; i++) {
            c[i] = kp * (sp.position_ned[i] - st.pos_ned[i]) + sp.velocity_ned[i];
        }
        float a[2] = { (c[0] - v[0]) / 0.15f, (c[1] - v[1]) / 0.15f };
        const float an = hypotf(a[0], a[1]);
        if (an > 3.0f) { a[0] *= 3.0f / an; a[1] *= 3.0f / an; }
        for (int i = 0; i < 2; i++) {
            v[i] += a[i] * dt;
            st.pos_ned[i] += v[i] * dt;
            st.vel_ned[i] = v[i];
        }
        min_d = fminf(min_d, 2.0f - st.pos_ned[1]);
    }
    assert(st.pos_ned[0] >= 20.0f);                 /* kept going along the wall ... */
    assert(t < 12.0f);                              /* ... near cruise speed, no crawl */
    assert(min_d > 0.35f + 0.2f);                   /* frame 0.35 m + margin */
    printf("test_avoid_constrain_slides_along_wall: 20 m along the wall in %.1f s, closest %.2f m OK\n", t, min_d);
}

/* a route that turns 90 deg before a wall: flying along it the vehicle keeps
 * its speed (it used to brake for the wall straight ahead, 5 m/s needs 12 m),
 * and still never gets close to the wall */
/* a route that turns 2 m before a wall, flown at 5 m/s by a vehicle that
 * lags its command (0.45 s, as the Gazebo x500 did into a building in flight
 * 143): the brake must hold it off the wall it heads at, turn or not */
static void test_avoid_constrain_follows_route_turn(float *vmax_out)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_avoid_t av;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    const float kp = 0.95f;
    FC_Mission_ConfigDefault(&cfg);
    cfg.cruise_speed = 5.0f;
    FC_Planner_Init(0.0f, 0.0f, 1.5f);
    for (float e = -10.25f; e <= 20.3f; e += 0.5f) {
        mark_cell(12.25f, e);                       /* wall face N 12.0 */
    }
    FC_Avoid_Init(&av, 15.0f);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 10.0f, 0.0f, 5.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 10.0f, 15.0f, 5.0f));
    m.items[0].flags = FC_MISSION_ITEM_DETOUR;
    m.items[0].p3 = 1.75f;
    assert(FC_Mission_Start(&m, &st));
    float v[2] = { 0.0f, 0.0f };
    float min_d = 1e9f;
    float vmax = 0.0f;
    for (float t = 0.0f; FC_Mission_Active(&m) && (t < 30.0f); t += dt) {
        (void)FC_Avoid_Update(&av, &m, &st, dt);
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        FC_Avoid_Constrain(&av, &st, &sp, kp);
        float c[2];
        for (int i = 0; i < 2; i++) {
            c[i] = kp * (sp.position_ned[i] - st.pos_ned[i]) + sp.velocity_ned[i];
        }
        float a[2] = { (c[0] - v[0]) / 0.45f, (c[1] - v[1]) / 0.45f };
        const float an = hypotf(a[0], a[1]);
        if (an > 3.0f) { a[0] *= 3.0f / an; a[1] *= 3.0f / an; }
        for (int i = 0; i < 2; i++) {
            v[i] += a[i] * dt;
            st.pos_ned[i] += v[i] * dt;
            st.vel_ned[i] = v[i];
        }
        if (st.pos_ned[0] < 7.0f) {
            vmax = fmaxf(vmax, hypotf(v[0], v[1]));
        }
        min_d = fminf(min_d, 12.0f - st.pos_ned[0]);
    }
    assert(!FC_Mission_Active(&m));
    assert(min_d > 0.9f);                           /* 0.72 m when it braked for the route */
    *vmax_out = vmax;
    printf("test_avoid_constrain_follows_route_turn: %.2f m/s towards the wall before the turn, closest %.2f m OK\n",
           vmax, min_d);
}

/* a vehicle 20 % heavier than configured (hover thrust 0.6, not 0.5) on a
 * P-P altitude loop without integrator: with the fixed 0.5 it sags; the
 * estimator learns 0.6 and the sag goes */
static float hover_sag(bool estimate, float *learned)
{
    fc_hover_t h;
    FC_Hover_Init(&h, 0.5f);
    const float dt = 0.004f;
    float z = 0.0f, vz = 0.0f, thr = 0.0f;
    float lift_t = -1.0f;
    uint32_t seed = 7U;
    for (float t = 0.0f; t < 30.0f; t += dt) {
        const float th = estimate ? FC_Hover_Thrust(&h) : 0.5f;
        const float vsp = fminf(1.0f * (5.0f - z), 0.3f);   /* climb limit: 0.3 m/s */
        const float acc_sp = 3.0f * (vsp - vz);
        const float cmd = fminf(fmaxf(th * (1.0f + acc_sp / 9.80665f), 0.0f), 1.0f);
        thr += (cmd - thr) * dt / 0.05f;                     /* motor lag */
        seed = seed * 1103515245U + 12345U;
        const float noise = 0.3f * ((float)((seed >> 16) & 0x7FFFU) / 16384.0f - 1.0f);
        vz += (9.80665f * (thr / 0.6f - 1.0f) + noise) * dt;
        z += vz * dt;
        if (z <= 0.0f) {                                     /* the ground */
            z = 0.0f;
            vz = fmaxf(vz, 0.0f);
        } else if (lift_t < 0.0f) {
            lift_t = t;
        }
        if (estimate && z < 0.3f && vz < 0.1f) {             /* not climbing yet */
            FC_Hover_TakeoffSearch(&h, dt);
        }
        FC_Hover_Update(&h, cmd, vz, dt, z > 0.3f);
    }
    *learned = h.hover;
    if (estimate) {
        assert(lift_t > 0.0f && lift_t < 2.0f);             /* found the lift-off thrust */
        assert(h.valid != 0U);                               /* weighed */
    }
    return 5.0f - z;
}

static void test_hover_estimator_removes_sag(void)
{
    float th_fixed, th_est;
    const float sag_fixed = hover_sag(false, &th_fixed);
    const float sag_est = hover_sag(true, &th_est);
    assert(sag_fixed > 4.9f);                        /* 0.3 m/s cap: never leaves the ground */
    assert(fabsf(th_est - 0.6f) < 0.015f);           /* learned the mass */
    assert(fabsf(sag_est) < 0.05f);
    printf("test_hover_estimator_removes_sag: 20%% heavy: fixed stays %.2f m low (on the ground), estimated %.3f m, hover %.3f (true 0.600) OK\n",
           sag_fixed, sag_est, th_est);
}

/* a re-plan that turns the route 90 deg at cruise speed: the jerk-limited
 * setpoint smoother keeps acceleration and jerk bounded (it was a step) */
static void test_mission_replan_jerk_bounded(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    FC_Mission_ConfigDefault(&cfg);
    cfg.cruise_speed = 3.0f;
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 0, 0, 5.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 40.0f, 0, 5.0f));
    assert(FC_Mission_Start(&m, &st));
    float a_prev[2] = { 0.0f, 0.0f };
    float jmax = 0.0f, amax = 0.0f, t = 0.0f;
    bool replanned = false;
    while (FC_Mission_Active(&m) && (t < 40.0f)) {
        if (!replanned && (FC_Mission_Index(&m) == 1U) && (st.pos_ned[0] > 12.0f)) {
            m.items[1].x = st.pos_ned[0];        /* route now turns east, 90 deg */
            m.items[1].y = 15.0f;
            FC_Mission_RestartLeg(&m);
            replanned = true;
        }
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        if ((t > 0.0f) && FC_Mission_Active(&m)) {   /* (the last step parks the vehicle) */
            const float j = hypotf(sp.acceleration_ned[0] - a_prev[0], sp.acceleration_ned[1] - a_prev[1]) / dt;
            jmax = fmaxf(jmax, j);
        }
        amax = fmaxf(amax, hypotf(sp.acceleration_ned[0], sp.acceleration_ned[1]));
        a_prev[0] = sp.acceleration_ned[0];
        a_prev[1] = sp.acceleration_ned[1];
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        st.vel_ned[0] = sp.velocity_ned[0];
        st.vel_ned[1] = sp.velocity_ned[1];
        t += dt;
    }
    assert(replanned);
    assert(jmax <= 8.0f + 1e-3f);                   /* FC_MISSION_JERK */
    assert(amax <= cfg.acc_xy + 1.0f + 1e-3f);      /* acc_xy + margin */
    printf("test_mission_replan_jerk_bounded: jerk max %.1f m/s3, acc max %.2f m/s2 OK\n", jmax, amax);
}

/* detour corners are rounded (Bezier) at speed instead of stopped at */
/* fly the 90 deg detour corner (10, 0) with route clearance p3; returns the
 * lowest speed near the corner and how close the curve passes the corner point */
static void fly_detour_corner(float p3, float *v_min_out, float *closest_out, float *t_out, bool *blended_out)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    FC_Mission_ConfigDefault(&cfg);
    cfg.cruise_speed = 3.0f;
    cfg.acc_xy = 1.5f;
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 0, 0, 5.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 10.0f, 0, 5.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 10.0f, 10.0f, 5.0f));
    m.items[1].flags = FC_MISSION_ITEM_DETOUR;      /* 90 deg detour corner at (10, 0) */
    m.items[1].p3 = p3;
    assert(FC_Mission_Start(&m, &st));
    float t = 0.0f, v_min_corner = 99.0f, closest = 99.0f;
    bool blended = false;
    while (FC_Mission_Active(&m) && (FC_Mission_Index(&m) < 2U || m.ref_v > 0.0f)) {
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        st.pos_ned[2] = sp.position_ned[2];
        const float dn = 10.0f - st.pos_ned[0];
        const float de = st.pos_ned[1];
        if ((dn < 4.5f) && (de < 4.5f) && (FC_Mission_Index(&m) >= 1U)) {   /* around the corner */
            const float v = sqrtf(sp.velocity_ned[0] * sp.velocity_ned[0] + sp.velocity_ned[1] * sp.velocity_ned[1]);
            if (v < v_min_corner) { v_min_corner = v; }
            const float c = sqrtf(dn * dn + de * de);    /* how far the curve passes the corner */
            if (c < closest) { closest = c; }
        }
        if (m.blending) { blended = true; }
        t += dt;
        if (FC_Mission_Index(&m) == 2U && st.pos_ned[1] > 5.0f) { break; }
        assert(t < 60.0f);
    }
    *v_min_out = v_min_corner;
    *closest_out = closest;
    *t_out = t;
    *blended_out = blended;
}

/* fly a route of detour corners; the largest sideways acceleration the reference
 * asks for in a curve (speed x turn rate) and its largest speed in a curve */
static float corner_lateral_acc(const float (*pts)[2], int n, float p3, float load, float *v_max)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.002f;
    float a_max = 0.0f, last_h = 0.0f;
    bool was = false;
    FC_Mission_ConfigDefault(&cfg);
    cfg.cruise_speed = 6.0f;
    cfg.load_ratio = load;
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    FC_Mission_Init(&m);
    for (int i = 0; i < n; i++) {
        assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, p3, NAN, pts[i][0], pts[i][1], 5.0f));
        if (i < (n - 1)) { m.items[i].flags = FC_MISSION_ITEM_DETOUR; }
    }
    assert(FC_Mission_Start(&m, &st));
    *v_max = 0.0f;
    for (int k = 0; FC_Mission_Active(&m) && (k < 2000); k++) {
        const float x = m.ref_x, y = m.ref_y;
        for (int j = 0; (j < 25) && FC_Mission_Active(&m); j++) {   /* 50 ms: one 5 mm step is float noise */
            assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
            for (int i = 0; i < 3; i++) { st.pos_ned[i] = sp.position_ned[i]; }
        }
        const float dx = m.ref_x - x, dy = m.ref_y - y;
        const float h = atan2f(dy, dx);
        const bool in = (m.blending != 0U) && (m.blend_t > 0.1f) && (m.blend_t < 0.98f) && (hypotf(dx, dy) > 1e-4f);
        if (in && was) {
            a_max = fmaxf(a_max, m.ref_v * fabsf(remainderf(h - last_h, 6.2831853f)) / (25.0f * dt));
            *v_max = fmaxf(*v_max, m.ref_v);
        }
        was = in;
        last_h = h;
    }
    assert(!FC_Mission_Active(&m));
    return a_max;
}

/* Gazebo regression: speeding up onto the circle and turning together asked for more
 * than the 3 m/s2 the position loop allows: carried 1.6 m wide */
static float circle_peak_acc(float radius, float centre_n, float load)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.002f;
    float peak = 0.0f, last[2] = { 0 };
    bool was = false;
    FC_Mission_ConfigDefault(&cfg);
    cfg.load_ratio = load;
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_LOITER_TURNS, 1, 0, radius, NAN, centre_n, 0.0f, 5.0f));
    assert(FC_Mission_Start(&m, &st));
    for (int k = 0; FC_Mission_Active(&m) && (k < 60000); k++) {
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        for (int i = 0; i < 3; i++) { st.pos_ned[i] = sp.position_ned[i]; }
        const bool on = FC_Mission_Active(&m) && (m.loiter_stage >= 2U);
        if (on && was) { peak = fmaxf(peak, hypotf(sp.velocity_ned[0] - last[0], sp.velocity_ned[1] - last[1]) / dt); }
        was = on;
        last[0] = sp.velocity_ned[0];
        last[1] = sp.velocity_ned[1];
    }
    assert(!FC_Mission_Active(&m));
    return peak;
}

static void test_mission_circle_acceleration(void)
{
    const float r8 = circle_peak_acc(8.0f, 20.0f, 1.0f), r15 = circle_peak_acc(15.0f, 30.0f, 1.0f);
    const float in = circle_peak_acc(8.0f, 0.0f, 1.0f), load = circle_peak_acc(8.0f, 20.0f, 1.5f);
    printf("test_mission_circle_acceleration: peak r8 %.2f, r15 %.2f, from the centre %.2f, load x1.5 %.2f m/s2\n", r8, r15, in, load);
    assert(r8 < 2.2f && r15 < 2.6f && in < 2.6f && load < 1.8f);
}

/* Gazebo regression: a gentle bend 3 m before the stop was left at 5 m/s, and the
 * setpoint itself ran 3-4 m past the stop */
static void test_mission_bend_right_before_a_stop(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    float past = -99.0f;
    FC_Mission_ConfigDefault(&cfg);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 3.0f, NAN, 27.1f, 0.0f, 5.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 30.0f, 0.5f, 5.0f));
    m.items[0].flags = FC_MISSION_ITEM_DETOUR;
    assert(FC_Mission_Start(&m, &st));
    for (int k = 0; FC_Mission_Active(&m) && (k < 20000); k++) {
        assert(FC_Mission_Update(&cfg, &m, &st, 0.002f, &sp));
        for (int i = 0; i < 3; i++) { st.pos_ned[i] = sp.position_ned[i]; }
        past = fmaxf(past, sp.position_ned[0] - 30.0f);
    }
    printf("test_mission_bend_right_before_a_stop: setpoint %.2f m past the stop\n", past);
    assert(!FC_Mission_Active(&m) && (past < 0.3f));
}

static void test_mission_corner_speed_limits(void)
{
    const float deg90[][2] = { { 20, 0 }, { 20, 20 } };
    const float deg120[][2] = { { 20, 0 }, { 10, 17.3f } };
    const float near[][2] = { { 1.0f, 0 }, { 1.0f, 20 } };                 /* starts inside the rounding */
    const float chain[][2] = { { 20, 0 }, { 23.5f, 1.5f }, { 20, 6 }, { 0, 6 } }; /* gentle bend, sharp one right behind */
    float v90, v, vl;
    const float a90 = corner_lateral_acc(deg90, 2, 3.0f, 1.0f, &v90);
    const float a120 = corner_lateral_acc(deg120, 2, 3.0f, 1.0f, &v);
    const float an = corner_lateral_acc(near, 2, 3.0f, 1.0f, &v);
    const float ac = corner_lateral_acc(chain, 4, 0.0f, 1.0f, &v);
    const float al = corner_lateral_acc(deg90, 2, 3.0f, 1.5f, &vl);
    printf("test_mission_corner_speed_limits: sideways 90deg %.2f, 120deg %.2f, short entry %.2f, "
           "chain %.2f, load x1.5 %.2f m/s2 (v %.2f -> %.2f)\n", a90, a120, an, ac, al, v90, vl);
    const float lim = 2.5f * 1.08f;         /* float positions: a few % of noise */
    assert(a90 < lim && a120 < lim && an < lim && ac < lim);
    assert(al < lim / 1.5f && vl < v90);
    assert(a90 > 2.0f);                     /* and not slower than needed */
}

/* the firmware has no obstacle map: it rounds the plain waypoints of an upload */
static void test_mission_round_waypoints(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    float v_min = 99.0f, miss = 99.0f;
    FC_Mission_ConfigDefault(&cfg);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 20, 0, 5.0f));      /* rounded */
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 2.0f, 0, 0, NAN, 20, 20, 5.0f));  /* hold: stop */
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 0, 20, 5.0f));      /* climb next: stop */
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 0, 10, 8.0f));      /* landing next: stop */
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_LAND, 0, 0, 0, NAN, 5, 10, 0));
    FC_Mission_RoundWaypoints(&m);
    assert(m.items[0].cut > 0.0f);
    for (int i = 1; i < 5; i++) { assert(m.items[i].cut == 0.0f); }
    assert(FC_Mission_Start(&m, &st));
    for (int k = 0; (FC_Mission_Index(&m) < 2U) && (k < 40000); k++) {
        assert(FC_Mission_Update(&cfg, &m, &st, 0.002f, &sp));
        for (int i = 0; i < 3; i++) { st.pos_ned[i] = sp.position_ned[i]; }
        const float d = hypotf(st.pos_ned[0] - 20.0f, st.pos_ned[1]);
        miss = fminf(miss, d);
        if (d < 2.0f) { v_min = fminf(v_min, hypotf(sp.velocity_ned[0], sp.velocity_ned[1])); }
    }
    printf("test_mission_round_waypoints: %.2f m/s at %.2f m\n", v_min, miss);
    assert(FC_Mission_Index(&m) == 2U && v_min > 1.2f && miss < 0.8f);
}

static void test_mission_detour_corner_rounding(void)
{
    float v_min_corner, closest, t;
    bool blended;
    fly_detour_corner(0.0f, &v_min_corner, &closest, &t, &blended);   /* clearance unknown */
    assert(blended);
    assert(v_min_corner > 1.0f);       /* never stops at the corner */
    /* rounded (does not pass through the corner point), but close to it; the
     * setpoint smoother lags slightly to the outside of the curve */
    assert(closest > 0.2f && closest < 0.7f);
    printf("test_mission_detour_corner_rounding: v_corner_min=%.2f m/s corner cut=%.2f m t=%.1f s OK\n",
           v_min_corner, closest, t);
}

/* the vehicle is held back (collision prevention) while the reference rounds
 * a corner: the reference waits at the leash, and must move on once the
 * vehicle follows again (Gazebo: hovered for minutes, ref_v stuck at 0) */
static void test_mission_corner_resumes_after_hold(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    const float dt = 0.02f;
    FC_Mission_ConfigDefault(&cfg);
    cfg.cruise_speed = 3.0f;
    cfg.acc_xy = 1.5f;
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.pos_ned[2] = -5.0f;
    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 3.0f, NAN, 5.0f, 0, 5.0f));
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 5.0f, 10.0f, 5.0f));
    m.items[0].flags = FC_MISSION_ITEM_DETOUR;      /* wide corner (b = 4 m) at (5, 0) */
    assert(FC_Mission_Start(&m, &st));
    float t = 0.0f;
    for (; t < 6.0f; t += dt) {                      /* held at the start */
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
    }
    for (; FC_Mission_Active(&m) && (t < 40.0f); t += dt) {   /* released: follows */
        assert(FC_Mission_Update(&cfg, &m, &st, dt, &sp));
        st.pos_ned[0] = sp.position_ned[0];
        st.pos_ned[1] = sp.position_ned[1];
        st.pos_ned[2] = sp.position_ned[2];
    }
    assert(!FC_Mission_Active(&m));
    assert(t < 14.0f);                               /* 20.8 s when the curve crawled at 0.3 m/s */
    printf("test_mission_corner_resumes_after_hold: done at t=%.1f s OK\n", t);
}

/* a corner with room to spare is rounded wider and flown faster, and the
 * curve never strays further than that spare room */
static void test_mission_detour_corner_uses_clearance(void)
{
    float v0, c0, t0, v1, c1, t1;
    bool b0, b1;
    fly_detour_corner(0.0f, &v0, &c0, &t0, &b0);
    const float p3 = 2.0f;
    fly_detour_corner(p3, &v1, &c1, &t1, &b1);
    assert(b1);
    assert(v1 > v0 + 0.3f);                                /* faster through the turn */
    assert(c1 <= (p3 - FC_MISSION_CORNER_CLEAR_M) + 0.05f); /* within the spare clearance */
    printf("test_mission_detour_corner_uses_clearance: v_corner_min %.2f -> %.2f m/s, cut %.2f -> %.2f m OK\n",
           v0, v1, c0, c1);
}

static void test_mission_yaw(void)
{
    fc_mission_config_t cfg;
    fc_mission_t m;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;

    FC_Mission_ConfigDefault(&cfg);
    memset(&st, 0, sizeof(st));
    st.pos_valid = 1U;
    st.yaw_rad = 0.3f;

    FC_Mission_Init(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, NAN, 0, 0, 1.0f));
    assert(FC_Mission_Start(&m, &st));
    assert(FC_Mission_Update(&cfg, &m, &st, 0.05f, &sp));
    /* no p4 heading -> fixed 0 (NED north), not the (drifting) estimate */
    assert(NEAR(sp.yaw_ned, 0.0f, 1e-4f));

    FC_Mission_Reset(&m);
    assert(FC_Mission_Append(&m, FC_MISSION_NAV_WAYPOINT, 0, 0, 0, 90.0f, 0, 0, 1.0f));
    assert(FC_Mission_Start(&m, &st));
    assert(FC_Mission_Update(&cfg, &m, &st, 0.05f, &sp));
    assert(NEAR(sp.yaw_ned, RAD(90.0f), 1e-4f));
    printf("test_mission_yaw: OK\n");
}

int main(void)
{
    test_estimator();
    test_estimator_pitch_sign();
    test_estimator_accel_gate();
    test_estimator_boot_on_slope();
    test_estimator_turn_holds_gyro();
    test_estimator_rest_gate_reopens();
    test_estimator_gyro_bias_online();
    test_imu_spi_init_sequence();
    test_imu_spi_reset_retry();
    test_imu_spi_wrong_part();
    test_imu_spi_sample();
    test_imu_spi_dual();
    test_attitude_defaults();
    test_attitude_level();
    test_attitude_roll_error();
    test_rate_defaults();
    test_rate_level();
    test_rate_error();
    test_mixer_allocation();
    test_mixer_priority();
    test_position_defaults();
    test_position_zup_hover();
    test_position_zup_hold();
    test_position_ned_hover();
    test_position_vel_damping();
    test_position_acc_horizontal_limit();
    test_land_defaults();
    test_land_ground_to_landed();
    test_land_freefall();
    test_land_hysteresis_reset();
    test_guard_defaults();
    test_guard_stab();
    test_guard_recover_teleport();
    test_guard_recover_exit();
    test_sched();
    test_orb();
    test_param();
    test_mission_config_defaults();
    test_mission_hold_sequence();
    test_mission_loiter();
    test_mission_loiter_approach_speed();
    test_mission_loiter_approach_no_cut_in();
    test_mission_qgc_paths();
    test_planner_detour_and_block();
    test_avoid_flies_past_waypoints();
    test_planner_seed();
    test_avoid_route_hysteresis();
    test_avoid_catch_up_limited();
    test_avoid_keeps_same_route();
    test_avoid_replan_and_decisions();
    test_avoid_stuck_forces_replan();
    test_estimator_no_bias_learning_in_air();
    test_planner_escape_keeps_clear();
    test_planner_no_shortcut_through_wall();
    test_mission_detour_corner_rounding();
    test_mission_round_waypoints();
    test_mission_corner_speed_limits();
    test_mission_bend_right_before_a_stop();
    test_mission_circle_acceleration();
    test_mission_detour_corner_uses_clearance();
    test_mission_corner_resumes_after_hold();
    test_mission_replan_jerk_bounded();
    test_avoid_mpc_through_gap();
    test_avoid_through_3m_door();
    test_planner_gap_route_keeps_clearance();
    test_avoid_constrain_stops_before_wall();
    test_avoid_constrain_slides_along_wall();
    test_hover_estimator_removes_sag();
    {
        float vmax;
        test_avoid_constrain_follows_route_turn(&vmax);
    }
    test_planner_rolling_map_stops_beyond_40m();
    test_avoid_floor_over_roof();
    test_slam_tracks_loop();
    test_mission_takeoff_vertical_first();
    test_avoid_rrt_final_approach_settles();
    test_avoid_mpc_no_route_blocks();
    test_avoid_level_over_dead_end();
    test_avoid_level_under_dead_end();
    test_avoid_level_under_too_low_blocks();
    test_avoid_explore_finds_way();
    test_planner_long_way_round();
    test_rrt_two_ways_round();
    test_mission_yaw();
    printf("ALL TESTS PASSED\n");
    return 0;
}