/* Host test for the RF telemetry protocol:
 *   gcc -std=c11 -Wall -Wextra -ICore/Inc tests/test_fc_rftlm.c Core/Src/fc_rftlm.c -lm -o /tmp/test_fc_rftlm && /tmp/test_fc_rftlm
 */
#include "fc_rftlm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static bool feed(rftlm_decoder_t *d, const uint8_t *buf, size_t n, int *frames)
{
    bool last = false;
    for (size_t i = 0; i < n; i++) {
        if (RFTLM_DecoderPush(d, buf[i])) { (*frames)++; last = true; } else { last = false; }
    }
    return last;
}

int main(void)
{
    uint8_t buf[RFTLM_MAX_FRAME];
    rftlm_decoder_t d;
    int frames = 0;

    /* CRC-16/CCITT-FALSE check value */
    assert(RFTLM_Crc16((const uint8_t *)"123456789", 9, 0xFFFF) == 0x29B1);

    /* telemetry round trip, fits one 32-byte NRF24 payload */
    rftlm_tlm_t t = { 513, 123456789u, { 1000, 1250, 1999, 2000 }, -12.34f, 45.67f, 179.99f, RFTLM_FLAG_ARMED };
    size_t n = RFTLM_EncodeTlm(&t, buf);
    assert(n == 27 && n <= 32);
    RFTLM_DecoderInit(&d);
    assert(feed(&d, buf, n, &frames) && frames == 1);
    rftlm_tlm_t r;
    assert(RFTLM_ParseTlm(&d, &r));
    assert(r.seq == 513 && r.t_ms == 123456789u && r.pulse_us[1] == 1250 && r.pulse_us[3] == 2000);
    assert(fabsf(r.roll_deg + 12.34f) < 0.006f && fabsf(r.yaw_deg - 179.99f) < 0.006f && r.flags == RFTLM_FLAG_ARMED);

    /* NaN angle is sent as 0, not garbage */
    t.pitch_deg = NAN;
    n = RFTLM_EncodeTlm(&t, buf);
    assert(feed(&d, buf, n, &frames) && RFTLM_ParseTlm(&d, &r) && r.pitch_deg == 0.0f);

    /* PID set keeps full float precision (decimal tuning) */
    rftlm_pid_t p = { 1, 0.1234567f, 0.0005f, 0.00321f }, q;
    n = RFTLM_EncodePid(RFTLM_SET_PID, &p, buf);
    assert(n == 19);
    assert(feed(&d, buf, n, &frames) && d.type == RFTLM_SET_PID && RFTLM_ParsePid(&d, &q));
    assert(q.axis == 1 && q.kp == p.kp && q.ki == p.ki && q.kd == p.kd);
    assert(RFTLM_PidValid(&q));
    q.kp = NAN; assert(!RFTLM_PidValid(&q));
    q.kp = -0.1f; assert(!RFTLM_PidValid(&q));
    q.kp = 0.1f; q.axis = 3; assert(!RFTLM_PidValid(&q));
    q.axis = 0; q.kd = RFTLM_GAIN_MAX + 1.0f; assert(!RFTLM_PidValid(&q));

    /* corrupted byte -> CRC error, decoder resyncs on the next frame */
    int before = frames;
    n = RFTLM_EncodeTlm(&t, buf);
    buf[10] ^= 0x40;
    assert(!feed(&d, buf, n, &frames) && frames == before && d.crc_errors == 1);
    buf[10] ^= 0x40;
    assert(feed(&d, buf, n, &frames) && frames == before + 1);

    /* garbage, a false sync and an oversized length, then a good frame */
    uint8_t junk[] = { 0x00, 0xA5, 0x13, 0xA5, 0x5A, 0x01, 0xFF, 0xA5, 0xA5 };
    feed(&d, junk, sizeof(junk), &frames);
    assert(d.len_errors == 1);
    n = RFTLM_EncodeGetPid(buf);
    assert(n == 6);
    /* junk ended inside a sync (0xA5): frame starting with A5 5A must still decode */
    assert(feed(&d, buf, n, &frames) && d.type == RFTLM_GET_PID && d.len == 0);

    /* ack */
    rftlm_ack_t a = { RFTLM_SET_PID, RFTLM_ACK_BUSY, 2 }, b;
    n = RFTLM_EncodeAck(&a, buf);
    assert(feed(&d, buf, n, &frames) && RFTLM_ParseAck(&d, &b));
    assert(b.cmd == RFTLM_SET_PID && b.status == RFTLM_ACK_BUSY && b.axis == 2);

    /* wrong-type parse is refused */
    assert(!RFTLM_ParseTlm(&d, &r));
    assert(RFTLM_EncodePid(RFTLM_TLM, &p, buf) == 0);

    /* devices: more than fit are truncated to 6 (one 32-byte radio packet), total kept */
    devscan_entry_t dv[9], back[RFTLM_MAX_DEVICES];
    for (int i = 0; i < 9; i++) dv[i] = (devscan_entry_t){ DEVSCAN_BUS_I2C1, (uint8_t)(0x10 + i), (uint8_t)i, DEV_BMM150 };
    n = RFTLM_EncodeDevices(dv, 9, buf);
    assert(n == 6 + 2 + 24 && n <= 32);
    uint32_t cnt, tot;
    assert(feed(&d, buf, n, &frames) && RFTLM_ParseDevices(&d, back, &cnt, &tot));
    assert(cnt == 6 && tot == 9 && back[5].addr == 0x15 && back[5].kind == DEV_BMM150);
    n = RFTLM_EncodeDevices(NULL, 0, buf);
    assert(feed(&d, buf, n, &frames) && RFTLM_ParseDevices(&d, back, &cnt, &tot) && cnt == 0 && tot == 0);
    n = RFTLM_EncodeGetDevices(buf);
    assert(feed(&d, buf, n, &frames) && d.type == RFTLM_GET_DEVICES);

    /* NRF config */
    devscan_nrf_cfg_t nc = { true, 2440, 2000, 115200, { 1, 2, 3, 4, 5 }, { 9, 8, 7, 6, 5 }, true, false }, nb;
    n = RFTLM_EncodeNrfCfg(&nc, buf);
    assert(n == 25);
    assert(feed(&d, buf, n, &frames) && RFTLM_ParseNrfCfg(&d, &nb));
    assert(nb.valid && nb.has_rx_addr && !nb.has_tx_addr && nb.freq_mhz == 2440 && nb.rate_kbps == 2000 &&
           nb.baud == 115200 && nb.rx_addr[4] == 5 && nb.tx_addr[0] == 9);

    /* state: round trip at its resolution, out-of-range values clamp, NaN -> 0 */
    rftlm_state_t ss = { { 12.3f, -45.6f, 7.0f }, { 10.0f, -40.0f, 0.0f }, { 0.1234f, -0.5f, 9.0f }, 0.6789f,
                         { 1.23f, -4.56f, -3.0f }, { 0.5f, -0.25f, NAN } }, sb;
    n = RFTLM_EncodeState(&ss, buf);
    assert(n == RFTLM_STATE_LEN + RFTLM_OVERHEAD && n <= RFTLM_MAX_FRAME);
    assert(feed(&d, buf, n, &frames) && RFTLM_ParseState(&d, &sb));
    assert(fabsf(sb.rate_deg_s[1] + 45.6f) < 0.051f && fabsf(sb.rate_sp_deg_s[0] - 10.0f) < 0.051f);
    assert(fabsf(sb.torque[0] - 0.1234f) < 1e-4f && fabsf(sb.torque[2] - 3.2767f) < 1e-4f);
    assert(fabsf(sb.thrust - 0.6789f) < 1e-4f && fabsf(sb.pos_ned_m[2] + 3.0f) < 0.006f);
    assert(fabsf(sb.vel_ned_mps[1] + 0.25f) < 0.006f && sb.vel_ned_mps[2] == 0.0f);

    /* setpoint */
    rftlm_setpoint_t ps = { { 5.25f, -12.5f, 179.99f }, { 10.0f, -2.5f, -3.0f }, { 1.5f, 0.0f, -0.3f }, 22, 1 }, pb;
    n = RFTLM_EncodeSetpoint(&ps, buf);
    assert(n == RFTLM_SETPOINT_LEN + RFTLM_OVERHEAD);
    assert(feed(&d, buf, n, &frames) && RFTLM_ParseSetpoint(&d, &pb));
    assert(fabsf(pb.att_sp_deg[1] + 12.5f) < 0.006f && fabsf(pb.att_sp_deg[2] - 179.99f) < 0.006f);
    assert(fabsf(pb.pos_sp_ned_m[0] - 10.0f) < 0.006f && fabsf(pb.vel_sp_ned_mps[2] + 0.3f) < 0.006f);
    assert(pb.mode == 22 && pb.guard == 1);

    /* sensors: values round trip, NaN fields arrive as NaN (not as a fake 0) */
    rftlm_sensors_t sn = { { 0.12f, -9.81f, 1.5f }, { 21.3f, -4.0f, 40.5f }, { 0.25f, -0.1f, 0.0f },
                           15.234f, NAN, 9, 3, 0.9f, -1.25f, 0.42f }, sr;
    n = RFTLM_EncodeSensors(&sn, buf);
    assert(n == RFTLM_SENSORS_LEN + RFTLM_OVERHEAD && n <= RFTLM_MAX_FRAME);
    assert(feed(&d, buf, n, &frames) && RFTLM_ParseSensors(&d, &sr));
    assert(fabsf(sr.accel_mps2[1] + 9.81f) < 0.006f && fabsf(sr.mag_ut[2] - 40.5f) < 0.06f);
    assert(fabsf(sr.gyro_bias_deg_s[0] - 0.25f) < 0.006f && fabsf(sr.battery_v - 15.234f) < 0.0006f);
    assert(isnan(sr.current_a) && sr.gps_sats == 9 && sr.gps_fix == 3 && fabsf(sr.gps_hdop - 0.9f) < 0.06f);
    assert(fabsf(sr.est_yaw_err_deg + 1.25f) < 0.006f && fabsf(sr.est_pos_err_m - 0.42f) < 0.006f);
    sn.battery_v = sn.gps_hdop = sn.est_yaw_err_deg = sn.est_pos_err_m = NAN;
    n = RFTLM_EncodeSensors(&sn, buf);
    assert(feed(&d, buf, n, &frames) && RFTLM_ParseSensors(&d, &sr));
    assert(isnan(sr.battery_v) && isnan(sr.gps_hdop) && isnan(sr.est_yaw_err_deg) && isnan(sr.est_pos_err_m));

    printf("test_fc_rftlm: ALL TESTS PASSED\n");
    return 0;
}
