#include "fc_rftlm.h"
#include <math.h>
#include <string.h>

enum { ST_SYNC0 = 0, ST_SYNC1, ST_TYPE, ST_LEN, ST_PAYLOAD, ST_CRC0, ST_CRC1 };

uint16_t RFTLM_Crc16(const uint8_t *data, size_t len, uint16_t crc)
{
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_u32(uint8_t *p, uint32_t v) { put_u16(p, (uint16_t)v); put_u16(p + 2, (uint16_t)(v >> 16)); }
static void put_f32(uint8_t *p, float f) { uint32_t v; memcpy(&v, &f, 4); put_u32(p, v); }
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t get_u32(const uint8_t *p) { return get_u16(p) | ((uint32_t)get_u16(p + 2) << 16); }
static float get_f32(const uint8_t *p) { uint32_t v = get_u32(p); float f; memcpy(&f, &v, 4); return f; }

/* degrees -> int16 hundredths, clamped; yaw/roll fit (+-180), NaN -> 0 */
static int16_t deg_to_cdeg(float deg)
{
    if (!isfinite(deg)) {
        return 0;
    }
    float c = deg * 100.0f;
    if (c > 32767.0f) { c = 32767.0f; }
    if (c < -32768.0f) { c = -32768.0f; }
    return (int16_t)lrintf(c);
}

/* value * scale -> int16, clamped, NaN -> 0 */
static int16_t to_i16(float v, float scale)
{
    if (!isfinite(v)) {
        return 0;
    }
    float c = v * scale;
    if (c > 32767.0f) { c = 32767.0f; }
    if (c < -32768.0f) { c = -32768.0f; }
    return (int16_t)lrintf(c);
}

/* like to_i16, but "not available" (NaN) travels as -32768 instead of 0 */
static int16_t na_i16(float v, float scale)
{
    if (!isfinite(v)) {
        return (int16_t)-32768;
    }
    int16_t r = to_i16(v, scale);
    return (r == -32768) ? (int16_t)-32767 : r;
}

static float from_na_i16(uint16_t raw, float scale)
{
    return ((int16_t)raw == -32768) ? NAN : (float)(int16_t)raw / scale;
}

/* unsigned, all ones = not available; clamps to all ones - 1 */
static uint32_t na_uint(float v, float scale, uint32_t all_ones)
{
    if (!isfinite(v)) {
        return all_ones;
    }
    float c = v * scale;
    if (c < 0.0f) { c = 0.0f; }
    if (c > (float)(all_ones - 1U)) { c = (float)(all_ones - 1U); }
    return (uint32_t)lrintf(c);
}

/* RFTLM_STATE field order and scales: rate, rate_sp (x10), torque, thrust (x1e4), pos, vel (x100) */
static const float k_state_scale[16] = { 10, 10, 10, 10, 10, 10, 1e4f, 1e4f, 1e4f, 1e4f, 100, 100, 100, 100, 100, 100 };

static void state_fields(rftlm_state_t *st, float *f[16])
{
    for (int i = 0; i < 3; i++) {
        f[i] = &st->rate_deg_s[i];
        f[3 + i] = &st->rate_sp_deg_s[i];
        f[6 + i] = &st->torque[i];
        f[10 + i] = &st->pos_ned_m[i];
        f[13 + i] = &st->vel_ned_mps[i];
    }
    f[9] = &st->thrust;
}

static size_t finish(uint8_t type, uint8_t len, uint8_t *out)
{
    out[0] = RFTLM_SYNC0;
    out[1] = RFTLM_SYNC1;
    out[2] = type;
    out[3] = len;
    put_u16(out + 4U + len, RFTLM_Crc16(out + 2, 2U + len, 0xFFFFU));
    return (size_t)len + RFTLM_OVERHEAD;
}

size_t RFTLM_EncodeTlm(const rftlm_tlm_t *tlm, uint8_t *out)
{
    if ((tlm == NULL) || (out == NULL)) {
        return 0U;
    }
    uint8_t *p = out + 4;
    put_u16(p, tlm->seq);
    put_u32(p + 2, tlm->t_ms);
    for (int i = 0; i < 4; i++) {
        put_u16(p + 6 + 2 * i, tlm->pulse_us[i]);
    }
    put_u16(p + 14, (uint16_t)deg_to_cdeg(tlm->roll_deg));
    put_u16(p + 16, (uint16_t)deg_to_cdeg(tlm->pitch_deg));
    put_u16(p + 18, (uint16_t)deg_to_cdeg(tlm->yaw_deg));
    p[20] = tlm->flags;
    return finish(RFTLM_TLM, RFTLM_TLM_LEN, out);
}

size_t RFTLM_EncodePid(uint8_t type, const rftlm_pid_t *pid, uint8_t *out)
{
    if ((pid == NULL) || (out == NULL) || ((type != RFTLM_PID) && (type != RFTLM_SET_PID))) {
        return 0U;
    }
    uint8_t *p = out + 4;
    p[0] = pid->axis;
    put_f32(p + 1, pid->kp);
    put_f32(p + 5, pid->ki);
    put_f32(p + 9, pid->kd);
    return finish(type, RFTLM_PID_LEN, out);
}

size_t RFTLM_EncodeAck(const rftlm_ack_t *ack, uint8_t *out)
{
    if ((ack == NULL) || (out == NULL)) {
        return 0U;
    }
    out[4] = ack->cmd;
    out[5] = ack->status;
    out[6] = ack->axis;
    return finish(RFTLM_ACK, RFTLM_ACK_LEN, out);
}

size_t RFTLM_EncodeState(const rftlm_state_t *st, uint8_t *out)
{
    if ((st == NULL) || (out == NULL)) {
        return 0U;
    }
    rftlm_state_t copy = *st;
    float *f[16];
    state_fields(&copy, f);
    for (int i = 0; i < 16; i++) {
        put_u16(out + 4 + 2 * i, (uint16_t)to_i16(*f[i], k_state_scale[i]));
    }
    return finish(RFTLM_STATE, RFTLM_STATE_LEN, out);
}

size_t RFTLM_EncodeSetpoint(const rftlm_setpoint_t *sp, uint8_t *out)
{
    if ((sp == NULL) || (out == NULL)) {
        return 0U;
    }
    for (int i = 0; i < 3; i++) {
        put_u16(out + 4 + 2 * i, (uint16_t)to_i16(sp->att_sp_deg[i], 100.0f));
        put_u16(out + 10 + 2 * i, (uint16_t)to_i16(sp->pos_sp_ned_m[i], 100.0f));
        put_u16(out + 16 + 2 * i, (uint16_t)to_i16(sp->vel_sp_ned_mps[i], 100.0f));
    }
    out[22] = sp->mode;
    out[23] = sp->guard;
    return finish(RFTLM_SETPOINT, RFTLM_SETPOINT_LEN, out);
}

size_t RFTLM_EncodeSensors(const rftlm_sensors_t *sn, uint8_t *out)
{
    if ((sn == NULL) || (out == NULL)) {
        return 0U;
    }
    uint8_t *p = out + 4;
    for (int i = 0; i < 3; i++) {
        put_u16(p + 2 * i, (uint16_t)to_i16(sn->accel_mps2[i], 100.0f));
        put_u16(p + 6 + 2 * i, (uint16_t)to_i16(sn->mag_ut[i], 10.0f));
        put_u16(p + 12 + 2 * i, (uint16_t)to_i16(sn->gyro_bias_deg_s[i], 100.0f));
    }
    put_u16(p + 18, (uint16_t)na_uint(sn->battery_v, 1000.0f, 0xFFFFU));
    put_u16(p + 20, (uint16_t)na_i16(sn->current_a, 100.0f));
    p[22] = sn->gps_sats;
    p[23] = sn->gps_fix;
    p[24] = (uint8_t)na_uint(sn->gps_hdop, 10.0f, 0xFFU);
    put_u16(p + 25, (uint16_t)na_i16(sn->est_yaw_err_deg, 100.0f));
    put_u16(p + 27, (uint16_t)na_uint(sn->est_pos_err_m, 100.0f, 0xFFFFU));
    return finish(RFTLM_SENSORS, RFTLM_SENSORS_LEN, out);
}

size_t RFTLM_EncodeGetPid(uint8_t *out)
{
    return (out == NULL) ? 0U : finish(RFTLM_GET_PID, 0U, out);
}

size_t RFTLM_EncodeGetDevices(uint8_t *out)
{
    return (out == NULL) ? 0U : finish(RFTLM_GET_DEVICES, 0U, out);
}

size_t RFTLM_EncodeDevices(const devscan_entry_t *dev, uint32_t total, uint8_t *out)
{
    if ((out == NULL) || ((dev == NULL) && (total > 0U))) {
        return 0U;
    }
    uint32_t n = (total > RFTLM_MAX_DEVICES) ? RFTLM_MAX_DEVICES : total;
    out[4] = (uint8_t)((total > 255U) ? 255U : total);
    out[5] = (uint8_t)n;
    for (uint32_t i = 0U; i < n; i++) {
        uint8_t *p = out + 6U + 4U * i;
        p[0] = dev[i].bus;
        p[1] = dev[i].addr;
        p[2] = dev[i].id;
        p[3] = dev[i].kind;
    }
    return finish(RFTLM_DEVICES, (uint8_t)(2U + 4U * n), out);
}

size_t RFTLM_EncodeNrfCfg(const devscan_nrf_cfg_t *cfg, uint8_t *out)
{
    if ((cfg == NULL) || (out == NULL)) {
        return 0U;
    }
    uint8_t *p = out + 4;
    p[0] = (uint8_t)((cfg->valid ? 1U : 0U) | (cfg->has_rx_addr ? 2U : 0U) | (cfg->has_tx_addr ? 4U : 0U));
    put_u16(p + 1, cfg->freq_mhz);
    put_u16(p + 3, cfg->rate_kbps);
    put_u32(p + 5, cfg->baud);
    memcpy(p + 9, cfg->rx_addr, 5);
    memcpy(p + 14, cfg->tx_addr, 5);
    return finish(RFTLM_NRFCFG, RFTLM_NRFCFG_LEN, out);
}

void RFTLM_DecoderInit(rftlm_decoder_t *dec)
{
    if (dec != NULL) {
        memset(dec, 0, sizeof(*dec));
    }
}

bool RFTLM_DecoderPush(rftlm_decoder_t *dec, uint8_t byte)
{
    if (dec == NULL) {
        return false;
    }
    switch (dec->state) {
    case ST_SYNC0:
        if (byte == RFTLM_SYNC0) { dec->state = ST_SYNC1; }
        break;
    case ST_SYNC1:
        dec->state = (byte == RFTLM_SYNC1) ? ST_TYPE : ((byte == RFTLM_SYNC0) ? ST_SYNC1 : ST_SYNC0);
        break;
    case ST_TYPE:
        dec->type = byte;
        dec->state = ST_LEN;
        break;
    case ST_LEN:
        if (byte > RFTLM_MAX_PAYLOAD) {
            dec->len_errors++;
            dec->state = (byte == RFTLM_SYNC0) ? ST_SYNC1 : ST_SYNC0;
            break;
        }
        dec->len = byte;
        dec->pos = 0U;
        dec->state = (byte == 0U) ? ST_CRC0 : ST_PAYLOAD;
        break;
    case ST_PAYLOAD:
        dec->payload[dec->pos++] = byte;
        if (dec->pos >= dec->len) { dec->state = ST_CRC0; }
        break;
    case ST_CRC0:
        dec->crc_rx = byte;
        dec->state = ST_CRC1;
        break;
    case ST_CRC1: {
        uint8_t hdr[2] = { dec->type, dec->len };
        uint16_t crc = RFTLM_Crc16(hdr, 2U, 0xFFFFU);
        crc = RFTLM_Crc16(dec->payload, dec->len, crc);
        dec->crc_rx |= (uint16_t)((uint16_t)byte << 8);
        dec->state = ST_SYNC0;
        if (crc == dec->crc_rx) {
            dec->frames_ok++;
            return true;
        }
        dec->crc_errors++;
        break;
    }
    default:
        dec->state = ST_SYNC0;
        break;
    }
    return false;
}

bool RFTLM_ParseTlm(const rftlm_decoder_t *dec, rftlm_tlm_t *tlm)
{
    if ((dec == NULL) || (tlm == NULL) || (dec->type != RFTLM_TLM) || (dec->len != RFTLM_TLM_LEN)) {
        return false;
    }
    const uint8_t *p = dec->payload;
    tlm->seq = get_u16(p);
    tlm->t_ms = get_u32(p + 2);
    for (int i = 0; i < 4; i++) {
        tlm->pulse_us[i] = get_u16(p + 6 + 2 * i);
    }
    tlm->roll_deg = (float)(int16_t)get_u16(p + 14) / 100.0f;
    tlm->pitch_deg = (float)(int16_t)get_u16(p + 16) / 100.0f;
    tlm->yaw_deg = (float)(int16_t)get_u16(p + 18) / 100.0f;
    tlm->flags = p[20];
    return true;
}

bool RFTLM_ParsePid(const rftlm_decoder_t *dec, rftlm_pid_t *pid)
{
    if ((dec == NULL) || (pid == NULL) || (dec->len != RFTLM_PID_LEN) ||
        ((dec->type != RFTLM_PID) && (dec->type != RFTLM_SET_PID))) {
        return false;
    }
    pid->axis = dec->payload[0];
    pid->kp = get_f32(dec->payload + 1);
    pid->ki = get_f32(dec->payload + 5);
    pid->kd = get_f32(dec->payload + 9);
    return true;
}

bool RFTLM_ParseAck(const rftlm_decoder_t *dec, rftlm_ack_t *ack)
{
    if ((dec == NULL) || (ack == NULL) || (dec->type != RFTLM_ACK) || (dec->len != RFTLM_ACK_LEN)) {
        return false;
    }
    ack->cmd = dec->payload[0];
    ack->status = dec->payload[1];
    ack->axis = dec->payload[2];
    return true;
}

bool RFTLM_ParseState(const rftlm_decoder_t *dec, rftlm_state_t *st)
{
    if ((dec == NULL) || (st == NULL) || (dec->type != RFTLM_STATE) || (dec->len != RFTLM_STATE_LEN)) {
        return false;
    }
    float *f[16];
    state_fields(st, f);
    for (int i = 0; i < 16; i++) {
        *f[i] = (float)(int16_t)get_u16(dec->payload + 2 * i) / k_state_scale[i];
    }
    return true;
}

bool RFTLM_ParseSetpoint(const rftlm_decoder_t *dec, rftlm_setpoint_t *sp)
{
    if ((dec == NULL) || (sp == NULL) || (dec->type != RFTLM_SETPOINT) || (dec->len != RFTLM_SETPOINT_LEN)) {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        sp->att_sp_deg[i] = (float)(int16_t)get_u16(dec->payload + 2 * i) / 100.0f;
        sp->pos_sp_ned_m[i] = (float)(int16_t)get_u16(dec->payload + 6 + 2 * i) / 100.0f;
        sp->vel_sp_ned_mps[i] = (float)(int16_t)get_u16(dec->payload + 12 + 2 * i) / 100.0f;
    }
    sp->mode = dec->payload[18];
    sp->guard = dec->payload[19];
    return true;
}

bool RFTLM_ParseSensors(const rftlm_decoder_t *dec, rftlm_sensors_t *sn)
{
    if ((dec == NULL) || (sn == NULL) || (dec->type != RFTLM_SENSORS) || (dec->len != RFTLM_SENSORS_LEN)) {
        return false;
    }
    const uint8_t *p = dec->payload;
    for (int i = 0; i < 3; i++) {
        sn->accel_mps2[i] = (float)(int16_t)get_u16(p + 2 * i) / 100.0f;
        sn->mag_ut[i] = (float)(int16_t)get_u16(p + 6 + 2 * i) / 10.0f;
        sn->gyro_bias_deg_s[i] = (float)(int16_t)get_u16(p + 12 + 2 * i) / 100.0f;
    }
    sn->battery_v = (get_u16(p + 18) == 0xFFFFU) ? NAN : (float)get_u16(p + 18) / 1000.0f;
    sn->current_a = from_na_i16(get_u16(p + 20), 100.0f);
    sn->gps_sats = p[22];
    sn->gps_fix = p[23];
    sn->gps_hdop = (p[24] == 0xFFU) ? NAN : (float)p[24] / 10.0f;
    sn->est_yaw_err_deg = from_na_i16(get_u16(p + 25), 100.0f);
    sn->est_pos_err_m = (get_u16(p + 27) == 0xFFFFU) ? NAN : (float)get_u16(p + 27) / 100.0f;
    return true;
}

static bool gain_ok(float g) { return isfinite(g) && (g >= 0.0f) && (g <= RFTLM_GAIN_MAX); }

bool RFTLM_PidValid(const rftlm_pid_t *pid)
{
    return (pid != NULL) && (pid->axis < 3U) && gain_ok(pid->kp) && gain_ok(pid->ki) && gain_ok(pid->kd);
}

bool RFTLM_ParseDevices(const rftlm_decoder_t *dec, devscan_entry_t *dev, uint32_t *count, uint32_t *total)
{
    if ((dec == NULL) || (dev == NULL) || (count == NULL) || (total == NULL) ||
        (dec->type != RFTLM_DEVICES) || (dec->len < 2U)) {
        return false;
    }
    uint32_t n = dec->payload[1];
    if ((n > RFTLM_MAX_DEVICES) || (dec->len != 2U + 4U * n)) {
        return false;
    }
    for (uint32_t i = 0U; i < n; i++) {
        const uint8_t *p = dec->payload + 2U + 4U * i;
        dev[i].bus = p[0];
        dev[i].addr = p[1];
        dev[i].id = p[2];
        dev[i].kind = p[3];
    }
    *count = n;
    *total = dec->payload[0];
    return true;
}

bool RFTLM_ParseNrfCfg(const rftlm_decoder_t *dec, devscan_nrf_cfg_t *cfg)
{
    if ((dec == NULL) || (cfg == NULL) || (dec->type != RFTLM_NRFCFG) || (dec->len != RFTLM_NRFCFG_LEN)) {
        return false;
    }
    const uint8_t *p = dec->payload;
    cfg->valid = (p[0] & 1U) != 0U;
    cfg->has_rx_addr = (p[0] & 2U) != 0U;
    cfg->has_tx_addr = (p[0] & 4U) != 0U;
    cfg->freq_mhz = get_u16(p + 1);
    cfg->rate_kbps = get_u16(p + 3);
    cfg->baud = get_u32(p + 5);
    memcpy(cfg->rx_addr, p + 9, 5);
    memcpy(cfg->tx_addr, p + 14, 5);
    return true;
}
