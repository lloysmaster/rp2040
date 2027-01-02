/*
 * Pruebas de PC para MSP: parser, CRC y handlers reales de msp_usb.c
 * (con TinyUSB reemplazado por stubs). No corre en el RP2040.
 *
 *   gcc -std=c11 -Wall -Wextra -I. -Isrc -Itools/host_test/stubs \
 *       -Itests/host_flash/include \
 *       tools/host_test/msp_host_test.c src/msp/msp_protocol.c -o msp_host_test
 *   ./msp_host_test
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "config/pid_parameter_mapping.h"

/* Se incluye el .c para alcanzar on_msp_request() y consume_snapshots(). */
#include "src/msp/msp_usb.c"

/* Host-only stub: passthrough/4way hardware path is outside MSP unit tests. */
void four_way_run(void)
{
}

uint8_t  host_tx[4096];
uint32_t host_tx_len;
uint32_t tud_cdc_n_write(uint8_t itf, const void *buf, uint32_t n)
{
    (void)itf;
    memcpy(&host_tx[host_tx_len], buf, n);
    host_tx_len += n;
    return n;
}

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint16_t build_v1(uint8_t *f, uint8_t cmd, const uint8_t *p, uint8_t len)
{
    f[0] = '$'; f[1] = 'M'; f[2] = '<'; f[3] = len; f[4] = cmd;
    uint8_t ck = (uint8_t)(len ^ cmd);
    for (uint8_t i = 0; i < len; ++i) { f[5 + i] = p[i]; ck ^= p[i]; }
    f[5 + len] = ck;
    return (uint16_t)(6u + len);
}

static uint16_t build_v2(uint8_t *f, uint16_t cmd, const uint8_t *p, uint16_t len)
{
    f[0] = '$'; f[1] = 'X'; f[2] = '<'; f[3] = 0;
    f[4] = (uint8_t)cmd; f[5] = (uint8_t)(cmd >> 8);
    f[6] = (uint8_t)len; f[7] = (uint8_t)(len >> 8);
    if (len) memcpy(&f[8], p, len);
    f[8 + len] = msp_crc8_dvb_s2(&f[3], 5u + len);
    return (uint16_t)(9u + len);
}

/* Envia una consulta por el parser real y deja la respuesta en host_tx. */
static bool request_v1(uint8_t cmd, const uint8_t *p, uint8_t len)
{
    uint8_t f[64];
    const uint16_t n = build_v1(f, cmd, p, len);
    host_tx_len = 0;
    msp_parser_feed(&parser, f, n, on_msp_request, NULL);
    return host_tx_len != 0;
}

static bool request_v2(uint16_t cmd, const uint8_t *p, uint16_t len)
{
    uint8_t f[64];
    const uint16_t n = build_v2(f, cmd, p, len);
    host_tx_len = 0u;
    msp_parser_feed(&parser, f, n, on_msp_request, NULL);
    return host_tx_len != 0u;
}

/* Valida la trama de respuesta v1 y devuelve el payload. */
static const uint8_t *reply_v1(uint8_t cmd, uint8_t *len_out, bool *error)
{
    CHECK(host_tx_len >= 6, "respuesta corta (%u)", host_tx_len);
    CHECK(host_tx[0] == '$' && host_tx[1] == 'M', "cabecera");
    *error = host_tx[2] == '!';
    const uint8_t len = host_tx[3];
    CHECK(host_tx[4] == cmd, "cmd %u != %u", host_tx[4], cmd);
    CHECK(host_tx_len == (uint32_t)(6u + len), "largo total");
    uint8_t ck = 0;
    for (uint32_t i = 3; i < 5u + len; ++i) ck ^= host_tx[i];
    CHECK(ck == host_tx[5u + len], "checksum de respuesta");
    *len_out = len;
    return &host_tx[5];
}

static void publish(bool armed, uint32_t block)
{
    msp_snapshot_t s;
    memset(&s, 0, sizeof(s));
    s.armed = armed;
    s.arming_block_flags = block;
    s.imu_healthy = true;
    s.anti_gravity_enabled = true;
    s.anti_gravity_throttle_delta = 30u;
    s.anti_gravity_config_boost_milli = 2000u;
    s.anti_gravity_decay_ms = 100u;
    s.pid_ff_gain_milli[0] = 250u;
    s.pid_ff_gain_milli[1] = 250u;
    s.pid_ff_gain_milli[2] = 120u;
    s.pid_ff_limit[0] = 200u;
    s.pid_ff_limit[1] = 200u;
    s.pid_ff_limit[2] = 120u;
    s.pid_iterm_relax_mask = 0x03u;
    s.pid_iterm_relax_rate_dhz[0] = 50u;
    s.gyro_lpf1_hz = GYRO_PT1_CUTOFF_HZ;
    s.gyro_lpf2_hz = GYRO_LPF2_CUTOFF_HZ;
    s.dterm_lpf_hz = PID_D_FILTER_CUTOFF_HZ;
    s.dynamic_notch_q_x100 = (uint16_t)(DYNAMIC_NOTCH_Q * 100.0f);
    s.dynamic_notch_min_hz = DYNAMIC_NOTCH_MIN_HZ;
    s.dynamic_notch_max_hz = DYNAMIC_NOTCH_MAX_HZ;
    msp_usb_publish_snapshot(&s);
    consume_snapshots();
}

static uint32_t status_disable_flags(uint8_t cmd, uint8_t *count_out)
{
    uint8_t len; bool err;
    CHECK(request_v1(cmd, NULL, 0), "sin respuesta a STATUS");
    const uint8_t *p = reply_v1(cmd, &len, &err);
    CHECK(!err && len == 27u, "STATUS len=%u err=%d", len, err);
    CHECK(p[24] == 1u, "STATUS rate profile count=%u", p[24]);
    CHECK(p[25] == 1u && p[26] == 0u,
          "STATUS battery profile count/index=%u/%u", p[25], p[26]);
    *count_out = p[16];
    return (uint32_t)p[17] | ((uint32_t)p[18] << 8) | ((uint32_t)p[19] << 16) | ((uint32_t)p[20] << 24);
}

static void test_parser_resync(void)
{
    /* "$M" + "$" (direccion invalida pero inicio de trama nueva) + "M<..." */
    uint8_t good[16];
    const uint16_t n = build_v1(good, 1u, NULL, 0u);   /* API_VERSION */
    uint8_t stream[32] = { '$', 'M' };
    memcpy(&stream[2], good, n);                        /* good[0] == '$' */
    host_tx_len = 0;
    msp_parser_init(&parser);
    msp_parser_feed(&parser, stream, (size_t)(2u + n), on_msp_request, NULL);
    CHECK(host_tx_len == 9u, "trama tras '$M' basura perdida (tx=%u)", host_tx_len);
    CHECK(parser.frames_ok == 1u, "frames_ok=%u", parser.frames_ok);
    CHECK(parser.frames_bad == 1u, "frames_bad=%u", parser.frames_bad);
}

static void test_parser_basic(void)
{
    msp_parser_init(&parser);
    uint8_t len; bool err;
    CHECK(request_v1(1u, NULL, 0u), "API_VERSION sin respuesta");
    const uint8_t *p = reply_v1(1u, &len, &err);
    CHECK(!err && len == 3u && p[0] == 0u && p[1] == 1u && p[2] == 49u,
          "API_VERSION debe anunciar 1.49");
    CHECK(!err && len == 3u && p[0] == 0u && p[1] == 1u && p[2] == 49u,
          "API_VERSION 1.49 readback");

    /* La webapp oficial exige FC_VARIANT="BTFL" para habilitar la UI completa. */
    CHECK(request_v1(2u, NULL, 0u), "FC_VARIANT sin respuesta");
    const uint8_t *variant = reply_v1(2u, &len, &err);
    CHECK(!err && len == 4u && memcmp(variant, "BTFL", 4u) == 0,
          "FC_VARIANT debe anunciar BTFL para la UI oficial");

    /* Betaflight App only enables its raw MSP CLI session from FC 4.5.4. */
    CHECK(request_v1(3u, NULL, 0u), "FC_VERSION sin respuesta");
    const uint8_t *fc_version = reply_v1(3u, &len, &err);
    CHECK(!err && len == 3u && fc_version[0] == 4u &&
          fc_version[1] == 5u && fc_version[2] == 4u,
          "FC_VERSION debe cumplir el piso CLI 4.5.4 de la App");

    /* checksum malo: no responde */
    uint8_t f[16]; const uint16_t n = build_v1(f, 1u, NULL, 0u);
    f[n - 1] ^= 0x55u;
    host_tx_len = 0;
    msp_parser_feed(&parser, f, n, on_msp_request, NULL);
    CHECK(host_tx_len == 0u, "respondio con checksum malo");

    /* MSPv2: SENSOR_CONFIG_ACTIVE */
    uint8_t f2[16];
    const uint16_t n2 = build_v2(f2, 0x300Au, NULL, 0u);
    host_tx_len = 0;
    msp_parser_feed(&parser, f2, n2, on_msp_request, NULL);
    CHECK(host_tx_len == 9u + 7u, "v2 sensor config active len=%u", host_tx_len);
    CHECK(host_tx[0] == '$' && host_tx[1] == 'X' && host_tx[2] == '>', "v2 cabecera");
    CHECK(msp_crc8_dvb_s2(&host_tx[3], 5u + 7u) == host_tx[15], "crc v2");

    /* API 1.47 standard MCU/sensor information must no longer collide with private IDs. */
    CHECK(request_v2(0x300Cu, NULL, 0u), "MSP2_MCU_INFO sin respuesta");
    CHECK(host_tx[6] == 8u && host_tx[8] == 254u && host_tx[9] == 6u &&
          memcmp(&host_tx[10], "RP2040", 6u) == 0, "MSP2_MCU_INFO payload");
    msp_snapshot_t gyro_snap;
    memset(&gyro_snap, 0, sizeof(gyro_snap));
    gyro_snap.imu_detected = true;
    gyro_snap.imu_who_am_i = 0x70u;
    msp_usb_publish_snapshot(&gyro_snap);
    consume_snapshots();
    CHECK(request_v2(0x300Du, NULL, 0u), "MSP2_GYRO_SENSOR_ACTIVE sin respuesta");
    CHECK(host_tx[6] == 2u && host_tx[8] == 1u && host_tx[9] == 5u,
          "MSP2_GYRO_SENSOR_ACTIVE MPU6500");
    CHECK(request_v2(0x300Au, NULL, 0u), "MSP2_SENSOR_CONFIG_ACTIVE snapshot sin respuesta");
    CHECK(host_tx[6] == 7u && host_tx[8] == 5u && host_tx[9] == 4u &&
          host_tx[10] == 0xFFu && host_tx[11] == 0xFFu &&
          host_tx[12] == 0xFFu && host_tx[13] == 0xFFu && host_tx[14] == 0xFFu,
          "MSP2_SENSOR_CONFIG_ACTIVE MPU6500 enum values and API 1.49 pitot slot");

    /* API 1.49 serial config has no per-port function mask. */
    CHECK(request_v2(0x1009u, NULL, 0u), "MSP2_COMMON_SERIAL_CONFIG sin respuesta");
    CHECK(host_tx[6] == 19u && host_tx[7] == 0u && host_tx[8] == 2u,
          "COMMON_SERIAL_CONFIG API 1.49 length/count");
    CHECK(host_tx[9] == 20u && host_tx[18] == 50u,
          "COMMON_SERIAL_CONFIG USB VCP/UART0 identifiers");
    for (uint8_t i = 10u; i < 18u; ++i)
        CHECK(host_tx[i] == 0u, "COMMON_SERIAL_CONFIG USB mask/baud byte %u", i);
    for (uint8_t i = 19u; i < 27u; ++i)
        CHECK(host_tx[i] == 0u, "COMMON_SERIAL_CONFIG UART0 mask/baud byte %u", i);

    /* MSP_STATUS sensor bits describe detected hardware, not transient health.
     * This reproduces the case where the MPU is present but imu_healthy is false. */
    gyro_snap.imu_healthy = false;
    msp_usb_publish_snapshot(&gyro_snap);
    consume_snapshots();
    CHECK(request_v1(101u, NULL, 0u), "STATUS sensor flags sin respuesta");
    uint8_t status_len; bool status_err;
    const uint8_t *status_payload = reply_v1(101u, &status_len, &status_err);
    CHECK(!status_err && status_len == 27u, "STATUS sensor flags len=%u err=%d",
          status_len, status_err);
    CHECK(status_payload[4] == 0x21u && status_payload[5] == 0u,
          "STATUS debe anunciar GYRO+ACC detectados aunque imu_healthy=false: 0x%02x%02x",
          status_payload[5], status_payload[4]);
    CHECK(status_payload[13] == 0u && status_payload[14] == 0u,
          "STATUS API 1.49 gyro cycle time field");
    CHECK(request_v1(150u, NULL, 0u), "STATUS_EX sin respuesta");
    const uint8_t *status_ex = reply_v1(150u, &status_len, &status_err);
    CHECK(!status_err && status_len == 27u &&
          status_ex[13] == 1u && status_ex[14] == 0u && status_ex[24] == 1u &&
          status_ex[25] == 1u && status_ex[26] == 0u,
          "STATUS_EX API 1.49 PID/rate/battery profile fields");

    /* BOARD_INFO bit 0 follows the MPU calibration record, which includes
     * both gyro and accelerometer offsets/reference. */
    CHECK(request_v1(4u, NULL, 0u), "BOARD_INFO sin respuesta");
    const uint8_t *board_info = reply_v1(4u, &status_len, &status_err);
    CHECK(!status_err && status_len == 74u, "BOARD_INFO API 1.49 len=%u", status_len);
    CHECK(board_info[68] == 1u && board_info[69] == 0u &&
          board_info[70] == 0u && board_info[71] == 0u,
          "BOARD_INFO must flag missing MPU calibration");
    gyro_snap.calibration_valid = true;
    gyro_snap.dshot_ok = false;
    msp_usb_publish_snapshot(&gyro_snap);
    consume_snapshots();
    CHECK(request_v1(4u, NULL, 0u), "BOARD_INFO tras calibracion MPU sin respuesta");
    board_info = reply_v1(4u, &status_len, &status_err);
    CHECK(!status_err && status_len == 74u && board_info[68] == 0u &&
          board_info[69] == 0u && board_info[70] == 0u && board_info[71] == 0u,
          "BOARD_INFO must clear ACC calibration problem when MPU calibration is valid");

    /* A failed MPU calibration is ACC_CALIBRATION (bit 23), not the
     * transient CALIBRATING state (bit 12). */
    gyro_snap.arming_block_flags = PREARM_FLAG_CAL;
    msp_usb_publish_snapshot(&gyro_snap);
    consume_snapshots();
    CHECK(request_v1(150u, NULL, 0u), "STATUS_EX calibration flag sin respuesta");
    const uint8_t *cal_status = reply_v1(150u, &status_len, &status_err);
    CHECK(!status_err && status_len == 27u &&
          cal_status[17] == 0u && cal_status[18] == 0u &&
          cal_status[19] == 0x80u && cal_status[20] == 0u,
          "STATUS_EX must report ACC_CALIBRATION bit 23, not CALIBRATING bit 12");
    gyro_snap.arming_block_flags = 0u;
    msp_usb_publish_snapshot(&gyro_snap);
    consume_snapshots();

    /* Legacy IMU and attitude replies must preserve signed little-endian values. */
    gyro_snap.raw_imu[0] = -512;
    gyro_snap.raw_imu[1] = 256;
    gyro_snap.raw_imu[3] = -90;
    gyro_snap.attitude_roll_decideg = -123;
    gyro_snap.attitude_pitch_decideg = 456;
    gyro_snap.attitude_yaw_deg = 270;
    msp_usb_publish_snapshot(&gyro_snap);
    consume_snapshots();
    CHECK(request_v1(102u, NULL, 0u), "RAW_IMU sin respuesta");
    const uint8_t *raw_payload = reply_v1(102u, &status_len, &status_err);
    CHECK(!status_err && status_len == 18u, "RAW_IMU len=%u err=%d",
          status_len, status_err);
    CHECK(raw_payload[0] == 0x00u && raw_payload[1] == 0xFEu &&
          raw_payload[2] == 0x00u && raw_payload[3] == 0x01u &&
          raw_payload[6] == 0xA6u && raw_payload[7] == 0xFFu,
          "RAW_IMU signed values/LE incorrect");
    CHECK(request_v1(108u, NULL, 0u), "ATTITUDE sin respuesta");
    const uint8_t *att_payload = reply_v1(108u, &status_len, &status_err);
    CHECK(!status_err && status_len == 6u, "ATTITUDE len=%u err=%d",
          status_len, status_err);
    CHECK(att_payload[0] == 0x85u && att_payload[1] == 0xFFu &&
          att_payload[2] == 0xC8u && att_payload[3] == 0x01u &&
          att_payload[4] == 0x0Eu && att_payload[5] == 0x01u,
          "ATTITUDE signed values/LE incorrect");

    /* SensorsTab polls MSP_ALTITUDE even when this target has no barometer/GPS.
     * An explicit zero sample must complete the request instead of timing out. */
    CHECK(request_v1(109u, NULL, 0u), "ALTITUDE sin respuesta");
    const uint8_t *altitude_payload = reply_v1(109u, &status_len, &status_err);
    CHECK(!status_err && status_len == 6u,
          "ALTITUDE sin hardware debe responder 6 bytes, len=%u err=%d",
          status_len, status_err);
    if (!status_err && status_len == 6u) {
        CHECK(altitude_payload[0] == 0u && altitude_payload[1] == 0u &&
              altitude_payload[2] == 0u && altitude_payload[3] == 0u &&
              altitude_payload[4] == 0u && altitude_payload[5] == 0u,
              "ALTITUDE sin hardware debe devolver altitud/vario cero");
    }

    gyro_snap.attitude_quaternion[0] = 32767;
    gyro_snap.attitude_quaternion[1] = 16384;
    gyro_snap.attitude_quaternion[2] = -8192;
    gyro_snap.attitude_quaternion[3] = -32767;
    msp_usb_publish_snapshot(&gyro_snap); consume_snapshots();
    CHECK(request_v1(167u, NULL, 0u), "ATTITUDE_QUATERNION sin respuesta");
    const uint8_t *quat_payload = reply_v1(167u, &status_len, &status_err);
    CHECK(!status_err && status_len == 8u, "ATTITUDE_QUATERNION len=%u err=%d", status_len, status_err);
    CHECK(quat_payload[0] == 0xFFu && quat_payload[1] == 0x7Fu && quat_payload[2] == 0x00u && quat_payload[3] == 0x40u && quat_payload[4] == 0x00u && quat_payload[5] == 0xE0u && quat_payload[6] == 0x01u && quat_payload[7] == 0x80u, "ATTITUDE_QUATERNION signed Q15/little-endian incorrect");

    /* API 1.49 additions: MOTOR_CONFIG KV, extended RAW_GPS and PITOT. */
    CHECK(request_v1(131u, NULL, 0u), "MOTOR_CONFIG API 1.49 sin respuesta");
    (void)reply_v1(131u, &len, &err);
    CHECK(!err && len == 12u, "MOTOR_CONFIG API 1.49 len=%u err=%d", len, err);
    CHECK(p[0] == 0u && p[1] == 0u,
          "MOTOR_CONFIG API 1.49 reserved minthrottle field must be zero");
    CHECK(p[2] == 0xD0u && p[3] == 0x07u &&
          p[4] == 0xE8u && p[5] == 0x03u && p[6] == 4u,
          "MOTOR_CONFIG throttle range / motor count offsets");
    CHECK(p[7] == 14u && p[8] == 1u && p[9] == 0u &&
          p[10] == 0u && p[11] == 0u,
          "MOTOR_CONFIG pole count / telemetry / KV fields");
    CHECK(request_v1(106u, NULL, 0u), "RAW_GPS API 1.49 sin respuesta");
    (void)reply_v1(106u, &len, &err);
    CHECK(!err && len == 23u, "RAW_GPS API 1.49 len=%u err=%d", len, err);
    CHECK(request_v1(170u, NULL, 0u), "PITOT API 1.49 sin respuesta");
    (void)reply_v1(170u, &len, &err);
    CHECK(!err && len == 8u, "PITOT API 1.49 len=%u err=%d", len, err);

    /* API 1.47 MSPv1 response extensions. */
    CHECK(request_v1(96u, NULL, 0u), "SENSOR_CONFIG sin respuesta");
    uint8_t v1_len; bool v1_err;
    (void)reply_v1(96u, &v1_len, &v1_err);
    CHECK(!v1_err && v1_len == 6u, "SENSOR_CONFIG API 1.49 len=%u", v1_len);
    CHECK(request_v1(126u, NULL, 0u), "SENSOR_ALIGNMENT sin respuesta");
    (void)reply_v1(126u, &v1_len, &v1_err);
    CHECK(!v1_err && v1_len == 11u, "SENSOR_ALIGNMENT API 1.47 len=%u", v1_len);

    /* RP2040 custom MSPv2 filter telemetry: schema and little-endian axis fields. */
    msp_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.dynamic_notch_active_mask = 0x05u;
    snap.dynamic_notch_candidate_dhz[0] = 1734u;
    snap.dynamic_notch_center_dhz[0] = 1700u;
    snap.dynamic_notch_candidate_dhz[2] = 3210u;
    snap.dynamic_notch_center_dhz[2] = 3200u;
    msp_usb_publish_snapshot(&snap);
    consume_snapshots();
    const uint16_t filter_n = build_v2(f2, 0x300Bu, NULL, 0u);
    host_tx_len = 0u;
    msp_parser_feed(&parser, f2, filter_n, on_msp_request, NULL);
    CHECK(host_tx_len == 9u + 17u, "RP2040_FILTER_STATUS len=%u", host_tx_len);
    CHECK(host_tx[2] == '>' && host_tx[6] == 17u && host_tx[7] == 0u,
          "RP2040_FILTER_STATUS v2 framing");
    CHECK(host_tx[8] == 1u && host_tx[9] == 0x05u, "filter schema/mask");
    CHECK(host_tx[10] == 1u && host_tx[11] == 0xC6u && host_tx[12] == 0x06u &&
          host_tx[13] == 0xA4u && host_tx[14] == 0x06u, "roll notch frequencies");
    CHECK(msp_crc8_dvb_s2(&host_tx[3], 22u) == host_tx[25], "filter status CRC");

    /* RP2040 PID runtime/config telemetry extension. */
    msp_snapshot_t pid_snap;
    memset(&pid_snap, 0, sizeof(pid_snap));
    pid_snap.anti_gravity_enabled = true;
    for (uint8_t i = 0u; i < 9u; ++i) {
        pid_snap.pid_legacy[i] = (uint8_t)(i + 1u);
    }
    pid_snap.anti_gravity_config_boost_milli = 2000u;
    pid_snap.anti_gravity_decay_ms = 100u;
    pid_snap.pid_ff_gain_milli[0] = 250u;
    pid_snap.pid_ff_limit[0] = 200u;
    pid_snap.pid_iterm_relax_mask = 0x03u;
    pid_snap.pid_iterm_relax_rate_dhz[0] = 50u;
    pid_snap.pid_i_gain_boost_milli[0] = 1500u;
    msp_usb_publish_snapshot(&pid_snap);
    consume_snapshots();
    const uint16_t pid_ext_n = build_v2(f2, 0xF00Cu, NULL, 0u);
    host_tx_len = 0u;
    msp_parser_feed(&parser, f2, pid_ext_n, on_msp_request, NULL);
    CHECK(host_tx_len == 9u + 44u, "RP2040_PID_STATUS len=%u", host_tx_len);
    CHECK(host_tx[8] == 1u && host_tx[9] == 1u, "PID status schema/flags");
    CHECK(host_tx[10] == 0xD0u && host_tx[11] == 0x07u &&
          host_tx[12] == 100u, "PID anti-gravity config");
    CHECK(host_tx[14] == 250u && host_tx[15] == 0u &&
          host_tx[16] == 200u && host_tx[17] == 0u &&
          host_tx[18] == 1u && host_tx[19] == 50u &&
          host_tx[21] == 0xDCu && host_tx[22] == 0x05u,
          "PID axis 0 FF/relax/boost fields");
    CHECK(host_tx[41] == 0u && host_tx[42] == 0u,
          "PID status Anti-Gravity throttle delta");
    CHECK(host_tx[43] == 1u && host_tx[44] == 2u &&
          host_tx[45] == 3u && host_tx[46] == 4u &&
          host_tx[47] == 5u && host_tx[48] == 6u &&
          host_tx[49] == 7u && host_tx[50] == 8u &&
          host_tx[51] == 9u,
          "PID status copies only the three primary-axis legacy PID triplets");
    CHECK(msp_crc8_dvb_s2(&host_tx[3], 49u) == host_tx[52],
          "RP2040_PID_STATUS CRC");

    /* payload sobredimensionado: se descarta sin respuesta */
    uint8_t big[8] = { '$', 'M', '<', 255u, 1u };
    host_tx_len = 0;
    msp_parser_feed(&parser, big, 5, on_msp_request, NULL);
    CHECK(host_tx_len == 0u && parser.frames_oversize >= 1u, "oversize no contado");
}

static void test_tuning_mailbox_completion(void)
{
    uint8_t payload[8] = {1u, 0u, 45u, 0u, 0xD0u, 0x07u, 150u, 0u};
    uint8_t values[MSP_TUNING_CONFIG_SIZE] = {0u};
    msp_parser_init(&parser);
    publish(false, 0u);
    CHECK(request_v2(0x3014u, payload, sizeof(payload)),
          "tuning completion first setter sin respuesta");
    CHECK(host_tx[2] == '>', "tuning completion first setter rechazado");
    CHECK(msp_usb_take_tuning_config(values), "tuning completion mailbox vacío");
    msp_usb_complete_tuning_config(true);

    CHECK(request_v2(0x3014u, payload, sizeof(payload)),
          "tuning completion setter ocupado sin respuesta");
    CHECK(host_tx[2] == '!', "mailbox debe esperar snapshot aplicado");

    msp_snapshot_t applied;
    memset(&applied, 0, sizeof(applied));
    applied.anti_gravity_enabled = false;
    applied.anti_gravity_throttle_delta = 45u;
    applied.anti_gravity_config_boost_milli = 2000u;
    applied.anti_gravity_decay_ms = 150u;
    applied.pid_ff_gain_milli[0] = 250u;
    applied.pid_ff_gain_milli[1] = 250u;
    applied.pid_ff_gain_milli[2] = 120u;
    applied.pid_ff_limit[0] = 200u;
    applied.pid_ff_limit[1] = 200u;
    applied.pid_ff_limit[2] = 120u;
    applied.pid_iterm_relax_mask = 0x03u;
    applied.pid_iterm_relax_rate_dhz[0] = 50u;
    msp_usb_publish_snapshot(&applied);
    consume_snapshots();

    CHECK(request_v2(0x3014u, payload, sizeof(payload)),
          "tuning completion setter después del snapshot sin respuesta");
    CHECK(host_tx[2] == '>', "mailbox debe liberarse con snapshot coincidente");
    CHECK(msp_usb_take_tuning_config(values), "tuning mailbox no se reabrió");
    msp_usb_complete_tuning_config(false);
}

static void test_anti_gravity_limits(void)
{
    CHECK(fc_anti_gravity_config_valid(30u, 2000u, 100u), "default Anti-Gravity limits");
    CHECK(fc_anti_gravity_config_valid(1u, 1000u, 10u), "Anti-Gravity lower boundaries");
    CHECK(fc_anti_gravity_config_valid(500u, 5000u, 1000u), "Anti-Gravity upper boundaries");
    CHECK(!fc_anti_gravity_config_valid(0u, 2000u, 100u), "Anti-Gravity zero threshold");
    CHECK(!fc_anti_gravity_config_valid(501u, 2000u, 100u), "Anti-Gravity threshold above max");
    CHECK(!fc_anti_gravity_config_valid(30u, 999u, 100u), "Anti-Gravity boost below min");
    CHECK(!fc_anti_gravity_config_valid(30u, 5001u, 100u), "Anti-Gravity boost above max");
    CHECK(!fc_anti_gravity_config_valid(30u, 2000u, 9u), "Anti-Gravity decay below min");
    CHECK(!fc_anti_gravity_config_valid(30u, 2000u, 1001u), "Anti-Gravity decay above max");
}

static void test_anti_gravity_setter(void)
{
    uint8_t payload[8] = {1u, 0u, 45u, 0u, 0xD0u, 0x07u, 150u, 0u};
    uint8_t mailbox[MSP_TUNING_CONFIG_SIZE] = {0u};

    msp_parser_init(&parser);
    publish(false, 0u);
    CHECK(request_v2(0x3014u, payload, sizeof(payload)), "Anti-Gravity setter sin respuesta");
    CHECK(host_tx[2] == '>' && host_tx[6] == 0u && host_tx[7] == 0u,
          "Anti-Gravity setter ACK");
    CHECK(request_v2(0x3014u, payload, sizeof(payload)),
          "Anti-Gravity mailbox ocupado sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar otra escritura mientras el mailbox está en vuelo");
    CHECK(msp_usb_take_tuning_config(mailbox), "Anti-Gravity mailbox vacio");
    CHECK(mailbox[0] == 1u && mailbox[1] == 0x03u &&
          mailbox[2] == 50u && mailbox[3] == 0u,
          "Anti-Gravity debe preservar I-term Relax");
    CHECK(mailbox[4] == 250u && mailbox[5] == 0u &&
          mailbox[8] == 250u && mailbox[9] == 0u &&
          mailbox[12] == 120u && mailbox[13] == 0u,
          "Anti-Gravity debe preservar FF por eje");
    CHECK(mailbox[16] == 0u && mailbox[17] == 45u && mailbox[18] == 0u &&
          mailbox[19] == 0xD0u && mailbox[20] == 0x07u &&
          mailbox[21] == 150u && mailbox[22] == 0u,
          "Anti-Gravity mailbox debe contener el bloque completo");
    msp_usb_complete_tuning_config(false);

    payload[2] = 0u; payload[3] = 0u; /* threshold below minimum */
    CHECK(request_v2(0x3014u, payload, sizeof(payload)), "invalid Anti-Gravity should reply");
    CHECK(host_tx[2] == '!', "invalid Anti-Gravity accepted");

    payload[2] = 45u; payload[3] = 0u;
    publish(true, 0u);
    CHECK(request_v2(0x3014u, payload, sizeof(payload)), "armed Anti-Gravity should reply");
    CHECK(host_tx[2] == '!', "armed Anti-Gravity accepted");
}

static void test_arming_flags(void)
{
    uint8_t count;
    msp_parser_init(&parser);
    memset(&latest_snapshot, 0, sizeof(latest_snapshot));
    latest_snapshot_valid = false;
    snapshot_read_index = snapshot_write_index = 0;

    /* Sin snapshot: ningun motivo, pero la cantidad de bits ya es la de BF 4.5.2 */
    CHECK(status_disable_flags(101u, &count) == 0u && count == 30u, "sin snapshot count=%u", count);

    struct { uint32_t in; uint32_t out; const char *name; } t[] = {
        { 0u,                       0u,           "ninguno" },
        { PREARM_FLAG_IMU,          1u << 0,      "NO_GYRO" },
        { PREARM_FLAG_NO_RC,        1u << 2,      "RX_FAILSAFE" },
        { PREARM_FLAG_THROTTLE,     1u << 7,      "THROTTLE" },
        { PREARM_FLAG_CAL,          1u << 23,     "ACC_CALIBRATION" },
        { PREARM_FLAG_ESC_SILENT,   1u << 20,     "DSHOT_TELEM" },
        { PREARM_FLAG_DSHOT,        1u << 24,     "MOTOR_PROTOCOL" },
        { PREARM_FLAG_SWITCH_HIGH,  1u << 29,     "ARM_SWITCH" },
        { PREARM_FLAG_NO_RC | PREARM_FLAG_CAL | PREARM_FLAG_SWITCH_HIGH,
          (1u << 2) | (1u << 23) | (1u << 29), "combinado" },
    };
    for (unsigned i = 0; i < sizeof(t) / sizeof(t[0]); ++i) {
        publish(false, t[i].in);
        for (int k = 0; k < 2; ++k) {
            const uint8_t cmd = k ? 150u : 101u;   /* STATUS y STATUS_EX */
            const uint32_t got = status_disable_flags(cmd, &count);
            CHECK(got == t[i].out && count == 30u, "%s cmd=%u: got 0x%08x esperado 0x%08x",
                  t[i].name, cmd, got, t[i].out);
        }
    }
    /* Armado: nunca hay inhibiciones aunque el snapshot traiga bits */
    publish(true, PREARM_FLAG_NO_RC | PREARM_FLAG_THROTTLE);
    CHECK(status_disable_flags(101u, &count) == 0u, "armado debe dar 0");
    uint8_t len; bool err;
    const uint8_t *p = reply_v1(101u, &len, &err);
    CHECK((p[6] & 1u) == 1u, "bit ARM no activo");
}

static void test_prearm_equivalence(void)
{
    /* prearm_flags() es nulo si y solo si prearm_check() devuelve NONE. */
    for (unsigned m = 0; m < 128u; ++m) {
        prearm_in_t in = {
            .rc_connected = m & 1u, .imu_ok = m & 2u, .cal_ok = m & 4u,
            .dshot_ok = m & 8u, .arm_switch = m & 16u, .throttle_low = m & 32u,
            .switch_seen_low = m & 64u
        };
        const bool none = prearm_check(&in) == PREARM_NONE;
        CHECK(none == (prearm_flags(&in) == 0u), "m=0x%02x check=%d flags=0x%x", m, (int)prearm_check(&in), prearm_flags(&in));
    }
}

static void test_rx_configuration(void)
{
    uint8_t len; bool err;
    msp_parser_init(&parser);
    CHECK(request_v1(44u, NULL, 0u), "RX_CONFIG sin respuesta");
    const uint8_t *p = reply_v1(44u, &len, &err);
    CHECK(!err && len == 39u, "RX_CONFIG len=%u", len);
    CHECK(p[0] == 9u, "RX provider=%u, esperado CRSF(9)", p[0]);
    CHECK((uint16_t)(p[1] | ((uint16_t)p[2] << 8)) == 1900u, "RX maxcheck");
    CHECK((uint16_t)(p[3] | ((uint16_t)p[4] << 8)) == 1500u, "RX midrc");
    const uint16_t expected_mincheck = crsf_to_pwm(PREARM_THROTTLE_MAX);
    CHECK((uint16_t)(p[5] | ((uint16_t)p[6] << 8)) == expected_mincheck,
          "RX mincheck=%u, esperado %u",
          (uint16_t)(p[5] | ((uint16_t)p[6] << 8)), expected_mincheck);

    CHECK(request_v1(50u, NULL, 0u), "RSSI_CONFIG sin respuesta");
    p = reply_v1(50u, &len, &err);
    CHECK(!err && len == 1u && p[0] == 0u, "RSSI_CONFIG");

    CHECK(request_v1(34u, NULL, 0u), "MODE_RANGES sin respuesta");
    p = reply_v1(34u, &len, &err);
    CHECK(!err && len == 4u, "MODE_RANGES len=%u", len);
    CHECK(p[0] == 0u && p[1] == 0u && p[2] == 36u && p[3] == 48u,
          "ARM debe estar en AUX1, 1800..2100 us");

    const uint8_t bad_payload = 1u;
    CHECK(request_v1(44u, &bad_payload, 1u), "RX_CONFIG inválido sin respuesta");
    (void)reply_v1(44u, &len, &err);
    CHECK(err && len == 0u, "RX_CONFIG debe rechazar payload");
}

static void test_battery_configuration(void)
{
    uint8_t len; bool err;
    msp_parser_init(&parser);

    CHECK(request_v1(32u, NULL, 0u), "BATTERY_CONFIG sin respuesta");
    const uint8_t *p = reply_v1(32u, &len, &err);
    CHECK(!err && len == 13u, "BATTERY_CONFIG len=%u", len);
    CHECK(p[0] == (uint8_t)((BATTERY_CELL_MIN_MV + 50u) / 100u),
          "BATTERY_CONFIG min cell");
    CHECK(p[1] == (uint8_t)((BATTERY_CELL_MAX_MV + 50u) / 100u),
          "BATTERY_CONFIG max cell");
    CHECK(p[2] == 0u && p[3] == 0u && p[4] == 0u,
          "BATTERY_CONFIG warning/capacity deben estar deshabilitados");
    CHECK(p[5] == 1u && p[6] == 0u,
          "BATTERY_CONFIG fuentes ADC/NONE");
    CHECK((uint16_t)(p[7] | ((uint16_t)p[8] << 8)) == BATTERY_CELL_MIN_MV,
          "BATTERY_CONFIG min mV");
    CHECK((uint16_t)(p[9] | ((uint16_t)p[10] << 8)) == BATTERY_CELL_MAX_MV,
          "BATTERY_CONFIG max mV");
    CHECK(p[11] == 0u && p[12] == 0u,
          "BATTERY_CONFIG warning mV deshabilitado");

    CHECK(request_v1(40u, NULL, 0u), "CURRENT_METER_CONFIG sin respuesta");
    p = reply_v1(40u, &len, &err);
    CHECK(!err && len == 1u && p[0] == 0u,
          "CURRENT_METER_CONFIG debe anunciar cero sensores");
}

static void test_analog_rssi(void)
{
    uint8_t len; bool err;
    publish(false, 0u);
    latest_snapshot.rc_connected = true;
    latest_snapshot.rc_link_stats_valid = true;
    latest_snapshot.rc_link_quality = 75u;
    CHECK(request_v1(110u, NULL, 0u), "ANALOG sin respuesta");
    const uint8_t *p = reply_v1(110u, &len, &err);
    const uint16_t rssi = (uint16_t)(p[3] | ((uint16_t)p[4] << 8));
    CHECK(!err && len == 9u && rssi == 767u, "ANALOG RSSI=%u, esperado 767", rssi);
}

static void test_rc_tuning(void)
{
    uint8_t len; bool err;
    publish(false, 0u);
    CHECK(request_v1(111u, NULL, 0u), "RC_TUNING sin respuesta");
    const uint8_t *p = reply_v1(111u, &len, &err);
    CHECK(!err && len == 24u, "RC_TUNING len=%u", len);
    CHECK(p[6] == 50u && p[7] == 0u, "thrMid/thrExpo = %u/%u", p[6], p[7]);
    for (int axis = 0; axis < 3; ++axis) {
        const uint16_t lim = (uint16_t)(p[16 + 2 * axis] | (p[17 + 2 * axis] << 8));
        CHECK(lim == 1998u, "rate_limit[%d]=%u", axis, lim);
    }
    CHECK(p[22] == 0u && p[23] == 0u, "rates_type/throttle_HOVER");
}

static void test_set_rc_tuning_limits(void)
{
    uint8_t len; bool err;
    uint8_t payload[23] = {0};
    uint8_t values[5] = {0};

    msp_parser_init(&parser);
    publish(false, 0u);
    latest_snapshot.rc_base_rate_dps = 200u;

    /* Minimo de RC rate y expo/super-rate en cero: debe aceptarse. */
    payload[0] = 1u;
    CHECK(request_v1(204u, payload, sizeof(payload)), "SET_RC_TUNING minimo sin respuesta");
    (void)reply_v1(204u, &len, &err);
    CHECK(!err && len == 0u, "SET_RC_TUNING minimo rechazado");
    CHECK(msp_usb_take_rate_update(values), "SET_RC_TUNING no publico mailbox");
    CHECK(values[0] == 1u && values[1] == 0u, "SET_RC_TUNING mailbox incorrecto");

    /* 76% de super-rate: 200 * 2 / (1 - .76) = 1666.7 dps, bajo el 85% FS. */
    payload[0] = 200u;
    payload[2] = payload[3] = payload[4] = 76u;
    CHECK(request_v1(204u, payload, sizeof(payload)), "SET_RC_TUNING limite valido sin respuesta");
    (void)reply_v1(204u, &len, &err);
    CHECK(!err, "SET_RC_TUNING limite fisico valido rechazado");
    CHECK(msp_usb_take_rate_update(values), "SET_RC_TUNING limite valido sin mailbox");

    /* 77% supera 85% del fondo de escala con la base y RC rate actuales. */
    payload[2] = payload[3] = payload[4] = 77u;
    CHECK(request_v1(204u, payload, sizeof(payload)), "SET_RC_TUNING fuera de limite sin respuesta");
    (void)reply_v1(204u, &len, &err);
    CHECK(err, "SET_RC_TUNING debe rechazar tasa maxima fuera de margen");
    CHECK(!msp_usb_take_rate_update(values), "SET_RC_TUNING invalido publico mailbox");

    latest_snapshot.armed = true;
    payload[2] = payload[3] = payload[4] = 0u;
    CHECK(request_v1(204u, payload, sizeof(payload)), "SET_RC_TUNING armado sin respuesta");
    (void)reply_v1(204u, &len, &err);
    CHECK(err, "SET_RC_TUNING debe rechazar cambios armado");
}

static void test_msp_set_pid(void)
{
    uint8_t len; bool err;
    uint8_t payload[15] = {
        145u, 95u, 4u, 145u, 95u, 4u, 175u, 80u, 0u,
        11u, 12u, 13u, 14u, 15u, 16u
    };
    uint8_t mailbox[9] = {0u};
    const uint8_t applied[3] = {0u, 0u, 0u};
    const uint8_t readback[9] = {0u};

    msp_parser_init(&parser);
    publish(false, 0u);
    CHECK(request_v1(202u, payload, sizeof(payload)), "SET_PID sin respuesta");
    (void)reply_v1(202u, &len, &err);
    CHECK(!err && len == 0u, "SET_PID debe aceptar tripletas legacy");
    CHECK(msp_usb_take_pid_update(mailbox), "SET_PID no publicó mailbox");
    CHECK(memcmp(mailbox, payload, sizeof(mailbox)) == 0,
          "SET_PID mailbox no conserva los tres ejes");
    msp_usb_mark_pid_diag_consumed();
    msp_usb_publish_pid_diag(applied, readback);

    CHECK(request_v1(112u, NULL, 0u), "PID readback tras SET_PID sin respuesta");
    const uint8_t *pid = reply_v1(112u, &len, &err);
    CHECK(!err && len == 15u, "PID readback len=%u", len);
    CHECK(memcmp(&pid[9], &payload[9], 6u) == 0,
          "PID readback debe conservar LEVEL/MAG legacy");

    CHECK(request_v1(202u, payload, 14u), "SET_PID longitud inválida sin respuesta");
    (void)reply_v1(202u, &len, &err);
    CHECK(err, "SET_PID debe rechazar payload truncado");

    latest_snapshot.armed = true;
    CHECK(request_v1(202u, payload, sizeof(payload)), "SET_PID armado sin respuesta");
    (void)reply_v1(202u, &len, &err);
    CHECK(err, "SET_PID debe rechazar cambios estando armado");
}

static void test_msp_set_pid_advanced(void)
{
    uint8_t len; bool err;
    uint8_t payload[61] = {0u};
    uint8_t tuning_config[MSP_TUNING_CONFIG_SIZE] = {0u};
    msp_parser_init(&parser);

    msp_snapshot_t snapshot;
    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.anti_gravity_enabled = true;
    snapshot.anti_gravity_config_boost_milli = 2000u;
    snapshot.anti_gravity_throttle_delta = 30u;
    snapshot.anti_gravity_decay_ms = 100u;
    snapshot.pid_ff_limit[0] = 200u;
    snapshot.pid_ff_limit[1] = 200u;
    snapshot.pid_ff_limit[2] = 120u;
    snapshot.pid_iterm_relax_rate_dhz[0] = 50u;
    msp_usb_publish_snapshot(&snapshot);
    consume_snapshots();

    payload[21] = 0xC4u; payload[22] = 0x09u; /* AG boost 2500 */
    payload[27] = 2u; /* I-term Relax RP+Yaw */
    payload[28] = 1u; /* setpoint mode */
    payload[32] = 0x5Eu; payload[33] = 0x01u; /* Roll FF 350 */
    payload[34] = 0x90u; payload[35] = 0x01u; /* Pitch FF 400 */
    payload[36] = 120u; payload[37] = 0u;     /* Yaw FF 120 */

    CHECK(request_v1(95u, payload, sizeof(payload)),
          "SET_PID_ADVANCED sin respuesta");
    (void)reply_v1(95u, &len, &err);
    CHECK(!err && len == 0u, "SET_PID_ADVANCED debe aceptar configuración válida");
    CHECK(msp_usb_take_tuning_config(tuning_config),
          "SET_PID_ADVANCED no publicó configuración completa");
    CHECK(tuning_config[0] == 1u && tuning_config[1] == 0x07u &&
          tuning_config[2] == 50u && tuning_config[3] == 0u,
          "SET_PID_ADVANCED I-term Relax schema/mask/threshold");
    CHECK(tuning_config[4] == 0x5Eu && tuning_config[5] == 0x01u &&
          tuning_config[8] == 0x90u && tuning_config[9] == 0x01u &&
          tuning_config[12] == 120u && tuning_config[13] == 0u,
          "SET_PID_ADVANCED FF por eje");
    CHECK(tuning_config[16] == 1u && tuning_config[17] == 30u &&
          tuning_config[18] == 0u && tuning_config[19] == 0xC4u &&
          tuning_config[20] == 0x09u && tuning_config[21] == 100u &&
          tuning_config[22] == 0u,
          "SET_PID_ADVANCED Anti-Gravity completo");
    CHECK(!msp_usb_take_tuning_config(tuning_config),
          "SET_PID_ADVANCED debe consumir una sola configuración");
    msp_usb_complete_tuning_config(false);

    payload[27] = 3u; /* unsupported I-term Relax mode */
    CHECK(request_v1(95u, payload, sizeof(payload)),
          "SET_PID_ADVANCED modo inválido sin respuesta");
    (void)reply_v1(95u, &len, &err);
    CHECK(err, "SET_PID_ADVANCED debe rechazar modo I-term inválido");

    payload[27] = 2u;
    payload[46] = 1u; /* unsupported I-term Relax cutoff */
    CHECK(request_v1(95u, payload, sizeof(payload)),
          "SET_PID_ADVANCED cutoff no soportado sin respuesta");
    (void)reply_v1(95u, &len, &err);
    CHECK(err, "SET_PID_ADVANCED debe rechazar cutoff no soportado");

    payload[46] = 0u;
    latest_snapshot.armed = true;
    CHECK(request_v1(95u, payload, sizeof(payload)),
          "SET_PID_ADVANCED armado sin respuesta");
    (void)reply_v1(95u, &len, &err);
    CHECK(err, "SET_PID_ADVANCED debe rechazar cambios estando armado");
}

static void test_pid_tuning_read_commands(void)
{
    uint8_t len; bool err;
    const uint8_t *p;
    msp_parser_init(&parser);

    msp_snapshot_t tuning_snapshot;
    memset(&tuning_snapshot, 0, sizeof(tuning_snapshot));
    tuning_snapshot.anti_gravity_enabled = true;
    tuning_snapshot.anti_gravity_config_boost_milli = 2000u;
    tuning_snapshot.pid_ff_gain_milli[0] = 250u;
    tuning_snapshot.pid_ff_gain_milli[1] = 250u;
    tuning_snapshot.pid_ff_gain_milli[2] = 120u;
    tuning_snapshot.pid_iterm_relax_mask = 0x03u;
    /* This snapshot is also the source for the subsequent FILTER_CONFIG read. */
    tuning_snapshot.gyro_lpf1_hz = GYRO_PT1_CUTOFF_HZ;
    tuning_snapshot.gyro_lpf2_hz = GYRO_LPF2_CUTOFF_HZ;
    tuning_snapshot.dterm_lpf_hz = PID_D_FILTER_CUTOFF_HZ;
    tuning_snapshot.dynamic_notch_q_x100 = (uint16_t)(DYNAMIC_NOTCH_Q * 100.0f);
    tuning_snapshot.dynamic_notch_min_hz = DYNAMIC_NOTCH_MIN_HZ;
    tuning_snapshot.dynamic_notch_max_hz = DYNAMIC_NOTCH_MAX_HZ;
    msp_usb_publish_snapshot(&tuning_snapshot);
    consume_snapshots();

    CHECK(request_v1(94u, NULL, 0u), "PID_ADVANCED sin respuesta");
    p = reply_v1(94u, &len, &err);
    CHECK(!err && len == 61u, "PID_ADVANCED len=%u", len);
    CHECK((uint16_t)(p[21] | ((uint16_t)p[22] << 8)) == 2000u,
          "PID_ADVANCED Anti-Gravity gain/boost");
    CHECK(p[27] == 1u && p[28] == 1u,
          "PID_ADVANCED I-term Relax RP/SETPOINT: %u/%u", p[27], p[28]);
    CHECK((uint16_t)(p[32] | ((uint16_t)p[33] << 8)) == 250u &&
          (uint16_t)(p[34] | ((uint16_t)p[35] << 8)) == 250u &&
          (uint16_t)(p[36] | ((uint16_t)p[37] << 8)) == 120u,
          "PID_ADVANCED FF per-axis values");
    CHECK(p[46] == 0u && p[47] == 0u,
          "PID_ADVANCED must not misreport relax cutoff or motor output limit");

    CHECK(request_v1(36u, NULL, 0u), "FEATURE_CONFIG sin respuesta");
    p = reply_v1(36u, &len, &err);
    CHECK(!err && len == 4u, "FEATURE_CONFIG len=%u", len);
    const uint32_t feature_mask = (uint32_t)p[0] |
        ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    CHECK(((feature_mask >> 22) & 1u) == (AIRMODE_ENABLED ? 1u : 0u),
          "FEATURE_CONFIG Airmode bit");
    CHECK(((feature_mask >> 28) & 1u) == (ANTI_GRAVITY_ENABLED ? 1u : 0u),
          "FEATURE_CONFIG Anti-Gravity bit");

    CHECK(request_v1(90u, NULL, 0u), "ADVANCED_CONFIG sin respuesta");
    p = reply_v1(90u, &len, &err);
    CHECK(!err && len == 20u, "ADVANCED_CONFIG len=%u", len);
    CHECK(p[0] == 1u, "ADVANCED_CONFIG gyro_sync_denom");
    CHECK(p[1] == (uint8_t)(MPU_SAMPLE_HZ / LOOP_FREQ_HZ),
          "ADVANCED_CONFIG pid_process_denom=%u", p[1]);
    CHECK(p[3] == 6u, "ADVANCED_CONFIG protocol debe ser DShot300");
    CHECK((uint16_t)(p[6] | ((uint16_t)p[7] << 8)) ==
          (uint16_t)((((DSHOT_MIN_THROTTLE - 48u) * 10000u) +
                      ((DSHOT_MAX_THROTTLE - 48u) / 2u)) /
                     (DSHOT_MAX_THROTTLE - 48u)),
          "ADVANCED_CONFIG digital idle");
    CHECK((uint16_t)(p[13] | ((uint16_t)p[14] << 8)) ==
          (uint16_t)((GYRO_CALIBRATION_LOOP_SAMPLES * 100u) / LOOP_FREQ_HZ),
          "ADVANCED_CONFIG calibration duration");

    CHECK(request_v1(131u, NULL, 0u), "MOTOR_CONFIG sin respuesta");
    p = reply_v1(131u, &len, &err);
    CHECK(!err && len == 12u, "MOTOR_CONFIG len=%u", len);
    CHECK((uint16_t)(p[0] | ((uint16_t)p[1] << 8)) == 0u,
          "MOTOR_CONFIG API 1.49 reserved minthrottle field");
    CHECK((uint16_t)(p[2] | ((uint16_t)p[3] << 8)) == 2000u,
          "MOTOR_CONFIG maxthrottle legacy");
    CHECK((uint16_t)(p[4] | ((uint16_t)p[5] << 8)) == 1000u,
          "MOTOR_CONFIG mincommand legacy");
    CHECK(p[6] == 4u && p[7] == (uint8_t)DSHOT_MOTOR_POLE_COUNT,
          "MOTOR_CONFIG motor count/poles");
    CHECK(p[8] == (DSHOT_BIDIRECTIONAL ? 1u : 0u) && p[9] == 0u,
          "MOTOR_CONFIG telemetry/ESC sensor");
    CHECK(p[10] == 0u && p[11] == 0u,
          "MOTOR_CONFIG motor KV unavailable");

    CHECK(request_v1(140u, NULL, 0u), "SIMPLIFIED_TUNING sin respuesta");
    p = reply_v1(140u, &len, &err);
    CHECK(!err && len == 53u, "SIMPLIFIED_TUNING len=%u", len);
    CHECK(p[0] == 0u && p[1] == 100u && p[17] == 0u && p[18] == 100u &&
          p[35] == 0u && p[36] == 100u,
          "SIMPLIFIED_TUNING slider modes/multipliers");
    CHECK((uint16_t)(p[19] | ((uint16_t)p[20] << 8)) ==
          (uint16_t)PID_D_FILTER_CUTOFF_HZ,
          "SIMPLIFIED_TUNING D-term cutoff");
    CHECK((uint16_t)(p[37] | ((uint16_t)p[38] << 8)) ==
          (uint16_t)GYRO_PT1_CUTOFF_HZ,
          "SIMPLIFIED_TUNING gyro LPF1");
    CHECK((uint16_t)(p[39] | ((uint16_t)p[40] << 8)) ==
          (uint16_t)GYRO_LPF2_CUTOFF_HZ,
          "SIMPLIFIED_TUNING gyro LPF2");

    CHECK(request_v1(92u, NULL, 0u), "FILTER_CONFIG sin respuesta");
    p = reply_v1(92u, &len, &err);
    CHECK(!err && len == 49u, "FILTER_CONFIG len=%u", len);
    CHECK(p[20] == (uint8_t)GYRO_PT1_CUTOFF_HZ &&
          p[22] == (uint8_t)GYRO_LPF2_CUTOFF_HZ,
          "FILTER_CONFIG gyro LPF cutoffs");
#if DYNAMIC_NOTCH_ENABLED
    CHECK((uint16_t)(p[39] | ((uint16_t)p[40] << 8)) ==
          (uint16_t)(DYNAMIC_NOTCH_Q * 100.0f),
          "FILTER_CONFIG dynamic notch Q");
    CHECK((uint16_t)(p[41] | ((uint16_t)p[42] << 8)) == DYNAMIC_NOTCH_MIN_HZ,
          "FILTER_CONFIG dynamic notch minimum");
    CHECK((uint16_t)(p[45] | ((uint16_t)p[46] << 8)) == DYNAMIC_NOTCH_MAX_HZ &&
          p[48] == 1u, "FILTER_CONFIG dynamic notch maximum/count");
#else
    CHECK(p[48] == 0u, "FILTER_CONFIG dynamic notch disabled");
#endif
#if DSHOT_BIDIRECTIONAL
    CHECK(p[43] == RPM_FILTER_HARMONICS &&
          p[44] == (uint8_t)RPM_FILTER_MIN_HZ,
          "FILTER_CONFIG RPM filter settings");
#else
    CHECK(p[43] == 0u && p[44] == 0u, "FILTER_CONFIG RPM disabled");
#endif

    const uint8_t bad_payload = 0u;
    CHECK(request_v1(140u, &bad_payload, 1u), "SIMPLIFIED_TUNING payload inválido sin respuesta");
    (void)reply_v1(140u, &len, &err);
    CHECK(err && len == 0u, "SIMPLIFIED_TUNING debe rechazar payload");
}

static void test_msp_set_filter_config_standard(void)
{
    uint8_t payload[49] = {0};
    uint8_t values[MSP_FILTER_CONFIG_SIZE] = {0};
    payload[0] = (uint8_t)GYRO_PT1_CUTOFF_HZ;
    payload[1] = 110u; /* D-term cutoff */
    payload[17] = 2u;
    payload[18] = 3u;
    payload[20] = (uint8_t)GYRO_PT1_CUTOFF_HZ;
    payload[21] = (uint8_t)((uint16_t)GYRO_PT1_CUTOFF_HZ >> 8);
    payload[22] = (uint8_t)GYRO_LPF2_CUTOFF_HZ;
    payload[23] = (uint8_t)((uint16_t)GYRO_LPF2_CUTOFF_HZ >> 8);
    payload[24] = 0u;
    payload[25] = 1u;
#if DYNAMIC_NOTCH_ENABLED
    payload[39] = 0x58u; payload[40] = 0x02u; /* Q=6.00 */
    payload[41] = 140u;
    payload[45] = 144u; payload[46] = 1u; /* 400 Hz */
    payload[48] = 1u;
#endif
#if DSHOT_BIDIRECTIONAL
    payload[43] = RPM_FILTER_HARMONICS;
    payload[44] = (uint8_t)RPM_FILTER_MIN_HZ;
#endif

    msp_parser_init(&parser);
    publish(false, 0u);
    CHECK(request_v1(93u, payload, sizeof(payload)),
          "MSP_SET_FILTER_CONFIG sin respuesta");
    CHECK(host_tx[2] == '>', "MSP_SET_FILTER_CONFIG ACK");
    CHECK(msp_usb_take_filter_config(values),
          "MSP_SET_FILTER_CONFIG no publicó mailbox");
    CHECK(values[0] == 1u && values[5] == 110u &&
          values[7] == (DYNAMIC_NOTCH_ENABLED ? 0x58u : (uint8_t)(DYNAMIC_NOTCH_Q * 100.0f)) &&
          values[8] == (DYNAMIC_NOTCH_ENABLED ? 0x02u : 0u),
          "MSP_SET_FILTER_CONFIG mapeo de campos");
    msp_usb_complete_filter_config(false);

    payload[5] = 1u; /* unsupported static notch must not be silently ignored */
    CHECK(request_v1(93u, payload, sizeof(payload)),
          "MSP_SET_FILTER_CONFIG notch no soportado sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar cambios de notch estático no aplicado");
    payload[5] = 0u;
    latest_snapshot.armed = true;
    CHECK(request_v1(93u, payload, sizeof(payload)),
          "MSP_SET_FILTER_CONFIG armado sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar MSP_SET_FILTER_CONFIG armado");
}

static void test_msp2_filter_config_setter(void)
{
    uint8_t payload[MSP_FILTER_CONFIG_SIZE] = {
        1u,
        120u, 0u,  /* gyro LPF1 */
        250u, 0u,  /* gyro LPF2 */
        100u, 0u,  /* D-term PT2 */
        0xF4u, 0x01u, /* SDFT Q = 5.00 */
        130u, 0u,  /* SDFT minimum */
        164u, 1u   /* SDFT maximum = 420 */
    };
    uint8_t values[MSP_FILTER_CONFIG_SIZE] = {0};
    msp_parser_init(&parser);
    publish(false, 0u);

    CHECK(request_v2(0x3016u, payload, sizeof(payload)),
          "RP2040_SET_FILTER_CONFIG sin respuesta");
    CHECK(host_tx[2] == '>' && host_tx[4] == 0x16u && host_tx[5] == 0x30u,
          "SET_FILTER_CONFIG ACK");
    CHECK(msp_usb_take_filter_config(values),
          "SET_FILTER_CONFIG no publicó mailbox");
    CHECK(memcmp(values, payload, sizeof(payload)) == 0,
          "SET_FILTER_CONFIG mailbox no coincide");
    msp_usb_complete_filter_config(true);
    msp_snapshot_t applied = {0};
    applied.gyro_lpf1_hz = 120u;
    applied.gyro_lpf2_hz = 250u;
    applied.dterm_lpf_hz = 100u;
    applied.dynamic_notch_q_x100 = 500u;
    applied.dynamic_notch_min_hz = 130u;
    applied.dynamic_notch_max_hz = 420u;
    msp_usb_publish_snapshot(&applied);
    consume_snapshots();
    uint8_t read_len = 0u;
    bool read_error = false;
    CHECK(request_v1(92u, NULL, 0u), "FILTER_CONFIG runtime readback sin respuesta");
    const uint8_t *readback = reply_v1(92u, &read_len, &read_error);
    CHECK(!read_error && read_len == 49u &&
          (uint16_t)(readback[20] | ((uint16_t)readback[21] << 8)) == 120u &&
          (uint16_t)(readback[22] | ((uint16_t)readback[23] << 8)) == 250u &&
          (uint16_t)(readback[39] | ((uint16_t)readback[40] << 8)) == 500u &&
          (uint16_t)(readback[41] | ((uint16_t)readback[42] << 8)) == 130u &&
          (uint16_t)(readback[45] | ((uint16_t)readback[46] << 8)) == 420u,
          "FILTER_CONFIG debe devolver filtros runtime aplicados");

    payload[7] = 99u; payload[8] = 0u; /* Q below 1.00 */
    CHECK(request_v2(0x3016u, payload, sizeof(payload)),
          "SET_FILTER_CONFIG Q inválido sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar Q debajo del mínimo");

    payload[7] = 0xF4u; payload[8] = 0x01u;
    payload[9] = 111u; payload[10] = 0u; /* below SDFT bin 4 */
    CHECK(request_v2(0x3016u, payload, sizeof(payload)),
          "SET_FILTER_CONFIG banda inválida sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar frecuencia debajo del rango SDFT");

    payload[9] = 130u; payload[10] = 0u;
    payload[11] = 0xF5u; payload[12] = 1u; /* 501 Hz > max bin */
    CHECK(request_v2(0x3016u, payload, sizeof(payload)),
          "SET_FILTER_CONFIG max inválido sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar frecuencia sobre el rango SDFT");

    payload[11] = 164u; payload[12] = 1u;
    latest_snapshot.armed = true;
    CHECK(request_v2(0x3016u, payload, sizeof(payload)),
          "SET_FILTER_CONFIG armado sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar cambios de filtros armado");
}

static void test_msp2_pid_tuning_setter(void)
{
    uint8_t payload[16] = {
        1u, 0x03u, 50u, 0u,       /* schema, relax R/P, 5.0 rad/s */
        250u, 0u, 200u, 0u,       /* roll FF gain 0.25, cap 200 */
        250u, 0u, 200u, 0u,       /* pitch */
        120u, 0u, 120u, 0u        /* yaw */
    };
    uint8_t values[MSP_TUNING_CONFIG_SIZE] = {0};
    msp_parser_init(&parser);
    publish(false, 0u);

    CHECK(request_v2(0x3013u, payload, sizeof(payload)),
          "RP2040_SET_PID_TUNING sin respuesta");
    CHECK(host_tx_len == 9u && host_tx[2] == '>' &&
          host_tx[4] == 0x13u && host_tx[5] == 0x30u &&
          host_tx[6] == 0u && host_tx[7] == 0u,
          "RP2040_SET_PID_TUNING ACK framing");
    CHECK(msp_crc8_dvb_s2(&host_tx[3], 5u) == host_tx[8],
          "RP2040_SET_PID_TUNING ACK CRC");
    CHECK(msp_usb_take_tuning_config(values), "PID tuning mailbox no publicado");
    CHECK(values[0] == 1u && memcmp(&values[1], &payload[1], 15u) == 0,
          "PID tuning fields no coinciden con el payload");
    CHECK(values[16] == 1u && values[17] == 30u && values[18] == 0u &&
          values[19] == 0xD0u && values[20] == 0x07u &&
          values[21] == 100u && values[22] == 0u,
          "PID tuning debe preservar Anti-Gravity activo");
    CHECK(!msp_usb_take_tuning_config(values), "tuning mailbox no se consumió");
    msp_usb_complete_tuning_config(false);

    payload[0] = 2u; /* schema desconocido */
    CHECK(request_v2(0x3013u, payload, sizeof(payload)),
          "PID tuning schema inválido sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar schema desconocido");
    payload[0] = 1u;
    payload[1] = 0x80u; /* máscara inválida */
    CHECK(request_v2(0x3013u, payload, sizeof(payload)),
          "PID tuning mask inválida sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar máscara fuera de rango");
    payload[1] = 0x03u;
    payload[2] = 0u; payload[3] = 0u; /* threshold 0 */
    CHECK(request_v2(0x3013u, payload, sizeof(payload)),
          "PID tuning threshold inválido sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar threshold cero");
    payload[2] = 50u;
    payload[4] = 0xFFu; payload[5] = 0xFFu; /* FF gain fuera de rango */
    CHECK(request_v2(0x3013u, payload, sizeof(payload)),
          "PID tuning FF gain inválido sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar FF gain fuera de rango");
    payload[4] = 250u; payload[5] = 0u;
    payload[6] = 0u; payload[7] = 0u; /* cap cero */
    CHECK(request_v2(0x3013u, payload, sizeof(payload)),
          "PID tuning FF cap inválido sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar FF cap cero");

    payload[6] = 200u; payload[7] = 0u;
    latest_snapshot.armed = true;
    CHECK(request_v2(0x3013u, payload, sizeof(payload)),
          "PID tuning armado sin respuesta");
    CHECK(host_tx[2] == '!', "Debe rechazar cambios estando armado");
}

static void test_msp_set_motor(void)
{
    uint8_t len;
    bool err;
    uint16_t values[4] = {0};
    uint8_t payload[16] = {
        0xE8u, 0x03u, /* 1000: stop */
        0xE8u, 0x03u, /* 1000: stop */
        0xDCu, 0x05u, /* 1500 */
        0xD0u, 0x07u, /* 2000 */
        0xFFu, 0xFFu, /* slots 5..8: ignored by this four-motor target */
        0xFFu, 0xFFu,
        0xFFu, 0xFFu,
        0xFFu, 0xFFu
    };

    msp_parser_init(&parser);
    publish(false, 0u);
    latest_snapshot.rc_connected = true;
    latest_snapshot.imu_healthy = true;
    latest_snapshot.calibration_valid = true;
    latest_snapshot.dshot_ok = true;
    latest_snapshot.rc_channels[RC_CHANNEL_ARM] = PREARM_ARM_SWITCH_MIN;
    latest_snapshot.rc_channels[RC_CHANNEL_THROTTLE] = PREARM_THROTTLE_MAX - 1u;

    CHECK(request_v1(214u, payload, sizeof(payload)), "SET_MOTOR sin respuesta");
    (void)reply_v1(214u, &len, &err);
    CHECK(!err && len == 0u, "SET_MOTOR válido debe responder ACK");
    CHECK(msp_usb_take_motor_test(values), "SET_MOTOR no publicó mailbox");
    CHECK(values[0] == 1000u && values[1] == 1000u &&
          values[2] == 1500u && values[3] == 2000u,
          "SET_MOTOR valores incorrectos: %u %u %u %u",
          values[0], values[1], values[2], values[3]);
    CHECK(!msp_usb_take_motor_test(values), "SET_MOTOR mailbox no se consumió");

    const uint8_t short_payload[6] = {
        0xE8u, 0x03u, 0xE8u, 0x03u, 0xE8u, 0x03u
    };
    CHECK(request_v1(214u, short_payload, sizeof(short_payload)),
          "SET_MOTOR corto sin respuesta");
    (void)reply_v1(214u, &len, &err);
    CHECK(err, "SET_MOTOR debe rechazar payload más corto que cuatro motores");

    payload[0] = 0xE7u; payload[1] = 0x03u; /* 999: fuera de rango */
    CHECK(request_v1(214u, payload, sizeof(payload)), "SET_MOTOR inválido sin respuesta");
    (void)reply_v1(214u, &len, &err);
    CHECK(err, "SET_MOTOR debe rechazar valor menor a 1000");

    payload[0] = 0xE8u; payload[1] = 0x03u;
    latest_snapshot.rc_channels[RC_CHANNEL_THROTTLE] = PREARM_THROTTLE_MAX;
    CHECK(request_v1(214u, payload, sizeof(payload)), "SET_MOTOR throttle alto sin respuesta");
    (void)reply_v1(214u, &len, &err);
    CHECK(err, "SET_MOTOR debe rechazar throttle no bajo");

    latest_snapshot.rc_channels[RC_CHANNEL_THROTTLE] = PREARM_THROTTLE_MAX - 1u;
    latest_snapshot.rc_channels[RC_CHANNEL_ARM] = PREARM_ARM_SWITCH_MIN + 1u;
    CHECK(request_v1(214u, payload, sizeof(payload)), "SET_MOTOR arm switch alto sin respuesta");
    (void)reply_v1(214u, &len, &err);
    CHECK(err, "SET_MOTOR debe rechazar switch armado");

    latest_snapshot.rc_channels[RC_CHANNEL_ARM] = PREARM_ARM_SWITCH_MIN;
    latest_snapshot.armed = true;
    CHECK(request_v1(214u, payload, sizeof(payload)), "SET_MOTOR armado sin respuesta");
    (void)reply_v1(214u, &len, &err);
    CHECK(err, "SET_MOTOR debe rechazar FC armado");
}

static void test_msp_pid_coefficient_mapping(void)
{
    /* MSPv1 wire mapping: P/I direct integer units; D in thousandths. */
    for (uint16_t raw = 0u; raw <= 255u; ++raw) {
        const uint8_t encoded = (uint8_t)raw;
        const float pi = fc_msp_pid_decode_pi_u8(encoded);
        const float d = fc_msp_pid_decode_d_u8(encoded);
        CHECK(fc_msp_pid_encode_pi_u8(pi) == encoded,
              "P/I mapping round-trip raw=%u", raw);
        CHECK(fc_msp_pid_encode_d_u8(d) == encoded,
              "D mapping round-trip raw=%u", raw);
    }

    CHECK(fc_msp_pid_encode_pi_u8(0.0f) == 0u &&
          fc_msp_pid_encode_pi_u8(255.0f) == 255u,
          "P/I mapping boundaries");
    CHECK(fc_msp_pid_encode_pi_u8(255.1f) == 255u,
          "P/I display must saturate above U8");
    CHECK(fc_msp_pid_encode_pi_u8(NAN) == 0u &&
          fc_msp_pid_encode_pi_u8(INFINITY) == 0u,
          "P/I non-finite values must encode as zero");

    CHECK(fc_msp_pid_encode_d_u8(0.0f) == 0u &&
          fc_msp_pid_encode_d_u8(0.255f) == 255u,
          "D mapping boundaries");
    CHECK(fc_msp_pid_encode_d_u8(0.256f) == 255u,
          "D display must saturate above U8");
    CHECK(fc_msp_pid_encode_d_u8(NAN) == 0u &&
          fc_msp_pid_encode_d_u8(INFINITY) == 0u,
          "D non-finite values must encode as zero");

    CHECK(FC_MSP_PID_D_SCALE == 1000.0f && FC_PID_D_STEP == 0.001f,
          "MSP D wire scale must remain aligned with internal 0.001 resolution");
}


static void test_msp2_runtime_config_audit(void)
{
    msp_parser_init(&parser);
    publish(false, 0u);
    latest_snapshot.pid_legacy[0] = 150u;
    latest_snapshot.pid_legacy[1] = 95u;
    latest_snapshot.pid_legacy[2] = 40u;
    latest_snapshot.pid_ff_gain_milli[0] = 250u;
    latest_snapshot.pid_ff_limit[0] = 200u;
    latest_snapshot.pid_iterm_relax_rate_dhz[0] = 50u;
    latest_snapshot.pid_iterm_relax_mask = 0x03u;
    latest_snapshot.rc_base_rate_dps = 200u;
    latest_snapshot.rc_rate_percent = 100u;
    latest_snapshot.rc_expo_percent = 20u;
    latest_snapshot.rc_super_rate_percent[0] = 70u;
    latest_snapshot.dynamic_notch_active_mask = 0x05u;
    latest_snapshot.dynamic_notch_candidate_dhz[0] = 1734u;
    latest_snapshot.dynamic_notch_center_dhz[0] = 1700u;

    CHECK(request_v2(0xF00Eu, NULL, 0u), "CONFIG_AUDIT sin respuesta");
    CHECK(host_tx[2] == '>', "CONFIG_AUDIT debe responder sin error");
    CHECK(host_tx[6] == 110u && host_tx[7] == 0u,
          "CONFIG_AUDIT debe tener 110 bytes, len=%u", host_tx[6]);
    const uint8_t *p = &host_tx[8];
    CHECK(p[0] == 1u && (p[1] & 1u) != 0u && (p[1] & 2u) == 0u,
          "CONFIG_AUDIT schema/flags");
    CHECK(p[2] == 150u && p[3] == 95u && p[4] == 40u,
          "CONFIG_AUDIT PID legacy");
    CHECK(p[11] == 250u && p[12] == 0u && p[17] == 200u,
          "CONFIG_AUDIT FF gain/cap");
    CHECK(p[23] == 0x03u && p[24] == 50u,
          "CONFIG_AUDIT I-term Relax");
    CHECK(p[37] == 200u && p[39] == 100u && p[40] == 20u &&
          p[41] == 70u, "CONFIG_AUDIT rates");
    CHECK(p[44 + 24] == 0u && p[44 + 25] == 1u,
          "CONFIG_AUDIT gyro filter types");
    CHECK(p[93] == 1u && p[94] == 0x05u &&
          p[95] == 1u && p[96] == (uint8_t)1734u &&
          p[97] == (uint8_t)(1734u >> 8),
          "CONFIG_AUDIT dynamic notch status");
}

static void test_sensor_config_and_board_alignment(void)
{
    uint8_t len = 0u;
    bool error = false;

    /* No advertise a configured accelerometer before silicon detection. */
    publish(false, 0u);
    CHECK(request_v1(96u, NULL, 0u), "SENSOR_CONFIG sin respuesta");
    const uint8_t *sensor = reply_v1(96u, &len, &error);
    CHECK(!error && len == 6u, "SENSOR_CONFIG len=%u err=%d", len, error);
    if (!error && len == 6u) {
        CHECK(sensor[0] == 1u, "ACC_NONE sin IMU detectada, recibido %u", sensor[0]);
        CHECK(sensor[1] == 1u, "BARO_NONE debe ser 1, recibido %u", sensor[1]);
        CHECK(sensor[2] == 1u, "MAG_NONE debe ser 1, recibido %u", sensor[2]);
        CHECK(sensor[3] == 0u && sensor[4] == 0u,
              "RANGEFINDER/OPTICALFLOW_NONE deben ser 0");
        CHECK(sensor[5] == 1u, "PITOT_NONE debe ser 1, recibido %u", sensor[5]);
    }

    CHECK(request_v1(126u, NULL, 0u), "SENSOR_ALIGNMENT sin respuesta");
    const uint8_t *sensor_alignment = reply_v1(126u, &len, &error);
    CHECK(!error && len == 11u, "SENSOR_ALIGNMENT len=%u err=%d", len, error);
    if (!error && len == 11u) {
        CHECK(sensor_alignment[0] == 8u && sensor_alignment[1] == 8u,
              "gyro/ACC alignment debe ser CW270_DEG_FLIP");
        CHECK(sensor_alignment[2] == 0u,
              "mag alignment debe permanecer neutral sin magnetómetro");
        CHECK(sensor_alignment[3] == 1u && sensor_alignment[4] == 1u,
              "gyro detectado y enabled mask deben indicar un gyro");
        for (uint8_t i = 5u; i < 11u; ++i)
            CHECK(sensor_alignment[i] == 0u,
                  "offset MAG[%u] debe ser cero", (unsigned)(i - 5u));
    }

    const uint8_t fixed_sensor_alignment[10] = {
        8u, 8u, 0u, 1u, 0u, 0u, 0u, 0u, 0u, 0u
    };
    CHECK(request_v1(220u, fixed_sensor_alignment, sizeof(fixed_sensor_alignment)),
          "SET_SENSOR_ALIGNMENT unchanged sin respuesta");
    CHECK(host_tx[2] == '>', "SET_SENSOR_ALIGNMENT debe aceptar alineación fija");
    uint8_t changed_sensor_alignment[10];
    memcpy(changed_sensor_alignment, fixed_sensor_alignment,
           sizeof(changed_sensor_alignment));
    changed_sensor_alignment[0] = 0u;
    CHECK(request_v1(220u, changed_sensor_alignment, sizeof(changed_sensor_alignment)),
          "SET_SENSOR_ALIGNMENT changed sin respuesta");
    CHECK(host_tx[2] == '!', "SET_SENSOR_ALIGNMENT no debe aceptar alineación no aplicada");
    const uint8_t neutral_acc_trim[4] = { 0u, 0u, 0u, 0u };
    CHECK(request_v1(239u, neutral_acc_trim, sizeof(neutral_acc_trim)),
          "SET_ACC_TRIM neutral sin respuesta");
    CHECK(host_tx[2] == '>', "SET_ACC_TRIM debe aceptar trim neutral");
    const uint8_t nonzero_acc_trim[4] = { 1u, 0u, 0u, 0u };
    CHECK(request_v1(239u, nonzero_acc_trim, sizeof(nonzero_acc_trim)),
          "SET_ACC_TRIM no neutral sin respuesta");
    CHECK(host_tx[2] == '!', "SET_ACC_TRIM no debe ACK trim no aplicado");

    publish(false, 0u);
    latest_snapshot.imu_detected = true;
    latest_snapshot.imu_who_am_i = 0x70u;
    CHECK(request_v1(96u, NULL, 0u), "SENSOR_CONFIG MPU6500 sin respuesta");
    sensor = reply_v1(96u, &len, &error);
    CHECK(!error && len == 6u && sensor[0] == 4u,
          "SENSOR_CONFIG debe identificar ACC_MPU6500");

    const uint8_t fixed_sensor_config[6] = { 4u, 1u, 1u, 0u, 0u, 1u };
    CHECK(request_v1(97u, fixed_sensor_config, sizeof(fixed_sensor_config)),
          "SET_SENSOR_CONFIG unchanged sin respuesta");
    CHECK(host_tx[2] == '>', "SET_SENSOR_CONFIG debe aceptar hardware sin cambios");
    uint8_t changed_sensor_config[6];
    memcpy(changed_sensor_config, fixed_sensor_config, sizeof(changed_sensor_config));
    changed_sensor_config[0] = 5u;
    CHECK(request_v1(97u, changed_sensor_config, sizeof(changed_sensor_config)),
          "SET_SENSOR_CONFIG changed sin respuesta");
    CHECK(host_tx[2] == '!', "SET_SENSOR_CONFIG no debe fingir cambio de hardware");

    CHECK(request_v2(0x300Au, NULL, 0u), "SENSOR_CONFIG_ACTIVE sin respuesta");
    CHECK(host_tx[2] == '>' && host_tx[6] == 7u &&
          host_tx[8] == 5u && host_tx[9] == 4u &&
          host_tx[10] == 0xFFu && host_tx[11] == 0xFFu &&
          host_tx[12] == 0xFFu && host_tx[13] == 0xFFu &&
          host_tx[14] == 0xFFu,
          "SENSOR_CONFIG_ACTIVE MPU6500/ausentes");
    CHECK(request_v2(0x300Du, NULL, 0u), "GYRO_SENSOR_ACTIVE sin respuesta");
    CHECK(host_tx[2] == '>' && host_tx[6] == 2u &&
          host_tx[8] == 1u && host_tx[9] == 5u,
          "GYRO_SENSOR_ACTIVE debe informar un MPU6500");

    /* MPU9250 and MPU9255 must be consistent across legacy and MSP2 replies. */
    for (uint8_t who = 0u; who < 2u; ++who) {
        latest_snapshot.imu_who_am_i = who == 0u ? 0x71u : 0x73u;
        CHECK(request_v1(96u, NULL, 0u), "SENSOR_CONFIG MPU925x sin respuesta");
        sensor = reply_v1(96u, &len, &error);
        CHECK(!error && len == 6u && sensor[0] == 5u,
              "SENSOR_CONFIG debe identificar ACC_MPU9250 para WHO_AM_I=0x%02X",
              latest_snapshot.imu_who_am_i);
        const uint8_t mpu925x_config[6] = { 5u, 1u, 1u, 0u, 0u, 1u };
        CHECK(request_v1(97u, mpu925x_config, sizeof(mpu925x_config)),
              "SET_SENSOR_CONFIG MPU925x sin respuesta");
        CHECK(host_tx[2] == '>',
              "SET_SENSOR_CONFIG debe aceptar la identidad MPU925x reportada");
        CHECK(request_v2(0x300Au, NULL, 0u), "SENSOR_CONFIG_ACTIVE MPU925x sin respuesta");
        CHECK(host_tx[2] == '>' && host_tx[6] == 7u &&
              host_tx[8] == 6u && host_tx[9] == 5u,
              "SENSOR_CONFIG_ACTIVE debe coincidir con MPU9250/9255");
        CHECK(request_v2(0x300Du, NULL, 0u), "GYRO_SENSOR_ACTIVE MPU925x sin respuesta");
        CHECK(host_tx[2] == '>' && host_tx[6] == 2u &&
              host_tx[8] == 1u && host_tx[9] == 6u,
              "GYRO_SENSOR_ACTIVE debe identificar MPU9250/9255");
    }
    latest_snapshot.imu_who_am_i = 0x00u;
    CHECK(request_v1(96u, NULL, 0u), "SENSOR_CONFIG IMU desconocida sin respuesta");
    sensor = reply_v1(96u, &len, &error);
    CHECK(!error && len == 6u && sensor[0] == 1u,
          "IMU desconocida no debe anunciar un ACC compatible");
    CHECK(request_v1(38u, NULL, 0u), "BOARD_ALIGNMENT_CONFIG sin respuesta");
    const uint8_t *alignment = reply_v1(38u, &len, &error);
    CHECK(!error && len == 6u, "BOARD_ALIGNMENT_CONFIG len=%u err=%d", len, error);
    if (!error && len == 6u) {
        CHECK(alignment[0] == 0u && alignment[1] == 0u &&
              alignment[2] == 0u && alignment[3] == 0u &&
              alignment[4] == 0u && alignment[5] == 0u,
              "alineamiento inicial debe ser cero");
    }

    const uint8_t set_alignment[6] = {
        90u, 0u,       /* roll = 90 */
        0xA6u, 0xFFu,  /* pitch = -90 */
        45u, 0u        /* yaw = 45 */
    };
    CHECK(request_v1(39u, set_alignment, sizeof(set_alignment)),
          "SET_BOARD_ALIGNMENT_CONFIG sin respuesta");
    (void)reply_v1(39u, &len, &error);
    CHECK(!error && len == 0u, "SET_BOARD_ALIGNMENT_CONFIG debe ACK");

    int16_t applied[3] = {0};
    CHECK(msp_usb_take_board_alignment(applied), "board alignment mailbox vacio");
    CHECK(applied[0] == 90 && applied[1] == -90 && applied[2] == 45,
          "mailbox board alignment: %d/%d/%d",
          applied[0], applied[1], applied[2]);
    CHECK(!msp_usb_take_board_alignment(applied),
          "board alignment mailbox debe consumirse una sola vez");

    /* Core 1 must not expose the candidate before Core 0 applies it. */
    CHECK(request_v1(38u, NULL, 0u), "BOARD_ALIGNMENT_CONFIG pending readback sin respuesta");
    alignment = reply_v1(38u, &len, &error);
    CHECK(!error && len == 6u &&
          alignment[0] == 0u && alignment[1] == 0u &&
          alignment[2] == 0u && alignment[3] == 0u &&
          alignment[4] == 0u && alignment[5] == 0u,
          "readback adelantado antes de confirmar Core 0");

    msp_usb_complete_board_alignment(true);
    msp_usb_service_board_alignment_result();
    CHECK(request_v1(38u, NULL, 0u), "BOARD_ALIGNMENT_CONFIG readback sin respuesta");
    alignment = reply_v1(38u, &len, &error);
    CHECK(!error && len == 6u && alignment[0] == 90u && alignment[1] == 0u &&
          alignment[2] == 0xA6u && alignment[3] == 0xFFu &&
          alignment[4] == 45u && alignment[5] == 0u,
          "BOARD_ALIGNMENT_CONFIG readback no coincide tras aplicar");

    /* A failed Core-0 apply must preserve the last confirmed readback. */
    const uint8_t second_alignment[6] = { 10u, 0u, 20u, 0u, 30u, 0u };
    CHECK(request_v1(39u, second_alignment, sizeof(second_alignment)),
          "segunda solicitud SET_BOARD_ALIGNMENT_CONFIG sin respuesta");
    (void)reply_v1(39u, &len, &error);
    CHECK(!error, "segunda solicitud de alineación rechazada inesperadamente");
    CHECK(msp_usb_take_board_alignment(applied),
          "segunda solicitud no llegó al mailbox");
    msp_usb_complete_board_alignment(false);
    msp_usb_service_board_alignment_result();
    CHECK(request_v1(38u, NULL, 0u), "readback tras fallo sin respuesta");
    alignment = reply_v1(38u, &len, &error);
    CHECK(!error && len == 6u && alignment[0] == 90u && alignment[2] == 0xA6u &&
          alignment[3] == 0xFFu && alignment[4] == 45u,
          "un fallo de aplicación modificó el readback confirmado");

    publish(true, 0u);
    const uint8_t rejected[6] = { 0u, 0u, 0u, 0u, 0u, 0u };
    CHECK(request_v1(39u, rejected, sizeof(rejected)),
          "SET_BOARD_ALIGNMENT_CONFIG armado sin respuesta de error");
    (void)reply_v1(39u, &len, &error);
    CHECK(error, "SET_BOARD_ALIGNMENT_CONFIG debe rechazarse armado");
}

static void test_msp2_common_serial_config(void)
{
    msp_parser_init(&parser);
    CHECK(request_v2(0x1009u, NULL, 0u),
          "MSP2_COMMON_SERIAL_CONFIG sin respuesta");
    CHECK(host_tx[2] == '>', "MSP2_COMMON_SERIAL_CONFIG rechazado");
    CHECK(host_tx[6] == 19u && host_tx[7] == 0u,
          "COMMON_SERIAL_CONFIG debe tener 19 bytes, len=%u",
          (unsigned)(host_tx[6] | ((uint16_t)host_tx[7] << 8)));
    if (host_tx[6] == 19u && host_tx[7] == 0u) {
        const uint8_t *p = &host_tx[8];
        CHECK(p[0] == 2u, "COMMON_SERIAL_CONFIG debe enumerar dos puertos");
        CHECK(p[1] == 20u, "COMMON_SERIAL_CONFIG primer puerto debe ser USB VCP");
        CHECK(p[10] == 50u, "COMMON_SERIAL_CONFIG segundo puerto debe ser UART0 (ID 50)");
        for (uint8_t i = 0u; i < 19u; ++i) {
            if (i == 0u || i == 1u || i == 10u) continue;
            CHECK(p[i] == 0u,
                  "COMMON_SERIAL_CONFIG byte reservado/máscara/baud[%u] debe ser cero",
                  i);
        }
    }
}

static void test_cli_rx_uart_readback(void)
{
    static const char command[] = "get rx_uart";
    static const char expected[] = "rx_uart = UART0\r\n";
    /* Exercise the actual MSP2 CLI transport used by Betaflight App. */
    msp_parser_init(&parser);
    CHECK(request_v2(0x3012u, (const uint8_t *)command,
                     (uint16_t)(sizeof(command) - 1u)),
          "MSP2_CLI_COMMAND get rx_uart sin respuesta");
    CHECK(host_tx[2] == '>', "MSP2_CLI_COMMAND get rx_uart rechazado");
    CHECK(host_tx[6] == (uint8_t)(sizeof(expected) + 2u) &&
          host_tx[7] == 0u, "MSP2_CLI_COMMAND payload length incorrecto");
    CHECK(host_tx[8] == (uint8_t)(sizeof(expected) - 1u) &&
          host_tx[9] == 0u && host_tx[10] == 0u &&
          host_tx_len == 9u + 3u + sizeof(expected) - 1u,
          "MSP2_CLI_COMMAND response header incorrecto");
    CHECK(memcmp(&host_tx[11], expected, sizeof(expected) - 1u) == 0,
          "MSP2_CLI_COMMAND get rx_uart debe informar UART0");

    /* Betaflight App 2026.12 requires the separate peripherals inventory. */
    static const char inventory_command[] = "peripherals";
    static const char expected_inventory[] =
        "serial VCP: msp_1*\r\n"
        "serial UART0: rx*\r\n";
    msp_parser_init(&parser);
    CHECK(request_v2(0x3012u, (const uint8_t *)inventory_command,
                     (uint16_t)(sizeof(inventory_command) - 1u)),
          "MSP2_CLI_COMMAND peripherals sin respuesta");
    CHECK(host_tx[2] == '>', "MSP2_CLI_COMMAND peripherals rechazado");
    CHECK(host_tx[8] == (uint8_t)(sizeof(expected_inventory) - 1u) &&
          host_tx[9] == 0u && host_tx[10] == 0u,
          "peripherals payload header incorrecto");
    CHECK(host_tx_len == 9u + 3u + sizeof(expected_inventory) - 1u &&
          memcmp(&host_tx[11], expected_inventory, sizeof(expected_inventory) - 1u) == 0,
          "peripherals debe enumerar VCP/MSP y UART0/CRSF en formato App");

    /* Keep the legacy interactive CLI covered as a separate path. */
    host_tx_len = 0u;
    memcpy(usb_cli_line, command, sizeof(command));
    usb_cli_line_length = (uint8_t)(sizeof(command) - 1u);
    usb_cli_execute_line();
    CHECK(host_tx_len == sizeof(expected) - 1u + 2u &&
          memcmp(host_tx, expected, sizeof(expected) - 1u) == 0,
          "legacy CLI get rx_uart debe informar UART0");
}

int main(void)
{
    test_cli_rx_uart_readback();
    test_msp2_common_serial_config();
    test_msp_pid_coefficient_mapping();
    test_msp2_runtime_config_audit();
    test_parser_basic();
    test_sensor_config_and_board_alignment();
    test_parser_resync();
    test_anti_gravity_limits();
    test_tuning_mailbox_completion();
    test_anti_gravity_setter();
    test_arming_flags();
    test_prearm_equivalence();
    test_rx_configuration();
    test_battery_configuration();
    test_analog_rssi();
    test_rc_tuning();
    test_set_rc_tuning_limits();
    test_msp_set_pid();
    test_pid_tuning_read_commands();
    test_msp2_pid_tuning_setter();
    test_msp2_filter_config_setter();
    test_msp_set_filter_config_standard();
    test_msp_set_pid_advanced();
    test_msp_set_motor();
    if (failures == 0) { printf("OK: todas las pruebas pasaron\n"); return 0; }
    printf("%d fallo(s)\n", failures);
    return 1;
}
