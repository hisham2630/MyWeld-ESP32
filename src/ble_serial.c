/**
 * BLE Serial Module — Binary Protocol V2 Implementation
 *
 * Replaces the old text-based protocol with a structured binary format.
 * Packet format: [SYNC=0xAA] [TYPE] [LEN] [PAYLOAD...] [CRC]
 *
 * Changes from V1:
 *   - STATUS notifications now send 32-byte binary packets (was ~80 byte text)
 *   - PARAMS characteristic accepts binary PARAMS_WRITE packets
 *   - CMD characteristic accepts binary CMD packets with sub-commands
 *   - ACK/NAK responses for every write operation
 *   - CRC validation on all incoming packets
 *
 * Safety: BLE cannot trigger a normal weld — physical START / AUTO contact required.
 * Debug diagnosis: authenticated CMD may enable continuous-pulse / MOSFET-hold.
 */

#include "ble_serial.h"
#include "ble_protocol.h"
#include "hw_descriptor.h"
#include "ota.h"
#include "settings.h"
#include "welding.h"
#include "audio.h"
#include "boot_audio.h"
#include "ui.h"
#include "esp_timer.h"
#include "status_led.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_nimble_hci.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

static const char *TAG = "BLE";

static bool     s_connected     = false;
static bool     s_authenticated = false;  // Reset on every disconnect
static uint16_t s_conn_handle = 0;
static uint16_t s_status_attr_handle = 0;
static uint16_t s_ota_attr_handle = 0;   // OTA characteristic notify handle

// ── PIN lockout state ───────────────────────────────────────────────────────
static uint8_t  s_failed_attempts  = 0;   // Consecutive wrong PIN count
static TickType_t s_lockout_start  = 0;   // Tick when lockout began (0 = inactive)

#define PAIRING_PROMPT_DELAY_US 1500000ULL  // 1.5s — skip if auto-auth succeeds first

static esp_timer_handle_t s_pairing_timer = NULL;

static void pairing_timer_cb(void *arg)
{
    (void)arg;
    if (s_connected && !s_authenticated) {
        audio_play_pairing();
    }
}

static void pairing_timer_stop(void)
{
    if (s_pairing_timer) {
        esp_timer_stop(s_pairing_timer);
    }
}

static void pairing_timer_start(void)
{
    if (!s_pairing_timer || s_authenticated) {
        return;
    }
    pairing_timer_stop();
    esp_timer_start_once(s_pairing_timer, PAIRING_PROMPT_DELAY_US);
}

static uint8_t lockout_remaining_sec(void)
{
    if (s_lockout_start == 0) return 0;
    TickType_t elapsed = xTaskGetTickCount() - s_lockout_start;
    uint32_t elapsed_sec = elapsed / configTICK_RATE_HZ;
    if (elapsed_sec >= BLE_AUTH_LOCKOUT_SEC) {
        s_lockout_start = 0;   // Lockout expired
        s_failed_attempts = 0;
        return 0;
    }
    return (uint8_t)(BLE_AUTH_LOCKOUT_SEC - elapsed_sec);
}

// ── OTA chunk queue: decouple flash writes from BLE callback ────────────────
// The BLE callback copies incoming chunk data here and returns immediately.
// A background FreeRTOS task drains the queue and calls ota_write_chunk.
#define OTA_Q_DEPTH     32        // Queue depth (32 × 256 = 8 KB RAM)
#define OTA_Q_DATA_MAX  244       // Max data per chunk (240 + padding)
#define OTA_Q_SEQ_BEGIN 0xFFFF    // Sentinel: flush task should call ota_begin()

typedef struct {
    uint16_t seq;
    uint16_t data_len;
    uint8_t  data[OTA_Q_DATA_MAX];
} ota_q_item_t;

static QueueHandle_t      s_ota_queue  = NULL;
static TaskHandle_t       s_ota_task   = NULL;

// Staging area for OTA_BEGIN payload — written by BLE callback, read by flush task
static ble_ota_begin_t    s_ota_begin_payload;

// Forward declarations
static int gap_event_cb(struct ble_gap_event *event, void *arg);
static void ota_queue_reset(void);

// ============================================================================
// UUIDs (same as V1 — no change needed)
// ============================================================================
//
// NimBLE BLE_UUID128_INIT() stores bytes in little-endian (LSB-first) order.
// UUID string: 00001234-0000-1000-8000-00805F9B34FB
// As 16 bytes (BE): 00 00 12 34  00 00  10 00  80 00  00 80 5F 9B 34 FB
// Fully reversed:   FB 34 9B 5F  80 00  00 80  00 10  00 00 34 12 00 00
//
static const ble_uuid128_t svc_uuid =
    BLE_UUID128_INIT(0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                     0x00, 0x10, 0x00, 0x00, 0x34, 0x12, 0x00, 0x00);

static const ble_uuid128_t chr_params_uuid =
    BLE_UUID128_INIT(0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                     0x00, 0x10, 0x00, 0x00, 0x35, 0x12, 0x00, 0x00);

static const ble_uuid128_t chr_status_uuid =
    BLE_UUID128_INIT(0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                     0x00, 0x10, 0x00, 0x00, 0x36, 0x12, 0x00, 0x00);

static const ble_uuid128_t chr_cmd_uuid =
    BLE_UUID128_INIT(0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                     0x00, 0x10, 0x00, 0x00, 0x37, 0x12, 0x00, 0x00);

static const ble_uuid128_t chr_ota_uuid =
    BLE_UUID128_INIT(0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                     0x00, 0x10, 0x00, 0x00, 0x38, 0x12, 0x00, 0x00);

// ============================================================================
// Helper: map firmware weld_state_t → protocol state byte
// ============================================================================

static uint8_t map_weld_state(weld_state_t state)
{
    switch (state) {
        case WELD_STATE_IDLE:      return 0; // IDLE
        case WELD_STATE_ARMED:     return 1; // READY (armed = ready to fire)
        case WELD_STATE_PRE_FIRE:  return 2; // CHARGING (pre-fire settling)
        case WELD_STATE_FIRING_P1:
        case WELD_STATE_PAUSE_1:
        case WELD_STATE_FIRING_P2:
        case WELD_STATE_PAUSE_2:
        case WELD_STATE_FIRING_P3:
        case WELD_STATE_PAUSE_3:
        case WELD_STATE_FIRING_P4: return 3; // FIRING
        case WELD_STATE_COOLDOWN:  return 4; // cooldown
        case WELD_STATE_BLOCKED:   return 5; // BLOCKED
        case WELD_STATE_ERROR:     return 6; // ERROR
        default:                   return 0;
    }
}

// ============================================================================
// Helper: compute charge percentage
// ============================================================================

static uint8_t compute_charge_percent(float voltage)
{
    return settings_get_charge_percent(voltage);
}

// ============================================================================
// Helper: send ACK notification
// ============================================================================

static void send_ack(uint8_t original_type)
{
    if (!s_connected || s_status_attr_handle == 0) return;

    uint8_t payload[2] = { original_type, 0x00 };
    uint8_t pkt[BLE_PROTO_HEADER_SIZE + 2 + BLE_PROTO_CRC_SIZE];
    int pkt_len = ble_proto_build_packet(pkt, BLE_MSG_ACK, payload, 2);

    struct os_mbuf *om = ble_hs_mbuf_from_flat(pkt, pkt_len);
    if (om) {
        ble_gatts_notify_custom(s_conn_handle, s_status_attr_handle, om);
    }
}

// ============================================================================
// Helper: send NAK notification
// ============================================================================

static void send_nak(uint8_t original_type, uint8_t error_code)
{
    if (!s_connected || s_status_attr_handle == 0) return;

    uint8_t payload[3] = { original_type, error_code, 0x00 };
    uint8_t pkt[BLE_PROTO_HEADER_SIZE + 3 + BLE_PROTO_CRC_SIZE];
    int pkt_len = ble_proto_build_packet(pkt, BLE_MSG_NAK, payload, 3);

    struct os_mbuf *om = ble_hs_mbuf_from_flat(pkt, pkt_len);
    if (om) {
        ble_gatts_notify_custom(s_conn_handle, s_status_attr_handle, om);
    }
}

// ============================================================================
// Helper: send OTA notification (via OTA characteristic)
// ============================================================================

static void send_ota_notify(uint8_t msg_type, const uint8_t *payload, uint8_t payload_len)
{
    if (!s_connected || s_ota_attr_handle == 0) return;

    uint8_t pkt[BLE_PROTO_HEADER_SIZE + 8 + BLE_PROTO_CRC_SIZE]; // max OTA response is small
    int pkt_len = ble_proto_build_packet(pkt, msg_type, payload, payload_len);

    struct os_mbuf *om = ble_hs_mbuf_from_flat(pkt, pkt_len);
    if (om) {
        ble_gatts_notify_custom(s_conn_handle, s_ota_attr_handle, om);
    }
}

// ============================================================================
// Helper: validate and extract a binary packet from raw BLE data
// Returns true if valid packet found, populates type/payload/payload_len
// ============================================================================

static bool validate_packet(const uint8_t *data, uint16_t data_len,
                            uint8_t *out_type, const uint8_t **out_payload,
                            uint8_t *out_payload_len)
{
    if (data_len < BLE_PROTO_HEADER_SIZE + BLE_PROTO_CRC_SIZE) return false;
    if (data[0] != BLE_PROTO_SYNC) return false;

    uint8_t type = data[1];
    uint8_t len  = data[2];

    if (data_len < (uint16_t)(BLE_PROTO_HEADER_SIZE + len + BLE_PROTO_CRC_SIZE)) return false;

    const uint8_t *payload = data + BLE_PROTO_HEADER_SIZE;
    uint8_t expected_crc = ble_proto_calc_crc(type, len, payload);
    uint8_t actual_crc   = data[BLE_PROTO_HEADER_SIZE + len];

    if (expected_crc != actual_crc) {
        ESP_LOGW(TAG, "CRC mismatch: expected 0x%02X, got 0x%02X", expected_crc, actual_crc);
        return false;
    }

    *out_type = type;
    *out_payload = payload;
    *out_payload_len = len;
    return true;
}

// ============================================================================
// Helper: build status packet payload from current state
// ============================================================================

static void build_status_payload(ble_status_packet_t *pkt)
{
    memset(pkt, 0, sizeof(*pkt));

    // Snapshot voltages under spinlock (written by ADC task on Core 1)
    weld_status_t ws = weld_status_snapshot();

    pkt->supercap_mv    = (uint16_t)(ws.supercap_voltage * 1000.0f);
    pkt->protection_mv  = (uint16_t)(ws.protection_voltage * 1000.0f);
    pkt->state          = map_weld_state(g_weld_state);
    pkt->charge_percent = compute_charge_percent(ws.supercap_voltage);
    pkt->auto_mode      = g_settings.auto_mode ? 1 : 0;
    pkt->active_preset  = g_settings.active_preset;
    pkt->session_welds  = g_settings.session_welds;
    pkt->total_welds    = g_settings.total_welds;
    pkt->ble_connected  = s_connected ? 1 : 0;
    pkt->sound_on       = g_settings.sound_on ? 1 : 0;
    pkt->theme          = g_settings.theme;
    pkt->error_code     = (g_weld_state == WELD_STATE_ERROR)   ? 0xFF :
                          (g_weld_state == WELD_STATE_BLOCKED) ? BLE_ERR_BUSY : 0;
    pkt->p1_x10         = (uint16_t)(g_settings.p1 * 10.0f);
    pkt->t_x10          = (uint16_t)(g_settings.t * 10.0f);
    pkt->p2_x10         = (uint16_t)(g_settings.p2 * 10.0f);
    pkt->p3_x10         = (uint16_t)(g_settings.p3 * 10.0f);
    pkt->p4_x10         = (uint16_t)(g_settings.p4 * 10.0f);
    pkt->s_x10          = (uint16_t)(g_settings.s_value * 10.0f);
    pkt->fw_major         = FW_VERSION_MAJOR;
    pkt->fw_minor         = FW_VERSION_MINOR;
    pkt->volume           = g_settings.volume;
    pkt->auth_lockout_sec = lockout_remaining_sec();

    // Debug / calibration: raw ADC values (reverse the cal_factor to get uncalibrated)
    float cal_v = g_settings.adc_cal_voltage;
    float cal_p = g_settings.adc_cal_protection;
    if (cal_v < 0.01f) cal_v = 1.0f;
    if (cal_p < 0.01f) cal_p = 1.0f;
    pkt->raw_supercap_mv    = (uint16_t)(ws.supercap_voltage / cal_v * 1000.0f);
    pkt->raw_protection_mv  = (uint16_t)(ws.protection_voltage / cal_p * 1000.0f);
    pkt->cal_factor_v_x1000 = (uint16_t)(cal_v * 1000.0f);
    pkt->cal_factor_p_x1000 = (uint16_t)(cal_p * 1000.0f);
    pkt->max_supercap_mv    = (uint16_t)(settings_get_max_voltage() * 1000.0f);
}

// ============================================================================
// PARAMS characteristic handler (READ → binary params, WRITE → binary params)
// ============================================================================

static int params_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        // Build a PARAMS_RESPONSE packet
        ble_params_packet_t params;
        memset(&params, 0, sizeof(params));
        params.p1_x10    = (uint16_t)(g_settings.p1 * 10.0f);
        params.t_x10     = (uint16_t)(g_settings.t * 10.0f);
        params.p2_x10    = (uint16_t)(g_settings.p2 * 10.0f);
        params.p3_x10    = (uint16_t)(g_settings.p3 * 10.0f);
        params.p4_x10    = (uint16_t)(g_settings.p4 * 10.0f);
        params.s_x10     = (uint16_t)(g_settings.s_value * 10.0f);
        params.auto_mode = g_settings.auto_mode ? 1 : 0;
        params.sound_on  = g_settings.sound_on ? 1 : 0;
        params.brightness = g_settings.brightness;
        params.volume    = g_settings.volume;
        params.theme     = g_settings.theme;
        strncpy(params.ble_name, g_settings.ble_name, sizeof(params.ble_name) - 1);

        uint8_t pkt[BLE_PROTO_HEADER_SIZE + sizeof(params) + BLE_PROTO_CRC_SIZE];
        int pkt_len = ble_proto_build_packet(pkt, BLE_MSG_PARAMS_RESPONSE,
                                              (const uint8_t *)&params, sizeof(params));
        os_mbuf_append(ctxt->om, pkt, pkt_len);
        return 0;
    }

    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint8_t buf[64];
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len >= sizeof(buf)) len = sizeof(buf) - 1;
        os_mbuf_copydata(ctxt->om, 0, len, buf);

        // Validate binary packet
        uint8_t msg_type;
        const uint8_t *payload;
        uint8_t payload_len;

        if (!validate_packet(buf, len, &msg_type, &payload, &payload_len)) {
            ESP_LOGW(TAG, "Invalid packet on PARAMS write (len=%d)", len);
            send_nak(BLE_MSG_PARAMS_WRITE, BLE_ERR_INVALID_RANGE);
            return 0;
        }

        if (msg_type != BLE_MSG_PARAMS_WRITE || payload_len < sizeof(ble_params_packet_t)) {
            ESP_LOGW(TAG, "Wrong type (0x%02X) or short payload (%d)", msg_type, payload_len);
            send_nak(BLE_MSG_PARAMS_WRITE, BLE_ERR_INVALID_RANGE);
            return 0;
        }

        // Decode parameters
        const ble_params_packet_t *p = (const ble_params_packet_t *)payload;

        float new_p1 = p->p1_x10 / 10.0f;
        float new_t  = p->t_x10  / 10.0f;
        float new_p2 = p->p2_x10 / 10.0f;
        float new_p3 = p->p3_x10 / 10.0f;
        float new_p4 = p->p4_x10 / 10.0f;
        float new_s  = p->s_x10  / 10.0f;

        // Validate ranges — P1 is always required
        // Use HW floor (PULSE_HW_MIN_MS) for BLE validation.
        if (new_p1 < PULSE_HW_MIN_MS || new_p1 > PULSE_MAX_MS) {
            ESP_LOGW(TAG, "P1 out of range: %.1f", new_p1);
            send_nak(BLE_MSG_PARAMS_WRITE, BLE_ERR_INVALID_RANGE);
            return 0;
        }
        // T can be 0 (single-pulse) or PAUSE_MIN..PAUSE_MAX
        if (new_t != 0.0f && (new_t < PAUSE_MIN_MS || new_t > PAUSE_MAX_MS)) {
            ESP_LOGW(TAG, "T out of range: %.1f", new_t);
            send_nak(BLE_MSG_PARAMS_WRITE, BLE_ERR_INVALID_RANGE);
            return 0;
        }
        // P2/P3/P4 can be 0 (disabled) or PULSE_MIN..PULSE_MAX
        if (new_p2 != 0.0f && (new_p2 < PULSE_HW_MIN_MS || new_p2 > PULSE_MAX_MS)) {
            send_nak(BLE_MSG_PARAMS_WRITE, BLE_ERR_INVALID_RANGE);
            return 0;
        }
        if (new_p3 != 0.0f && (new_p3 < PULSE_HW_MIN_MS || new_p3 > PULSE_MAX_MS)) {
            send_nak(BLE_MSG_PARAMS_WRITE, BLE_ERR_INVALID_RANGE);
            return 0;
        }
        if (new_p4 != 0.0f && (new_p4 < PULSE_HW_MIN_MS || new_p4 > PULSE_MAX_MS)) {
            send_nak(BLE_MSG_PARAMS_WRITE, BLE_ERR_INVALID_RANGE);
            return 0;
        }
        if (new_s < S_VALUE_MIN || new_s > S_VALUE_MAX) {
            send_nak(BLE_MSG_PARAMS_WRITE, BLE_ERR_INVALID_RANGE);
            return 0;
        }

        // Enforce P1 ≤ P2 rule: warm-up pulse must not exceed main pulse
        if (new_p2 > 0.0f && new_p1 > new_p2) {
            new_p1 = new_p2;
            ESP_LOGW(TAG, "P1 clamped to P2 (%.1f) — warm-up > main is invalid", new_p2);
        }

        // Reject parameter changes while firing
        if (g_weld_state >= WELD_STATE_FIRING_P1 &&
            g_weld_state <= WELD_STATE_FIRING_P4) {
            send_nak(BLE_MSG_PARAMS_WRITE, BLE_ERR_BUSY);
            return 0;
        }

        // Reject if not authenticated
        if (!s_authenticated) {
            send_nak(BLE_MSG_PARAMS_WRITE, BLE_ERR_AUTH_REQUIRED);
            return 0;
        }

        // Apply
        g_settings.p1        = new_p1;
        g_settings.t         = new_t;
        g_settings.p2        = new_p2;
        g_settings.p3        = new_p3;
        g_settings.p4        = new_p4;
        g_settings.s_value   = new_s;
        g_settings.auto_mode = p->auto_mode != 0;
        g_settings.sound_on  = p->sound_on != 0;
        g_settings.brightness = p->brightness;
        g_settings.volume    = p->volume;
        g_settings.theme     = p->theme;

        settings_sync_pulse_chain();

        // Apply volume and mute state to audio engine
        audio_set_muted(!g_settings.sound_on);
        audio_set_volume(g_settings.volume);

        // Play a tone so the user hears the new volume level
        audio_play_beep();

        // Update BLE name if changed
        if (p->ble_name[0] != '\0') {
            if (strncmp(g_settings.ble_name, p->ble_name, sizeof(p->ble_name)) != 0) {
                strncpy(g_settings.ble_name, p->ble_name, sizeof(g_settings.ble_name) - 1);
                g_settings.ble_name[sizeof(g_settings.ble_name) - 1] = '\0';

                // Update the GAP service name record
                ble_svc_gap_device_name_set(g_settings.ble_name);

                // Re-apply advertising data so scanners see the new name immediately
                // without requiring a device reboot.
                ble_gap_adv_stop();
                struct ble_hs_adv_fields fields = {0};
                fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
                fields.name = (uint8_t *)g_settings.ble_name;
                fields.name_len = strlen(g_settings.ble_name);
                fields.name_is_complete = 1;
                fields.uuids128 = (ble_uuid128_t[]) { svc_uuid };
                fields.num_uuids128 = 1;
                fields.uuids128_is_complete = 1;
                ble_gap_adv_set_fields(&fields);

                struct ble_gap_adv_params adv_params = {0};
                adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
                adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
                ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER,
                                  &adv_params, gap_event_cb, NULL);

                ESP_LOGI(TAG, "BLE device name updated to: '%s'", g_settings.ble_name);
            }
        }

        settings_save();
        ESP_LOGI(TAG, "Params updated: P1=%.1f T=%.1f P2=%.1f P3=%.1f P4=%.1f S=%.1f MODE=%s",
                 g_settings.p1, g_settings.t, g_settings.p2, g_settings.p3, g_settings.p4, g_settings.s_value,
                 g_settings.auto_mode ? "AUTO" : "MAN");

        // Refresh ESP32 UI labels — g_settings was updated from BLE
        ui_refresh_params();

        send_ack(BLE_MSG_PARAMS_WRITE);
        return 0;
    }

    return BLE_ATT_ERR_UNLIKELY;
}

// ============================================================================
// STATUS characteristic handler (READ/NOTIFY → binary status)
// ============================================================================

static int status_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        ble_status_packet_t status;
        build_status_payload(&status);

        uint8_t pkt[BLE_PROTO_HEADER_SIZE + sizeof(status) + BLE_PROTO_CRC_SIZE];
        int pkt_len = ble_proto_build_packet(pkt, BLE_MSG_STATUS,
                                              (const uint8_t *)&status, sizeof(status));
        os_mbuf_append(ctxt->om, pkt, pkt_len);
    }
    return 0;
}

// ============================================================================
// CMD characteristic handler (WRITE → binary commands)
// ============================================================================

static int cmd_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                         struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;

    uint8_t buf[256];
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len >= sizeof(buf)) len = sizeof(buf) - 1;
    os_mbuf_copydata(ctxt->om, 0, len, buf);

    // Validate binary packet
    uint8_t msg_type;
    const uint8_t *payload;
    uint8_t payload_len;

    if (!validate_packet(buf, len, &msg_type, &payload, &payload_len)) {
        ESP_LOGW(TAG, "Invalid CMD packet (len=%d)", len);
        send_nak(BLE_MSG_CMD, BLE_ERR_UNKNOWN_CMD);
        return 0;
    }

    if (msg_type == BLE_MSG_PRESET_LIST) {
        // Authentication required to read preset data
        if (!s_authenticated) {
            send_nak(BLE_MSG_PRESET_LIST, BLE_ERR_AUTH_REQUIRED);
            return 0;
        }
        // Send full preset data in 4 paged notifications (5 presets × 30 bytes each = 151b/page)
        uint8_t total_pages = BLE_MAX_PRESETS / BLE_PRESETS_PER_PAGE;
        for (uint8_t page = 0; page < total_pages; page++) {
            ble_preset_list_resp_t resp;
            memset(&resp, 0, sizeof(resp));
            resp.page_index = page;
            int base = page * BLE_PRESETS_PER_PAGE;
            for (int i = 0; i < BLE_PRESETS_PER_PAGE && (base + i) < MAX_PRESETS; i++) {
                const weld_preset_t *src = &g_settings.presets[base + i];
                strncpy(resp.entries[i].name, src->name, BLE_PRESET_NAME_LEN - 1);
                resp.entries[i].p1_x10 = (uint16_t)(src->p1 * 10.0f);
                resp.entries[i].t_x10  = (uint16_t)(src->t  * 10.0f);
                resp.entries[i].p2_x10 = (uint16_t)(src->p2 * 10.0f);
                resp.entries[i].p3_x10 = (uint16_t)(src->p3 * 10.0f);
                resp.entries[i].p4_x10 = (uint16_t)(src->p4 * 10.0f);
            }
            uint8_t pkt[BLE_PROTO_HEADER_SIZE + sizeof(resp) + BLE_PROTO_CRC_SIZE];
            int pkt_len = ble_proto_build_packet(pkt, BLE_MSG_PRESET_LIST_RESP,
                                                  (const uint8_t *)&resp, sizeof(resp));
            struct os_mbuf *om = ble_hs_mbuf_from_flat(pkt, pkt_len);
            if (om) {
                ble_gatts_notify_custom(s_conn_handle, s_status_attr_handle, om);
            }
        }
        ESP_LOGI(TAG, "Sent preset list (%d pages, %d presets total)", total_pages, BLE_MAX_PRESETS);
        return 0;
    }

    if (msg_type == BLE_MSG_VERSION) {
        // Version request — respond with version info + hardware variant
        ble_version_packet_t ver;
        memset(&ver, 0, sizeof(ver));
        ver.major = FW_VERSION_MAJOR;
        ver.minor = FW_VERSION_MINOR;
        ver.patch = FW_VERSION_PATCH;
        // Build date: extract YYMMDD from __DATE__ ("Feb 23 2026")
        snprintf(ver.build_date, sizeof(ver.build_date), "%d%02d%02d",
                 FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH);

        // Hardware variant fields (protocol V5+)
        ver.board_variant = HW_DESCRIPTOR.board_variant;
        ver.display_type  = HW_DESCRIPTOR.display_type;
        ver.audio_type    = HW_DESCRIPTOR.audio_type;
        ver.hw_compat_id  = HW_DESCRIPTOR.hw_compat_id;

        uint8_t pkt[BLE_PROTO_HEADER_SIZE + sizeof(ver) + BLE_PROTO_CRC_SIZE];
        int pkt_len = ble_proto_build_packet(pkt, BLE_MSG_VERSION_RESPONSE,
                                              (const uint8_t *)&ver, sizeof(ver));

        struct os_mbuf *om = ble_hs_mbuf_from_flat(pkt, pkt_len);
        if (om) {
            ble_gatts_notify_custom(s_conn_handle, s_status_attr_handle, om);
        }
        return 0;
    }

    if (msg_type != BLE_MSG_CMD || payload_len < 1) {
        send_nak(BLE_MSG_CMD, BLE_ERR_UNKNOWN_CMD);
        return 0;
    }

    uint8_t sub_cmd = payload[0];

    // BLE_CMD_AUTH is always allowed (even before authentication)
    if (sub_cmd == BLE_CMD_AUTH) {
        if (payload_len < 6) {
            send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
            return 0;
        }

        // Check lockout first
        uint8_t remaining = lockout_remaining_sec();
        if (remaining > 0) {
            ESP_LOGW(TAG, "Auth rejected — locked out for %d more seconds", remaining);
            send_nak(BLE_MSG_CMD, BLE_ERR_AUTH_LOCKED);
            return 0;
        }

        char pin[PIN_MAX_LEN];
        memset(pin, 0, sizeof(pin));
        memcpy(pin, &payload[1], PIN_MAX_LEN - 1);
        pin[PIN_MAX_LEN - 1] = '\0';

        if (settings_verify_pin(pin)) {
            s_authenticated = true;
            s_failed_attempts = 0;
            pairing_timer_stop();
            audio_play_connected();
            audio_play_ble_connect();
            ESP_LOGI(TAG, "BLE authenticated successfully");
            send_ack(BLE_MSG_CMD);
        } else {
            s_authenticated = false;
            s_failed_attempts++;
            ESP_LOGW(TAG, "BLE auth failed — wrong PIN (attempt %d/%d)",
                     s_failed_attempts, BLE_AUTH_MAX_ATTEMPTS);
            if (s_failed_attempts >= BLE_AUTH_MAX_ATTEMPTS) {
                pairing_timer_stop();
                s_lockout_start = xTaskGetTickCount();
                ESP_LOGW(TAG, "Too many failed attempts — locking out for %d seconds",
                         BLE_AUTH_LOCKOUT_SEC);
                send_nak(BLE_MSG_CMD, BLE_ERR_AUTH_LOCKED);
            } else {
                pairing_timer_stop();
                audio_play_pairing();
                send_nak(BLE_MSG_CMD, BLE_ERR_AUTH_FAILED);
            }
        }
        return 0;
    }

    // All other commands require authentication
    if (!s_authenticated) {
        ESP_LOGW(TAG, "CMD 0x%02X rejected — not authenticated", sub_cmd);
        send_nak(BLE_MSG_CMD, BLE_ERR_AUTH_REQUIRED);
        return 0;
    }

    switch (sub_cmd) {
        case BLE_CMD_LOAD_PRESET: {
            if (payload_len < 2) {
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_PRESET);
                return 0;
            }
            uint8_t idx = payload[1];
            if (idx == PRESET_USER_DEFINED) {
                settings_set_user_defined();
                ESP_LOGI(TAG, "Switched to User Defined mode via BLE");
                ui_refresh_params();
                send_ack(BLE_MSG_CMD);
                break;
            }
            if (idx >= MAX_PRESETS) {
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_PRESET);
                return 0;
            }
            settings_load_preset(idx);
            ESP_LOGI(TAG, "Loaded preset %d: '%s'", idx, g_settings.presets[idx].name);
            // Refresh ESP32 display immediately — don't wait for next UI cycle
            ui_refresh_params();
            send_ack(BLE_MSG_CMD);
            break;
        }

        case BLE_CMD_SAVE_PRESET: {
            // Payload: [sub_cmd(1), index(1), name[20], p1_x10(2), t_x10(2), p2_x10(2),
            //           p3_x10(2), p4_x10(2)] = 32 bytes
            if (payload_len < 32) {
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
                return 0;
            }
            uint8_t idx = payload[1];
            if (idx >= MAX_PRESETS) {
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_PRESET);
                return 0;
            }

            // Extract name (20 bytes, null-terminated)
            char name[PRESET_NAME_LEN];
            memset(name, 0, sizeof(name));
            memcpy(name, &payload[2], PRESET_NAME_LEN);
            name[PRESET_NAME_LEN - 1] = '\0';

            // Extract weld parameters (little-endian uint16 × 0.1)
            uint16_t p1_x10  = (uint16_t)(payload[22] | (payload[23] << 8));
            uint16_t t_x10   = (uint16_t)(payload[24] | (payload[25] << 8));
            uint16_t p2_x10  = (uint16_t)(payload[26] | (payload[27] << 8));
            uint16_t p3_x10  = (uint16_t)(payload[28] | (payload[29] << 8));
            uint16_t p4_x10  = (uint16_t)(payload[30] | (payload[31] << 8));

            float p1 = p1_x10 / 10.0f;
            float t  = t_x10  / 10.0f;
            float p2 = p2_x10 / 10.0f;
            float p3 = p3_x10 / 10.0f;
            float p4 = p4_x10 / 10.0f;

            // Auto-clamp to enforce constraints:
            // P1 ≤ P2, P3 ≤ P2, P4 ≤ P3, T = 0 or PAUSE_MIN–PAUSE_MAX
            if (p1 > p2) p1 = p2;
            if (p3 > p2) p3 = p2;
            if (p4 > p3) p4 = p3;
            t = settings_clamp_param(t, PAUSE_MIN_MS, PAUSE_MAX_MS, true);

            // Validate pulse ranges
            if (p1 < PULSE_HW_MIN_MS || p1 > PULSE_MAX_MS ||
                p2 < PULSE_HW_MIN_MS || p2 > PULSE_MAX_MS ||
                (p3 != 0.0f && (p3 < PULSE_HW_MIN_MS || p3 > PULSE_MAX_MS)) ||
                (p4 != 0.0f && (p4 < PULSE_HW_MIN_MS || p4 > PULSE_MAX_MS))) {
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
                return 0;
            }

            settings_save_preset(idx, name, p1, t, p2, p3, p4);
            ESP_LOGI(TAG, "Saved preset %d: '%s'", idx, name);
            send_ack(BLE_MSG_CMD);
            break;
        }

        case BLE_CMD_FACTORY_RESET:
            ESP_LOGW(TAG, "Factory reset requested via BLE");
            settings_factory_reset();
            send_ack(BLE_MSG_CMD);              // Notify app before reboot
            ui_trigger_reboot_countdown(true);   // 3-2-1 "Factory Reset" on screen, then esp_restart()
            break;

        case BLE_CMD_RESET_WELD_COUNTER: {
            if (payload_len < 2) {
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
                return 0;
            }
            uint8_t target = payload[1];
            if (target == 0 || target == 2) {
                g_settings.session_welds = 0;
            }
            if (target == 1 || target == 2) {
                g_settings.total_welds = 0;
            }
            settings_save_now();
            ESP_LOGI(TAG, "Weld counter reset (target=%d)", target);
            send_ack(BLE_MSG_CMD);
            break;
        }

        case BLE_CMD_CHANGE_PIN: {
            if (payload_len < 6) {
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
                return 0;
            }
            char new_pin[PIN_MAX_LEN];
            memset(new_pin, 0, sizeof(new_pin));
            memcpy(new_pin, &payload[1], PIN_MAX_LEN - 1);
            new_pin[PIN_MAX_LEN - 1] = '\0';
            // Validate: must be exactly 4 ASCII digits
            bool valid = true;
            for (int i = 0; i < 4; i++) {
                if (new_pin[i] < '0' || new_pin[i] > '9') { valid = false; break; }
            }
            if (!valid) {
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
                return 0;
            }
            settings_change_pin(new_pin);
            ESP_LOGI(TAG, "PIN changed via BLE");
            send_ack(BLE_MSG_CMD);
            break;
        }

        case BLE_CMD_CALIBRATE_ADC: {
            // Payload: [0x05, channel(1), ref_mv_lo(1), ref_mv_hi(1)]
            // channel: 0 = supercap ADC cal, 1 = protection ADC cal
            //          2 = max supercap voltage (ref_mv = target mV)
            if (payload_len < 4) {
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
                return 0;
            }

            uint8_t channel = payload[1];
            uint16_t ref_mv = (uint16_t)(payload[2] | (payload[3] << 8));
            float reference = (float)ref_mv / 1000.0f;

            if (channel == 2) {
                // --- Channel 2: Set max supercap voltage ---
                if (reference < SUPERCAP_V_MIN || reference > SUPERCAP_V_MAX) {
                    ESP_LOGW(TAG, "Max supercap voltage %.2fV out of range (%.1f–%.1f)",
                             reference, SUPERCAP_V_MIN, SUPERCAP_V_MAX);
                    send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
                    return 0;
                }
                g_settings.max_supercap_voltage = reference;
                calibration_save();
                ESP_LOGI(TAG, "Max supercap voltage set to %.2fV via BLE", reference);
                send_ack(BLE_MSG_CMD);
                break;
            }

            // --- Channel 0/1: ADC calibration ---
            if (channel > 1 || reference < 0.1f || reference > 30.0f) {
                ESP_LOGW(TAG, "Calibrate ADC: invalid channel=%d ref=%.2fV", channel, reference);
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
                return 0;
            }

            // Get current reading and reverse existing cal_factor to find uncalibrated value
            weld_status_t ws = weld_status_snapshot();
            float uncal;
            if (channel == 0) {
                float current_cal = g_settings.adc_cal_voltage;
                if (current_cal < 0.01f) current_cal = 1.0f;
                uncal = ws.supercap_voltage / current_cal;
            } else {
                float current_cal = g_settings.adc_cal_protection;
                if (current_cal < 0.01f) current_cal = 1.0f;
                uncal = ws.protection_voltage / current_cal;
            }

            if (uncal < 0.01f) {
                ESP_LOGW(TAG, "Calibrate ADC: uncalibrated reading too low (%.3f), no signal?", uncal);
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
                return 0;
            }

            float new_factor = reference / uncal;

            // Sanity check: factor should be close to 1.0
            if (new_factor < 0.5f || new_factor > 2.0f) {
                ESP_LOGW(TAG, "Calibrate ADC: factor %.3f out of range (0.5–2.0)", new_factor);
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
                return 0;
            }

            if (channel == 0) {
                g_settings.adc_cal_voltage = new_factor;
                ESP_LOGI(TAG, "ADC cal voltage: ref=%.2fV uncal=%.2fV factor=%.4f",
                         reference, uncal, new_factor);
            } else {
                g_settings.adc_cal_protection = new_factor;
                ESP_LOGI(TAG, "ADC cal protection: ref=%.2fV uncal=%.2fV factor=%.4f",
                         reference, uncal, new_factor);
            }

            calibration_save();
            send_ack(BLE_MSG_CMD);
            break;
        }

        case BLE_CMD_REBOOT: {
            ESP_LOGI(TAG, "Reboot requested via BLE");
            send_ack(BLE_MSG_CMD);
            ui_trigger_reboot_countdown(false);  // 3-2-1 "Rebooting" on screen, then esp_restart()
            break;
        }

        case BLE_CMD_CONTINUOUS_PULSE: {
            // Payload: [0x09, enable(0|1)]
            if (payload_len < 2) {
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
                return 0;
            }
            bool enable = (payload[1] != 0);
            if (enable && ota_is_active()) {
                send_nak(BLE_MSG_CMD, BLE_ERR_BUSY);
                return 0;
            }
            welding_set_continuous_pulse(enable);
            ESP_LOGI(TAG, "BLE continuous pulse → %s", enable ? "ON" : "OFF");
            send_ack(BLE_MSG_CMD);
            break;
        }

        case BLE_CMD_MOSFET_HOLD: {
            // Payload: [0x0A, enable(0|1)]
            if (payload_len < 2) {
                send_nak(BLE_MSG_CMD, BLE_ERR_INVALID_RANGE);
                return 0;
            }
            bool enable = (payload[1] != 0);
            if (enable && ota_is_active()) {
                send_nak(BLE_MSG_CMD, BLE_ERR_BUSY);
                return 0;
            }
            welding_set_mosfet_hold(enable);
            ESP_LOGI(TAG, "BLE MOSFET hold → %s", enable ? "ON" : "OFF");
            send_ack(BLE_MSG_CMD);
            break;
        }

        default:
            ESP_LOGW(TAG, "Unknown CMD sub-command: 0x%02X", sub_cmd);
            send_nak(BLE_MSG_CMD, BLE_ERR_UNKNOWN_CMD);
            break;
    }

    return 0;
}

// ============================================================================
// OTA characteristic handler (WRITE → OTA commands, NOTIFY → OTA status)
// ============================================================================

static int ota_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                         struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;

    uint8_t buf[256];
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len >= sizeof(buf)) len = sizeof(buf) - 1;
    os_mbuf_copydata(ctxt->om, 0, len, buf);

    // Validate binary packet
    uint8_t msg_type;
    const uint8_t *payload;
    uint8_t payload_len;

    if (!validate_packet(buf, len, &msg_type, &payload, &payload_len)) {
        ESP_LOGW(TAG, "Invalid OTA packet (len=%d)", len);
        return 0;
    }

    switch (msg_type) {

        case BLE_MSG_OTA_BEGIN: {
            // Require PIN authentication
            if (!s_authenticated) {
                ESP_LOGW(TAG, "OTA rejected — not authenticated");
                ble_ota_ack_t ack = { .status = BLE_OTA_STATUS_AUTH_REQ, .progress = 0, .seq = 0 };
                send_ota_notify(BLE_MSG_OTA_ACK, (const uint8_t *)&ack, sizeof(ack));
                return 0;
            }

            if (payload_len < sizeof(ble_ota_begin_t)) {
                ESP_LOGW(TAG, "OTA_BEGIN too short: %d", payload_len);
                ble_ota_ack_t ack = { .status = BLE_OTA_STATUS_FLASH_ERR, .progress = 0, .seq = 0 };
                send_ota_notify(BLE_MSG_OTA_ACK, (const uint8_t *)&ack, sizeof(ack));
                return 0;
            }

            // Early hw_compat_id check — reject BEFORE queuing for flash task.
            // The background ota_begin() has the same check as defense-in-depth.
            {
                const ble_ota_begin_t *begin = (const ble_ota_begin_t *)payload;
                if (begin->hw_compat_id != 0 &&
                    begin->hw_compat_id != HW_DESCRIPTOR.hw_compat_id) {
                    ESP_LOGE(TAG, "OTA rejected: HW mismatch (incoming=0x%08lx device=0x%08lx)",
                             (unsigned long)begin->hw_compat_id,
                             (unsigned long)HW_DESCRIPTOR.hw_compat_id);
                    ble_ota_ack_t ack = { .status = BLE_OTA_STATUS_HW_MISMATCH, .progress = 0, .seq = 0 };
                    send_ota_notify(BLE_MSG_OTA_ACK, (const uint8_t *)&ack, sizeof(ack));
                    return 0;
                }
            }

            // Recover from a leftover session so retry works (previous failed/cancelled OTA)
            if (ota_get_state() != OTA_STATE_IDLE) {
                ESP_LOGW(TAG, "OTA_BEGIN while active (state=%d) — clearing for retry",
                         ota_get_state());
                ota_queue_reset();
                ota_abort();
            } else if (ota_is_active()) {
                // Orphaned pending (cancelled before begin finished)
                ESP_LOGW(TAG, "OTA_BEGIN with orphaned pending — clearing");
                ota_queue_reset();
                ota_request_abort();
                ota_abort();
            }

            // Stop diagnosis modes so Core 1 isn't busy pulsing during flash setup
            welding_diag_stop_all();

            // ── CRITICAL: Do NOT call ota_begin() here! ────────────────────
            // esp_ota_begin() can block; do it on the flush task.
            // Mark pending immediately so welding locks out before flash starts.
            memcpy(&s_ota_begin_payload, payload, sizeof(ble_ota_begin_t));
            ota_mark_pending();

            if (s_ota_queue) {
                // Drop any leftover chunks from a previous failed transfer
                ota_queue_reset();

                ota_q_item_t item;
                item.seq      = OTA_Q_SEQ_BEGIN;  // Sentinel: "call ota_begin()"
                item.data_len = 0;
                if (xQueueSend(s_ota_queue, &item, 0) == pdTRUE) {
                    ESP_LOGI(TAG, "OTA BEGIN queued for background processing");
                    // Show "Preparing..." on LCD immediately
                    ui_show_ota_progress(0);
                } else {
                    ESP_LOGE(TAG, "OTA queue full — cannot queue BEGIN");
                    ota_abort();
                    ble_ota_ack_t ack = { .status = BLE_OTA_STATUS_BUSY, .progress = 0, .seq = 0 };
                    send_ota_notify(BLE_MSG_OTA_ACK, (const uint8_t *)&ack, sizeof(ack));
                }
            } else {
                // No queue — should not happen
                ESP_LOGE(TAG, "OTA queue not initialized");
                ota_abort();
                ble_ota_ack_t ack = { .status = BLE_OTA_STATUS_FLASH_ERR, .progress = 0, .seq = 0 };
                send_ota_notify(BLE_MSG_OTA_ACK, (const uint8_t *)&ack, sizeof(ack));
            }
            break;
        }

        case BLE_MSG_OTA_DATA: {
            if (!ota_is_active()) {
                return 0;
            }

            if (payload_len < 3) {
                ble_ota_ack_t ack = { .status = BLE_OTA_STATUS_FLASH_ERR, .progress = ota_get_progress(), .seq = 0 };
                send_ota_notify(BLE_MSG_OTA_ACK, (const uint8_t *)&ack, sizeof(ack));
                return 0;
            }

            const ble_ota_data_t *chunk = (const ble_ota_data_t *)payload;
            uint16_t data_len = payload_len - 2;

            // ── Fast path: copy to queue, return immediately ──
            // The ota_flush_task handles the slow esp_ota_write.
            if (s_ota_queue) {
                ota_q_item_t item;
                item.seq      = chunk->seq;
                item.data_len = (data_len > OTA_Q_DATA_MAX) ? OTA_Q_DATA_MAX : data_len;
                memcpy(item.data, chunk->data, item.data_len);

                if (xQueueSend(s_ota_queue, &item, 0) != pdTRUE) {
                    // Queue full — fall back to synchronous write
                    ESP_LOGW(TAG, "OTA queue full at seq=%u, sync fallback", chunk->seq);
                    uint8_t result = ota_write_chunk(chunk->seq, chunk->data, data_len);
                    ble_ota_ack_t ack = { .status = result, .progress = ota_get_progress(), .seq = chunk->seq };
                    send_ota_notify(BLE_MSG_OTA_ACK, (const uint8_t *)&ack, sizeof(ack));
                }
            } else {
                // No queue — synchronous (shouldn't happen)
                uint8_t result = ota_write_chunk(chunk->seq, chunk->data, data_len);
                ble_ota_ack_t ack = { .status = result, .progress = ota_get_progress(), .seq = chunk->seq };
                send_ota_notify(BLE_MSG_OTA_ACK, (const uint8_t *)&ack, sizeof(ack));
            }
            break;
        }

        case BLE_MSG_OTA_END: {
            if (!ota_is_active()) {
                return 0;
            }

            uint8_t result = ota_finish();

            ble_ota_result_t res = { .result = result };
            send_ota_notify(BLE_MSG_OTA_RESULT, (const uint8_t *)&res, sizeof(res));

            if (result == BLE_OTA_RESULT_SUCCESS) {
                ESP_LOGI(TAG, "OTA success! Rebooting in 2 seconds...");
                // Give BLE time to send the result notification
                vTaskDelay(pdMS_TO_TICKS(2000));
                esp_restart();
            } else {
                ESP_LOGE(TAG, "OTA failed with result: 0x%02X", result);
                ota_abort();
            }
            break;
        }

        case BLE_MSG_OTA_ABORT: {
            ESP_LOGW(TAG, "OTA abort requested by app");
            ota_queue_reset();
            // Active session: full teardown. In-flight begin: flag only (begin rolls back).
            if (ota_get_state() != OTA_STATE_IDLE) {
                ota_abort();
            } else {
                ota_request_abort();
            }

            ble_ota_result_t res = { .result = BLE_OTA_RESULT_ABORTED };
            send_ota_notify(BLE_MSG_OTA_RESULT, (const uint8_t *)&res, sizeof(res));
            break;
        }

        default:
            ESP_LOGW(TAG, "Unknown OTA msg type: 0x%02X", msg_type);
            break;
    }

    return 0;
}

// ============================================================================
// GATT Service Definition
// ============================================================================

static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                // PARAMS: read current params, write new params
                .uuid = &chr_params_uuid.u,
                .access_cb = params_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE,
            },
            {
                // STATUS: periodic binary status notifications
                .uuid = &chr_status_uuid.u,
                .access_cb = status_access_cb,
                .val_handle = &s_status_attr_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            {
                // CMD: commands (load preset, factory reset, etc.)
                .uuid = &chr_cmd_uuid.u,
                .access_cb = cmd_access_cb,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                // OTA: firmware update (write chunks, notify progress)
                .uuid = &chr_ota_uuid.u,
                .access_cb = ota_access_cb,
                .val_handle = &s_ota_attr_handle,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_NOTIFY,
            },
            { 0 }, // Terminator
        },
    },
    { 0 }, // Terminator
};

// ============================================================================
// GAP Event Handler
// ============================================================================

static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                s_connected = true;
                s_conn_handle = event->connect.conn_handle;

                // Set preferred MTU — the Android app initiates the exchange
                ble_att_set_preferred_mtu(247);

                pairing_timer_start();
                status_led_set_event(LED_EVT_BLE_CONNECTED);

                ESP_LOGI(TAG, "BLE client connected (handle=%d)", s_conn_handle);
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            pairing_timer_stop();
            s_connected = false;
            s_authenticated = false;  // Force re-auth on next connection
            s_failed_attempts = 0;    // Reset lockout counter on disconnect
            s_lockout_start = 0;
            // Abort OTA if in progress (disconnect = restart from scratch)
            if (ota_is_active()) {
                ESP_LOGW(TAG, "BLE disconnect during OTA — aborting");
                ota_queue_reset();
                if (ota_get_state() != OTA_STATE_IDLE) {
                    ota_abort();
                } else {
                    // Begin may still be inside esp_ota_begin() — flag only
                    ota_request_abort();
                }
            }
            // Safety: stop continuous pulse / MOSFET hold when app disconnects
            welding_diag_stop_all();
            ESP_LOGI(TAG, "BLE client disconnected, re-advertising");
            status_led_set_event(LED_EVT_BLE_DISCONNECTED);
            // Re-start advertising
            {
                struct ble_gap_adv_params adv_params = {0};
                adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
                adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
                ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER,
                                  &adv_params, gap_event_cb, NULL);
            }
            break;

        case BLE_GAP_EVENT_MTU:
            ESP_LOGI(TAG, "MTU negotiated: %d", event->mtu.value);
            break;

        case BLE_GAP_EVENT_PHY_UPDATE_COMPLETE:
            // Android 8+ requests 2M PHY immediately after connecting.
            // Log and ignore — the connection is still valid even if PHY
            // upgrade fails (BLE_ERR_UNK_CONN_ID is benign here).
            if (event->phy_updated.status != 0) {
                ESP_LOGW(TAG, "PHY update failed (status=%d) — connection maintained on 1M PHY",
                         event->phy_updated.status);
            } else {
                ESP_LOGI(TAG, "PHY updated: TX=%d RX=%d",
                         event->phy_updated.tx_phy, event->phy_updated.rx_phy);
            }
            break;

        default:
            break;
    }
    return 0;
}

// ============================================================================
// BLE Host Task
// ============================================================================

static void ble_host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void ble_on_sync(void)
{
    // Set device name
    ble_svc_gap_device_name_set(g_settings.ble_name);

    // Configure advertising data WITH service UUID for filtering
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)g_settings.ble_name;
    fields.name_len = strlen(g_settings.ble_name);
    fields.name_is_complete = 1;

    // Advertise service UUID so the app can filter by it
    fields.uuids128 = (ble_uuid128_t[]) { svc_uuid };
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;

    ble_gap_adv_set_fields(&fields);

    // Start advertising
    struct ble_gap_adv_params adv_params = {0};
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER,
                      &adv_params, gap_event_cb, NULL);

    ESP_LOGI(TAG, "BLE advertising as '%s' (Binary Protocol V2)", g_settings.ble_name);
    boot_audio_on_ble_adv_ready();
}

// ============================================================================
// OTA Flush Task — writes chunks to flash off the BLE callback thread
// ============================================================================

#define OTA_ACK_WINDOW 32

/** Drop all queued OTA items (leftover chunks after a failed/cancelled transfer). */
static void ota_queue_reset(void)
{
    if (s_ota_queue) {
        xQueueReset(s_ota_queue);
    }
}

static void ota_flush_task(void *arg)
{
    ota_q_item_t item;
    for (;;) {
        // Block until a chunk arrives
        if (xQueueReceive(s_ota_queue, &item, portMAX_DELAY) != pdTRUE) continue;

        // ── Handle OTA_BEGIN sentinel ──────────────────────────────────
        if (item.seq == OTA_Q_SEQ_BEGIN) {
            ESP_LOGI(TAG, "OTA flush: calling ota_begin() (flash setup)");
            uint8_t result = ota_begin(&s_ota_begin_payload);

            // If the app aborted while we were inside esp_ota_begin(), treat as abort
            if (result == BLE_OTA_STATUS_OK && ota_abort_requested()) {
                ESP_LOGW(TAG, "OTA begin OK but abort requested — discarding session");
                ota_abort();
                result = BLE_OTA_STATUS_ABORT;
            }

            // Send the real ACK/NAK to the app
            ble_ota_ack_t ack = { .status = result, .progress = 0, .seq = 0 };
            send_ota_notify(BLE_MSG_OTA_ACK, (const uint8_t *)&ack, sizeof(ack));

            if (result == BLE_OTA_STATUS_OK) {
                ESP_LOGI(TAG, "OTA session started (background)");

                // Request fast connection interval for OTA throughput
                struct ble_gap_upd_params conn_params = {0};
                conn_params.itvl_min = 6;     // 7.5ms
                conn_params.itvl_max = 12;    // 15ms
                conn_params.latency  = 0;
                conn_params.supervision_timeout = 400; // 4 seconds
                int rc = ble_gap_update_params(s_conn_handle, &conn_params);
                if (rc == 0) {
                    ESP_LOGI(TAG, "Requested fast BLE conn interval for OTA");
                } else {
                    ESP_LOGW(TAG, "Failed to update conn params: rc=%d", rc);
                }
            } else {
                ESP_LOGE(TAG, "ota_begin() failed: 0x%02X", result);
                ui_hide_ota_progress();
            }
            continue;
        }

        // Discard data chunks if session was aborted / never started
        if (!ota_is_active()) {
            continue;
        }

        // ── Normal data chunk ──────────────────────────────────────────
        uint8_t result = ota_write_chunk(item.seq, item.data, item.data_len);

        // Windowed ACK: respond every N chunks, on error, or at 100%
        bool should_ack = (result != BLE_OTA_STATUS_OK)
                       || ((item.seq + 1) % OTA_ACK_WINDOW == 0)
                       || (ota_get_progress() >= 100);

        if (should_ack) {
            ble_ota_ack_t ack = {
                .status   = result,
                .progress = ota_get_progress(),
                .seq      = item.seq
            };
            send_ota_notify(BLE_MSG_OTA_ACK, (const uint8_t *)&ack, sizeof(ack));
        }

        if (result != BLE_OTA_STATUS_OK) {
            ESP_LOGE(TAG, "OTA flush failed at seq=%u: 0x%02X", item.seq, result);
        }
    }
}

// ============================================================================
// Public API
// ============================================================================

void ble_serial_init(void)
{
    // Create OTA chunk queue + flush task
    s_ota_queue = xQueueCreate(OTA_Q_DEPTH, sizeof(ota_q_item_t));
    if (s_ota_queue) {
        xTaskCreatePinnedToCore(ota_flush_task, "ota_flush", 4096, NULL, 5, &s_ota_task, 1);
        ESP_LOGI(TAG, "OTA flush queue created (depth=%d)", OTA_Q_DEPTH);
    }

    // Initialize NimBLE
    esp_err_t ret = nimble_port_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "NimBLE init failed: %s", esp_err_to_name(ret));
        return;
    }

    // Register GATT services
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_gatts_count_cfg(gatt_svcs);
    ble_gatts_add_svcs(gatt_svcs);

    // Set sync callback
    ble_hs_cfg.sync_cb = ble_on_sync;

    const esp_timer_create_args_t pairing_timer_args = {
        .callback = pairing_timer_cb,
        .name = "pairing_prompt",
    };
    esp_timer_create(&pairing_timer_args, &s_pairing_timer);

    // Start NimBLE host task
    nimble_port_freertos_init(ble_host_task);

    ESP_LOGI(TAG, "BLE serial initialized — Binary Protocol V2");
}

bool ble_serial_is_connected(void)
{
    return s_connected;
}

void ble_serial_send_status(void)
{
    if (!s_connected || s_status_attr_handle == 0) return;

    // Suppress status notifications during OTA to save BLE bandwidth
    if (ota_is_active()) return;

    // Build binary STATUS packet
    ble_status_packet_t status;
    build_status_payload(&status);

    uint8_t pkt[BLE_PROTO_HEADER_SIZE + sizeof(status) + BLE_PROTO_CRC_SIZE];
    int pkt_len = ble_proto_build_packet(pkt, BLE_MSG_STATUS,
                                          (const uint8_t *)&status, sizeof(status));

    struct os_mbuf *om = ble_hs_mbuf_from_flat(pkt, pkt_len);
    if (om) {
        ble_gatts_notify_custom(s_conn_handle, s_status_attr_handle, om);
    }
}

void ble_serial_notify(const char *message)
{
    // Legacy text notification — still works for debug logging
    if (!s_connected || !message || s_status_attr_handle == 0) return;

    struct os_mbuf *om = ble_hs_mbuf_from_flat(message, strlen(message));
    if (om) {
        ble_gatts_notify_custom(s_conn_handle, s_status_attr_handle, om);
    }
}
