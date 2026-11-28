/**
 * Settings Module — Full NVS Persistence
 * 
 * Uses ESP-IDF nvs_flash API to store/load all parameters.
 * Debounced auto-save prevents flash wear.
 */

#include "settings.h"
#include "welding.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_timer.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "Settings";
static const char *NVS_NAMESPACE = "myweld";
static const char *CAL_PARTITION  = "calib";
static const char *CAL_NAMESPACE  = "cal";

app_settings_t g_settings;

static nvs_handle_t s_nvs_handle = 0;
static esp_timer_handle_t s_save_timer = NULL;
static bool s_dirty = false;
static bool s_ble_name_needs_save = false;

/** Default BLE name: MyWeld_XX:XX:XX from the last 3 BT MAC octets (15 chars max). */
static void settings_fill_default_ble_name(char *buf, size_t buflen)
{
    uint8_t mac[6] = {0};
    if (esp_read_mac(mac, ESP_MAC_BT) != ESP_OK) {
        esp_read_mac(mac, ESP_MAC_WIFI_STA);
    }
    snprintf(buf, buflen, "%s_%02X:%02X:%02X",
             BLE_DEVICE_NAME, mac[3], mac[4], mac[5]);
}

// Factory default presets (7 factory read-only + 13 user-customisable)
// Factory presets: { name, p1, t, p2, p3, p4 }
// NOTE: T values must be 0 (single-pulse) or PAUSE_MIN_MS–PAUSE_MAX_MS
// Auto-clamp: P1 ≤ P2, P3 ≤ P2, P4 ≤ P3
static const weld_preset_t factory_presets[MAX_PRESETS] = {
    { "0.1mm Nickel",     3.0f, 20.0f,  5.0f,  0.0f, 0.0f },  // 0
    { "0.15mm Nickel",    6.0f, 22.0f, 10.0f,  0.0f, 0.0f },  // 1
    { "0.2mm Nickel",     8.0f, 25.0f, 12.0f,  0.0f, 0.0f },  // 2
    { "0.3mm Nickel",    12.0f, 30.0f, 18.0f,  0.0f, 0.0f },  // 3
    { "0.5mm Nickel",    18.0f, 35.0f, 25.0f,  0.0f, 0.0f },  // 4
    { "Stainless Steel", 20.0f, 40.0f, 30.0f,  0.0f, 0.0f },  // 5
    { "Aluminum",        25.0f, 45.0f, 35.0f,  0.0f, 0.0f },  // 6 (last factory)
    { "Custom 1",        10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 7
    { "Custom 2",        10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 8
    { "Custom 3",        10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 9
    { "Custom 4",        10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 10
    { "Custom 5",        10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 11
    { "Custom 6",        10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 12
    { "Custom 7",        10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 13
    { "Custom 8",        10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 14
    { "Custom 9",        10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 15
    { "Custom 10",       10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 16
    { "Custom 11",       10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 17
    { "Custom 12",       10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 18
    { "Custom 13",       10.0f, 25.0f, 10.0f,  0.0f, 0.0f },  // 19
};

static void settings_load_defaults(void)
{
    g_settings.p1 = PULSE_DEFAULT_P1;
    g_settings.t  = PULSE_DEFAULT_T;
    g_settings.p2 = PULSE_DEFAULT_P2;
    g_settings.p3 = PULSE_DEFAULT_P3;
    g_settings.p4 = PULSE_DEFAULT_P4;
    g_settings.s_value = S_VALUE_DEFAULT;
    g_settings.auto_mode = false;
    g_settings.brightness = 80;
    g_settings.volume = 80;
    g_settings.sound_on = true;
    g_settings.theme = 0; 
    g_settings.session_welds = 0;
    g_settings.total_welds = 0;
    g_settings.active_preset = PRESET_USER_DEFINED;
    memcpy(g_settings.presets, factory_presets, sizeof(factory_presets));
    g_settings.adc_cal_voltage = 1.4070f;
    g_settings.adc_cal_protection = 1.0410f;
    g_settings.max_supercap_voltage = SUPERCAP_V_DEFAULT;
    settings_fill_default_ble_name(g_settings.ble_name, sizeof(g_settings.ble_name));
    strncpy(g_settings.pin, PIN_DEFAULT, PIN_MAX_LEN - 1);
    g_settings.pin[PIN_MAX_LEN - 1] = '\0';
}

// ============================================================================
// NVS Read/Write Helpers
// ============================================================================

// Named to avoid clash with ESP-IDF 6.1+ nvs_get_float / nvs_set_float APIs.
static float settings_nvs_get_f(const char *key, float def)
{
    int32_t raw = 0;
    if (nvs_get_i32(s_nvs_handle, key, &raw) == ESP_OK) {
        // Store floats as int32 × 1000 for precision
        return (float)raw / 1000.0f;
    }
    return def;
}

static void settings_nvs_set_f(const char *key, float val)
{
    int32_t raw = (int32_t)(val * 1000.0f);
    nvs_set_i32(s_nvs_handle, key, raw);
}

static void settings_load_from_nvs(void)
{
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &s_nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS namespace not found, using defaults");
        settings_load_defaults();
        s_ble_name_needs_save = true;
        return;
    }

    g_settings.p1 = settings_nvs_get_f("p1", PULSE_DEFAULT_P1);
    g_settings.t  = settings_nvs_get_f("t", PULSE_DEFAULT_T);
    g_settings.p2 = settings_nvs_get_f("p2", PULSE_DEFAULT_P2);
    g_settings.p3 = settings_nvs_get_f("p3", PULSE_DEFAULT_P3);
    g_settings.p4 = settings_nvs_get_f("p4", PULSE_DEFAULT_P4);
    g_settings.s_value = settings_nvs_get_f("sValue", S_VALUE_DEFAULT);

    uint8_t u8val;
    if (nvs_get_u8(s_nvs_handle, "autoMode", &u8val) == ESP_OK) g_settings.auto_mode = u8val;
    if (nvs_get_u8(s_nvs_handle, "bright", &u8val) == ESP_OK) g_settings.brightness = u8val;
    if (nvs_get_u8(s_nvs_handle, "vol", &u8val) == ESP_OK) g_settings.volume = u8val;
    if (nvs_get_u8(s_nvs_handle, "soundOn", &u8val) == ESP_OK) g_settings.sound_on = u8val;
    if (nvs_get_u8(s_nvs_handle, "theme", &u8val) == ESP_OK) g_settings.theme = u8val;
    if (nvs_get_u8(s_nvs_handle, "actPreset", &u8val) == ESP_OK) g_settings.active_preset = u8val;

    uint32_t u32val;
    if (nvs_get_u32(s_nvs_handle, "totalWeld", &u32val) == ESP_OK) g_settings.total_welds = u32val;

    // NOTE: ADC calibration is loaded from dedicated 'calib' partition
    //       via calibration_init() — not stored here anymore.

    size_t name_len = sizeof(g_settings.ble_name);
    bool have_name = (nvs_get_str(s_nvs_handle, "bleName", g_settings.ble_name, &name_len) == ESP_OK);
    // Missing name, or legacy factory default "MyWeld" → unique MAC-based name
    if (!have_name || strcmp(g_settings.ble_name, BLE_DEVICE_NAME) == 0) {
        settings_fill_default_ble_name(g_settings.ble_name, sizeof(g_settings.ble_name));
        s_ble_name_needs_save = true;
        ESP_LOGI(TAG, "BLE name defaulted to '%s'", g_settings.ble_name);
    }

    size_t pin_len = sizeof(g_settings.pin);
    if (nvs_get_str(s_nvs_handle, "pin", g_settings.pin, &pin_len) != ESP_OK) {
        strncpy(g_settings.pin, PIN_DEFAULT, PIN_MAX_LEN - 1);
        g_settings.pin[PIN_MAX_LEN - 1] = '\0';
    }

    // Load presets
    // Factory presets (0–6): ALWAYS from firmware code — ensures FW updates take effect
    for (int i = 0; i < FACTORY_PRESETS_COUNT; i++) {
        memcpy(&g_settings.presets[i], &factory_presets[i], sizeof(weld_preset_t));
    }
    // User-custom presets (7–19): load from NVS, fall back to defaults
    for (int i = FACTORY_PRESETS_COUNT; i < MAX_PRESETS; i++) {
        char key[16];
        snprintf(key, sizeof(key), "preset%d", i);
        size_t blob_size = sizeof(weld_preset_t);
        if (nvs_get_blob(s_nvs_handle, key, &g_settings.presets[i], &blob_size) != ESP_OK) {
            memcpy(&g_settings.presets[i], &factory_presets[i], sizeof(weld_preset_t));
        }
    }

    g_settings.session_welds = 0; // Always reset session counter on boot

    nvs_close(s_nvs_handle);
    s_nvs_handle = 0;

    ESP_LOGI(TAG, "Settings loaded: P1=%.1f T=%.1f P2=%.1f P3=%.1f P4=%.1f mode=%s preset=%d welds=%lu",
             g_settings.p1, g_settings.t, g_settings.p2,
             g_settings.p3, g_settings.p4,
             g_settings.auto_mode ? "AUTO" : "MAN",
             g_settings.active_preset,
             (unsigned long)g_settings.total_welds);
}

static void settings_write_to_nvs(void)
{
    settings_sync_pulse_chain();

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &s_nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS for writing: %s", esp_err_to_name(err));
        return;
    }

    settings_nvs_set_f("p1", g_settings.p1);
    settings_nvs_set_f("t", g_settings.t);
    settings_nvs_set_f("p2", g_settings.p2);
    settings_nvs_set_f("p3", g_settings.p3);
    settings_nvs_set_f("p4", g_settings.p4);
    settings_nvs_set_f("sValue", g_settings.s_value);
    nvs_set_u8(s_nvs_handle, "autoMode", g_settings.auto_mode);
    nvs_set_u8(s_nvs_handle, "bright", g_settings.brightness);
    nvs_set_u8(s_nvs_handle, "vol", g_settings.volume);
    nvs_set_u8(s_nvs_handle, "soundOn", g_settings.sound_on);
    nvs_set_u8(s_nvs_handle, "theme", g_settings.theme);
    nvs_set_u8(s_nvs_handle, "actPreset", g_settings.active_preset);
    nvs_set_u32(s_nvs_handle, "totalWeld", g_settings.total_welds);
    // NOTE: ADC calibration is saved to dedicated 'calib' partition
    //       via calibration_save() — not stored here anymore.
    nvs_set_str(s_nvs_handle, "bleName", g_settings.ble_name);
    nvs_set_str(s_nvs_handle, "pin", g_settings.pin);

    // Only persist user-custom presets (7–19) — factory presets live in firmware
    for (int i = FACTORY_PRESETS_COUNT; i < MAX_PRESETS; i++) {
        char key[16];
        snprintf(key, sizeof(key), "preset%d", i);
        nvs_set_blob(s_nvs_handle, key, &g_settings.presets[i], sizeof(weld_preset_t));
    }

    nvs_commit(s_nvs_handle);
    nvs_close(s_nvs_handle);
    s_nvs_handle = 0;
    s_dirty = false;

    ESP_LOGI(TAG, "Settings saved to NVS");
}

// ============================================================================
// Debounced Save Timer Callback
// ============================================================================

static void save_timer_callback(void *arg)
{
    (void)arg;
    if (s_dirty) {
        settings_write_to_nvs();
    }
}

// ============================================================================
// Public API
// ============================================================================

void settings_init(void)
{
    settings_load_defaults();
    settings_load_from_nvs();

    // Create debounce timer for auto-save
    esp_timer_create_args_t timer_args = {
        .callback = save_timer_callback,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "nvs_save",
    };
    esp_timer_create(&timer_args, &s_save_timer);

    if (settings_sync_pulse_chain() || s_ble_name_needs_save) {
        settings_save();
        s_ble_name_needs_save = false;
    }

    ESP_LOGI(TAG, "Settings initialized (BLE name='%s')", g_settings.ble_name);
}

// ============================================================================
// Calibration — Dedicated NVS Partition (survives factory reset)
// ============================================================================

void calibration_save(void)
{
    nvs_handle_t h;
    if (nvs_open_from_partition(CAL_PARTITION, CAL_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open calibration partition for writing");
        return;
    }
    nvs_set_i32(h, "calV", (int32_t)(g_settings.adc_cal_voltage * 1000.0f));
    nvs_set_i32(h, "calP", (int32_t)(g_settings.adc_cal_protection * 1000.0f));
    nvs_set_i32(h, "maxScV", (int32_t)(g_settings.max_supercap_voltage * 1000.0f));
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "Calibration saved: voltage=%.4f protection=%.4f maxSc=%.2fV",
             g_settings.adc_cal_voltage, g_settings.adc_cal_protection,
             g_settings.max_supercap_voltage);
}

void calibration_init(void)
{
    // Initialize the dedicated calibration NVS partition
    esp_err_t ret = nvs_flash_init_partition(CAL_PARTITION);
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase_partition(CAL_PARTITION);
        ret = nvs_flash_init_partition(CAL_PARTITION);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init calibration partition: %s", esp_err_to_name(ret));
        return;
    }

    // Try to load from dedicated partition
    nvs_handle_t h;
    bool found = false;
    if (nvs_open_from_partition(CAL_PARTITION, CAL_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        int32_t raw;
        if (nvs_get_i32(h, "calV", &raw) == ESP_OK) {
            g_settings.adc_cal_voltage = (float)raw / 1000.0f;
            found = true;
        }
        if (nvs_get_i32(h, "calP", &raw) == ESP_OK) {
            g_settings.adc_cal_protection = (float)raw / 1000.0f;
            found = true;
        }
        nvs_close(h);
    }

    // Load max supercap voltage from dedicated partition
    if (nvs_open_from_partition(CAL_PARTITION, CAL_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        int32_t raw;
        if (nvs_get_i32(h, "maxScV", &raw) == ESP_OK) {
            float val = (float)raw / 1000.0f;
            if (val >= SUPERCAP_V_MIN && val <= SUPERCAP_V_MAX) {
                g_settings.max_supercap_voltage = val;
            }
        }
        nvs_close(h);
    }

    // Migration: if not in calib partition, check legacy myweld namespace
    if (!found) {
        nvs_handle_t legacy;
        if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &legacy) == ESP_OK) {
            int32_t raw;
            bool migrated = false;
            if (nvs_get_i32(legacy, "adcCalV", &raw) == ESP_OK) {
                g_settings.adc_cal_voltage = (float)raw / 1000.0f;
                nvs_erase_key(legacy, "adcCalV");
                migrated = true;
            }
            if (nvs_get_i32(legacy, "adcCalP", &raw) == ESP_OK) {
                g_settings.adc_cal_protection = (float)raw / 1000.0f;
                nvs_erase_key(legacy, "adcCalP");
                migrated = true;
            }
            if (migrated) {
                nvs_commit(legacy);
                calibration_save();
                ESP_LOGI(TAG, "Calibration migrated from legacy NVS to dedicated partition");
            }
            nvs_close(legacy);
        }
    }

    ESP_LOGI(TAG, "Calibration loaded: voltage=%.4f protection=%.4f maxSc=%.2fV",
             g_settings.adc_cal_voltage, g_settings.adc_cal_protection,
             g_settings.max_supercap_voltage);
}

void settings_save(void)
{
    s_dirty = true;
    // Restart debounce timer (2 seconds)
    esp_timer_stop(s_save_timer);
    esp_timer_start_once(s_save_timer, NVS_SAVE_DEBOUNCE_MS * 1000);
}

void settings_save_now(void)
{
    esp_timer_stop(s_save_timer);
    settings_write_to_nvs();
}

void settings_factory_reset(void)
{
    // Erase main settings NVS — calibration lives in separate partition
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
    settings_load_defaults();

    // Reload calibration from dedicated partition (unaffected by factory reset)
    nvs_handle_t cal_h;
    if (nvs_open_from_partition(CAL_PARTITION, CAL_NAMESPACE, NVS_READONLY, &cal_h) == ESP_OK) {
        int32_t raw;
        if (nvs_get_i32(cal_h, "calV", &raw) == ESP_OK) {
            g_settings.adc_cal_voltage = (float)raw / 1000.0f;
        }
        if (nvs_get_i32(cal_h, "calP", &raw) == ESP_OK) {
            g_settings.adc_cal_protection = (float)raw / 1000.0f;
        }
        nvs_close(cal_h);
    }

    settings_write_to_nvs();
    ESP_LOGW(TAG, "Factory reset complete — calibration preserved (separate partition)");
}

void settings_load_preset(uint8_t index)
{
    if (index == PRESET_USER_DEFINED || index >= MAX_PRESETS) return;
    const weld_preset_t *p = &g_settings.presets[index];
    g_settings.p1 = p->p1;
    g_settings.t  = p->t;
    g_settings.p2 = p->p2;
    g_settings.p3 = p->p3;
    g_settings.p4 = p->p4;
    settings_sync_pulse_chain();
    // NOTE: s_value and auto_mode are device-level preferences, NOT per-preset.
    // Loading a preset must NOT change them — only weld pulse parameters.
    g_settings.active_preset = index;
    settings_save();

    // Reset welding trigger flags so the new parameters take effect cleanly.
    // Without this, s_auto_fired / s_man_fired can stay stuck from a previous
    // weld cycle, making the trigger path appear dead after a preset change.
    welding_reset_state();

    ESP_LOGI(TAG, "Loaded preset %d: %s (P1=%.1f T=%.1f P2=%.1f P3=%.1f P4=%.1f) [mode=%s]",
             index, p->name, p->p1, p->t, p->p2, p->p3, p->p4,
             g_settings.auto_mode ? "AUTO" : "MAN");
}

void settings_set_user_defined(void)
{
    g_settings.active_preset = PRESET_USER_DEFINED;
    settings_save();
    welding_reset_state();
    ESP_LOGI(TAG, "Switched to User Defined (P1=%.1f T=%.1f P2=%.1f P3=%.1f P4=%.1f S=%.1f)",
             g_settings.p1, g_settings.t, g_settings.p2, g_settings.p3, g_settings.p4,
             g_settings.s_value);
}

void settings_save_preset(uint8_t index, const char *name,
                          float p1, float t, float p2,
                          float p3, float p4)
{
    if (index >= MAX_PRESETS) return;
    // Factory presets (0–6) are read-only — reject writes
    if (index < FACTORY_PRESETS_COUNT) {
        ESP_LOGW(TAG, "Cannot overwrite factory preset %d ('%s')",
                 index, g_settings.presets[index].name);
        return;
    }
    weld_preset_t *p = &g_settings.presets[index];
    strncpy(p->name, name, PRESET_NAME_LEN - 1);
    p->name[PRESET_NAME_LEN - 1] = '\0';
    p->p1        = p1;
    p->t         = t;
    p->p2        = p2;
    p->p3        = p3;
    p->p4        = p4;
    if (p->t <= 0.0f) {
        p->p2 = 0.0f;
        p->p3 = 0.0f;
        p->p4 = 0.0f;
    } else if (p->p3 <= 0.0f) {
        p->p4 = 0.0f;
    }
    settings_save_now();
    ESP_LOGI(TAG, "Saved preset %d: '%s' (P1=%.1f T=%.1f P2=%.1f P3=%.1f P4=%.1f)",
             index, name, p1, t, p2, p3, p4);
}

void settings_increment_weld_count(void)
{
    g_settings.session_welds++;
    g_settings.total_welds++;
    // Persist total counter immediately (important data)
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u32(h, "totalWeld", g_settings.total_welds);
        nvs_commit(h);
        nvs_close(h);
    }
}

bool settings_verify_pin(const char *pin)
{
    if (pin == NULL) return false;
    return strncmp(g_settings.pin, pin, PIN_MAX_LEN) == 0;
}

void settings_change_pin(const char *new_pin)
{
    if (new_pin == NULL || strlen(new_pin) == 0) return;
    strncpy(g_settings.pin, new_pin, PIN_MAX_LEN - 1);
    g_settings.pin[PIN_MAX_LEN - 1] = '\0';
    settings_save_now();
    ESP_LOGI(TAG, "PIN changed");
}

// ============================================================================
// Dynamic Voltage Threshold Getters
// ============================================================================

float settings_get_max_voltage(void)
{
    return g_settings.max_supercap_voltage;
}

float settings_get_full_voltage(void)
{
    return g_settings.max_supercap_voltage - 0.2f;
}

float settings_get_weak_warn(void)
{
    // Typical 2S2P bank (max ≤ 6.5 V): fixed 5.0 V advisory before 4.7 V block.
    if (g_settings.max_supercap_voltage <= 6.5f) {
        return SUPERCAP_V_WEAK_WARN;
    }
    return g_settings.max_supercap_voltage * 0.88f;
}

float settings_get_low_warn(void)
{
    return settings_get_weak_warn();
}

float settings_get_low_block(void)
{
    return SUPERCAP_V_BLOCK;
}

uint8_t settings_get_charge_percent(float voltage)
{
    float high = settings_get_max_voltage();
    if (high < 0.1f || voltage <= 0.0f) {
        return 0;
    }
    if (voltage >= high) {
        return 100;
    }
    return (uint8_t)((voltage / high) * 100.0f);
}

float settings_get_contact_threshold(void)
{
    // Contact detect divider: Vin × R_low / (R_high + R_low) × detection ratio
    return g_settings.max_supercap_voltage
           * (CONTACT_R_LOW / (CONTACT_R_HIGH + CONTACT_R_LOW))
           * CONTACT_DETECT_RATIO;
}

float settings_nudge_param(float current, float delta, float min_active,
                           float max_v, bool allow_off)
{
    if (allow_off && current <= 0.0f) {
        if (delta > 0.0f) return min_active;
        if (delta < 0.0f) return max_v;
        return 0.0f;
    }
    float raw = current + delta;
    if (raw > max_v) return allow_off ? 0.0f : min_active;
    if (raw < min_active) return allow_off ? 0.0f : max_v;
    return raw;
}

bool settings_sync_pulse_chain(void)
{
    bool changed = false;
    if (g_settings.t <= 0.0f) {
        if (g_settings.p2 != 0.0f) { g_settings.p2 = 0.0f; changed = true; }
        if (g_settings.p3 != 0.0f) { g_settings.p3 = 0.0f; changed = true; }
        if (g_settings.p4 != 0.0f) { g_settings.p4 = 0.0f; changed = true; }
    } else if (g_settings.p3 <= 0.0f && g_settings.p4 != 0.0f) {
        g_settings.p4 = 0.0f;
        changed = true;
    }
    return changed;
}

float settings_clamp_param(float value, float min_active, float max_v,
                           bool allow_off)
{
    if (allow_off && value <= 0.0f) return 0.0f;
    if (value < min_active) return min_active;
    if (value > max_v) return max_v;
    return value;
}
