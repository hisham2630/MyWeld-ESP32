#ifndef SETTINGS_H
#define SETTINGS_H

#include "config.h"

/**
 * Application settings stored in NVS.
 * Loaded on boot, saved on change (debounced to prevent flash wear).
 */
typedef struct {
    // Active weld parameters (4-pulse system)
    float p1;                    // Pulse 1 (ms) — always active, 1–50
    float t;                     // Shared pause between pulses (ms), 0 = single pulse
    float p2;                    // Pulse 2 (ms), 0 = disabled
    float p3;                    // Pulse 3 (ms), 0 = disabled
    float p4;                    // Pulse 4 (ms), 0 = disabled
    float s_value;               // AUTO mode delay (s)
    bool  auto_mode;             // true = AUTO, false = MAN

    // UI settings
    uint8_t brightness;          // Display brightness (0–100)
    uint8_t volume;              // Master sound volume (0–100%)
    bool    sound_on;            // Audio enable/disable
    uint8_t theme;               // 0 = dark, 1 = light

    // Counters
    uint32_t session_welds;      // Session counter (resets on boot)
    uint32_t total_welds;        // Lifetime counter (persists)

    // Presets
    uint8_t       active_preset; // Currently selected preset index
    weld_preset_t presets[MAX_PRESETS];

    // ADC calibration factors
    float adc_cal_voltage;       // Multiplier for supercap ADC
    float adc_cal_protection;    // Multiplier for protection ADC

    // Configurable supercap voltage
    float max_supercap_voltage;  // Max charge voltage (V), range: SUPERCAP_V_MIN–SUPERCAP_V_MAX

    // BLE
    char ble_name[32];           // BLE device name (default MyWeld_XX:XX:XX)
    char pin[PIN_MAX_LEN];       // Connection PIN (4 ASCII digits, null-terminated)
} app_settings_t;

// Global settings instance
extern app_settings_t g_settings;

/**
 * Initialize settings: load from NVS or set factory defaults.
 */
void settings_init(void);

/**
 * Initialize calibration from dedicated NVS partition.
 * Migrates from legacy settings if needed. Call AFTER settings_init().
 */
void calibration_init(void);

/**
 * Save current calibration factors to dedicated NVS partition.
 * Call after ADC calibration is performed.
 */
void calibration_save(void);

/**
 * Save current settings to NVS (debounced).
 * Call this after any parameter change.
 */
void settings_save(void);

/**
 * Force-save settings immediately (bypass debounce).
 * Use before shutdown or after weld counter increment.
 */
void settings_save_now(void);

/**
 * Reset all settings to factory defaults.
 * Erases NVS and reloads defaults.
 */
void settings_factory_reset(void);

/**
 * Load a preset's values into the active parameters.
 * @param index Preset index (0 to MAX_PRESETS-1)
 */
void settings_load_preset(uint8_t index);

/**
 * Switch to User Defined mode (pulses editable from dashboard).
 * Current pulse values are preserved; only active_preset changes.
 */
void settings_set_user_defined(void);

/**
 * Save explicit parameters into a preset slot.
 * @param index    Preset index (0 to MAX_PRESETS-1)
 * @param name     Preset name (max PRESET_NAME_LEN-1 chars)
 * @param p1       P1 / warm-up (ms), P1 ≤ P2
 * @param t        Pause duration (ms), 0 or 5–150
 * @param p2       P2 / main weld (ms), peak
 * @param p3       P3 / forge (ms), P3 ≤ P2
 * @param p4       P4 / temper (ms), P4 ≤ P3
 */
void settings_save_preset(uint8_t index, const char *name,
                          float p1, float t, float p2,
                          float p3, float p4);

/**
 * Verify a PIN string against the stored PIN.
 * @return true if match
 */
bool settings_verify_pin(const char *pin);

/**
 * Change the stored PIN.
 * @param new_pin 4 ASCII digits, null-terminated
 */
void settings_change_pin(const char *new_pin);

/**
 * Increment weld counter (session + total).
 * Auto-saves total to NVS.
 */
void settings_increment_weld_count(void);

// ============================================================================
// Dynamic Voltage Threshold Getters
// All derived from g_settings.max_supercap_voltage.
// ============================================================================

/** Max charge voltage — charger disabled above this. */
float settings_get_max_voltage(void);

/** "Fully charged" threshold — max - 0.2V (hysteresis for charger re-enable). */
float settings_get_full_voltage(void);

/** Low voltage warning — weak-weld advisory (5.0 V on typical banks). UI shows yellow. */
float settings_get_low_warn(void);

/** Weak-weld advisory threshold — voice warning, welding still allowed. */
float settings_get_weak_warn(void);

/** Low voltage block — fixed SUPERCAP_V_BLOCK (4.7 V). Welding disabled below this. */
float settings_get_low_block(void);

/** Charge 0–100 as voltage / max. Same formula on LCD, TFT, and BLE. */
uint8_t settings_get_charge_percent(float voltage);

/** Contact detection threshold — based on max voltage and contact divider. */
float settings_get_contact_threshold(void);

/**
 * Nudge a parameter by delta. When allow_off, 0 is a legal extra value
 * (OFF / single-pulse). Crossing below min_active snaps to 0; leaving 0
 * snaps up to min_active.
 */
float settings_nudge_param(float current, float delta, float min_active,
                           float max_v, bool allow_off);

/**
 * Clamp a typed or wheel-selected value into range. 0 stays OFF when
 * allow_off; values in (0, min_active) snap up to min_active.
 */
float settings_clamp_param(float value, float min_active, float max_v,
                           bool allow_off);

/**
 * Backend pulse-chain rules. T = 0 is single-pulse: P2/P3/P4 are forced OFF.
 * P3 = 0 also forces P4 OFF. Call after any write to T/P2/P3/P4.
 * @return true if a value was changed
 */
bool settings_sync_pulse_chain(void);

#endif // SETTINGS_H
