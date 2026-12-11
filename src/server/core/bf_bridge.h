/*
 * libfpv - Betaflight-side glue, C interface usable from libfpv's C++ code.
 * All functions must be called on the simulation thread.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef LIBFPV_BF_BRIDGE_H
#define LIBFPV_BF_BRIDGE_H

#include <stdbool.h>
#include <stdint.h>

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    BFB_CLI_OK = 0,
    BFB_CLI_BUSY = 1,   /* the Configurator is in CLI mode */
    BFB_CLI_ERROR = 2,
};

/* Runs CLI commands (newline separated) and returns the CLI output in
 * *output (free with bfb_free). Never send save/exit/defaults without
 * "noreboot"/"nosave": libfpv filters those before calling this. */
int bfb_cli_run(const char *script, char **output);
void bfb_free(void *p);

typedef struct {
    uint8_t ratesType;
    uint8_t rcRate[3];
    uint8_t rate[3];
    uint8_t expo[3];
    uint16_t rateLimit[3];
    uint8_t profileIndex;
} bfbRates_t;

bool bfb_is_armed(void);
uint32_t bfb_arming_disable_flags(void);
const char *bfb_arming_disable_flag_name(int index);
int bfb_arming_disable_flag_count(void);
bool bfb_failsafe_active(void);
uint32_t bfb_flight_mode_flags(void);
bool bfb_config_dirty(void);
void bfb_write_eeprom(void);
int bfb_cli_mode(void);
bfbRates_t bfb_get_rates(void);

/* Saves pending changes, then makes `path` the active EEPROM (one file per
 * quad preset). A missing file is created with Betaflight defaults.
 * Returns 1 if the file existed, 0 if created, -1 on error. */
int bfb_switch_eeprom(const char *path);
/* Betaflight's own reboot path (re-runs init in-process, like the
 * Configurator's "Save and Reboot"). */
void bfb_reboot(void);
int bfb_reboot_required(void);
/* Forgets the battery so Betaflight detects it again on the next update:
 * the warning and critical voltages follow the new pack's cell count. */
void bfb_battery_reset(void);
/* The quad was moved (teleport): the position estimate restarts at rest
 * from the next sensor readings instead of flying over from the old place. */
void bfb_position_reseed(void);
/* Zeroes the total armed time (the OSD flight timer). */
void bfb_flight_time_reset(void);

/* Gyro/accelerometer/baro calibration after boot still running. */
int bfb_calibrating(void);
/* Betaflight's "props out" setting; the simulated props follow it. */
int bfb_yaw_motors_reversed(void);
/* Armed in crash flip (turtle) mode: the motors spin backwards. */
int bfb_crash_flip_active(void);
/* The OSD DISABLE mode is on: Betaflight clears the OSD. */
int bfb_osd_disabled(void);
/* The BEEPER mode (the pilot's beeper switch) is on. */
int bfb_beeper_switch(void);
/* The USER1 mode (RESPAWN in the Modes tab) is on. */
int bfb_respawn_mode(void);
/* Text of OSD custom message element `index` (0..3, "Custom message N" in
 * the Configurator), drawn wherever the player put that element; up to 16
 * characters, "" draws nothing, NULL gives the element back to Betaflight. */
void bfb_osd_set_host_message(int index, const char *text);
/* Aim mode: the crosshairs and the artificial horizon elements are not
 * drawn; libfpv draws its own aiming dot over the OSD. */
void bfb_osd_set_aim_dot(int on);
/* Shows the boot logo again for its few seconds, as after a power-up. */
void bfb_osd_restart(void);
/* Calibration, RX recovery or boot grace still pending. */
int bfb_settling(void);

/* The GPS feature is on in the active EEPROM. */
int bfb_gps_configured(void);
/* Betaflight booted with the GPS feature on (features apply at boot). */
int bfb_gps_running(void);
/* The active EEPROM turns a feature on or off that the running Betaflight
 * does not have that way yet (features apply at boot), or changes the motor
 * protocol family or bidirectional DShot (the motor driver starts at boot). */
int bfb_features_pending(void);
/* A new drone powers up: blackbox logging follows its blackbox_device. */
void bfb_blackbox_restart(void);
/* The folder blackbox_device VIRTUAL writes LOG00001.BFL... to (it must
 * exist), and how many logs a new one keeps: it deletes all LOG*.BFL there
 * but the newest `keep` (0 = keep all). */
void bfb_blackbox_setup(const char *dir, int keep);
/* The LED strip's last frame (bf_ledstrip.c): for each configured LED, in
 * strip order, its colour (3 bytes RGB) and its position on Betaflight's
 * 16 x 16 LED grid (x << 4 | y). Returns the LED count, 0 when the LED_STRIP
 * feature is off. */
int bfb_led_strip(uint8_t *rgb, uint8_t *xy, int max);
/* Betaflight's debug[] values, as `debug_mode` sets them (the blackbox's
 * debug fields). */
#define BFB_DEBUG_VALUE_COUNT 8
void bfb_debug_values(int16_t out[BFB_DEBUG_VALUE_COUNT]);
/* Feeds Betaflight's virtual GPS: position (metres) and velocity (m/s) in
 * a local east/north/up frame. */
void bfb_gps_update(float east, float north, float up, float vEast, float vNorth, float vUp);
/* Feeds Betaflight's virtual barometer: altitude in metres. */
void bfb_baro_update(float up);
/* The simulated RC link's statistics (D36), like an ExpressLRS receiver
 * reports them over CRSF: link quality 0..100 %, the RF mode (RFMD) the
 * link quality element shows, RSSI dBm, SNR dB and the transmitter's power
 * in mW. Call every step while the link is simulated; Betaflight's OSD,
 * warnings and statistics read them. */
void bfb_rc_link_stats(int lq, int rfMode, int rssiDbm, int snrDb, int txPowerMw);
/* Hands link quality and RSSI back to Betaflight's own sources. While the
 * link is not simulated, the OSD leaves out its elements (RSSI, RSSI dBm,
 * link quality, RSNR, TX power): they would show only defaults. */
void bfb_rc_link_release(void);
/* Makes the home point (same frame) override the one Betaflight sets when
 * arming. Call every step while the host's home applies; when it stops,
 * Betaflight takes the next arming point again. */
void bfb_gps_set_home(float east, float north, float up);
/* Betaflight's GPS lap timer gate; reset also clears the laps (the timer
 * starts at the next pass through the gate) */
void bfb_lap_timer_set_gate(float east, float north, float up, int reset);
/* hand the home point back to Betaflight (the arming point) */
void bfb_gps_release_home(void);
/* A respawned drone's RC link is good at once: ends any failsafe, clears
 * RXLOSS and the failsafe arming block without the recovery delay; arming
 * still needs the arm switch read off from live packets. */
void bfb_rx_recovered(void);

void bfb_ws_set_enabled(int enabled);
void bfb_ws_set_base_port(int basePort);
int bfb_ws_base_port(void);
int bfb_ws_client_count(void);

/* The Configurator's port opened on demand on the local network
 * (LIBFPV_CONFIGURATOR_ON_DEMAND builds, serial_ws_lan.c). available is 0
 * elsewhere, and open then fails. open returns 0 or -1 with the reason in
 * error; host gets this device's address on the network, "" when none. */
int bfb_ws_lan_available(void);
int bfb_ws_lan_open(char *error, size_t errorSize);
void bfb_ws_lan_close(void);
int bfb_ws_lan_is_open(void);
void bfb_ws_lan_host(char *out, size_t size);

#ifdef __cplusplus
}
#endif

#endif
