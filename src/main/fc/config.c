/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#include "build/build_config.h"
#include "build/debug.h"

#include "blackbox/blackbox_io.h"

#include "common/color.h"
#include "common/axis.h"
#include "common/maths.h"
#include "common/filter.h"

#include "config/config_eeprom.h"
#include "config/feature.h"
#include "config/parameter_group.h"
#include "config/parameter_group_ids.h"

#include "drivers/system.h"
#include "drivers/pwm_mapping.h"
#include "drivers/pwm_output.h"
#include "drivers/serial.h"
#include "drivers/timer.h"
#include "drivers/bus_i2c.h"

#include "sensors/sensors.h"
#include "sensors/gyro.h"
#include "sensors/compass.h"
#include "sensors/acceleration.h"
#include "sensors/battery.h"
#include "sensors/boardalignment.h"
#include "sensors/rangefinder.h"
#ifdef USE_I2C_DEVICE_ADDRESSES
#include "config/i2c_device_addresses.h"
#include "drivers/i2c_device_catalog.h"
#include "sensors/barometer.h"
#include "sensors/opflow.h"
#include "sensors/pitotmeter.h"
#include "sensors/multi_sensor.h"
#include "sensors/multi_mag.h"
#endif

#include "io/beeper.h"
#include "io/serial.h"
#include "io/ledstrip.h"
#include "io/gps.h"
#include "io/osd.h"

#include "rx/rx.h"

#include "flight/mixer.h"
#include "flight/servos.h"
#include "flight/pid.h"
#include "flight/imu.h"
#include "flight/failsafe.h"
#include "flight/ez_tune.h"

#include "fc/config.h"
#include "fc/control_profile.h"
#include "fc/i2c_legacy_config.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_controls.h"
#include "fc/rc_curves.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "fc/settings.h"

#include "navigation/navigation.h"

#ifndef DEFAULT_FEATURES
#define DEFAULT_FEATURES 0
#endif

#define BRUSHED_MOTORS_PWM_RATE 16000
#define BRUSHLESS_MOTORS_PWM_RATE 400

#if !defined(VBAT_ADC_CHANNEL)
#define VBAT_ADC_CHANNEL ADC_CHN_NONE
#endif
#if !defined(RSSI_ADC_CHANNEL)
#define RSSI_ADC_CHANNEL ADC_CHN_NONE
#endif
#if !defined(CURRENT_METER_ADC_CHANNEL)
#define CURRENT_METER_ADC_CHANNEL ADC_CHN_NONE
#endif
#if !defined(AIRSPEED_ADC_CHANNEL)
#define AIRSPEED_ADC_CHANNEL ADC_CHN_NONE
#endif

PG_REGISTER_WITH_RESET_TEMPLATE(featureConfig_t, featureConfig, PG_FEATURE_CONFIG, 0);

PG_RESET_TEMPLATE(featureConfig_t, featureConfig,
    .enabledFeatures = DEFAULT_FEATURES | COMMON_DEFAULT_FEATURES
);

// Keep PG version split because USE_AUTO_TRANSITION changes the stored layout only on >512 KB targets.
#ifdef USE_AUTO_TRANSITION
PG_REGISTER_WITH_RESET_TEMPLATE(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 11);
#else
PG_REGISTER_WITH_RESET_TEMPLATE(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 7);
#endif

PG_RESET_TEMPLATE(systemConfig_t, systemConfig,
    .current_profile_index = 0,
    .current_battery_profile_index = 0,
    .current_mixer_profile_index = 0,
    .debug_mode = SETTING_DEBUG_MODE_DEFAULT,
#ifdef USE_DEV_TOOLS
    .groundTestMode = SETTING_GROUND_TEST_MODE_DEFAULT,     // disables motors, set heading trusted for FW (for dev use)
#endif
#ifdef USE_I2C
    .i2c_speed = SETTING_I2C_SPEED_DEFAULT,
#endif
    .throttle_tilt_compensation_strength = SETTING_THROTTLE_TILT_COMP_STR_DEFAULT,      // 0-100, 0 - disabled
#ifdef USE_AUTO_TRANSITION
    .vtolTransitionToFwMinAirspeed = SETTING_VTOL_TRANSITION_TO_FW_MIN_AIRSPEED_CM_S_DEFAULT,
    .vtolTransitionToMcMaxAirspeed = SETTING_VTOL_TRANSITION_TO_MC_MAX_AIRSPEED_CM_S_DEFAULT,
    .vtolFwToMcAutoSwitchAirspeed = SETTING_VTOL_FW_TO_MC_AUTO_SWITCH_AIRSPEED_CM_S_DEFAULT,
    .vtolAutotransitionAlways = SETTING_VTOL_AUTOTRANSITION_ALWAYS_DEFAULT,
    .vtolTransitionLiftMinPercent = SETTING_VTOL_TRANSITION_LIFT_MIN_PERCENT_DEFAULT,
    .vtolTransitionMcAuthorityMinPercent = SETTING_VTOL_TRANSITION_MC_AUTHORITY_MIN_PERCENT_DEFAULT,
    .vtolTransitionFwAuthorityMinPercent = SETTING_VTOL_TRANSITION_FW_AUTHORITY_MIN_PERCENT_DEFAULT,
    .vtolMcProtectionMode = SETTING_VTOL_MC_PROTECTION_MODE_DEFAULT,
    .vtolMcThrReservePercent = SETTING_VTOL_MC_THR_RESERVE_PERCENT_DEFAULT,
#endif
    .craftName = SETTING_NAME_DEFAULT,
    .pilotName = SETTING_NAME_DEFAULT
);

PG_REGISTER_WITH_RESET_TEMPLATE(beeperConfig_t, beeperConfig, PG_BEEPER_CONFIG, 2);

PG_RESET_TEMPLATE(beeperConfig_t, beeperConfig,
                  .beeper_off_flags = 0,
                  .preferred_beeper_off_flags = 0,
                  .dshot_beeper_enabled = SETTING_DSHOT_BEEPER_ENABLED_DEFAULT,
                  .dshot_beeper_tone = SETTING_DSHOT_BEEPER_TONE_DEFAULT,
                  .pwmMode = SETTING_BEEPER_PWM_MODE_DEFAULT,
);

PG_REGISTER_WITH_RESET_TEMPLATE(adcChannelConfig_t, adcChannelConfig, PG_ADC_CHANNEL_CONFIG, 0);

PG_RESET_TEMPLATE(adcChannelConfig_t, adcChannelConfig,
    .adcFunctionChannel = {
        [ADC_BATTERY]   = VBAT_ADC_CHANNEL,
        [ADC_RSSI]      = RSSI_ADC_CHANNEL,
        [ADC_CURRENT]   = CURRENT_METER_ADC_CHANNEL,
        [ADC_AIRSPEED]  = AIRSPEED_ADC_CHANNEL,
    }
);

#define SAVESTATE_NONE 0
#define SAVESTATE_SAVEONLY 1
#define SAVESTATE_SAVEANDNOTIFY 2

static uint8_t saveState = SAVESTATE_NONE;

void validateNavConfig(void)
{
    // Make sure minAlt is not more than maxAlt, maxAlt cannot be set lower than 500.
    navConfigMutable()->general.land_slowdown_minalt = MIN(navConfig()->general.land_slowdown_minalt, navConfig()->general.land_slowdown_maxalt - 100);
}


// Stubs to handle target-specific configs
__attribute__((weak)) void validateAndFixTargetConfig(void)
{
#if !defined(SITL_BUILD)
    __NOP();
#endif
}

__attribute__((weak)) void targetConfiguration(void)
{
#if !defined(SITL_BUILD)
    __NOP();
#endif
}

#ifdef SWAP_SERIAL_PORT_0_AND_1_DEFAULTS
#define FIRST_PORT_INDEX 1
#define SECOND_PORT_INDEX 0
#else
#define FIRST_PORT_INDEX 0
#define SECOND_PORT_INDEX 1
#endif

uint32_t getLooptime(void)
{
    return gyroConfig()->looptime;
}

uint32_t getGyroLooptime(void)
{
    return gyro.targetLooptime;
}

void validateAndFixConfig(void)
{

#ifdef USE_ADAPTIVE_FILTER
//     gyroConfig()->adaptiveFilterMinHz has to be at least 5 units lower than gyroConfig()->gyro_main_lpf_hz
     if (gyroConfig()->adaptiveFilterMinHz + 5 > gyroConfig()->gyro_main_lpf_hz) {
        gyroConfigMutable()->adaptiveFilterMinHz = gyroConfig()->gyro_main_lpf_hz - 5;
    }
    //gyroConfig()->adaptiveFilterMaxHz has to be at least 5 units higher than gyroConfig()->gyro_main_lpf_hz
    if (gyroConfig()->adaptiveFilterMaxHz - 5 < gyroConfig()->gyro_main_lpf_hz) {
        gyroConfigMutable()->adaptiveFilterMaxHz = gyroConfig()->gyro_main_lpf_hz + 5;
    }
#endif

    if (accelerometerConfig()->acc_notch_cutoff >= accelerometerConfig()->acc_notch_hz) {
        accelerometerConfigMutable()->acc_notch_hz = 0;
    }

    // Disable unused features
    featureClear(FEATURE_UNUSED_1 | FEATURE_UNUSED_3 | FEATURE_UNUSED_4 | FEATURE_UNUSED_5 | FEATURE_UNUSED_6 | FEATURE_UNUSED_7 | FEATURE_UNUSED_8 | FEATURE_UNUSED_9 | FEATURE_UNUSED_10);

#if defined(USE_LED_STRIP) && (defined(USE_SOFTSERIAL1) || defined(USE_SOFTSERIAL2))
    if (featureConfigured(FEATURE_SOFTSERIAL) && featureConfigured(FEATURE_LED_STRIP)) {
        const timerHardware_t *ledTimerHardware = timerGetByTag(IO_TAG(WS2811_PIN), TIM_USE_ANY);
        if (ledTimerHardware != NULL) {
            bool sameTimerUsed = false;

#if defined(USE_SOFTSERIAL1)
            const timerHardware_t *ss1TimerHardware = timerGetByTag(IO_TAG(SOFTSERIAL_1_RX_PIN), TIM_USE_ANY);
            if (ss1TimerHardware != NULL && ss1TimerHardware->tim == ledTimerHardware->tim) {
                sameTimerUsed = true;
            }
#endif
#if defined(USE_SOFTSERIAL2)
            const timerHardware_t *ss2TimerHardware = timerGetByTag(IO_TAG(SOFTSERIAL_2_RX_PIN), TIM_USE_ANY);
            if (ss2TimerHardware != NULL && ss2TimerHardware->tim == ledTimerHardware->tim) {
                sameTimerUsed = true;
            }
#endif
            if (sameTimerUsed) {
                // led strip needs the same timer as softserial
                featureClear(FEATURE_LED_STRIP);
            }
        }
    }
#endif

#ifndef USE_SERVO_SBUS
    if (servoConfig()->servo_protocol == SERVO_TYPE_SBUS || servoConfig()->servo_protocol == SERVO_TYPE_SBUS_PWM) {
        servoConfigMutable()->servo_protocol = SERVO_TYPE_PWM;
    }
#endif

    if (!isSerialConfigValid(serialConfigMutable())) {
        pgResetCopy(serialConfigMutable(), PG_SERIAL_CONFIG);
    }

    // Ensure sane values of navConfig settings
    validateNavConfig();

    // Limitations of different protocols
#if !defined(USE_DSHOT)
    // Named explicitly rather than tested as "above BRUSHED". This is a DSHOT
    // check, and the enum has since grown a UART protocol above DSHOT600 that a
    // build without DSHOT can still drive perfectly well - a range test would
    // quietly rewrite it to MULTISHOT on every boot.
    if (motorConfig()->motorPwmProtocol >= PWM_TYPE_DSHOT150 &&
        motorConfig()->motorPwmProtocol <= PWM_TYPE_DSHOT600) {
        motorConfigMutable()->motorPwmProtocol = PWM_TYPE_MULTISHOT;
    }
#endif

#if !defined(USE_MOTOR_SRXL2)
    // A configuration restored onto a build without the driver would keep SRXL2
    // selected, and nothing would drive the motors: the branch that installs the
    // SRXL2 writer is compiled out, so the writer stays null, while the protocol
    // is not timer-based and so escapes the "not enough outputs" check too. The
    // result is a model that arms and does nothing, which is the one outcome
    // worth spending a boot-time rewrite on.
    if (motorConfig()->motorPwmProtocol == PWM_TYPE_SRXL2) {
        motorConfigMutable()->motorPwmProtocol = PWM_TYPE_STANDARD;
    }
#else
    // Reverse is either off or one of the channels a Smart ESC can be programmed
    // to watch, which Spektrum document as 5 to 9. The setting's range cannot
    // express "zero, or five to nine", so anything between is normalised here:
    // channel 1 aliases the throttle and the driver refuses it outright, and 2
    // to 4 would be sent faithfully to an ESC with no way to act on them. Both
    // used to leave a reverse mode the Configurator offered and nothing
    // performed. Corrected to off, where it can be seen.
    const uint8_t reverseChannel = motorConfig()->srxl2ReverseChannel;
    if (reverseChannel != 0 && (reverseChannel < 5 || reverseChannel > 9)) {
        motorConfigMutable()->srxl2ReverseChannel = 0;
    }
#endif

    // Call target-specific validation function
    validateAndFixTargetConfig();

#ifdef USE_MAG
    if (compassConfig()->mag_align == ALIGN_DEFAULT) {
        compassConfigMutable()->mag_align = CW270_DEG_FLIP;
    }
#endif

    if (settingsValidate(NULL)) {
        DISABLE_ARMING_FLAG(ARMING_DISABLED_INVALID_SETTING);
    } else {
        ENABLE_ARMING_FLAG(ARMING_DISABLED_INVALID_SETTING);
    }
}

void applyAndSaveBoardAlignmentDelta(int16_t roll, int16_t pitch)
{
    updateBoardAlignment(roll, pitch);
    saveConfigAndNotify();
}

// Default settings
void createDefaultConfig(void)
{
    // Radio
#ifdef RX_CHANNELS_TAER
    parseRcChannels("TAER1234");
#else
    parseRcChannels("AETR1234");
#endif

#ifdef USE_BLACKBOX
#ifdef ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
    featureSet(FEATURE_BLACKBOX);
#endif
#endif

    featureSet(FEATURE_AIRMODE);

    targetConfiguration();

#ifdef MSP_UART
    int port = findSerialPortIndexByIdentifier(MSP_UART);
    if (port) {
        serialConfigMutable()->portConfigs[port].functionMask = FUNCTION_MSP;
        serialConfigMutable()->portConfigs[port].msp_baudrateIndex = BAUD_115200;
    }
#endif
}

void resetConfigs(void)
{
    pgResetAll(MAX_PROFILE_COUNT);
    pgActivateProfile(0);

    createDefaultConfig();

    setConfigProfile(getConfigProfile());
#ifdef USE_LED_STRIP
    reevaluateLedConfig();
#endif
}

static void activateConfig(void)
{
    activateControlConfig();
    activateBatteryProfile();
    activateMixerConfig();

    resetAdjustmentStates();

    updateUsedModeActivationConditionFlags();

    failsafeReset();

    accSetCalibrationValues();
    accInitFilters();

    imuConfigure();

    pidInit();

    navigationUsePIDs();
}

void readEEPROM(void)
{
    // Sanity check, read flash
    if (!loadEEPROM()) {
#ifdef USE_I2C_DEVICE_ADDRESSES
        // Controlled auto-write may fail. Keep safe RAM defaults and service recovery.
        if (!i2cDeviceAddressIsRecoveryRequired()) {
            failureMode(FAILURE_INVALID_EEPROM_CONTENTS);
        }
#else
        failureMode(FAILURE_INVALID_EEPROM_CONTENTS);
#endif
    }

    setConfigProfile(getConfigProfile());
    setConfigBatteryProfile(getConfigBatteryProfile());
    setConfigMixerProfile(getConfigMixerProfile());

#ifdef USE_I2C_DEVICE_ADDRESSES
    i2cDeviceAddressDependencies_t dependencies;
    i2cRegistryGetDependencies(&dependencies);
    i2cDeviceAddressBootLoad(getI2CAddressBootInspection(), &dependencies);
    if (i2cDeviceAddressIsRecoveryRequired()) {
        return;
    }
    i2cAddressConfirmBootFlash();
#endif
    validateAndFixConfig();
    activateConfig();
}

void processSaveConfigAndNotify(void)
{
    suspendRxSignal();
    if (!writeEEPROM()) {
        resumeRxSignal();
        return;
    }
    readEEPROM();
    resumeRxSignal();
    beeper(BEEPER_ACTION_SUCCESS);
#ifdef USE_OSD
    osdShowEEPROMSavedNotification();
#endif
}

#ifdef USE_I2C_DEVICE_ADDRESSES
static bool i2cRegistryValidateCurrentConfig(void);
#endif

bool writeEEPROM(void)
{
#ifdef USE_I2C_DEVICE_ADDRESSES
    if (!i2cRegistryValidateCurrentConfig()) { return false; }
#endif
    return writeConfigToEEPROM();
}

#ifdef USE_I2C_DEVICE_ADDRESSES
bool writeI2cRecoveryEEPROM(void)
{
    return i2cRegistryValidateCurrentConfig() && writeConfigToEEPROMForI2cRecovery();
}
#endif

void resetEEPROM(void)
{
    resetConfigs();
}

void ensureEEPROMContainsValidData(void)
{
#ifdef USE_I2C_DEVICE_ADDRESSES
    if (getI2CAddressBootInspection()->globalValid) {
        return;
    }
#else
    if (isEEPROMContentValid()) {
        return;
    }
#endif
    resetEEPROM();
    suspendRxSignal();
#ifdef USE_I2C_DEVICE_ADDRESSES
    writeConfigToEEPROMControlled();
#else
    writeEEPROM();
#endif
    resumeRxSignal();
}

/*
 * Used to save the EEPROM and notify the user with beeps and OSD notifications.
 * This consolidates all save calls in the loop in to a single save operation. This save is actioned in the next loop, if the model is disarmed.
 */
void saveConfigAndNotify(void)
{
#ifdef USE_OSD
    osdStartedSaveProcess();
#endif
    saveState = SAVESTATE_SAVEANDNOTIFY;
}

/*
 * Used to save the EEPROM without notifications. Can be used instead of writeEEPROM() if no reboot is called after the write.
 * This consolidates all save calls in the loop in to a single save operation. This save is actioned in the next loop, if the model is disarmed.
 * If any save with notifications are requested, notifications are shown.
 */
void saveConfig(void)
{
    if (saveState != SAVESTATE_SAVEANDNOTIFY) {
        saveState = SAVESTATE_SAVEONLY;
    }
}

void processDelayedSave(void)
{
#ifdef USE_I2C_DEVICE_ADDRESSES
    if (i2cDeviceAddressRuntimeResetPending()) { saveState = SAVESTATE_NONE; return; }
#endif
    if (saveState == SAVESTATE_SAVEANDNOTIFY) {
        processSaveConfigAndNotify();
        saveState = SAVESTATE_NONE;
    } else if (saveState == SAVESTATE_SAVEONLY) {
        suspendRxSignal();
        writeEEPROM();
        resumeRxSignal();
        saveState = SAVESTATE_NONE;
    }
}

uint8_t getConfigProfile(void)
{
    return systemConfig()->current_profile_index;
}

bool setConfigProfile(uint8_t profileIndex)
{
    bool ret = true; // return true if current_profile_index has changed
    if (systemConfig()->current_profile_index == profileIndex) {
        ret =  false;
    }
    if (profileIndex >= MAX_PROFILE_COUNT) {// sanity check
        profileIndex = 0;
    }
    pgActivateProfile(profileIndex);
    systemConfigMutable()->current_profile_index = profileIndex;
    // set the control rate profile to match
    setControlProfile(profileIndex);
#ifdef USE_EZ_TUNE
    ezTuneUpdate();
#endif
    return ret;
}

bool setConfigProfileAndWriteEEPROM(uint8_t profileIndex)
{
    const uint8_t previous = getConfigProfile();
    if (setConfigProfile(profileIndex)) {
        // profile has changed, so ensure current values saved before new profile is loaded
        suspendRxSignal();
        const bool saved = writeEEPROM();
        if (saved) { readEEPROM(); }
        else { setConfigProfile(previous); }
        resumeRxSignal();
        if (!saved) { return false; }
    }
    beeperConfirmationBeeps(profileIndex + 1);
    return true;
}

uint8_t getConfigBatteryProfile(void)
{
    return systemConfig()->current_battery_profile_index;
}

bool setConfigBatteryProfile(uint8_t profileIndex)
{
    bool ret = true; // return true if current_battery_profile_index has changed
    if (systemConfig()->current_battery_profile_index == profileIndex) {
        ret =  false;
    }
    if (profileIndex >= MAX_BATTERY_PROFILE_COUNT) {// sanity check
        profileIndex = 0;
    }
    systemConfigMutable()->current_battery_profile_index = profileIndex;
    setBatteryProfile(profileIndex);
    return ret;
}

bool setConfigBatteryProfileAndWriteEEPROM(uint8_t profileIndex)
{
    const uint8_t previous = getConfigBatteryProfile();
    const uint8_t previousControl = getConfigProfile();
    if (setConfigBatteryProfile(profileIndex)) {
        // profile has changed, so ensure current values saved before new profile is loaded
        suspendRxSignal();
        const bool saved = writeEEPROM();
        if (saved) { readEEPROM(); }
        else { setConfigBatteryProfile(previous); setConfigProfile(previousControl); }
        resumeRxSignal();
        if (!saved) { return false; }
    }
    beeperConfirmationBeeps(profileIndex + 1);
    return true;
}

uint8_t getConfigMixerProfile(void)
{
    return systemConfig()->current_mixer_profile_index;
}

bool setConfigMixerProfile(uint8_t profileIndex)
{
    bool ret = true; // return true if current_mixer_profile_index has changed
    if (systemConfig()->current_mixer_profile_index == profileIndex) {
        ret =  false;
    }
    if (profileIndex >= MAX_MIXER_PROFILE_COUNT) {// sanity check
        profileIndex = 0;
    }
    systemConfigMutable()->current_mixer_profile_index = profileIndex;
    return ret;
}

bool setConfigMixerProfileAndWriteEEPROM(uint8_t profileIndex)
{
    const uint8_t previous = getConfigMixerProfile();
    if (setConfigMixerProfile(profileIndex)) {
        // profile has changed, so ensure current values saved before new profile is loaded
        suspendRxSignal();
        const bool saved = writeEEPROM();
        if (saved) { readEEPROM(); }
        else { setConfigMixerProfile(previous); }
        resumeRxSignal();
        if (!saved) { return false; }
    }
    beeperConfirmationBeeps(profileIndex + 1);
    return true;
}

void setGyroCalibration(float getGyroZero[XYZ_AXIS_COUNT])
{
    gyroConfigMutable()->gyro_zero_cal[X] = (int16_t) getGyroZero[X];
    gyroConfigMutable()->gyro_zero_cal[Y] = (int16_t) getGyroZero[Y];
    gyroConfigMutable()->gyro_zero_cal[Z] = (int16_t) getGyroZero[Z];
}

void setGravityCalibration(float getGravity)
{
    gyroConfigMutable()->gravity_cmss_cal = getGravity;
}

void beeperOffSet(uint32_t mask)
{
    beeperConfigMutable()->beeper_off_flags |= mask;
}

void beeperOffSetAll(uint8_t beeperCount)
{
    beeperConfigMutable()->beeper_off_flags = (1 << beeperCount) -1;
}

void beeperOffClear(uint32_t mask)
{
    beeperConfigMutable()->beeper_off_flags &= ~(mask);
}

void beeperOffClearAll(void)
{
    beeperConfigMutable()->beeper_off_flags = 0;
}

uint32_t getBeeperOffMask(void)
{
    return beeperConfig()->beeper_off_flags;
}

void setBeeperOffMask(uint32_t mask)
{
    beeperConfigMutable()->beeper_off_flags = mask;
}

uint32_t getPreferredBeeperOffMask(void)
{
    return beeperConfig()->preferred_beeper_off_flags;
}

void setPreferredBeeperOffMask(uint32_t mask)
{
    beeperConfigMutable()->preferred_beeper_off_flags = mask;
}

#ifdef USE_I2C_DEVICE_ADDRESSES
/* Stable selections mirror the audited physical manifest, never native enum ordinals. */
static void legacyDependencies(const i2cLegacyConfigEdit_t *edit, i2cDeviceAddressDependencies_t *d)
{
    memset(d, 0, sizeof(*d));
    d->targetVerified = true;
    d->reservationsComplete = true;
    d->bmp280AdapterApproved = true;
    switch (edit->barometer) {
    case BARO_NONE: case BARO_MSP: case BARO_CRSF: case BARO_FAKE: d->barometer = I2C_DEVICE_SELECTION_NONE; break;
    case BARO_AUTODETECT: d->barometer = I2C_DEVICE_SELECTION_AUTO; break;
    case BARO_BMP280: d->barometer = 0x0102; break;
    case BARO_SPL06: d->barometer = 0x0104; break;
    case BARO_MS5611: d->barometer = 0x0106; break;
    case BARO_DPS310: d->barometer = 0x0107; break;
    default: d->unresolvedBusMask |= 1u << 2; break;
    }
    switch (edit->compass) {
    case MAG_NONE: case MAG_MSP: case MAG_FAKE: d->magnetometer = I2C_DEVICE_SELECTION_NONE; break;
    case MAG_AUTODETECT: d->magnetometer = I2C_DEVICE_SELECTION_AUTO; break;
    case MAG_HMC5883: d->magnetometer = 0x0201; break;
    case MAG_QMC5883: d->magnetometer = 0x0202; break;
    case MAG_QMC5883P: d->magnetometer = 0x0203; break;
    case MAG_AK8963: d->magnetometer = 0x0204; break;
    case MAG_AK8975: d->magnetometer = 0x0205; break;
    case MAG_MAG3110: d->magnetometer = 0x0206; break;
    case MAG_IST8310: d->magnetometer = 0x0208; break;
    case MAG_RM3100: d->magnetometer = I2C_DEVICE_SELECTION_NONE; break; // SPI-only on this target.
    case MAG_IST8308: d->magnetometer = 0x0209; break;
    case MAG_LIS3MDL: d->magnetometer = 0x0207; break;
    case MAG_MLX90393: d->magnetometer = 0x020b; break;
    case MAG_VCM5883: d->magnetometer = 0x020a; break;
    case MAG_LIS2MDL: d->magnetometer = 0x020c; break;
    default: d->unresolvedBusMask |= 1u << 1; break;
    }
    switch (edit->pitot) {
    case PITOT_NONE: case PITOT_ADC: case PITOT_VIRTUAL: case PITOT_FAKE: case PITOT_MSP: d->pitot = I2C_DEVICE_SELECTION_NONE; break;
    case PITOT_AUTODETECT: d->pitot = I2C_DEVICE_SELECTION_AUTO; break;
    case PITOT_MS4525: d->pitot = 0x0301; break;
    case PITOT_DLVR: d->pitot = 0x0302; break;
    case PITOT_MS5525: d->pitot = 0x0303; break;
    default: d->unresolvedBusMask |= 1u << 2; break;
    }
    switch (edit->rangefinder) {
    case RANGEFINDER_VL53L0X: d->rangefinder = 0x0402; break;
    case RANGEFINDER_VL53L1X: d->rangefinder = 0x0403; break;
    case RANGEFINDER_US42: d->rangefinder = 0x0404; break;
    case RANGEFINDER_TOF10102I2C: d->rangefinder = 0x0406; break;
    case RANGEFINDER_TERARANGER_EVO: d->rangefinder = 0x0405; break;
    case RANGEFINDER_SRF10: d->unresolvedBusMask |= 1u << 1; break;
    default: d->rangefinder = I2C_DEVICE_SELECTION_NONE; break;
    }
#ifdef USE_MULTI_SENSOR
    d->multiBaro = edit->multiBaro;
#endif
#ifdef USE_MULTI_MAG
    d->multiMag = edit->multiMag;
#endif
    const batteryMetersConfig_t *meters = &edit->batteryMeters;
    d->batteryCurrentEnabled = (edit->features & FEATURE_CURRENT_METER) != 0;
    d->batteryCurrentType = meters->current.type;
#ifdef USE_ADC
    d->batteryVoltageEnabled = (edit->features & FEATURE_VBAT) != 0;
    d->batteryVoltageType = meters->voltage.type;
#endif
#ifdef USE_INA226
    // Detection initializes the physical INA even when monitoring is disabled by a feature bit.
    d->ina226Enabled = d->batteryCurrentType == CURRENT_SENSOR_INA226
        || d->batteryVoltageType == VOLTAGE_SENSOR_INA226;
    d->ina226Bus = meters->ina226.i2cBus;
    d->ina226Address = meters->ina226.i2cAddress;
#endif
    const battery2Config_t *battery2 = &edit->battery2;
    d->battery2VoltageEnabled = battery2->voltageEnabled;
    d->battery2CurrentEnabled = battery2->currentEnabled;
    d->battery2VoltageSensor = battery2->voltageSensor;
    d->battery2CurrentSensor = battery2->currentSensor;
    d->battery2CanBatteryId = battery2->canBatteryId;
#ifdef USE_BATTERY2_INA2XX
    d->ina2xxEnabled = (d->battery2VoltageEnabled && d->battery2VoltageSensor == BATTERY2_SENSOR_I2C)
        || (d->battery2CurrentEnabled && d->battery2CurrentSensor == BATTERY2_SENSOR_I2C);
    d->ina2xxAddress = battery2->currentI2cAddress;
#endif
#ifdef USE_DASHBOARD
    d->oledEnabled = (edit->features & FEATURE_DASHBOARD) != 0;
#endif
#ifdef USE_I2C_IO_EXPANDER
    d->pcf8574Enabled = true;
#endif
#if defined(USE_1WIRE) && defined(USE_1WIRE_DS2482)
    d->ds2482Enabled = true;
#endif
}

void i2cRegistryGetDependencies(i2cDeviceAddressDependencies_t *d)
{
    i2cLegacyConfigEdit_t edit;
    i2cLegacyConfigEditInit(&edit);
    legacyDependencies(&edit, d);
}

bool i2cRegistryDependenciesValid(void)
{
    i2cDeviceAddressDependencies_t d;
    i2cDeviceAddressError_t error;
    i2cRegistryGetDependencies(&d);
    return i2cDeviceAddressValidate(i2cDeviceAddressPending(), &d, &error);
}

_Static_assert(sizeof(i2cLegacyConfigEdit_t) <= 256, "I2C legacy candidate exceeds its RAM budget");

void i2cLegacyConfigEditInit(i2cLegacyConfigEdit_t *edit)
{
    *edit = (i2cLegacyConfigEdit_t){
        .generation = i2cDeviceAddressState()->configGeneration,
        .features = featureMask(),
        .capacity = currentBatteryProfile ? currentBatteryProfile->capacity.value : 0,
        .batteryMeters = *batteryMetersConfig(),
        .battery2 = *battery2Config(),
        .batteryProfile = getConfigBatteryProfile(),
        .accelerometer = accelerometerConfig()->acc_hardware,
        .barometer = barometerConfig()->baro_hardware,
        .compass = compassConfig()->mag_hardware,
        .pitot = pitotmeterConfig()->pitot_hardware,
        .rangefinder = rangefinderConfig()->rangefinder_hardware,
#ifdef USE_OPFLOW
        .opticalFlow = opticalFlowConfig()->opflow_hardware,
#endif
#ifdef USE_MULTI_SENSOR
        .multiBaro = multiSensorConfig()->baroEnabled,
#endif
#ifdef USE_MULTI_MAG
        .multiMag = multiMagConfig()->enabled,
#endif
    };
}

static bool prepareLegacyConfigEdit(const i2cLegacyConfigEdit_t *edit)
{
    i2cDeviceAddressDependencies_t candidate;
    i2cDeviceAddressError_t error;
    const i2cDeviceAddressState_t *state = i2cDeviceAddressState();
    if (!state->bootCaptured || state->bootInvalidLatched || state->configGeneration != edit->generation) {
        return false;
    }

    legacyDependencies(edit, &candidate);
    const i2cDeviceAddressRegistry_t *pending = i2cDeviceAddressPending();
    if (i2cDeviceAddressDependenciesEqual(&candidate, i2cDeviceAddressPendingDependencies())) {
        return i2cDeviceAddressValidate(pending, &candidate, &error);
    }
    return i2cDeviceAddressCommit(pending, &candidate, ARMING_FLAG(ARMED), edit->generation, &error);
}

bool i2cLegacyConfigEditCommit(const i2cLegacyConfigEdit_t *edit)
{
    if (edit->batteryProfile != getConfigBatteryProfile() || !prepareLegacyConfigEdit(edit)) {
        return false;
    }

    // All validation has succeeded. MSP, CLI and the arming state run cooperatively.
    featureConfigMutable()->enabledFeatures = edit->features;
    *batteryMetersConfigMutable() = edit->batteryMeters;
    *battery2ConfigMutable() = edit->battery2;
    if (currentBatteryProfile) {
        currentBatteryProfileMutable->capacity.value = edit->capacity;
    }
    accelerometerConfigMutable()->acc_hardware = edit->accelerometer;
    barometerConfigMutable()->baro_hardware = edit->barometer;
    compassConfigMutable()->mag_hardware = edit->compass;
    pitotmeterConfigMutable()->pitot_hardware = edit->pitot;
    rangefinderConfigMutable()->rangefinder_hardware = edit->rangefinder;
#ifdef USE_OPFLOW
    opticalFlowConfigMutable()->opflow_hardware = edit->opticalFlow;
#endif
#ifdef USE_MULTI_SENSOR
    multiSensorConfigMutable()->baroEnabled = edit->multiBaro;
#endif
#ifdef USE_MULTI_MAG
    multiMagConfigMutable()->enabled = edit->multiMag;
#endif
    return true;
}

i2cLegacySettingResult_e i2cLegacySetU8(unsigned settingIndex, uint8_t value)
{
    i2cLegacyConfigEdit_t edit;
    i2cLegacyConfigEditInit(&edit);
    switch (settingIndex) {
#ifdef SETTING_BARO_HARDWARE
    case SETTING_BARO_HARDWARE: edit.barometer = value; break;
#endif
#ifdef SETTING_MAG_HARDWARE
    case SETTING_MAG_HARDWARE: edit.compass = value; break;
#endif
#ifdef SETTING_PITOT_HARDWARE
    case SETTING_PITOT_HARDWARE: edit.pitot = value; break;
#endif
#ifdef SETTING_RANGEFINDER_HARDWARE
    case SETTING_RANGEFINDER_HARDWARE: edit.rangefinder = value; break;
#endif
#ifdef SETTING_MULTI_BARO_ENABLED
    case SETTING_MULTI_BARO_ENABLED: edit.multiBaro = value != 0; break;
#endif
#ifdef SETTING_MULTI_MAG_ENABLED
    case SETTING_MULTI_MAG_ENABLED: edit.multiMag = value != 0; break;
#endif
#ifdef SETTING_VBAT_METER_TYPE
    case SETTING_VBAT_METER_TYPE: edit.batteryMeters.voltage.type = value; break;
#endif
    case SETTING_CURRENT_METER_TYPE: edit.batteryMeters.current.type = value; break;
#ifdef SETTING_INA_BUS
    case SETTING_INA_BUS: edit.batteryMeters.ina226.i2cBus = value; break;
#endif
#ifdef SETTING_INA_ADDRESS
    case SETTING_INA_ADDRESS: edit.batteryMeters.ina226.i2cAddress = value; break;
#endif
    default: return I2C_LEGACY_SETTING_UNHANDLED;
    }

    const setting_t *setting = settingGet(settingIndex);
    if (value < settingGetMin(setting) || value > settingGetMax(setting) || !i2cLegacyConfigEditCommit(&edit)) {
        return I2C_LEGACY_SETTING_REJECTED;
    }
    return I2C_LEGACY_SETTING_ACCEPTED;
}

bool i2cLegacyResetConfig(void)
{
    if (i2cDeviceAddressPending()->count || i2cDeviceAddressIsRecoveryRequired() ||
        i2cRegistryTransactionBusy() || ARMING_FLAG(ARMED)) {
        return false;
    }

    // Synchronous cooperative reset; keep the bounded reset scratch off the MSP stack.
    static i2cLegacyConfigEdit_t edit;
    i2cLegacyConfigEditInit(&edit);
    if (!pgResetCopy(&edit.batteryMeters, PG_BATTERY_METERS_CONFIG) ||
        !pgResetCopy(&edit.battery2, PG_BATTERY2_CONFIG)) {
        return false;
    }

    // MATEKH743HD targetConfiguration only changes PINIO and beeper settings.
    // Read the same reset templates as resetConfigs without writing any live PG.
#define READ_RESET_FIELD(type, pgn, member, selector) do { \
        static type defaults; \
        if (!pgResetCopy(&defaults, pgn)) { return false; } \
        edit.selector = defaults.member; \
    } while (0)
    READ_RESET_FIELD(featureConfig_t, PG_FEATURE_CONFIG, enabledFeatures, features);
    READ_RESET_FIELD(barometerConfig_t, PG_BAROMETER_CONFIG, baro_hardware, barometer);
    READ_RESET_FIELD(compassConfig_t, PG_COMPASS_CONFIG, mag_hardware, compass);
    READ_RESET_FIELD(pitotmeterConfig_t, PG_PITOTMETER_CONFIG, pitot_hardware, pitot);
    READ_RESET_FIELD(rangefinderConfig_t, PG_RANGEFINDER_CONFIG, rangefinder_hardware, rangefinder);
#ifdef USE_MULTI_SENSOR
    READ_RESET_FIELD(multiSensorConfig_t, PG_MULTI_SENSOR_CONFIG, baroEnabled, multiBaro);
#endif
#ifdef USE_MULTI_MAG
    READ_RESET_FIELD(multiMagConfig_t, PG_MULTI_MAG_CONFIG, enabled, multiMag);
#endif
#undef READ_RESET_FIELD
    if (!prepareLegacyConfigEdit(&edit)) {
        return false;
    }

    i2cDeviceAddressRequireResetReboot();
    // Resetting live mixer/RX/calibration requires a clean initialization before flight.
    mixerResetDisarmedMotors();
    stopMotors();
    resetEEPROM();
    return true;
}

static bool i2cRegistryValidateCurrentConfig(void)
{
    i2cDeviceAddressDependencies_t current;
    i2cDeviceAddressError_t error;
    i2cRegistryGetDependencies(&current);
    return i2cDeviceAddressDependenciesEqual(&current, i2cDeviceAddressPendingDependencies())
        && i2cDeviceAddressValidate(i2cDeviceAddressPending(), &current, &error);
}
#endif
