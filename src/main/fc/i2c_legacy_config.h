/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once

#ifdef USE_I2C_DEVICE_ADDRESSES

#include "sensors/battery_config_structs.h"

typedef struct {
    uint32_t generation;
    uint32_t features;
    uint32_t capacity;
    batteryMetersConfig_t batteryMeters;
    battery2Config_t battery2;
    uint8_t batteryProfile;
    uint8_t accelerometer;
    uint8_t barometer;
    uint8_t compass;
    uint8_t pitot;
    uint8_t rangefinder;
    uint8_t opticalFlow;
    bool multiBaro;
    bool multiMag;
} i2cLegacyConfigEdit_t;

typedef enum {
    I2C_LEGACY_SETTING_UNHANDLED,
    I2C_LEGACY_SETTING_REJECTED,
    I2C_LEGACY_SETTING_ACCEPTED,
} i2cLegacySettingResult_e;

void i2cLegacyConfigEditInit(i2cLegacyConfigEdit_t *edit);
bool i2cLegacyConfigEditCommit(const i2cLegacyConfigEdit_t *edit);
i2cLegacySettingResult_e i2cLegacySetU8(unsigned settingIndex, uint8_t value);
bool i2cLegacyResetConfig(void);

#endif
