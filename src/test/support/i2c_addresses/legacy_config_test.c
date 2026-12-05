/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "config/i2c_device_addresses.h"
#include "config/parameter_group_ids.h"
#include "drivers/i2c_device_catalog.h"
#include "fc/i2c_legacy_config.h"
#include "fc/runtime_config.h"
#include "msp/msp.h"
#include "msp/msp_protocol.h"
#include "msp/msp_protocol_v2_inav.h"
#include "sensors/battery2_config_msp.h"

#define USE_BARO
#define USE_MAG
#define USE_PITOT
#define USE_RANGEFINDER
#define USE_OPFLOW
#define USE_DASHBOARD
#define USE_MULTI_SENSOR
#define USE_MULTI_MAG

typedef struct { uint8_t baro_hardware; } barometerConfig_t;
typedef struct { uint8_t mag_hardware; } compassConfig_t;
typedef struct { uint8_t pitot_hardware; } pitotmeterConfig_t;
typedef struct { uint8_t rangefinder_hardware; } rangefinderConfig_t;
typedef struct { bool baroEnabled; } multiSensorConfig_t;
typedef struct { bool enabled; } multiMagConfig_t;
typedef struct { uint32_t enabledFeatures; } featureConfig_t;
static barometerConfig_t barometer;
static compassConfig_t compass;
static pitotmeterConfig_t pitotmeter;
static rangefinderConfig_t rangefinder;
static multiSensorConfig_t multiSensor;
static multiMagConfig_t multiMag;
static featureConfig_t features;
static struct { uint8_t acc_hardware; } accelerometer;
static struct { uint8_t opflow_hardware; } opticalFlow;
static batteryMetersConfig_t meters;
static battery2Config_t battery2;
static batteryProfile_t profile;
static const batteryProfile_t *currentBatteryProfile = &profile;
#define currentBatteryProfileMutable (&profile)

#define barometerConfig() (&barometer)
#define compassConfig() (&compass)
#define pitotmeterConfig() (&pitotmeter)
#define rangefinderConfig() (&rangefinder)
#define accelerometerConfig() (&accelerometer)
#define opticalFlowConfig() (&opticalFlow)
#define batteryMetersConfig() (&meters)
#define battery2Config() (&battery2)
#define multiSensorConfig() (&multiSensor)
#define multiMagConfig() (&multiMag)

#define barometerConfigMutable() barometerConfig()
#define compassConfigMutable() compassConfig()
#define pitotmeterConfigMutable() pitotmeterConfig()
#define rangefinderConfigMutable() rangefinderConfig()
#define accelerometerConfigMutable() accelerometerConfig()
#define opticalFlowConfigMutable() opticalFlowConfig()
#define batteryMetersConfigMutable() batteryMetersConfig()
#define battery2ConfigMutable() battery2Config()
#define multiSensorConfigMutable() multiSensorConfig()
#define multiMagConfigMutable() multiMagConfig()
#define featureConfigMutable() (&features)

#define SETTING_CURRENT_METER_TYPE 1
#define SETTING_INA_ADDRESS 2
#define SETTING_INA_BUS 3
typedef struct { uint8_t min, max; } setting_t;
static const setting_t settings[] = { {0, 0}, {0, CURRENT_SENSOR_MAX}, {0x40, 0x4f}, {1, 4} };
static const setting_t *settingGet(unsigned index) { return &settings[index]; }
static uint8_t settingGetMin(const setting_t *setting) { return setting->min; }
static uint8_t settingGetMax(const setting_t *setting) { return setting->max; }
static uint8_t getConfigBatteryProfile(void) { return 0; }
static uint32_t featureMask(void) { return features.enabledFeatures; }
static bool i2cRegistryTransactionBusy(void) { return false; }
static bool pgResetCopy(void *copy, int pgn);
static void resetEEPROM(void);
#define MAX_SUPPORTED_MOTORS 4
static int16_t motor_disarmed[MAX_SUPPORTED_MOTORS];
static int motorZeroCommand;
static unsigned motorStops;
static void stopMotors(void) { motorStops++; }
static void mixerResetDisarmedMotors(void) { for (unsigned i=0;i<MAX_SUPPORTED_MOTORS;i++) motor_disarmed[i]=motorZeroCommand; }
static unsigned rssiUpdates;
static void rxUpdateRSSISource(void) { rssiUpdates++; }

uint32_t armingFlags;

#include "legacy_config_production.inc"

static i2cLegacyConfigEdit_t old;
static bool watching;
static unsigned inspections;
static uint8_t prospectiveBattery2Address;

void observeLegacyValidation(const i2cDeviceAddressDependencies_t *candidate)
{
    if (!watching) { return; }
    inspections++;
    assert(candidate->ina2xxAddress == prospectiveBattery2Address);
    assert(battery2.currentI2cAddress == old.battery2.currentI2cAddress);
    assert(battery2.voltageScale == old.battery2.voltageScale);
    assert(battery2.currentEnabled == old.battery2.currentEnabled);
    assert(battery2.canBatteryId == old.battery2.canBatteryId);
    assert(meters.current.type == old.batteryMeters.current.type);
    assert(meters.current.scale == old.batteryMeters.current.scale);
    assert(meters.current.offset == old.batteryMeters.current.offset);
    assert(profile.capacity.value == old.capacity);
    assert(accelerometer.acc_hardware == old.accelerometer);
    assert(opticalFlow.opflow_hardware == old.opticalFlow);
    assert(barometer.baro_hardware == old.barometer);
    assert(features.enabledFeatures == old.features);
    assert(i2cDeviceAddressState()->configGeneration == old.generation);
}

static void watch(uint8_t address)
{
    i2cLegacyConfigEditInit(&old);
    inspections = 0;
    prospectiveBattery2Address = address;
    watching = true;
}

static void checked(void)
{
    assert(inspections == 1);
    watching = false;
}

static bool pgResetCopy(void *copy, int pgn)
{
    switch (pgn) {
    case PG_BATTERY_METERS_CONFIG:
        *(batteryMetersConfig_t *)copy = (batteryMetersConfig_t){
            .current.type = CURRENT_SENSOR_ADC,
            .ina226 = {.i2cBus = 1, .i2cAddress = 0x41},
        };
        break;
    case PG_BATTERY2_CONFIG:
        *(battery2Config_t *)copy = (battery2Config_t){.currentI2cAddress = 0x45};
        break;
    case PG_FEATURE_CONFIG: *(featureConfig_t *)copy = (featureConfig_t){0}; break;
    case PG_BAROMETER_CONFIG: *(barometerConfig_t *)copy = (barometerConfig_t){.baro_hardware = BARO_AUTODETECT}; break;
    case PG_COMPASS_CONFIG: *(compassConfig_t *)copy = (compassConfig_t){0}; break;
    case PG_PITOTMETER_CONFIG: *(pitotmeterConfig_t *)copy = (pitotmeterConfig_t){0}; break;
    case PG_RANGEFINDER_CONFIG: *(rangefinderConfig_t *)copy = (rangefinderConfig_t){0}; break;
    case PG_MULTI_SENSOR_CONFIG: *(multiSensorConfig_t *)copy = (multiSensorConfig_t){0}; break;
    case PG_MULTI_MAG_CONFIG: *(multiMagConfig_t *)copy = (multiMagConfig_t){0}; break;
    default: return false;
    }
    return true;
}

static unsigned resetCalls;
static void resetEEPROM(void)
{
    resetCalls++;
    pgResetCopy(&meters, PG_BATTERY_METERS_CONFIG);
    pgResetCopy(&battery2, PG_BATTERY2_CONFIG);
    pgResetCopy(&features, PG_FEATURE_CONFIG);
    pgResetCopy(&barometer, PG_BAROMETER_CONFIG);
    pgResetCopy(&compass, PG_COMPASS_CONFIG);
    pgResetCopy(&pitotmeter, PG_PITOTMETER_CONFIG);
    pgResetCopy(&rangefinder, PG_RANGEFINDER_CONFIG);
    pgResetCopy(&multiSensor, PG_MULTI_SENSOR_CONFIG);
    pgResetCopy(&multiMag, PG_MULTI_MAG_CONFIG);
}

static mspResult_e msp(uint16_t command, uint8_t *payload, size_t length)
{
    sbuf_t input;
    sbufInit(&input, payload, payload + length);
    return setLegacyMsp(command, &input);
}

int main(void)
{
    resetEEPROM();
    battery2.voltageScale = 1000;
    barometer.baro_hardware = BARO_BMP280;
    profile.capacity.value = 6000;
    meters.current.scale = 250;
    meters.current.offset = 7;

    i2cDeviceAddressDependencies_t d;
    i2cRegistryGetDependencies(&d);
    i2cDeviceAddressInspection_t inspection = {.globalValid = true, .state = I2C_ADDR_LOAD_ABSENT};
    i2cDeviceAddressBootLoad(&inspection, &d);
    i2cDeviceAddressRegistry_t registry = {.count = 1, .entries = {{0x0102, 0, 2, 0x40}}};
    i2cDeviceAddressError_t error;
    assert(i2cDeviceAddressCommit(&registry, &d, false, 1, &error));

    uint8_t batteryPayload[] = {
        0x20, 0x03, 0, 0, 8, 0, 0, 0, 4, 0xae, 0x01, 0x5e, 0x01, 0x4a, 0x01,
        0, BATTERY2_SENSOR_I2C, 1, BATTERY2_SENSOR_I2C, 7, 0x40,
    };
    watch(0x40);
    assert(msp(MSP2_INAV_SET_BATTERY2_CONFIG, batteryPayload, sizeof(batteryPayload)) == MSP_RESULT_ERROR);
    checked();
    assert(battery2.voltageScale == 1000 && !battery2.currentEnabled && battery2.currentI2cAddress == 0x45);
    assert(i2cDeviceAddressState()->configGeneration == old.generation);

    batteryPayload[20] = 0x46;
    watch(0x46);
    assert(msp(MSP2_INAV_SET_BATTERY2_CONFIG, batteryPayload, sizeof(batteryPayload)) == MSP_RESULT_ACK);
    checked();
    assert(battery2.voltageScale == 800 && battery2.currentEnabled && battery2.currentI2cAddress == 0x46);
    assert(i2cDeviceAddressState()->configGeneration == old.generation + 1);
    assert(i2cDeviceAddressBootDependencies()->ina2xxAddress == 0x45);
    assert(i2cDeviceAddressPendingDependencies()->ina2xxAddress == 0x46);

    batteryPayload[0] = 0x84;
    batteryPayload[17] = 0;
    batteryPayload[19] = 8;
    batteryPayload[20] = 0;
    armingFlags = ARMED;
    watch(0x46);
    assert(msp(MSP2_INAV_SET_BATTERY2_CONFIG, batteryPayload, 15) == MSP_RESULT_ACK);
    checked();
    assert(battery2.voltageScale == 900 && battery2.currentEnabled && battery2.canBatteryId == 7);
    assert(i2cDeviceAddressState()->configGeneration == old.generation);
    assert(msp(MSP2_INAV_SET_BATTERY2_CONFIG, batteryPayload, 20) == MSP_RESULT_ERROR);
    assert(battery2.currentEnabled);
    armingFlags = 0;
    watch(0x46);
    assert(msp(MSP2_INAV_SET_BATTERY2_CONFIG, batteryPayload, 20) == MSP_RESULT_ACK);
    checked();
    assert(!battery2.currentEnabled && battery2.currentI2cAddress == 0x46 && battery2.canBatteryId == 8);
    assert(msp(MSP2_INAV_SET_BATTERY2_CONFIG, batteryPayload, 21) == MSP_RESULT_ERROR);
    assert(msp(MSP2_INAV_SET_BATTERY2_CONFIG, batteryPayload, 19) == MSP_RESULT_ERROR);

    uint8_t sensors[] = {7, BARO_AUTODETECT, MAG_NONE, PITOT_NONE, RANGEFINDER_NONE, 3};
    watch(0x46);
    assert(msp(MSP_SET_SENSOR_CONFIG, sensors, sizeof(sensors)) == MSP_RESULT_ERROR);
    checked();
    assert(barometer.baro_hardware == BARO_BMP280 && !accelerometer.acc_hardware && !opticalFlow.opflow_hardware);

    uint8_t current[] = {0x64, 0, 8, 0, CURRENT_SENSOR_INA226, 0x88, 0x13};
    armingFlags = ARMED;
    assert(msp(MSP_SET_CURRENT_METER_CONFIG, current, sizeof(current)) == MSP_RESULT_ERROR);
    assert(meters.current.type == CURRENT_SENSOR_ADC && meters.current.scale == 250 && profile.capacity.value == 6000);
    uint8_t featurePayload[] = {FEATURE_VBAT, 0, 0, 0};
    assert(msp(MSP_SET_FEATURE, featurePayload, sizeof(featurePayload)) == MSP_RESULT_ERROR);
    assert(!rssiUpdates && !featureMask());
    armingFlags = 0;
    watch(0x46);
    assert(msp(MSP_SET_FEATURE, featurePayload, sizeof(featurePayload)) == MSP_RESULT_ACK);
    checked();
    assert(rssiUpdates == 1 && featureMask() == FEATURE_VBAT);
    watch(0x46);
    assert(msp(MSP_SET_CURRENT_METER_CONFIG, current, sizeof(current)) == MSP_RESULT_ACK);
    checked();
    assert(meters.current.type == CURRENT_SENSOR_INA226 && meters.current.scale == 100
        && meters.current.offset == 8 && profile.capacity.value == 5000);

    i2cLegacyConfigEdit_t stale;
    i2cLegacyConfigEditInit(&stale);
    assert(i2cLegacySetU8(SETTING_INA_ADDRESS, 0) == I2C_LEGACY_SETTING_REJECTED);
    assert(i2cLegacySetU8(SETTING_INA_BUS, 0) == I2C_LEGACY_SETTING_REJECTED);
    assert(i2cLegacySetU8(999, 0) == I2C_LEGACY_SETTING_UNHANDLED);
    watch(0x46);
    assert(i2cLegacySetU8(SETTING_INA_ADDRESS, 0x42) == I2C_LEGACY_SETTING_ACCEPTED);
    checked();
    stale.batteryMeters.current.scale = 2;
    assert(!i2cLegacyConfigEditCommit(&stale));
    assert(meters.current.scale == 100 && meters.ina226.i2cAddress == 0x42);

    assert(i2cRegistryValidateCurrentConfig());
    meters.ina226.i2cAddress = 0x43;
    assert(!i2cRegistryValidateCurrentConfig());
    meters.ina226.i2cAddress = 0x42;
    assert(!i2cLegacyResetConfig() && resetCalls == 1);
    registry.count = 0;
    i2cRegistryGetDependencies(&d);
    assert(i2cDeviceAddressCommit(&registry, &d, false, i2cDeviceAddressState()->configGeneration, &error));
    watch(0x45);
    motor_disarmed[0] = 1700;
    assert(i2cLegacyResetConfig());
    assert(motor_disarmed[0] == motorZeroCommand && motorStops == 1);
    assert(i2cDeviceAddressRuntimeResetPending() && !i2cDeviceAddressCanArm());
    assert(!i2cDeviceAddressIsRecoveryRequired());
    checked();
    assert(resetCalls == 2 && i2cRegistryValidateCurrentConfig());

    puts("production legacy staging: pre-validation PG images, MSP tails and whole commits, conflict/ARM/stale, generic limits and reset passed");
    return 0;
}
