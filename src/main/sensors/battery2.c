/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify this software
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option)
 * any later version.
 */

#include <stdint.h>

#include "platform.h"
#ifdef USE_I2C_DEVICE_ADDRESSES
#include "drivers/i2c_device_catalog.h"
#endif

#include "common/filter.h"
#include "common/maths.h"
#include "common/time.h"
#include "common/utils.h"
#include "config/parameter_group.h"
#include "config/parameter_group_ids.h"
#include "drivers/ina2xx.h"
#if defined(USE_BATTERY2_ADC)
#include "drivers/adc.h"
#endif
#include "sensors/battery.h"
#if defined(USE_DRONECAN)
#include "sensors/battery_sensor_dronecan.h"
#endif

#define BATTERY2_READ_INTERVAL_US      100000
#define BATTERY2_MAH_DIVISOR           360000000LL
#define BATTERY2_VOLTAGE_HYSTERESIS    10
#define BATTERY2_VOLTAGE_LPF_FREQ      1
#define BATTERY2_CAN_TIMEOUT_MS        1500
#define BATTERY2_ADC_VREF_MV            3300u

PG_REGISTER_WITH_RESET_TEMPLATE(battery2Config_t, battery2Config, PG_BATTERY2_CONFIG, 1);

PG_RESET_TEMPLATE(battery2Config_t, battery2Config,
    .voltageScale = 1000,
    .voltageOffset = 0,
    .currentScale = 2,
    .currentOffset = 0,
    .cells = 0,
    .cellDetect = 430,
    .cellWarning = 350,
    .cellCritical = 330,
    .voltageEnabled = 1,
    .voltageSensor = BATTERY2_SENSOR_I2C,
    .currentEnabled = 1,
    .currentSensor = BATTERY2_SENSOR_I2C,
    .canBatteryId = 1,
    .currentI2cAddress = 69
);

static uint16_t battery2Voltage;
static pt1Filter_t battery2VoltageFilter;
static bool battery2VoltageFilterInitialized;
static uint32_t battery2VoltageFilterElapsed;
static int16_t battery2Amperage;
static uint32_t battery2MAhDrawn;
static uint8_t battery2Cells;
static battery2State_e battery2State = BATTERY2_UNAVAILABLE;
static bool battery2Present;
static bool battery2HasPreviousSample;
static int64_t battery2MAhAccumulator;
static timeUs_t battery2PollElapsed;
static uint16_t battery2CanVoltage;
static int16_t battery2CanAmperage;
static uint32_t battery2CanLastUpdateMs;
static bool battery2CanSampleReceived;

#if defined(USE_BATTERY2_INA2XX)
static ina2xxDev_t battery2Ina;

static bool battery2DetectSensor(void)
{
#ifdef USE_I2C_DEVICE_ADDRESSES
    const i2cDeviceAddressDependencies_t *boot = i2cDeviceAddressBootDependencies();
    return boot && boot->ina2xxEnabled && i2cDeviceAddressHasBootSnapshot()
        && ina2xxInit(&battery2Ina, BATTERY2_I2C_BUS, boot->ina2xxAddress, 0);
#else
    const uint8_t address = battery2Config()->currentI2cAddress;
#ifdef USE_INA226
    const batteryMetersConfig_t *primary = batteryMetersConfig();
    bool primaryUsesIna226 = primary->current.type == CURRENT_SENSOR_INA226;
#ifdef USE_ADC
    primaryUsesIna226 = primaryUsesIna226 || primary->voltage.type == VOLTAGE_SENSOR_INA226;
#endif
    // On targets without the I2C address registry, keep the primary meter's endpoint exclusive.
    if (primaryUsesIna226 && primary->ina226.i2cBus == BATTERY2_I2C_BUS + 1
        && primary->ina226.i2cAddress == address) {
        return false;
    }
#endif
    return ina2xxInit(&battery2Ina, BATTERY2_I2C_BUS, address, 0);
#endif
}
#endif

static const battery2Config_t *battery2MeasurementCalibration(void)
{
#ifdef USE_I2C_DEVICE_ADDRESSES
    static battery2Config_t calibration;
    static bool captured;
    const battery2Config_t *live = battery2Config();
    if (!captured) { calibration = *live; captured = true; }
    const i2cDeviceAddressDependencies_t *boot = i2cDeviceAddressBootDependencies();
    if (i2cDeviceAddressHasBootSnapshot()) {
        if (live->voltageSensor == boot->battery2VoltageSensor && live->voltageEnabled == boot->battery2VoltageEnabled &&
            (live->voltageSensor != BATTERY2_SENSOR_I2C || live->currentI2cAddress == boot->ina2xxAddress) &&
            (live->voltageSensor != BATTERY2_SENSOR_CAN || live->canBatteryId == boot->battery2CanBatteryId)) {
            calibration.voltageScale = live->voltageScale;
            calibration.voltageOffset = live->voltageOffset;
        }
        if (live->currentSensor == boot->battery2CurrentSensor && live->currentEnabled == boot->battery2CurrentEnabled &&
            (live->currentSensor != BATTERY2_SENSOR_I2C || live->currentI2cAddress == boot->ina2xxAddress) &&
            (live->currentSensor != BATTERY2_SENSOR_CAN || live->canBatteryId == boot->battery2CanBatteryId)) {
            calibration.currentScale = live->currentScale;
            calibration.currentOffset = live->currentOffset;
        }
    }
    return &calibration;
#else
    return battery2Config();
#endif
}

void battery2Init(void)
{
    battery2MeasurementCalibration();
    battery2Voltage = 0;
    pt1FilterSetCutoff(&battery2VoltageFilter, BATTERY2_VOLTAGE_LPF_FREQ);
    pt1FilterReset(&battery2VoltageFilter, 0);
    battery2VoltageFilterInitialized = false;
    battery2VoltageFilterElapsed = 0;
    battery2Amperage = 0;
    battery2MAhDrawn = 0;
    battery2Cells = 0;
    battery2State = BATTERY2_UNAVAILABLE;
    battery2Present = false;
    battery2HasPreviousSample = false;
    battery2MAhAccumulator = 0;
    battery2PollElapsed = 0;

    // Persisted calibration is authoritative. Defaults for an explicit sensor
    // type change are selected by Configurator, never inferred from scale values.

#if defined(USE_BATTERY2_INA2XX)
#ifdef USE_I2C_DEVICE_ADDRESSES
    const i2cDeviceAddressDependencies_t *boot = i2cDeviceAddressBootDependencies();
    if (boot && boot->ina2xxEnabled) {
#else
    if ((battery2Config()->voltageEnabled && battery2Config()->voltageSensor == BATTERY2_SENSOR_I2C)
        || (battery2Config()->currentEnabled && battery2Config()->currentSensor == BATTERY2_SENSOR_I2C)) {
#endif
        battery2DetectSensor();
    }
#endif
}

void battery2ReceiveCanInfo(uint8_t batteryId, uint16_t voltage, int16_t amperage)
{
#if defined(USE_DRONECAN)
#ifdef USE_I2C_DEVICE_ADDRESSES
    const uint8_t configuredId = i2cDeviceAddressBootDependencies()->battery2CanBatteryId;
#else
    const uint8_t configuredId = battery2Config()->canBatteryId;
#endif
    if (batteryId == configuredId) {
        battery2CanVoltage = voltage;
        battery2CanAmperage = amperage;
        battery2CanLastUpdateMs = millis();
        battery2CanSampleReceived = true;
    }
#else
    UNUSED(batteryId);
    UNUSED(voltage);
    UNUSED(amperage);
#endif
}

static uint16_t battery2ApplyVoltageCalibration(uint16_t rawVoltage)
{
    const int32_t calibrated = ((int32_t)rawVoltage * battery2MeasurementCalibration()->voltageScale / 1000)
        + battery2MeasurementCalibration()->voltageOffset;
    return (uint16_t)constrain(calibrated, 0, UINT16_MAX);
}

static uint16_t battery2ApplyVoltageOffset(uint16_t rawVoltage)
{
    return (uint16_t)constrain((int32_t)rawVoltage + battery2MeasurementCalibration()->voltageOffset, 0, UINT16_MAX);
}

static int16_t battery2ApplyCurrentCalibration(int32_t shuntMicroVolts)
{
    const int32_t calibrated = (shuntMicroVolts - (int32_t)battery2MeasurementCalibration()->currentOffset * 1000)
        / MAX(1, battery2MeasurementCalibration()->currentScale);
    return (int16_t)constrain(calibrated, INT16_MIN, INT16_MAX);
}

static void battery2AccumulateVoltageFilterElapsed(timeUs_t elapsed)
{
    if (elapsed > UINT32_MAX - battery2VoltageFilterElapsed) {
        battery2VoltageFilterElapsed = UINT32_MAX;
    } else {
        battery2VoltageFilterElapsed += elapsed;
    }
}

static uint8_t battery2DetectCells(uint16_t voltage)
{
    if (battery2Config()->cells > 0) {
        return MIN(battery2Config()->cells, 12);
    }

    const uint16_t cellDetect = battery2Config()->cellDetect;
    if (cellDetect == 0) {
        return 0;
    }

    uint8_t cells = (voltage / cellDetect) + 1;
    if (cells == 7 || cells == 9 || cells == 11) {
        cells++;
    }
    return MIN(cells, 12);
}

static void battery2UpdateVoltageState(void)
{
    if (!battery2Present) {
        battery2Cells = 0;
        battery2State = BATTERY2_UNAVAILABLE;
        return;
    }

    battery2Cells = battery2DetectCells(battery2Voltage);
    if (battery2Cells == 0 || battery2Config()->cellWarning == 0 || battery2Config()->cellCritical == 0) {
        battery2State = BATTERY2_UNAVAILABLE;
        return;
    }

    const uint16_t warningVoltage = battery2Cells * battery2Config()->cellWarning;
    const uint16_t criticalVoltage = battery2Cells * battery2Config()->cellCritical;

    switch (battery2State) {
    case BATTERY2_UNAVAILABLE:
        battery2State = battery2Voltage <= criticalVoltage ? BATTERY2_CRITICAL
            : battery2Voltage <= warningVoltage ? BATTERY2_WARNING : BATTERY2_OK;
        break;
    case BATTERY2_OK:
        if (battery2Voltage <= criticalVoltage) {
            battery2State = BATTERY2_CRITICAL;
        } else if (battery2Voltage <= warningVoltage) {
            battery2State = BATTERY2_WARNING;
        }
        break;
    case BATTERY2_WARNING:
        if (battery2Voltage <= criticalVoltage) {
            battery2State = BATTERY2_CRITICAL;
        } else if (battery2Voltage > warningVoltage + BATTERY2_VOLTAGE_HYSTERESIS) {
            battery2State = BATTERY2_OK;
        }
        break;
    case BATTERY2_CRITICAL:
        if (battery2Voltage > criticalVoltage + BATTERY2_VOLTAGE_HYSTERESIS) {
            battery2State = BATTERY2_WARNING;
        }
        break;
    }
}

void battery2Update(timeUs_t timeDelta)
{
    battery2PollElapsed += timeDelta;
    if (battery2PollElapsed < BATTERY2_READ_INTERVAL_US) {
        return;
    }

    const timeUs_t sampleTime = battery2PollElapsed;
    battery2PollElapsed = 0;

    // Keep source routing fixed until reboot. Calibration and thresholds remain live.
#ifdef USE_I2C_DEVICE_ADDRESSES
    const i2cDeviceAddressDependencies_t *boot = i2cDeviceAddressBootDependencies();
    const bool voltageEnabled = boot->battery2VoltageEnabled;
    const bool currentEnabled = boot->battery2CurrentEnabled;
    const uint8_t voltageSensor = boot->battery2VoltageSensor;
    const uint8_t currentSensor = boot->battery2CurrentSensor;
#else
    const battery2Config_t *config = battery2Config();
    const bool voltageEnabled = config->voltageEnabled;
    const bool currentEnabled = config->currentEnabled;
    const uint8_t voltageSensor = config->voltageSensor;
    const uint8_t currentSensor = config->currentSensor;
#endif
    bool voltageAvailable = !voltageEnabled;
    bool currentAvailable = !currentEnabled;
    uint16_t voltage = 0;
    int16_t amperage = 0;
    bool voltageIsCan = false;
    bool voltageIsAdc = false;
    const bool canFresh = battery2CanSampleReceived
        && (millis() - battery2CanLastUpdateMs) <= BATTERY2_CAN_TIMEOUT_MS;

#if defined(USE_BATTERY2_INA2XX)
    if (battery2Ina.busDev) {
        uint16_t rawVoltage;
        int32_t rawShuntVoltage;
        if (voltageEnabled && voltageSensor == BATTERY2_SENSOR_I2C
            && ina2xxReadBusVoltage(&battery2Ina, &rawVoltage)) {
            voltage = rawVoltage;
            voltageAvailable = true;
        }
        if (currentEnabled && currentSensor == BATTERY2_SENSOR_I2C
            && ina2xxReadShuntVoltage(&battery2Ina, &rawShuntVoltage)) {
            amperage = battery2ApplyCurrentCalibration(rawShuntVoltage);
            currentAvailable = true;
        }
    }
#endif

#if defined(USE_BATTERY2_ADC)
    if (voltageEnabled && voltageSensor == BATTERY2_SENSOR_ADC
        && adcIsFunctionAssigned(ADC_BATTERY2)) {
        const uint16_t raw = adcGetChannel(ADC_BATTERY2);
        const uint64_t centivolts = ((uint64_t)raw * battery2MeasurementCalibration()->voltageScale * BATTERY2_ADC_VREF_MV) / (0xFFFu * 1000u);
        voltage = centivolts > UINT16_MAX ? UINT16_MAX : (uint16_t)centivolts;
        voltageAvailable = true;
        voltageIsAdc = true;
    }
    if (currentEnabled && currentSensor == BATTERY2_SENSOR_ADC
        && adcIsFunctionAssigned(ADC_CURRENT2)) {
        const uint16_t raw = adcGetChannel(ADC_CURRENT2);
        const int32_t rawMicroVolts = (int32_t)(((uint64_t)raw * BATTERY2_ADC_VREF_MV * 1000u) / 0xFFFu);
        amperage = battery2ApplyCurrentCalibration(rawMicroVolts);
        currentAvailable = true;
    }
#endif

#if defined(USE_DRONECAN)
    if (canFresh && voltageEnabled && voltageSensor == BATTERY2_SENSOR_CAN) {
        voltage = battery2CanVoltage;
        voltageAvailable = true;
        voltageIsCan = true;
    }
    if (canFresh && currentEnabled && currentSensor == BATTERY2_SENSOR_CAN) {
        amperage = battery2CanAmperage;
        currentAvailable = true;
    }
#endif

    battery2Present = (voltageEnabled || currentEnabled) && voltageAvailable && currentAvailable;
    if (voltageEnabled) {
        if (voltageAvailable) {
            const uint16_t voltageSample = voltageIsCan ? voltage
                : voltageIsAdc ? battery2ApplyVoltageOffset(voltage)
                : battery2ApplyVoltageCalibration(voltage);
            if (!battery2VoltageFilterInitialized) {
                pt1FilterReset(&battery2VoltageFilter, voltageSample);
                battery2VoltageFilterInitialized = true;
                battery2Voltage = voltageSample;
            } else {
                battery2AccumulateVoltageFilterElapsed(sampleTime);
                battery2Voltage = pt1FilterApply3(&battery2VoltageFilter, voltageSample, US2S(battery2VoltageFilterElapsed));
            }
            battery2VoltageFilterElapsed = 0;
        } else if (!battery2VoltageFilterInitialized) {
            battery2Voltage = 0;
        } else {
            battery2AccumulateVoltageFilterElapsed(sampleTime);
        }
        // Preserve filter state and elapsed time during read failures; battery2Present gates the public value.
    } else {
        battery2Voltage = 0;
        battery2VoltageFilterInitialized = false;
        battery2VoltageFilterElapsed = 0;
    }
    battery2Amperage = currentEnabled && currentAvailable ? amperage : 0;

    if (!battery2Present) {
        battery2HasPreviousSample = false;
        battery2State = BATTERY2_UNAVAILABLE;
        battery2Cells = 0;
        return;
    }

    // Do not count reverse current as consumed capacity.
    if (battery2HasPreviousSample) {
        battery2MAhAccumulator += (int64_t)MAX(0, battery2Amperage) * sampleTime;
    }
    battery2HasPreviousSample = true;
    battery2MAhDrawn = battery2MAhAccumulator / BATTERY2_MAH_DIVISOR;
    if (voltageEnabled) {
        battery2UpdateVoltageState();
    } else {
        battery2State = BATTERY2_UNAVAILABLE;
        battery2Cells = 0;
    }
}

bool isBattery2Supported(void)
{
#if defined(USE_BATTERY2_INA2XX) || defined(USE_DRONECAN) || defined(USE_BATTERY2_ADC)
    return true;
#else
    return false;
#endif
}

bool isBattery2Present(void)
{
    return battery2Present;
}

bool isBattery2PowerAvailable(void)
{
#ifdef USE_I2C_DEVICE_ADDRESSES
    const i2cDeviceAddressDependencies_t *boot = i2cDeviceAddressBootDependencies();
    return isBattery2Present() && boot->battery2VoltageEnabled && boot->battery2CurrentEnabled;
#else
    const battery2Config_t *config = battery2Config();
    return isBattery2Present() && config->voltageEnabled && config->currentEnabled;
#endif
}

battery2State_e getBattery2State(void)
{
    return battery2State;
}

uint16_t getBattery2Voltage(void)
{
    return isBattery2Present() ? battery2Voltage : 0;
}

int16_t getBattery2Amperage(void)
{
    return isBattery2Present() ? battery2Amperage : 0;
}

uint32_t getBattery2MahDrawn(void)
{
    return battery2MAhDrawn;
}

uint8_t getBattery2CellCount(void)
{
    return isBattery2Present() ? battery2Cells : 0;
}
