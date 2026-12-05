/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include "config/i2c_device_addresses.h"

#define I2C_DEVICE_SELECTION_AUTO 0
#define I2C_DEVICE_SELECTION_NONE 0xffff
#define I2C_ENDPOINT_BMP280 0x0102
#define I2C_ENDPOINT_MULTI_MAG 0x02f0

/* Integration captures the complete prospective config before activation. Zero-init is fail-closed
 * for nonempty registries. Barometer, magnetometer, pitot and rangefinder use stable endpoint IDs.
 * Battery selectors remain firmware-local and are never encoded as endpoint IDs. */
struct i2cDeviceAddressDependencies_s {
    bool targetVerified;
    bool reservationsComplete;
    bool bmp280AdapterApproved;
    bool multiBaro;
    bool multiMag;
    bool ina226Enabled;
    bool ina2xxEnabled;
    bool oledEnabled;
    bool pcf8574Enabled;
    bool ds2482Enabled;
    uint8_t unresolvedBusMask;
    uint16_t barometer;
    uint16_t magnetometer;
    uint16_t pitot;
    uint16_t rangefinder;
    uint8_t ina226Bus;
    uint8_t ina226Address;
    uint8_t ina2xxAddress;
    bool batteryVoltageEnabled;
    bool batteryCurrentEnabled;
    uint8_t batteryVoltageType;
    uint8_t batteryCurrentType;
    bool battery2VoltageEnabled;
    bool battery2CurrentEnabled;
    uint8_t battery2VoltageSensor;
    uint8_t battery2CurrentSensor;
    uint8_t battery2CanBatteryId;
};

typedef struct {
    i2cDeviceAddressEntry_t key;
    uint8_t defaults[2];
    uint8_t defaultCount;
    uint8_t group;
    i2cAddressReason_e readOnlyReason;
    bool selected;
    bool mutable;
    /* Actual remains unknown until a driver explicitly reports successful identity/init. */
    bool actualKnown;
    uint8_t actualAddress;
    uint8_t legacyAddress;
} i2cDeviceCatalogEntry_t;

void i2cDeviceCatalogRecordDetected(uint16_t endpointId, uint8_t instance, uint8_t physicalBus, uint8_t address);
void i2cDeviceCatalogResetObservation(void);
/* Confirmed driver detections, separate from the address-configuration catalog.
 * Identity is model + physical address + bus; no probing or heap allocation. */
#define I2C_DEVICE_DETECTED_MAX 64
size_t i2cDeviceDetectedCount(void);
bool i2cDeviceDetectedGet(size_t index, i2cDeviceAddressEntry_t *entry);
bool i2cDeviceDetectedOverflow(void);

size_t i2cDeviceCatalogCount(void);
bool i2cDeviceCatalogGet(size_t index, const i2cDeviceAddressDependencies_t *dependencies,
    i2cDeviceCatalogEntry_t *entry);
bool i2cDeviceCatalogFind(const i2cDeviceAddressEntry_t *key,
    const i2cDeviceAddressDependencies_t *dependencies, i2cDeviceCatalogEntry_t *entry);
/* Native mapping is explicit; the passed HW value never becomes persisted identity. */
bool i2cDeviceCatalogKeyForNative(uint16_t hardware, uint8_t tag, uint8_t physicalBus,
    i2cDeviceAddressEntry_t *key);

void i2cDeviceCatalogRecordMultiMag(uint8_t slot, uint8_t bus, uint8_t address);
