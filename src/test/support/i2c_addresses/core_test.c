/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "config/i2c_device_addresses.h"
#include "drivers/i2c_device_catalog.h"

static i2cDeviceAddressDependencies_t dependencies(void)
{
    return (i2cDeviceAddressDependencies_t){
        .targetVerified = true, .reservationsComplete = true, .bmp280AdapterApproved = true,
        .barometer = I2C_ENDPOINT_BMP280, .magnetometer = I2C_DEVICE_SELECTION_NONE,
        .pitot = I2C_DEVICE_SELECTION_NONE, .rangefinder = I2C_DEVICE_SELECTION_NONE,
        .ina226Bus = 1, .ina226Address = 0x40, .ina2xxAddress = 0x45,
    };
}

static uint16_t globalCrc(const uint8_t *bytes, size_t count)
{
    uint16_t value = 0;
    while (count--) {
        value ^= (uint16_t)*bytes++ << 8;
        for (unsigned bit = 0; bit < 8; bit++) value = value & 0x8000 ? (uint16_t)(value * 2 ^ 0x1021) : (uint16_t)(value * 2);
    }
    return value;
}

static size_t image(uint8_t *bytes, const uint8_t *raw)
{
    size_t cursor = 0;
    bytes[cursor++] = 42;
    if (raw) {
        bytes[cursor++] = 0x9a; bytes[cursor++] = 1; // 410 bytes including PG header.
        bytes[cursor++] = 0x1e; bytes[cursor++] = 4; // PG 1054.
        bytes[cursor++] = 0; bytes[cursor++] = 0;
        memcpy(bytes + cursor, raw, 404); cursor += 404;
    }
    bytes[cursor++] = 0; bytes[cursor++] = 0;
    const uint16_t crc = globalCrc(bytes, cursor);
    bytes[cursor++] = crc; bytes[cursor++] = crc >> 8;
    return cursor;
}

static void storage(void)
{
    assert(i2cDeviceAddressCrc32((const uint8_t *)"123456789", 9) == 0xcbf43926u);
    i2cDeviceAddressRegistry_t registry = {0};
    uint8_t raw[404], bytes[420];
    i2cDeviceAddressInspection_t inspected;
    assert(i2cDeviceAddressEncode(&registry, 0, raw));
    assert(!memcmp(raw, "I2CA\1\0\0\0\0\0\6\0\1\0\1\0", 16));
    assert(i2cDeviceAddressDecode(raw, 404, 0, &inspected));
    assert(inspected.state == I2C_ADDR_LOAD_CLEAN && inspected.registry.count == 0);
    size_t length = image(bytes, NULL);
    i2cDeviceAddressInspectEEPROM(bytes, length, 42, &inspected);
    assert(inspected.globalValid && inspected.state == I2C_ADDR_LOAD_ABSENT);
    length = image(bytes, raw);
    i2cDeviceAddressInspectEEPROM(bytes, length, 42, &inspected);
    assert(inspected.globalValid && inspected.state == I2C_ADDR_LOAD_CLEAN);
    for (size_t cut = 0; cut < length; cut++) {
        i2cDeviceAddressInspectEEPROM(bytes, cut, 42, &inspected);
        assert(!inspected.globalValid && inspected.state == I2C_ADDR_LOAD_INVALID);
    }
    for (size_t i = 0; i < sizeof(raw); i++) {
        raw[i] ^= 0x80;
        assert(!i2cDeviceAddressDecode(raw, 404, 0, &inspected));
        raw[i] ^= 0x80;
    }
    assert(!i2cDeviceAddressDecode(raw, 403, 0, &inspected));
    assert(!i2cDeviceAddressDecode(raw, 404, 1, &inspected));
    assert(i2cDeviceAddressEncode(&registry, I2C_ADDR_REASON_RAW_GLOBAL_INVALID, raw));
    length = image(bytes, raw);
    i2cDeviceAddressInspectEEPROM(bytes, length, 42, &inspected);
    assert(inspected.globalValid && inspected.state == I2C_ADDR_LOAD_INVALID);
    assert(inspected.reason == I2C_ADDR_REASON_RAW_GLOBAL_INVALID);
    memset(bytes, 0xff, sizeof(bytes));
    i2cDeviceAddressInspectEEPROM(bytes, sizeof(bytes), 42, &inspected);
    assert(!inspected.globalValid && inspected.state == I2C_ADDR_LOAD_INVALID);
}

static void validation(void)
{
    i2cDeviceAddressDependencies_t d = dependencies();
    i2cDeviceAddressError_t error;
    i2cDeviceAddressRegistry_t registry = {.count = 1, .entries = {{0x0102, 0, 2, 0x40}}};
    assert(i2cDeviceAddressValidate(&registry, &d, &error));
    registry.entries[0].address = 8; assert(i2cDeviceAddressValidate(&registry, &d, &error));
    registry.entries[0].address = 0x75; assert(i2cDeviceAddressValidate(&registry, &d, &error));
    registry.entries[0].address = 0x77; assert(!i2cDeviceAddressValidate(&registry, &d, &error));
    assert(error.reason == I2C_ADDR_REASON_ADDRESS_CONFLICT); // Range-valid but reserved for onboard barometers.
    registry.entries[0].address = 7; assert(!i2cDeviceAddressValidate(&registry, &d, &error));
    registry.entries[0].address = 0x78; assert(!i2cDeviceAddressValidate(&registry, &d, &error));
    registry.entries[0].address = 0x48; assert(!i2cDeviceAddressValidate(&registry, &d, &error));
    assert(error.reason == I2C_ADDR_REASON_ADDRESS_CONFLICT && error.keyA.bus == error.keyB.bus);
    registry.entries[0].address = 0x40;
    d.ina226Enabled = true; // Same address on I2C1 is permitted.
    assert(i2cDeviceAddressValidate(&registry, &d, &error));
    d.ina226Bus = 2;
    assert(!i2cDeviceAddressValidate(&registry, &d, &error));
    d = dependencies(); d.pitot = 0x0303; registry.entries[0].address = 0x77;
    assert(!i2cDeviceAddressValidate(&registry, &d, &error)); // MS5525's alternative 0x77 is reserved.
    registry.entries[0].address = 0x40; assert(i2cDeviceAddressValidate(&registry, &d, &error));
    d.barometer = I2C_DEVICE_SELECTION_AUTO; assert(!i2cDeviceAddressValidate(&registry, &d, &error));
    registry.count = 0; assert(i2cDeviceAddressValidate(&registry, &d, &error)); // Empty DEFAULT retains stock AUTO.
    d = dependencies(); registry.count = 2; registry.entries[0] = (i2cDeviceAddressEntry_t){0x0102, 0, 2, 0x40};
    registry.entries[1] = registry.entries[0]; assert(!i2cDeviceAddressValidate(&registry, &d, &error));
    assert(error.reason == I2C_ADDR_REASON_DUPLICATE_KEY);
    registry.count = 65; assert(!i2cDeviceAddressValidate(&registry, &d, &error));
    registry.count = 1; registry.entries[0] = (i2cDeviceAddressEntry_t){0x0a01, 0, 1, 0x41};
    assert(!i2cDeviceAddressValidate(&registry, &d, &error) && error.reason == I2C_ADDR_REASON_LEGACY_OWNER);
    registry.entries[0] = (i2cDeviceAddressEntry_t){0x02f0, 6, 2, 0x41};
    assert(!i2cDeviceAddressValidate(&registry, &d, &error) && error.reason == I2C_ADDR_REASON_CALIBRATION_BINDING);
}

static void bootAndRecovery(void)
{
    i2cDeviceAddressTestReset();
    i2cDeviceAddressDependencies_t d = dependencies();
    i2cDeviceAddressRegistry_t registry = {.count = 1, .entries = {{0x0102, 0, 2, 0x40}}};
    i2cDeviceAddressInspection_t inspected = {.globalValid = true, .state = I2C_ADDR_LOAD_ABSENT};
    i2cDeviceAddressError_t error;
    uint8_t raw[404];
    i2cDeviceAddressBootLoad(&inspected, &d);
    assert(i2cDeviceAddressCanArm());
    i2cDeviceCatalogEntry_t observed;
    assert(i2cDeviceCatalogGet(0, &d, &observed) && !observed.actualKnown);
    i2cDeviceCatalogRecordDetected(0x0102, 0, 1, 0x40); // A different physical bus cannot claim this endpoint.
    assert(i2cDeviceCatalogGet(0, &d, &observed) && !observed.actualKnown);
    i2cDeviceCatalogRecordDetected(0x0102, 0, 2, 0x76);
    assert(i2cDeviceCatalogGet(0, &d, &observed) && observed.actualKnown && observed.actualAddress == 0x76);
    assert(i2cDeviceAddressResolve(0x0102, 0, 2, 0x76) == 0x76);
    assert(!i2cDeviceAddressCommit(&registry, &d, true, 1, &error));
    assert(!i2cDeviceAddressCommit(&registry, &d, false, 0, &error));
    assert(i2cDeviceAddressCommit(&registry, &d, false, 1, &error));
    assert(i2cDeviceAddressState()->configGeneration == 2 && i2cDeviceAddressState()->rebootRequired);
    assert(i2cDeviceAddressResolve(0x0102, 0, 2, 0x76) == 0x76); // Pending never becomes runtime.
    assert(i2cDeviceAddressGetPendingRaw(raw));
    assert(i2cDeviceAddressDecode(raw, 404, 0, &inspected));
    assert(!i2cDeviceAddressPersistVerified(&inspected, false, 2)); // HAL failure cannot confirm an exact-looking image.
    assert(i2cDeviceAddressState()->persistedGeneration == 1);
    assert(i2cDeviceAddressPersistVerified(&inspected, true, 2));
    assert(i2cDeviceAddressState()->persistedGeneration == 2);
    i2cDeviceAddressTestReset();
    i2cDeviceAddressBootLoad(&inspected, &d);
    assert(i2cDeviceAddressResolve(0x0102, 0, 2, 0x76) == 0x40);
    inspected.globalValid = false; inspected.state = I2C_ADDR_LOAD_INVALID;
    inspected.reason = I2C_ADDR_REASON_RAW_GLOBAL_INVALID;
    assert(!i2cDeviceAddressPersistVerified(&inspected, false, 1));
    assert(!i2cDeviceAddressCanArm());
    assert(i2cDeviceAddressState()->persistedGeneration == 0);
    assert(i2cDeviceAddressResolve(0x0102, 0, 2, 0x76) == 0x40); // Persist fault cannot change running addresses.
    i2cDeviceAddressTestReset();
    i2cDeviceAddressLatchInspection(&inspected);
    i2cDeviceAddressResetRaw(raw);
    assert(!i2cDeviceAddressDecode(raw, 404, 0, &inspected));
    assert(inspected.globalValid && inspected.reason == I2C_ADDR_REASON_RAW_GLOBAL_INVALID);
    i2cDeviceAddressBootLoad(&inspected, &d);
    assert(!i2cDeviceAddressCanArm() && !i2cDeviceAddressHasBootSnapshot());
    assert(!i2cDeviceAddressPersistGuard(false, false, false, false, &error));
    assert(!i2cDeviceAddressRecover(&d, true, 1, &error));
    assert(i2cDeviceAddressRecover(&d, false, 1, &error));
    assert(!i2cDeviceAddressPersistGuard(false, false, false, false, &error));
    assert(i2cDeviceAddressPersistGuard(false, false, false, true, &error));
    assert(!i2cDeviceAddressCanArm());
    assert(i2cDeviceAddressGetPendingRaw(raw) && i2cDeviceAddressDecode(raw, 404, 0, &inspected));
    assert(i2cDeviceAddressPersistVerified(&inspected, true, 2));
    assert(!i2cDeviceAddressCanArm());
    i2cDeviceAddressTestReset(); i2cDeviceAddressBootLoad(&inspected, &d);
    assert(i2cDeviceAddressCanArm());
}

static void perChannelDependencies(void)
{
    const size_t fields[] = {
        offsetof(i2cDeviceAddressDependencies_t, batteryVoltageEnabled),
        offsetof(i2cDeviceAddressDependencies_t, batteryCurrentEnabled),
        offsetof(i2cDeviceAddressDependencies_t, batteryVoltageType),
        offsetof(i2cDeviceAddressDependencies_t, batteryCurrentType),
        offsetof(i2cDeviceAddressDependencies_t, battery2VoltageEnabled),
        offsetof(i2cDeviceAddressDependencies_t, battery2CurrentEnabled),
        offsetof(i2cDeviceAddressDependencies_t, battery2VoltageSensor),
        offsetof(i2cDeviceAddressDependencies_t, battery2CurrentSensor),
        offsetof(i2cDeviceAddressDependencies_t, battery2CanBatteryId),
    };
    for (unsigned i = 0; i < sizeof(fields)/sizeof(fields[0]); i++) {
        i2cDeviceAddressTestReset();
        i2cDeviceAddressDependencies_t d = dependencies();
        d.ina226Enabled = d.ina2xxEnabled = true;
        d.ina226Bus = 1; d.ina226Address = 0x40; d.ina2xxAddress = 0x45;
        i2cDeviceAddressInspection_t inspection = {.globalValid=true,.state=I2C_ADDR_LOAD_ABSENT};
        i2cDeviceAddressBootLoad(&inspection, &d);
        ((uint8_t *)&d)[fields[i]] = 1;
        i2cDeviceAddressError_t error;
        assert(!i2cDeviceAddressValidateDependencies(&d, true, &error));
        assert(i2cDeviceAddressState()->configGeneration == 1);
        assert(i2cDeviceAddressValidateDependencies(&d, false, &error));
        assert(i2cDeviceAddressState()->configGeneration == 2);
        assert(((const uint8_t *)i2cDeviceAddressBootDependencies())[fields[i]] == 0);
        assert(((const uint8_t *)i2cDeviceAddressPendingDependencies())[fields[i]] == 1);
    }
}

static void runtimeResetBarrier(void)
{
    i2cDeviceAddressTestReset();
    i2cDeviceAddressDependencies_t d = dependencies();
    i2cDeviceAddressInspection_t inspection = {.globalValid=true,.state=I2C_ADDR_LOAD_ABSENT};
    i2cDeviceAddressBootLoad(&inspection, &d);
    assert(i2cDeviceAddressCanArm());
    i2cDeviceAddressRequireResetReboot();
    assert(!i2cDeviceAddressCanArm() && i2cDeviceAddressHasBootSnapshot());
    assert(i2cDeviceAddressRuntimeResetPending() && !i2cDeviceAddressIsRecoveryRequired());
    i2cDeviceAddressError_t error;
    assert(i2cDeviceAddressPersistGuard(false, false, false, false, &error));
    i2cDeviceAddressRegistry_t registry = {0};
    assert(i2cDeviceAddressCommit(&registry, &d, false, 1, &error));
    assert(i2cDeviceAddressState()->rebootRequired && !i2cDeviceAddressCanArm());
    i2cDeviceAddressTestReset(); i2cDeviceAddressBootLoad(&inspection, &d);
    assert(i2cDeviceAddressCanArm() && !i2cDeviceAddressRuntimeResetPending());
}

static void detectedDevices(void)
{
    i2cDeviceCatalogResetObservation();
    i2cDeviceAddressEntry_t entry;
    assert(i2cDeviceDetectedCount() == 0 && !i2cDeviceDetectedGet(0, &entry));
    i2cDeviceCatalogRecordDetected(0x0207, 0, 3, 0x1c);
    i2cDeviceCatalogRecordDetected(0x0106, 0, 2, 0x77);
    i2cDeviceCatalogRecordDetected(0x0207, 0, 1, 0x1e);
    i2cDeviceCatalogRecordDetected(0x0207, 0, 3, 0x1c); // deduplicate even outside catalog bus
    i2cDeviceCatalogRecordDetected(0x0106, 0, 0, 0x77);
    i2cDeviceCatalogRecordDetected(0x0106, 0, 2, 0x78);
    assert(i2cDeviceDetectedCount() == 3);
    assert(i2cDeviceDetectedGet(0, &entry) && entry.endpointId == 0x0106 && entry.address == 0x77);
    assert(i2cDeviceDetectedGet(1, &entry) && entry.endpointId == 0x0207 && entry.bus == 3);
    assert(i2cDeviceDetectedGet(2, &entry) && entry.bus == 1 && entry.address == 0x1e);
    assert(!i2cDeviceDetectedGet(2, NULL));
    for (unsigned i = 0; i < 65; i++) i2cDeviceCatalogRecordDetected(0x0301, 0, 1, 8 + i);
    assert(i2cDeviceDetectedCount() == 64 && i2cDeviceDetectedOverflow());
    i2cDeviceCatalogResetObservation();
    assert(i2cDeviceDetectedCount() == 0 && !i2cDeviceDetectedOverflow());
}

static void threeModelAddresses(void)
{
    i2cDeviceAddressDependencies_t d = dependencies();
    d.barometer = 0x0104; d.multiMag = true;
    i2cDeviceAddressRegistry_t registry = { .count = 3, .entries = {
        { .endpointId=0x0104, .instance=0, .bus=2, .address=0x41 },
        { .endpointId=0x02f0, .instance=1, .bus=1, .address=0x42 },
        { .endpointId=0x02f0, .instance=4, .bus=1, .address=0x43 },
    }};
    i2cDeviceAddressError_t error;
    assert(i2cDeviceAddressValidate(&registry, &d, &error));
    registry.entries[2].address=0x42;
    assert(!i2cDeviceAddressValidate(&registry, &d, &error) && error.reason==I2C_ADDR_REASON_ADDRESS_CONFLICT);
    registry.entries[2].address=0x43;
    d.multiMag=false;
    assert(!i2cDeviceAddressValidate(&registry, &d, &error));
    d.multiMag=true; d.multiBaro=true;
    assert(i2cDeviceAddressValidate(&registry, &d, &error));
    i2cDeviceAddressInspection_t inspection={.globalValid=true,.state=I2C_ADDR_LOAD_CLEAN,.registry=registry};
    i2cDeviceAddressTestReset(); i2cDeviceAddressBootLoad(&inspection,&d);
    assert(i2cDeviceAddressCanArm());
    assert(i2cDeviceAddressResolve(0x0104,0,2,0x76)==0x41);
    assert(i2cDeviceAddressResolve(0x02f0,1,1,0x0d)==0x42);
    registry.entries[1].address=0x44;
    assert(i2cDeviceAddressCommit(&registry,&d,false,1,&error));
    assert(i2cDeviceAddressResolve(0x02f0,1,1,0x0d)==0x42);
    assert(i2cDeviceAddressResolve(0x02f0,4,1,0x1e)==0x43);
    i2cDeviceAddressTestReset();
}

int main(void)
{
    threeModelAddresses(); detectedDevices(); perChannelDependencies(); runtimeResetBarrier();
    storage(); validation(); bootAndRecovery();
    puts("registry core: storage corruption, reservations, pending/boot, fault and recovery scenarios passed");
    return 0;
}
