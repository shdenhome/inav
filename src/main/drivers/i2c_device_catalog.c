/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <string.h>
#ifndef I2C_DEVICE_ADDRESS_HOST_TEST
#include "platform.h"
#include "drivers/bus.h"
#endif
#include "drivers/i2c_device_catalog.h"

/* MATEKH743HD/v1, cross-checked against the accepted preprocessor inventory.
 * These are logical contexts, not claims that a sensor has been detected. */
typedef struct {
    uint16_t id;
    uint8_t instance, bus, a, b, count, reason;
} catalogDefinition_t;
static const catalogDefinition_t definitions[] = {
    {0x0102, 0, 2, 0x76, 0x00, 1, 0},
    {0x0104, 0, 2, 0x76, 0x00, 1, 11},
    {0x0106, 0, 2, 0x77, 0x00, 1, 9},
    {0x0107, 0, 2, 0x76, 0x77, 2, 10},
    {0x0201, 0, 1, 0x1e, 0x00, 1, 10},
    {0x0202, 0, 1, 0x0d, 0x00, 1, 10},
    {0x0203, 0, 1, 0x2c, 0x00, 1, 10},
    {0x0204, 0, 1, 0x0c, 0x00, 1, 10},
    {0x0205, 0, 1, 0x0c, 0x00, 1, 10},
    {0x0206, 0, 1, 0x0e, 0x00, 1, 10},
    {0x0207, 0, 1, 0x1e, 0x00, 1, 10},
    {0x0208, 0, 1, 0x0c, 0x0e, 2, 10},
    {0x0209, 0, 1, 0x0c, 0x00, 1, 10},
    {0x020a, 0, 1, 0x0c, 0x00, 1, 10},
    {0x020b, 0, 1, 0x0c, 0x00, 1, 10},
    {0x020c, 0, 1, 0x1e, 0x00, 1, 10},
    {0x02f0, 0, 1, 0x0c, 0, 1, 7},
    {0x02f0, 1, 1, 0x0d, 0, 1, 7},
    {0x02f0, 2, 1, 0x0e, 0, 1, 7},
    {0x02f0, 3, 1, 0x1c, 0, 1, 7},
    {0x02f0, 4, 1, 0x1e, 0, 1, 7},
    {0x02f0, 5, 1, 0x2c, 0, 1, 7},
    {0x02f0, 6, 2, 0x0c, 0, 1, 7},
    {0x02f0, 7, 2, 0x0d, 0, 1, 7},
    {0x02f0, 8, 2, 0x0e, 0, 1, 7},
    {0x02f0, 9, 2, 0x1c, 0, 1, 7},
    {0x02f0, 10, 2, 0x1e, 0, 1, 7},
    {0x02f0, 11, 2, 0x2c, 0, 1, 7},
    {0x0301, 0, 2, 0x28, 0x00, 1, 10},
    {0x0302, 0, 2, 0x28, 0x00, 1, 10},
    {0x0303, 0, 2, 0x76, 0x77, 2, 12},
    {0x0402, 0, 1, 0x29, 0x00, 1, 10},
    {0x0403, 0, 1, 0x29, 0x00, 1, 10},
    {0x0404, 0, 1, 0x70, 0x00, 1, 10},
    {0x0405, 0, 1, 0x31, 0x00, 1, 10},
    {0x0406, 0, 1, 0x52, 0x00, 1, 10},
    {0x0501, 0, 2, 0x48, 0x00, 1, 9},
    {0x0501, 1, 2, 0x49, 0x00, 1, 9},
    {0x0501, 2, 2, 0x4a, 0x00, 1, 9},
    {0x0501, 3, 2, 0x4b, 0x00, 1, 9},
    {0x0501, 4, 2, 0x4c, 0x00, 1, 9},
    {0x0501, 5, 2, 0x4d, 0x00, 1, 9},
    {0x0501, 6, 2, 0x4e, 0x00, 1, 9},
    {0x0501, 7, 2, 0x4f, 0x00, 1, 9},
    {0x0601, 0, 2, 0x18, 0x00, 1, 10},
    {0x0701, 0, 1, 0x3c, 0x00, 1, 10},
    {0x0801, 0, 1, 0x20, 0x00, 1, 10},
    {0x0a01, 0, 1, 0x40, 0x00, 1, 6},
    {0x0a02, 0, 2, 0x45, 0x00, 1, 6},
};

size_t i2cDeviceCatalogCount(void)
{
    return sizeof(definitions) / sizeof(definitions[0]);
}

static uint8_t detectedAddresses[sizeof(definitions) / sizeof(definitions[0])];
static i2cDeviceAddressEntry_t detectedDevices[I2C_DEVICE_DETECTED_MAX];
static size_t detectedCount;
static bool detectedOverflow;

size_t i2cDeviceDetectedCount(void) { return detectedCount; }
bool i2cDeviceDetectedOverflow(void) { return detectedOverflow; }
bool i2cDeviceDetectedGet(size_t index, i2cDeviceAddressEntry_t *entry)
{
    if (!entry || index >= detectedCount) { return false; }
    *entry = detectedDevices[index];
    return true;
}

void i2cDeviceCatalogResetObservation(void)
{
    memset(detectedAddresses, 0, sizeof(detectedAddresses));
    detectedCount = 0;
    detectedOverflow = false;
}

void i2cDeviceCatalogRecordDetected(uint16_t endpointId, uint8_t instance, uint8_t physicalBus, uint8_t address)
{
    if (!endpointId || !physicalBus || physicalBus > 4 || address < 0x08 || address > 0x77) { return; }
    const i2cDeviceAddressEntry_t device = { .endpointId = endpointId, .instance = address,
        .bus = physicalBus, .address = address };
    size_t position = 0;
    while (position < detectedCount && i2cDeviceAddressCompareKeys(&detectedDevices[position], &device) < 0) { position++; }
    if (position == detectedCount || i2cDeviceAddressCompareKeys(&detectedDevices[position], &device)) {
        if (detectedCount == I2C_DEVICE_DETECTED_MAX) { detectedOverflow = true; }
        else {
            memmove(&detectedDevices[position + 1], &detectedDevices[position],
                (detectedCount - position) * sizeof(device));
            detectedDevices[position] = device;
            detectedCount++;
        }
    }
    for (size_t i = 0; i < i2cDeviceCatalogCount(); i++) {
        if (definitions[i].id == endpointId && definitions[i].instance == instance && definitions[i].bus == physicalBus) {
            detectedAddresses[i] = address;
            return;
        }
    }
}

static bool isSelected(uint16_t selection, uint16_t id)
{
    return selection == I2C_DEVICE_SELECTION_AUTO || selection == id;
}

bool i2cDeviceCatalogGet(size_t index, const i2cDeviceAddressDependencies_t *d,
    i2cDeviceCatalogEntry_t *entry)
{
    if (!d || !entry || index >= i2cDeviceCatalogCount()) {
        return false;
    }
    const catalogDefinition_t *def = &definitions[index];
    memset(entry, 0, sizeof(*entry));
    entry->key.endpointId = def->id;
    entry->key.instance = def->instance;
    entry->key.bus = def->bus;
    entry->defaults[0] = def->a;
    entry->defaults[1] = def->b;
    entry->defaultCount = def->count;
    entry->readOnlyReason = (i2cAddressReason_e)def->reason;
    entry->actualKnown = detectedAddresses[index] != 0;
    entry->actualAddress = detectedAddresses[index];
    const unsigned category = def->id >> 8;
    switch (category) {
    case 1:
        entry->group = 1;
        entry->selected = !d->multiBaro && isSelected(d->barometer, def->id);
        if (d->multiBaro) {
            entry->selected = def->id == 0x0106 || def->id == 0x0104;
            if (def->id == 0x0104) { entry->group = 5; }
        }
        break;
    case 2:
        if (def->id == I2C_ENDPOINT_MULTI_MAG) {
            entry->selected = d->multiMag;
            entry->group = 32 + def->instance;
        } else {
            entry->selected = !d->multiMag && isSelected(d->magnetometer, def->id);
            entry->group = 2;
        }
        break;
    case 3:
        /* DLVR is explicitly excluded from the stock AUTO detector. */
        entry->selected = isSelected(d->pitot, def->id) &&
            !(d->pitot == I2C_DEVICE_SELECTION_AUTO && def->id == 0x0302);
        entry->group = 3;
        break;
    case 4:
        /* Rangefinder has no AUTO detector. */
        entry->selected = d->rangefinder == def->id;
        entry->group = 4;
        break;
    case 5:
        /* temperatureInit probes every LM75 slot, even with no assigned rows. */
        entry->selected = true;
        entry->group = 16 + def->instance;
        break;
    case 6: entry->selected = d->ds2482Enabled; entry->group = 80; break;
    case 7: entry->selected = d->oledEnabled; entry->group = 81; break;
    case 8: entry->selected = d->pcf8574Enabled; entry->group = 82; break;
    case 10:
        entry->group = def->id == 0x0a01 ? 83 : 84;
        if (def->id == 0x0a01) {
            entry->selected = d->ina226Enabled;
            entry->key.bus = d->ina226Bus;
            entry->legacyAddress = d->ina226Address;
        } else {
            entry->selected = d->ina2xxEnabled;
            entry->legacyAddress = d->ina2xxAddress;
        }
        break;
    default: entry->readOnlyReason = I2C_ADDR_REASON_UNSUPPORTED; break;
    }
    if (def->id == I2C_ENDPOINT_BMP280) {
        entry->readOnlyReason = I2C_ADDR_REASON_ENDPOINT_EVIDENCE_PENDING;
        if (!d->targetVerified) {
            entry->readOnlyReason = I2C_ADDR_REASON_TARGET_MANIFEST_UNVERIFIED;
        } else if (!d->reservationsComplete || (d->unresolvedBusMask & (1u << def->bus))) {
            entry->readOnlyReason = I2C_ADDR_REASON_RESERVATION_UNRESOLVED;
        } else if (d->multiBaro || d->barometer != I2C_ENDPOINT_BMP280) {
            entry->readOnlyReason = I2C_ADDR_REASON_AMBIGUOUS;
        } else if (d->bmp280AdapterApproved) {
            entry->mutable = true;
            entry->readOnlyReason = I2C_ADDR_REASON_NONE;
        }
    }
    if (def->id == 0x0104 || (def->id == I2C_ENDPOINT_MULTI_MAG &&
        (def->instance % 6 == 1 || def->instance % 6 == 3 || def->instance % 6 == 4))) {
        const bool selected = def->id == 0x0104 ?
            (d->multiBaro || d->barometer == 0x0104) : d->multiMag;
        entry->mutable = d->targetVerified && d->reservationsComplete &&
            !(d->unresolvedBusMask & (1u << def->bus)) && selected;
        entry->readOnlyReason = entry->mutable ? I2C_ADDR_REASON_NONE : I2C_ADDR_REASON_AMBIGUOUS;
    }
    return true;
}

bool i2cDeviceCatalogFind(const i2cDeviceAddressEntry_t *key,
    const i2cDeviceAddressDependencies_t *d, i2cDeviceCatalogEntry_t *entry)
{
    if (!key || !entry) { return false; }
    for (size_t i = 0; i < i2cDeviceCatalogCount(); i++) {
        if (i2cDeviceCatalogGet(i, d, entry) && !i2cDeviceAddressCompareKeys(key, &entry->key)) {
            return true;
        }
    }
    return false;
}

bool i2cDeviceCatalogKeyForNative(uint16_t hardware, uint8_t tag, uint8_t physicalBus,
    i2cDeviceAddressEntry_t *key)
{
    if (!key) { return false; }
    memset(key, 0, sizeof(*key));
#ifndef I2C_DEVICE_ADDRESS_HOST_TEST
    switch (hardware) {
    case DEVHW_BMP280: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0102; key->instance = 0; break;
    case DEVHW_SPL06: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0104; key->instance = 0; break;
    case DEVHW_MS5611: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0106; key->instance = 0; break;
    case DEVHW_DPS310_0: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0107; key->instance = 0; break;
    case DEVHW_DPS310_1: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0107; key->instance = 0; break;
    case DEVHW_HMC5883: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0201; key->instance = 0; break;
    case DEVHW_QMC5883: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0202; key->instance = 0; break;
    case DEVHW_QMC5883P: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0203; key->instance = 0; break;
    case DEVHW_AK8963: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0204; key->instance = 0; break;
    case DEVHW_AK8975: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0205; key->instance = 0; break;
    case DEVHW_MAG3110: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0206; key->instance = 0; break;
    case DEVHW_LIS2MDL: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x020c; key->instance = 0; break;
    case DEVHW_LIS3MDL: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0207; key->instance = 0; break;
    case DEVHW_IST8310_0: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0208; key->instance = 0; break;
    case DEVHW_IST8310_1: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0208; key->instance = 0; break;
    case DEVHW_IST8308: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0209; key->instance = 0; break;
    case DEVHW_VCM5883: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x020a; key->instance = 0; break;
    case DEVHW_MLX90393: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x020b; key->instance = 0; break;
    case DEVHW_DS2482: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0601; key->instance = 0; break;
    case DEVHW_LM75_0: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0501; key->instance = 0; break;
    case DEVHW_LM75_1: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0501; key->instance = 1; break;
    case DEVHW_LM75_2: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0501; key->instance = 2; break;
    case DEVHW_LM75_3: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0501; key->instance = 3; break;
    case DEVHW_LM75_4: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0501; key->instance = 4; break;
    case DEVHW_LM75_5: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0501; key->instance = 5; break;
    case DEVHW_LM75_6: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0501; key->instance = 6; break;
    case DEVHW_LM75_7: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0501; key->instance = 7; break;
    case DEVHW_VL53L0X: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0402; key->instance = 0; break;
    case DEVHW_VL53L1X: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0403; key->instance = 0; break;
    case DEVHW_US42: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0404; key->instance = 0; break;
    case DEVHW_TERARANGER_EVO_I2C: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0405; key->instance = 0; break;
    case DEVHW_TOF10120_I2C: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0406; key->instance = 0; break;
    case DEVHW_MS4525: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0301; key->instance = 0; break;
    case DEVHW_MS5525: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0303; key->instance = 0; break;
    case DEVHW_DLVR: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0302; key->instance = 0; break;
    case DEVHW_UG2864: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0701; key->instance = 0; break;
    case DEVHW_PCF8574: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0801; key->instance = 0; break;
    case DEVHW_INA226: if (tag != 0 || physicalBus != 1) { return false; }
        key->endpointId = 0x0a01; key->instance = 0; break;
    case DEVHW_INA2XX: if (tag != 0 || physicalBus != 2) { return false; }
        key->endpointId = 0x0a02; key->instance = 0; break;
    default: return false;
    }
    key->bus = physicalBus;
    return true;
#else
    (void)hardware; (void)tag; (void)physicalBus;
    return false;
#endif
}

void i2cDeviceCatalogRecordMultiMag(uint8_t slot, uint8_t bus, uint8_t address)
{
    for (size_t i = 0; i < i2cDeviceCatalogCount(); i++) {
        if (definitions[i].id == I2C_ENDPOINT_MULTI_MAG && definitions[i].instance == slot && definitions[i].bus == bus) {
            detectedAddresses[i] = address;
            return;
        }
    }
}
