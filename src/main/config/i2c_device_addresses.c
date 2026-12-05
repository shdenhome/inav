/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <string.h>
#ifndef I2C_DEVICE_ADDRESS_HOST_TEST
#include "platform.h"
#endif
#include "config/i2c_device_addresses.h"
#include "drivers/i2c_device_catalog.h"

_Static_assert(sizeof(i2cDeviceAddressConfig_t) == 404, "storage ABI");
_Static_assert(16 + I2C_DEVICE_ADDRESS_CAPACITY * 6 + 4 == 404, "storage capacity");

static i2cDeviceAddressState_t state;
static bool bootUsable;
static bool runtimeResetRequiresReboot;
static i2cDeviceAddressRegistry_t pending, boot;
static i2cDeviceAddressDependencies_t pendingDependencies, bootDependencies;

#if defined(USE_I2C_DEVICE_ADDRESSES) && !defined(I2C_DEVICE_ADDRESS_HOST_TEST)
#include "config/parameter_group.h"
PG_REGISTER_WITH_RESET_FN(i2cDeviceAddressConfig_t, i2cDeviceAddressConfig, I2C_DEVICE_ADDRESS_PG_ID, 0);
void pgResetFn_i2cDeviceAddressConfig(i2cDeviceAddressConfig_t *config)
{
    i2cDeviceAddressResetRaw(config->raw);
}
#endif

static uint16_t read16(const uint8_t *p) { return p[0] | ((uint16_t)p[1] << 8); }
static uint32_t read32(const uint8_t *p) { return read16(p) | ((uint32_t)read16(p + 2) << 16); }
static void write16(uint8_t *p, uint16_t x) { p[0] = x; p[1] = x >> 8; }
static void write32(uint8_t *p, uint32_t x) { write16(p, x); write16(p + 2, x >> 16); }

uint32_t i2cDeviceAddressCrc32(const uint8_t *bytes, size_t length)
{
    uint32_t crc = 0xffffffffu;
    for (size_t i = 0; i < length; i++) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; bit++) {
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0);
        }
    }
    return crc ^ 0xffffffffu;
}

static uint16_t crc16(const uint8_t *bytes, size_t length)
{
    uint16_t crc = 0;
    for (size_t i = 0; i < length; i++) {
        crc ^= (uint16_t)bytes[i] << 8;
        for (unsigned bit = 0; bit < 8; bit++) {
            crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
        }
    }
    return crc;
}

int i2cDeviceAddressCompareKeys(const i2cDeviceAddressEntry_t *a, const i2cDeviceAddressEntry_t *b)
{
    if (a->endpointId != b->endpointId) { return a->endpointId < b->endpointId ? -1 : 1; }
    if (a->instance != b->instance) { return a->instance < b->instance ? -1 : 1; }
    if (a->bus != b->bus) { return a->bus < b->bus ? -1 : 1; }
    return 0;
}

static bool quarantineReasonValid(unsigned reason)
{
    return reason == 8 || reason == 16 || (reason >= 18 && reason <= 30) || reason == 32;
}

static bool fail(i2cDeviceAddressError_t *error, i2cAddressReason_e reason,
    const i2cDeviceAddressEntry_t *a, const i2cDeviceAddressEntry_t *b)
{
    if (error) {
        memset(error, 0, sizeof(*error));
        error->reason = reason;
        if (a) { error->keyA = *a; }
        if (b) { error->keyB = *b; }
    }
    return false;
}

static bool invalidInspection(i2cDeviceAddressInspection_t *inspection, i2cAddressReason_e reason)
{
    inspection->state = I2C_ADDR_LOAD_INVALID;
    inspection->reason = reason;
    memset(&inspection->registry, 0, sizeof(inspection->registry));
    return false;
}

bool i2cDeviceAddressEncode(const i2cDeviceAddressRegistry_t *registry, i2cAddressReason_e reason,
    uint8_t raw[I2C_DEVICE_ADDRESS_RAW_SIZE])
{
    if (!registry || !raw || registry->count > I2C_DEVICE_ADDRESS_CAPACITY ||
        (reason && (!quarantineReasonValid(reason) || registry->count))) {
        return false;
    }
    for (unsigned i = 0; i < registry->count; i++) {
        const i2cDeviceAddressEntry_t *e = &registry->entries[i];
        if (!e->endpointId || e->bus < 1 || e->bus > 2 || e->address < 0x08 || e->address > 0x77 ||
            (i && i2cDeviceAddressCompareKeys(e - 1, e) >= 0)) {
            return false;
        }
    }
    memset(raw, 0, I2C_DEVICE_ADDRESS_RAW_SIZE);
    write32(raw, 0x41433249u);
    raw[4] = 1;
    raw[5] = reason ? 1 : 0;
    raw[6] = reason;
    write16(raw + 8, registry->count);
    write16(raw + 10, 6);
    write32(raw + 12, I2C_DEVICE_ADDRESS_MANIFEST);
    for (unsigned i = 0; i < registry->count; i++) {
        uint8_t *record = raw + 16 + 6 * i;
        const i2cDeviceAddressEntry_t *e = &registry->entries[i];
        write16(record, e->endpointId);
        record[2] = e->instance;
        record[3] = e->bus;
        record[4] = e->address;
    }
    write32(raw + 400, i2cDeviceAddressCrc32(raw, 400));
    return true;
}

bool i2cDeviceAddressDecode(const uint8_t *raw, size_t length, uint8_t version,
    i2cDeviceAddressInspection_t *inspection)
{
    if (!inspection) { return false; }
    memset(inspection, 0, sizeof(*inspection));
    inspection->globalValid = true;
    if (version != 0) { return invalidInspection(inspection, I2C_ADDR_REASON_REGISTRY_SCHEMA_UNSUPPORTED); }
    if (!raw || length != I2C_DEVICE_ADDRESS_RAW_SIZE) {
        return invalidInspection(inspection, I2C_ADDR_REASON_REGISTRY_MALFORMED);
    }
    memcpy(inspection->raw, raw, I2C_DEVICE_ADDRESS_RAW_SIZE);
    if (read32(raw) != 0x41433249u) {
        return invalidInspection(inspection, I2C_ADDR_REASON_REGISTRY_MALFORMED);
    }
    if (raw[4] != 1) { return invalidInspection(inspection, I2C_ADDR_REASON_REGISTRY_SCHEMA_UNSUPPORTED); }
    if (read32(raw + 400) != i2cDeviceAddressCrc32(raw, 400)) {
        return invalidInspection(inspection, I2C_ADDR_REASON_REGISTRY_INTEGRITY_FAILED);
    }
    const unsigned count = read16(raw + 8);
    if (raw[5] > 1 || raw[7] || count > I2C_DEVICE_ADDRESS_CAPACITY || read16(raw + 10) != 6 ||
        (!raw[5] && raw[6]) || (raw[5] && (count || !quarantineReasonValid(raw[6])))) {
        return invalidInspection(inspection, I2C_ADDR_REASON_REGISTRY_MALFORMED);
    }
    for (unsigned offset = 16 + 6 * count; offset < 400; offset++) {
        if (raw[offset]) { return invalidInspection(inspection, I2C_ADDR_REASON_REGISTRY_MALFORMED); }
    }
    if (read32(raw + 12) != I2C_DEVICE_ADDRESS_MANIFEST) {
        return invalidInspection(inspection, I2C_ADDR_REASON_STALE_MANIFEST);
    }
    if (raw[5]) { return invalidInspection(inspection, (i2cAddressReason_e)raw[6]); }
    for (unsigned i = 0; i < count; i++) {
        const uint8_t *record = raw + 16 + 6 * i;
        i2cDeviceAddressEntry_t *e = &inspection->registry.entries[i];
        e->endpointId = read16(record);
        e->instance = record[2]; e->bus = record[3]; e->address = record[4];
        if (record[5] || !e->endpointId || e->bus < 1 || e->bus > 2 ||
            e->address < 0x08 || e->address > 0x77) {
            return invalidInspection(inspection, I2C_ADDR_REASON_REGISTRY_ENTRY_INVALID);
        }
        if (i && i2cDeviceAddressCompareKeys(e - 1, e) >= 0) {
            return invalidInspection(inspection, I2C_ADDR_REASON_REGISTRY_ENTRY_INVALID);
        }
    }
    inspection->registry.count = count;
    inspection->state = I2C_ADDR_LOAD_CLEAN;
    return true;
}

void i2cDeviceAddressInspectEEPROM(const uint8_t *bytes, size_t length, uint8_t format,
    i2cDeviceAddressInspection_t *inspection)
{
    if (!inspection) { return; }
    memset(inspection, 0, sizeof(*inspection));
    invalidInspection(inspection, I2C_ADDR_REASON_RAW_GLOBAL_INVALID);
    if (!bytes || length < 5 || bytes[0] != format) { return; }
    size_t cursor = 1, registryOffset = 0;
    unsigned registryCount = 0;
    while (true) {
        if (length - cursor < 2) { return; }
        const unsigned recordSize = read16(bytes + cursor);
        if (!recordSize) {
            if (length - cursor < 4 || crc16(bytes, cursor + 2) != read16(bytes + cursor + 2)) { return; }
            inspection->globalValid = true;
            inspection->imageSize = cursor + 4;
            break;
        }
        if (recordSize < 6 || recordSize > length - cursor) { return; }
        if (read16(bytes + cursor + 2) == I2C_DEVICE_ADDRESS_PG_ID) {
            registryCount++;
            registryOffset = cursor;
        }
        cursor += recordSize;
    }
    const size_t imageSize = inspection->imageSize;
    if (registryCount > 1) { invalidInspection(inspection, I2C_ADDR_REASON_REGISTRY_DUPLICATE); return; }
    if (!registryCount) {
        inspection->state = I2C_ADDR_LOAD_ABSENT;
        inspection->reason = I2C_ADDR_REASON_NONE;
        return;
    }
    const uint8_t *record = bytes + registryOffset;
    if (record[5] != 0) { invalidInspection(inspection, I2C_ADDR_REASON_REGISTRY_MALFORMED); return; }
    i2cDeviceAddressDecode(record + 6, read16(record) - 6, record[4], inspection);
    inspection->imageSize = imageSize;
}

static const i2cDeviceAddressEntry_t *findOverride(const i2cDeviceAddressRegistry_t *registry,
    const i2cDeviceAddressEntry_t *key)
{
    for (unsigned i = 0; i < registry->count; i++) {
        if (!i2cDeviceAddressCompareKeys(&registry->entries[i], key)) { return &registry->entries[i]; }
    }
    return NULL;
}

bool i2cDeviceAddressValidate(const i2cDeviceAddressRegistry_t *registry,
    const i2cDeviceAddressDependencies_t *d, i2cDeviceAddressError_t *error)
{
    if (error) { memset(error, 0, sizeof(*error)); }
    if (!registry || !d) { return fail(error, I2C_ADDR_REASON_RESERVATION_UNRESOLVED, NULL, NULL); }
    if (registry->count > I2C_DEVICE_ADDRESS_CAPACITY) {
        return fail(error, I2C_ADDR_REASON_CAPACITY_EXCEEDED, NULL, NULL);
    }
    if ((d->ina226Enabled && (d->ina226Bus < 1 || d->ina226Bus > 2 ||
         d->ina226Address < 0x40 || d->ina226Address > 0x4f)) ||
        (d->ina2xxEnabled && (d->ina2xxAddress < 0x40 || d->ina2xxAddress > 0x4f))) {
        return fail(error, I2C_ADDR_REASON_INVALID_BUS_INSTANCE, NULL, NULL);
    }
    /* Legitimate empty DEFAULT retains all stock AUTO/aliases/source traffic. */
    if (!registry->count) { return true; }
    for (unsigned i = 0; i < registry->count; i++) {
        const i2cDeviceAddressEntry_t *e = &registry->entries[i];
        if (e->address < 0x08 || e->address > 0x77) {
            return fail(error, I2C_ADDR_REASON_INVALID_ADDRESS, e, NULL);
        }
        if (i && i2cDeviceAddressCompareKeys(e - 1, e) >= 0) {
            return fail(error, I2C_ADDR_REASON_DUPLICATE_KEY, e - 1, e);
        }
        i2cDeviceCatalogEntry_t catalog;
        if (!i2cDeviceCatalogFind(e, d, &catalog)) {
            return fail(error, I2C_ADDR_REASON_INVALID_BUS_INSTANCE, e, NULL);
        }
        if (!catalog.mutable) { return fail(error, catalog.readOnlyReason, e, NULL); }
        /* This target name spans boards with fixed onboard barometers at 0x76/
         * 0x77, including the two-baro variant. Deselecting a driver does not
         * disconnect its physical chip. Until an exact fitted-board manifest
         * is admitted, non-DEFAULT overrides must keep both addresses reserved. */
        if (e->bus == 2 && (e->address == 0x76 || e->address == 0x77)) {
            const i2cDeviceAddressEntry_t onboard = {
                .endpointId = e->address == 0x76 ? 0x0104 : 0x0106,
                .instance = 0, .bus = 2, .address = e->address,
            };
            return fail(error, I2C_ADDR_REASON_ADDRESS_CONFLICT, e, &onboard);
        }
    }
    if (!d->targetVerified || !d->reservationsComplete || d->unresolvedBusMask) {
        return fail(error, !d->targetVerified ? I2C_ADDR_REASON_TARGET_MANIFEST_UNVERIFIED :
            I2C_ADDR_REASON_RESERVATION_UNRESOLVED, NULL, NULL);
    }
    /* The complete prospective dependency set must refer to existing compiled detectors. */
    const uint16_t selections[] = {d->barometer, d->magnetometer, d->pitot, d->rangefinder};
    for (unsigned category = 1; category <= 4; category++) {
        uint16_t selection = selections[category - 1];
        if (selection == I2C_DEVICE_SELECTION_NONE || selection == I2C_DEVICE_SELECTION_AUTO ||
            (category == 1 && d->multiBaro) || (category == 2 && d->multiMag)) { continue; }
        bool found = false;
        for (size_t i = 0; i < i2cDeviceCatalogCount(); i++) {
            i2cDeviceCatalogEntry_t c;
            i2cDeviceCatalogGet(i, d, &c);
            found |= c.key.endpointId == selection && (selection >> 8) == category;
        }
        if (!found) { return fail(error, I2C_ADDR_REASON_RESERVATION_UNRESOLVED, NULL, NULL); }
    }
    bool conflict = false;
    i2cDeviceAddressEntry_t firstA = {0}, firstB = {0};
    for (size_t i = 0; i < i2cDeviceCatalogCount(); i++) {
        i2cDeviceCatalogEntry_t a;
        i2cDeviceCatalogGet(i, d, &a);
        if (!a.selected) { continue; }
        if (a.key.bus < 1 || a.key.bus > 2 || !a.defaultCount || a.defaults[0] < 0x08 || a.defaults[0] > 0x77) {
            return fail(error, I2C_ADDR_REASON_INVALID_BUS_INSTANCE, &a.key, NULL);
        }
        const i2cDeviceAddressEntry_t *oa = findOverride(registry, &a.key);
        for (size_t j = i + 1; j < i2cDeviceCatalogCount(); j++) {
            i2cDeviceCatalogEntry_t b;
            i2cDeviceCatalogGet(j, d, &b);
            if (!b.selected || a.group == b.group || a.key.bus != b.key.bus) { continue; }
            const i2cDeviceAddressEntry_t *ob = findOverride(registry, &b.key);
            for (unsigned ai = 0; ai < ((oa || a.legacyAddress) ? 1 : a.defaultCount); ai++) {
                for (unsigned bi = 0; bi < ((ob || b.legacyAddress) ? 1 : b.defaultCount); bi++) {
                    const uint8_t address = oa ? oa->address : a.legacyAddress ? a.legacyAddress : a.defaults[ai];
                    if (address != (ob ? ob->address : b.legacyAddress ? b.legacyAddress : b.defaults[bi])) { continue; }
                    i2cDeviceAddressEntry_t ka = a.key, kb = b.key;
                    ka.address = kb.address = address;
                    if (i2cDeviceAddressCompareKeys(&ka, &kb) > 0) {
                        i2cDeviceAddressEntry_t temp = ka; ka = kb; kb = temp;
                    }
                    if (!conflict || i2cDeviceAddressCompareKeys(&ka, &firstA) < 0 ||
                        (!i2cDeviceAddressCompareKeys(&ka, &firstA) &&
                         (i2cDeviceAddressCompareKeys(&kb, &firstB) < 0 ||
                          (!i2cDeviceAddressCompareKeys(&kb, &firstB) && address < firstA.address)))) {
                        firstA = ka; firstB = kb; conflict = true;
                    }
                }
            }
        }
    }
    return conflict ? fail(error, I2C_ADDR_REASON_ADDRESS_CONFLICT, &firstA, &firstB) : true;
}

static void copyPendingToPG(void)
{
#if defined(USE_I2C_DEVICE_ADDRESSES) && !defined(I2C_DEVICE_ADDRESS_HOST_TEST)
    i2cDeviceAddressGetPendingRaw(i2cDeviceAddressConfigMutable()->raw);
#endif
}

void i2cDeviceAddressLatchInspection(const i2cDeviceAddressInspection_t *inspection)
{
    if (inspection && (!inspection->globalValid || inspection->state == I2C_ADDR_LOAD_INVALID)) {
        if (!state.bootInvalidLatched) { state.reason = quarantineReasonValid(inspection->reason) ? inspection->reason : I2C_ADDR_REASON_RAW_GLOBAL_INVALID; }
        state.bootInvalidLatched = true;
    }
}

void i2cDeviceAddressResetRaw(uint8_t raw[I2C_DEVICE_ADDRESS_RAW_SIZE])
{
    static const i2cDeviceAddressRegistry_t empty = {0};
    i2cDeviceAddressEncode(&empty, state.bootInvalidLatched ? state.reason : I2C_ADDR_REASON_NONE, raw);
}

void i2cDeviceAddressBootLoad(const i2cDeviceAddressInspection_t *inspection,
    const i2cDeviceAddressDependencies_t *d)
{
    if (state.bootCaptured) { return; }
    i2cDeviceCatalogResetObservation();
    state.bootCaptured = true;
    state.configGeneration = 1;
    if (!inspection || !d) {
        state.bootInvalidLatched = true;
        state.reason = I2C_ADDR_REASON_RESERVATION_UNRESOLVED;
    } else {
        i2cDeviceAddressLatchInspection(inspection);
        if (!state.bootInvalidLatched) {
            i2cDeviceAddressError_t error;
            if (!i2cDeviceAddressValidate(&inspection->registry, d, &error)) {
                state.bootInvalidLatched = true;
                state.reason = error.reason == I2C_ADDR_REASON_INVALID_BUS_INSTANCE ||
                    error.reason <= I2C_ADDR_REASON_TARGET_MANIFEST_UNVERIFIED ?
                    I2C_ADDR_REASON_REGISTRY_ENTRY_INVALID : error.reason;
            } else {
                pending = boot = inspection->registry;
                pendingDependencies = bootDependencies = *d;
                bootUsable = true;
                state.persistedGeneration = 1;
            }
        }
    }
    copyPendingToPG();
}

const i2cDeviceAddressState_t *i2cDeviceAddressState(void) { return &state; }
const i2cDeviceAddressRegistry_t *i2cDeviceAddressPending(void) { return &pending; }
const i2cDeviceAddressDependencies_t *i2cDeviceAddressBootDependencies(void) { return &bootDependencies; }
const i2cDeviceAddressDependencies_t *i2cDeviceAddressPendingDependencies(void) { return &pendingDependencies; }
bool i2cDeviceAddressCanArm(void) { return state.bootCaptured && !state.bootInvalidLatched && !runtimeResetRequiresReboot; }
void i2cDeviceAddressRequireResetReboot(void) { runtimeResetRequiresReboot = true; state.rebootRequired = true; }
bool i2cDeviceAddressRuntimeResetPending(void) { return runtimeResetRequiresReboot; }
bool i2cDeviceAddressHasBootSnapshot(void) { return bootUsable; }
bool i2cDeviceAddressIsRecoveryRequired(void) { return state.bootInvalidLatched; }

static bool registriesEqual(const i2cDeviceAddressRegistry_t *a, const i2cDeviceAddressRegistry_t *b)
{
    if (a->count != b->count) { return false; }
    for (unsigned i = 0; i < a->count; i++) {
        if (i2cDeviceAddressCompareKeys(&a->entries[i], &b->entries[i]) || a->entries[i].address != b->entries[i].address) {
            return false;
        }
    }
    return true;
}

bool i2cDeviceAddressDependenciesEqual(const i2cDeviceAddressDependencies_t *a,
    const i2cDeviceAddressDependencies_t *b)
{
    if (!a || !b) { return false; }
#define EQ(field) if (a->field != b->field) { return false; }
    EQ(targetVerified) EQ(reservationsComplete) EQ(bmp280AdapterApproved) EQ(multiBaro) EQ(multiMag)
    EQ(ina226Enabled) EQ(ina2xxEnabled) EQ(oledEnabled) EQ(pcf8574Enabled) EQ(ds2482Enabled)
    EQ(unresolvedBusMask) EQ(barometer) EQ(magnetometer) EQ(pitot) EQ(rangefinder)
    EQ(ina226Bus) EQ(ina226Address) EQ(ina2xxAddress)
    EQ(batteryVoltageEnabled) EQ(batteryCurrentEnabled) EQ(batteryVoltageType) EQ(batteryCurrentType)
    EQ(battery2VoltageEnabled) EQ(battery2CurrentEnabled) EQ(battery2VoltageSensor) EQ(battery2CurrentSensor) EQ(battery2CanBatteryId)
#undef EQ
    return true;
}

bool i2cDeviceAddressCommit(const i2cDeviceAddressRegistry_t *registry,
    const i2cDeviceAddressDependencies_t *d, bool armed, uint32_t expectedGeneration,
    i2cDeviceAddressError_t *error)
{
    if (error) { memset(error, 0, sizeof(*error)); }
    if (!state.bootCaptured || state.bootInvalidLatched || armed || expectedGeneration != state.configGeneration) {
        return fail(error, I2C_ADDR_REASON_RECOVERY_REQUIRED, NULL, NULL);
    }
    if (!i2cDeviceAddressValidate(registry, d, error)) { return false; }
    const bool changed = !registriesEqual(registry, &pending) || !i2cDeviceAddressDependenciesEqual(d, &pendingDependencies);
    if (!changed) { return true; }
    if (state.configGeneration == UINT32_MAX) { return fail(error, I2C_ADDR_REASON_RECOVERY_REQUIRED, NULL, NULL); }
    pending = *registry;
    pendingDependencies = *d;
    state.configGeneration++;
    state.rebootRequired = runtimeResetRequiresReboot || !registriesEqual(&pending, &boot) || !i2cDeviceAddressDependenciesEqual(d, &bootDependencies);
    copyPendingToPG();
    return true;
}

bool i2cDeviceAddressValidateDependencies(const i2cDeviceAddressDependencies_t *d, bool armed,
    i2cDeviceAddressError_t *error)
{
    if (i2cDeviceAddressDependenciesEqual(d, &pendingDependencies)) {
        return i2cDeviceAddressValidate(&pending, d, error);
    }
    return i2cDeviceAddressCommit(&pending, d, armed, state.configGeneration, error);
}

bool i2cDeviceAddressRecover(const i2cDeviceAddressDependencies_t *d, bool armed,
    uint32_t expectedGeneration, i2cDeviceAddressError_t *error)
{
    if (!state.bootCaptured || !state.bootInvalidLatched || armed || expectedGeneration != state.configGeneration ||
        state.configGeneration == UINT32_MAX) {
        return fail(error, I2C_ADDR_REASON_RECOVERY_REQUIRED, NULL, NULL);
    }
    static const i2cDeviceAddressRegistry_t empty = {0};
    if (!i2cDeviceAddressValidate(&empty, d, error)) { return false; }
    pending = empty;
    pendingDependencies = *d;
    state.configGeneration++;
    state.recoveryPrepared = true;
    state.recoveryPersisted = false;
    state.rebootRequired = true;
    copyPendingToPG();
    return true;
}

bool i2cDeviceAddressGetPendingRaw(uint8_t raw[I2C_DEVICE_ADDRESS_RAW_SIZE])
{
    if (state.bootInvalidLatched && !state.recoveryPrepared) {
        static const i2cDeviceAddressRegistry_t empty = {0};
        return i2cDeviceAddressEncode(&empty, state.reason, raw);
    }
    return i2cDeviceAddressEncode(&pending, I2C_ADDR_REASON_NONE, raw);
}

bool i2cDeviceAddressPersistGuard(bool armed, bool staging, bool controlledAutoWrite,
    bool explicitRecovery, i2cDeviceAddressError_t *error)
{
    if (error) { memset(error, 0, sizeof(*error)); }
    if (armed || staging) { return fail(error, I2C_ADDR_REASON_RECOVERY_REQUIRED, NULL, NULL); }
    if (controlledAutoWrite) {
        return state.bootInvalidLatched && !state.bootCaptured && !state.recoveryPrepared;
    }
    if (!state.bootCaptured || (state.bootInvalidLatched && (!state.recoveryPrepared || !explicitRecovery))) {
        return fail(error, I2C_ADDR_REASON_RECOVERY_REQUIRED, NULL, NULL);
    }
    return i2cDeviceAddressValidate(&pending, &pendingDependencies, error);
}

bool i2cDeviceAddressPersistVerified(const i2cDeviceAddressInspection_t *readback,
    bool dependenciesEqual, uint32_t expectedGeneration)
{
    if (!readback) { return false; }
    if (!readback->globalValid || readback->state == I2C_ADDR_LOAD_INVALID) {
        if (!state.bootInvalidLatched) {
            state.reason = quarantineReasonValid(readback->reason) ? readback->reason : I2C_ADDR_REASON_PERSIST_VERIFY_FAILED;
        }
        state.bootInvalidLatched = true;
        state.recoveryPrepared = false;
        state.recoveryPersisted = false;
        state.persistedGeneration = 0;
        state.rebootRequired = true;
        copyPendingToPG();
        return false;
    }
    if (!state.bootCaptured || expectedGeneration != state.configGeneration || !dependenciesEqual ||
        readback->state != I2C_ADDR_LOAD_CLEAN || !registriesEqual(&pending, &readback->registry)) {
        return false;
    }
    static uint8_t expected[I2C_DEVICE_ADDRESS_RAW_SIZE];
    if (!i2cDeviceAddressGetPendingRaw(expected) || memcmp(expected, readback->raw, sizeof(expected))) { return false; }
    state.persistedGeneration = state.configGeneration;
    state.recoveryPersisted = state.recoveryPrepared;
    return true;
}

uint8_t i2cDeviceAddressResolve(uint16_t endpointId, uint8_t instance, uint8_t physicalBus,
    uint8_t defaultAddress)
{
    if (!bootUsable) { return 0; }
    const i2cDeviceAddressEntry_t key = {.endpointId = endpointId, .instance = instance, .bus = physicalBus};
    const i2cDeviceAddressEntry_t *entry = findOverride(&boot, &key);
    return entry ? entry->address : defaultAddress;
}

#ifdef I2C_DEVICE_ADDRESS_HOST_TEST
void i2cDeviceAddressTestReset(void)
{
    bootUsable = false;
    runtimeResetRequiresReboot = false;
    memset(&state, 0, sizeof(state));
    memset(&pending, 0, sizeof(pending));
    memset(&boot, 0, sizeof(boot));
    memset(&pendingDependencies, 0, sizeof(pendingDependencies));
    memset(&bootDependencies, 0, sizeof(bootDependencies));
}
#endif
