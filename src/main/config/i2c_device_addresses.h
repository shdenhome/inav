/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define I2C_DEVICE_ADDRESS_CAPACITY 64
#define I2C_DEVICE_ADDRESS_RAW_SIZE 404
#define I2C_DEVICE_ADDRESS_PG_ID 1054
#define I2C_DEVICE_ADDRESS_MANIFEST 0x00010001u

/* One namespace shared by storage and wire. Never serialize a native struct. */
typedef enum {
    I2C_ADDR_REASON_NONE = 0, I2C_ADDR_REASON_CRITICAL = 1,
    I2C_ADDR_REASON_BYPASS_UNAUDITED = 2, I2C_ADDR_REASON_AMBIGUOUS = 3,
    I2C_ADDR_REASON_DEFAULTS_TOO_MANY = 4, I2C_ADDR_REASON_UNSUPPORTED = 5,
    I2C_ADDR_REASON_LEGACY_OWNER = 6, I2C_ADDR_REASON_CALIBRATION_BINDING = 7,
    I2C_ADDR_REASON_QUARANTINE = 8, I2C_ADDR_REASON_UNVERIFIED_IDENTITY = 9,
    I2C_ADDR_REASON_ENDPOINT_EVIDENCE_PENDING = 10,
    I2C_ADDR_REASON_MANUFACTURER_VARIANT_UNVERIFIED = 11,
    I2C_ADDR_REASON_SPECIAL_PROBE_AND_IDENTITY = 12,
    I2C_ADDR_REASON_SOURCE_REGISTRATION_DEFECT = 13,
    I2C_ADDR_REASON_UNREACHABLE_INSTANCE = 14,
    I2C_ADDR_REASON_TARGET_MANIFEST_UNVERIFIED = 15,
    I2C_ADDR_REASON_RESERVATION_UNRESOLVED = 16,
    I2C_ADDR_REASON_NON_FC_I2C = 17, I2C_ADDR_REASON_INVALID_BUS_INSTANCE = 18,
    I2C_ADDR_REASON_DUPLICATE_KEY = 19, I2C_ADDR_REASON_CAPACITY_EXCEEDED = 20,
    I2C_ADDR_REASON_ADDRESS_CONFLICT = 21, I2C_ADDR_REASON_STALE_MANIFEST = 22,
    I2C_ADDR_REASON_RAW_GLOBAL_INVALID = 23, I2C_ADDR_REASON_REGISTRY_MALFORMED = 24,
    I2C_ADDR_REASON_REGISTRY_DUPLICATE = 25,
    I2C_ADDR_REASON_REGISTRY_SCHEMA_UNSUPPORTED = 26,
    I2C_ADDR_REASON_REGISTRY_INTEGRITY_FAILED = 27,
    I2C_ADDR_REASON_REGISTRY_ENTRY_INVALID = 28,
    I2C_ADDR_REASON_PERSIST_VERIFY_FAILED = 29,
    I2C_ADDR_REASON_RECOVERY_REQUIRED = 30,
    I2C_ADDR_REASON_RECOVERY_SERVICE_UNAVAILABLE = 31,
    I2C_ADDR_REASON_INVALID_ADDRESS = 32
} i2cAddressReason_e;

typedef struct {
    uint16_t endpointId;
    uint8_t instance;
    uint8_t bus;
    uint8_t address;
} i2cDeviceAddressEntry_t;

typedef struct {
    uint16_t count;
    i2cDeviceAddressEntry_t entries[I2C_DEVICE_ADDRESS_CAPACITY];
} i2cDeviceAddressRegistry_t;

typedef struct { uint8_t raw[I2C_DEVICE_ADDRESS_RAW_SIZE]; } i2cDeviceAddressConfig_t;

typedef struct {
    i2cAddressReason_e reason;
    i2cDeviceAddressEntry_t keyA;
    i2cDeviceAddressEntry_t keyB;
} i2cDeviceAddressError_t;

typedef enum { I2C_ADDR_LOAD_ABSENT, I2C_ADDR_LOAD_CLEAN, I2C_ADDR_LOAD_INVALID } i2cDeviceAddressLoad_e;
typedef struct {
    bool globalValid;
    size_t imageSize;
    i2cDeviceAddressLoad_e state;
    i2cAddressReason_e reason;
    uint8_t raw[I2C_DEVICE_ADDRESS_RAW_SIZE];
    i2cDeviceAddressRegistry_t registry;
} i2cDeviceAddressInspection_t;

struct i2cDeviceAddressDependencies_s;
typedef struct i2cDeviceAddressDependencies_s i2cDeviceAddressDependencies_t;

typedef struct {
    bool bootCaptured;
    bool bootInvalidLatched;
    bool recoveryPrepared;
    bool recoveryPersisted;
    bool rebootRequired;
    i2cAddressReason_e reason;
    uint32_t configGeneration;
    uint32_t persistedGeneration;
} i2cDeviceAddressState_t;

uint32_t i2cDeviceAddressCrc32(const uint8_t *bytes, size_t length);
int i2cDeviceAddressCompareKeys(const i2cDeviceAddressEntry_t *a, const i2cDeviceAddressEntry_t *b);
/* Pure bounded authority; call before the stock ensure/reset/scanner. */
void i2cDeviceAddressInspectEEPROM(const uint8_t *bytes, size_t length, uint8_t format,
    i2cDeviceAddressInspection_t *inspection);
bool i2cDeviceAddressDecode(const uint8_t *raw, size_t length, uint8_t version,
    i2cDeviceAddressInspection_t *inspection);
bool i2cDeviceAddressEncode(const i2cDeviceAddressRegistry_t *registry, i2cAddressReason_e quarantineReason,
    uint8_t raw[I2C_DEVICE_ADDRESS_RAW_SIZE]);
bool i2cDeviceAddressValidate(const i2cDeviceAddressRegistry_t *registry,
    const i2cDeviceAddressDependencies_t *dependencies, i2cDeviceAddressError_t *error);
/* First call wins, including INVALID. Call after side-effect-free PG load, before activateConfig. */
void i2cDeviceAddressBootLoad(const i2cDeviceAddressInspection_t *inspection,
    const i2cDeviceAddressDependencies_t *dependencies);
/* Latch invalid raw status before reset; generic reset always preserves this quarantine. */
void i2cDeviceAddressLatchInspection(const i2cDeviceAddressInspection_t *inspection);
void i2cDeviceAddressResetRaw(uint8_t raw[I2C_DEVICE_ADDRESS_RAW_SIZE]);
const i2cDeviceAddressState_t *i2cDeviceAddressState(void);
const i2cDeviceAddressRegistry_t *i2cDeviceAddressPending(void);
const i2cDeviceAddressDependencies_t *i2cDeviceAddressBootDependencies(void);
const i2cDeviceAddressDependencies_t *i2cDeviceAddressPendingDependencies(void);
bool i2cDeviceAddressDependenciesEqual(const i2cDeviceAddressDependencies_t *a,
    const i2cDeviceAddressDependencies_t *b);
bool i2cDeviceAddressValidateDependencies(const i2cDeviceAddressDependencies_t *dependencies,
    bool armed, i2cDeviceAddressError_t *error);
bool i2cDeviceAddressCanArm(void);
void i2cDeviceAddressRequireResetReboot(void);
bool i2cDeviceAddressRuntimeResetPending(void);
bool i2cDeviceAddressHasBootSnapshot(void);
bool i2cDeviceAddressIsRecoveryRequired(void);
/* Atomically changes pending only. Caller serializes the accepted pending raw into its PG. */
bool i2cDeviceAddressCommit(const i2cDeviceAddressRegistry_t *registry,
    const i2cDeviceAddressDependencies_t *dependencies, bool armed, uint32_t expectedGeneration,
    i2cDeviceAddressError_t *error);
bool i2cDeviceAddressRecover(const i2cDeviceAddressDependencies_t *dependencies, bool armed,
    uint32_t expectedGeneration, i2cDeviceAddressError_t *error);
bool i2cDeviceAddressGetPendingRaw(uint8_t raw[I2C_DEVICE_ADDRESS_RAW_SIZE]);
bool i2cDeviceAddressPersistGuard(bool armed, bool staging, bool controlledAutoWrite,
    bool explicitRecovery, i2cDeviceAddressError_t *error);
/* Only call after full global inspection and exact dependency readback comparison by integration. */
bool i2cDeviceAddressPersistVerified(const i2cDeviceAddressInspection_t *readback,
    bool dependenciesEqual, uint32_t expectedGeneration);
uint8_t i2cDeviceAddressResolve(uint16_t endpointId, uint8_t instance, uint8_t physicalBus,
    uint8_t defaultAddress);

#if defined(USE_I2C_DEVICE_ADDRESSES)
#include "config/parameter_group.h"
PG_DECLARE(i2cDeviceAddressConfig_t, i2cDeviceAddressConfig);
#endif

#ifdef I2C_DEVICE_ADDRESS_HOST_TEST
void i2cDeviceAddressTestReset(void);
#endif
