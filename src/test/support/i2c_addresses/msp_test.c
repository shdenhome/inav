/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "config/i2c_device_addresses.h"
#include "drivers/i2c_device_catalog.h"
#include "fc/runtime_config.h"
#include "msp/msp_i2c_device_addresses.h"
#include "msp/msp_i2c_device_addresses_codec.h"

uint32_t armingFlags;
static uint32_t owner = 1, now, writes;
static i2cDeviceAddressDependencies_t dependencies;
uint32_t millis(void) { return now; }
uint32_t mspSerialGetCurrentOwner(void) { return owner; }
void i2cRegistryGetDependencies(i2cDeviceAddressDependencies_t *out) { *out = dependencies; }
bool i2cRegistryDependenciesValid(void)
{
    i2cDeviceAddressError_t error;
    return i2cDeviceAddressValidate(i2cDeviceAddressPending(), &dependencies, &error);
}
bool writeEEPROM(void)
{
    writes++;
    uint8_t raw[404];
    i2cDeviceAddressInspection_t inspected;
    assert(i2cDeviceAddressGetPendingRaw(raw));
    assert(i2cDeviceAddressDecode(raw, 404, 0, &inspected));
    return i2cDeviceAddressPersistVerified(&inspected, true, i2cDeviceAddressState()->configGeneration);
}

bool writeI2cRecoveryEEPROM(void) { return writeEEPROM(); }

static uint8_t input[176], output[176];
static size_t outputLength;
static i2cAddressWireHeader_t call(i2cAddressWireHeader_t header, size_t length, const uint8_t *body)
{
    memset(input, 0, sizeof(input));
    memset(output, 0xa5, sizeof(output));
    assert(i2cAddressWireEncodeHeader(input, sizeof(input), &header));
    if (length > 40) { memcpy(input + 40, body, length - 40); }
    mspPacket_t command = {.cmd = header.op < 16 ? 0x2250 : 0x2251}, reply = {0};
    sbufInit(&command.buf, input, input + length);
    sbufInit(&reply.buf, output, output + sizeof(output));
    assert(mspI2cDeviceAddresses(&command, &reply) == MSP_RESULT_ACK);
    outputLength = (size_t)(reply.buf.ptr - output);
    assert(outputLength <= sizeof(output));
    i2cAddressWireHeader_t result;
    assert(i2cAddressWireDecodeHeader(output, outputLength, &result));
    return result;
}

static i2cAddressWireHeader_t request(uint8_t op)
{
    return (i2cAddressWireHeader_t){.op = op, .configGeneration = i2cDeviceAddressState()->configGeneration,
        .catalogGeneration = 1, .sessionNonce = 0x1122334455667788ULL};
}

static void reset(bool invalid)
{
    i2cDeviceAddressTestReset(); mspI2cDeviceSessionReset();
    owner = 1; armingFlags = 0; now = 0; writes = 0;
    dependencies = (i2cDeviceAddressDependencies_t){.targetVerified = true, .reservationsComplete = true,
        .bmp280AdapterApproved = true, .barometer = 0x0102, .magnetometer = 0xffff,
        .pitot = 0xffff, .rangefinder = 0xffff, .ina226Bus = 1, .ina226Address = 0x40, .ina2xxAddress = 0x45};
    i2cDeviceAddressInspection_t inspected = {.globalValid = !invalid,
        .state = invalid ? I2C_ADDR_LOAD_INVALID : I2C_ADDR_LOAD_ABSENT,
        .reason = invalid ? I2C_ADDR_REASON_RAW_GLOBAL_INVALID : 0};
    i2cDeviceAddressBootLoad(&inspected, &dependencies);
}

static void transactions(void)
{
    reset(false);
    i2cAddressWireHeader_t h = {0}, result = call(h, 40, NULL);
    assert(result.status == 0 && result.sessionNonce == 0 && outputLength == 56 && output[52] == 23);
    h = request(3); result = call(h, 40, NULL);
    assert(result.status == 0 && result.sessionNonce == h.sessionNonce);
    h = request(1); h.count = 5; result = call(h, 40, NULL);
    assert(result.status == 0 && result.count == 5 && outputLength == 160);
    assert(output[40] == 2 && output[41] == 1 && output[47] == 1 && output[55] == 0);
    i2cDeviceCatalogRecordDetected(0x0106, 0, 2, 0x77);
    i2cDeviceCatalogRecordDetected(0x0207, 0, 3, 0x1c);
    i2cAddressWireHeader_t found = request(5); found.count = 1;
    result = call(found, 40, NULL);
    assert(result.status == 0 && result.total == 2 && result.count == 1 && outputLength == 64);
    assert(output[40] == 6 && output[41] == 1 && output[45] == 0x77 && output[46] == 2);
    assert(output[47] == 12 && output[54] == 0x77 && output[55] == 0x77 && output[56] == 1);
    found.offset = 1; result = call(found, 40, NULL);
    assert(result.status == 0 && output[40] == 7 && output[41] == 2 && output[46] == 3 && output[55] == 0x1c);
    found.offset = 3; assert(call(found, 40, NULL).status == I2C_WIRE_BAD_OFFSET);
    i2cDeviceCatalogResetObservation();

    h = request(16); h.transactionId = 7; h.total = 1;
    assert(call(h, 40, NULL).status == 0);
    uint8_t record[6] = {2, 1, 0, 2, 0x40, 1};
    h.op = 17; h.count = 1;
    assert(call(h, 46, record).status == I2C_WIRE_BAD_VALUE);
    i2cAddressWireHeader_t status = request(4);
    assert(call(status, 40, NULL).offset == 0);
    h.op = 18; h.count = 0;
    assert(call(h, 40, NULL).status == I2C_WIRE_INCOMPLETE);
    assert(i2cDeviceAddressPending()->count == 0 && writes == 0);
    h = request(16); h.transactionId = 8; h.total = 1;
    assert(call(h, 40, NULL).status == 0);
    h.op = 17; h.count = 1; record[5] = 0;
    assert(call(h, 46, record).offset == 1);
    assert(call(h, 46, record).offset == 1); // Lost ACK retry must compare fields, not native padding.
    h.op = 18; h.count = 0;
    result = call(h, 40, NULL);
    assert(result.status == 0 && result.configGeneration == 2 && writes == 0);
    assert(i2cDeviceAddressPending()->count == 1 && i2cDeviceAddressResolve(0x0102, 0, 2, 0x76) == 0x76);
    result = call(h, 40, NULL); // Original expected generation is accepted for its COMMIT receipt.
    assert(result.status == 0 && result.configGeneration == 2);
    h = request(19); h.transactionId = 8;
    assert(call(h, 40, NULL).status == 0);
    h = request(4); assert(call(h, 40, NULL).detail == 2);
    h = request(16); h.transactionId = 8; h.total = 1;
    assert(call(h, 40, NULL).status == I2C_WIRE_TOKEN_MISMATCH);
    h = request(20);
    assert(call(h, 40, NULL).status == 0 && writes == 1);
    assert(call(h, 40, NULL).status == 0 && writes == 1);
    owner = 2;
    h = request(3); h.sessionNonce = 0x9876;
    assert(call(h, 40, NULL).status == I2C_WIRE_BUSY);
    h = request(4); h.sessionNonce = 0;
    assert(call(h, 40, NULL).sessionNonce == 0);
    owner = 1; armingFlags = ARMED;
    h = request(16); h.transactionId = 9;
    assert(call(h, 40, NULL).status == I2C_WIRE_ARMED);
    assert(writes == 1 && i2cDeviceAddressPending()->count == 1);
    armingFlags = 0;
    h = request(20);
    assert(call(h, 40, NULL).status == I2C_WIRE_WRONG_SESSION);
    owner = 0; h = (i2cAddressWireHeader_t){0};
    assert(call(h, 40, NULL).status == 0 && output[52] == 17); // Out-of-band transport only advertises reads.
}

static void recovery(void)
{
    reset(true);
    i2cAddressWireHeader_t h = {0};
    assert(call(h, 40, NULL).status == 0 && output[52] == 29);
    i2cDeviceCatalogRecordDetected(0x0106, 0, 2, 0x77);
    h = request(5); h.count = 5; h.sessionNonce = 0;
    i2cAddressWireHeader_t empty = call(h, 40, NULL);
    assert(empty.status == 0 && empty.total == 0 && empty.count == 0);
    h = request(3); assert(call(h, 40, NULL).status == 0);
    h = request(16); h.transactionId = 1;
    assert(call(h, 40, NULL).status == I2C_WIRE_VALIDATION_FAILED);
    h = request(21);
    const uint8_t intent[] = {0x44, 0x46, 0x4c, 0x54};
    i2cAddressWireHeader_t result = call(h, 44, intent);
    assert(result.status == 0 && (result.flags & 112) == 112 && writes == 0);
    assert(!i2cDeviceAddressCanArm());
    h = request(20); result = call(h, 40, NULL);
    assert(result.status == 0 && result.persistedGeneration == result.configGeneration && writes == 1);
    assert(!i2cDeviceAddressCanArm());
    assert(call(h, 40, NULL).status == 0 && writes == 1);
}

static void tokenStatus(void)
{
    reset(false);
    i2cAddressWireHeader_t h = request(4); h.transactionId = 50; h.sessionNonce = 0;
    assert(call(h, 40, NULL).status == I2C_WIRE_BAD_VALUE);
    h = request(3); assert(call(h, 40, NULL).status == 0);
    h = request(16); h.transactionId = 50; h.total = 1;
    assert(call(h, 40, NULL).status == 0);
    h.op = 4; h.total = 0;
    assert(call(h, 40, NULL).detail == 1);
    h.transactionId = 51;
    assert(call(h, 40, NULL).status == I2C_WIRE_TOKEN_MISMATCH);
    h = request(18); h.transactionId = 50; h.total = 1;
    assert(call(h, 40, NULL).status == I2C_WIRE_INCOMPLETE);
    h = request(4); h.transactionId = 50;
    assert(call(h, 40, NULL).detail == 3);
    h = request(16); h.transactionId = 51; h.total = 0;
    assert(call(h, 40, NULL).status == 0);
    h.op = 18; assert(call(h, 40, NULL).status == 0);
    h = request(4); h.transactionId = 51;
    assert(call(h, 40, NULL).detail == 2);
    h = request(16); h.transactionId = 53; h.total = 1;
    assert(call(h, 40, NULL).status == 0);
    h = request(18); h.transactionId = 50; h.total = 1;
    assert(call(h, 40, NULL).status == I2C_WIRE_TOKEN_MISMATCH);
    h = request(4); h.transactionId = 53;
    assert(call(h, 40, NULL).detail == 1);
    h.transactionId = 52;
    assert(call(h, 40, NULL).status == I2C_WIRE_TOKEN_MISMATCH);
}

static i2cAddressWireHeader_t committedAddress(uint32_t token, uint8_t address)
{
    i2cAddressWireHeader_t h = request(16); h.transactionId = token; h.total = 1;
    assert(call(h, 40, NULL).status == 0);
    uint8_t record[6] = {2,1,0,2,address,0};
    h.op = 17; h.count = 1; assert(call(h, 46, record).status == 0);
    h.op = 18; h.count = 0; assert(call(h, 40, NULL).status == 0);
    return h;
}

static void stalePacketsPreserveNewStage(void)
{
    reset(false);
    i2cAddressWireHeader_t h = request(3); assert(call(h, 40, NULL).status == 0);
    const i2cAddressWireHeader_t old = committedAddress(71, 0x40);
    committedAddress(72, 0x41);
    h = request(16); h.transactionId = 73; h.total = 1;
    assert(call(h, 40, NULL).status == 0);
    assert(call(old, 40, NULL).status == I2C_WIRE_STALE_GENERATION);
    h = request(4); h.transactionId = 73;
    assert(call(h, 40, NULL).detail == 1);
    i2cAddressWireHeader_t stale = old; stale.op = 4; stale.total = 0;
    assert(call(stale, 40, NULL).status == I2C_WIRE_STALE_GENERATION);
    assert(call(h, 40, NULL).detail == 1);
    stale.transactionId = 73; stale.op = 18; stale.total = 1;
    assert(call(stale, 40, NULL).status == I2C_WIRE_STALE_GENERATION);
    assert(call(h, 40, NULL).detail == 1);
}

static void ownerIsolation(void)
{
    reset(false);
    i2cAddressWireHeader_t h = request(3);
    assert(call(h, 40, NULL).status == 0);
    h = request(16); h.transactionId = 99; h.total = 1;
    assert(call(h, 40, NULL).status == 0);
    owner = 2;
    h.op = 18;
    assert(call(h, 40, NULL).status == I2C_WIRE_WRONG_SESSION);
    owner = 1;
    h = request(4);
    assert(call(h, 40, NULL).detail == 1); // Foreign COMMIT cannot discard the owner's staging.
    dependencies.ina226Address = 0x41;
    i2cDeviceAddressError_t error;
    assert(i2cDeviceAddressValidateDependencies(&dependencies, false, &error));
    h = request(3); // Reusing a nonce must not rebind the old transaction to a new generation.
    assert(call(h, 40, NULL).status == I2C_WIRE_STALE_GENERATION);
    h.sessionNonce++;
    assert(call(h, 40, NULL).status == 0);
    h = request(4); h.sessionNonce++;
    assert(call(h, 40, NULL).detail == 0);
}

int main(void)
{
    transactions(); recovery(); ownerIsolation(); tokenStatus(); stalePacketsPreserveNewStage();
    puts("real MSP handler: malformed chunks, complete commit, lost ACKs, owner/ARM gates and quarantine recovery passed");
    return 0;
}
