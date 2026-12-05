/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define I2C_ADDRESS_WIRE_HEADER_SIZE 40u
#define I2C_ADDRESS_WIRE_RECORD_SIZE 6u
#define I2C_ADDRESS_WIRE_MAX_PAYLOAD 176u
#define I2C_ADDRESS_WIRE_MAX_CHUNK 22u
#define I2C_ADDRESS_WIRE_MAX_PAGE 5u
#define I2C_ADDRESS_WIRE_CAPACITY 64u
#define I2C_ADDRESS_WIRE_READ_COMMAND 0x2250u
#define I2C_ADDRESS_WIRE_WRITE_COMMAND 0x2251u
#define I2C_ADDRESS_WIRE_RECOVERY_INTENT 0x544C4644u

typedef enum {
    I2C_WIRE_OK = 0, I2C_WIRE_BAD_SCHEMA = 1, I2C_WIRE_BAD_LENGTH = 2,
    I2C_WIRE_BAD_VALUE = 3, I2C_WIRE_UNKNOWN_ENDPOINT = 4, I2C_WIRE_READ_ONLY = 5,
    I2C_WIRE_CONFLICT = 6, I2C_WIRE_AMBIGUOUS = 7, I2C_WIRE_ARMED = 8,
    I2C_WIRE_BUSY = 9, I2C_WIRE_STALE_GENERATION = 10, I2C_WIRE_STALE_CATALOG = 11,
    I2C_WIRE_WRONG_SESSION = 12, I2C_WIRE_BAD_OFFSET = 13, I2C_WIRE_INCOMPLETE = 14,
    I2C_WIRE_CAPACITY_EXCEEDED = 15, I2C_WIRE_TOKEN_MISMATCH = 16,
    I2C_WIRE_EXPIRED = 17, I2C_WIRE_VALIDATION_FAILED = 18,
    I2C_WIRE_PERSIST_FAILED = 19, I2C_WIRE_REBOOT_REQUIRED = 20,
    I2C_WIRE_UNSUPPORTED_OP = 21
} i2cAddressWireStatus_e;

/* In-memory fields only. These structures are never copied onto the wire. */
typedef struct {
    uint8_t op, status, flags;
    uint16_t count;
    uint32_t transactionId, configGeneration, persistedGeneration, catalogGeneration;
    uint16_t offset, total, detail;
    uint64_t sessionNonce;
} i2cAddressWireHeader_t;

typedef struct {
    uint16_t endpointId;
    uint8_t instance, bus, address;
} i2cAddressWireRecord_t;

/* Failures leave the output object/buffer unchanged; no allocation or hardware access. */
bool i2cAddressWireDecodeHeader(const uint8_t *bytes, size_t length, i2cAddressWireHeader_t *header);
bool i2cAddressWireEncodeHeader(uint8_t *bytes, size_t capacity, const i2cAddressWireHeader_t *header);
bool i2cAddressWireDecodeRecord(const uint8_t *bytes, size_t length, i2cAddressWireRecord_t *record);
bool i2cAddressWireEncodeRecord(uint8_t *bytes, size_t capacity, const i2cAddressWireRecord_t *record);
/* Shape only. Session, owner, generations, ARMED and full-candidate validation remain mandatory. */
i2cAddressWireStatus_e i2cAddressWireValidateRequest(uint16_t command,
    const uint8_t *bytes, size_t length, i2cAddressWireHeader_t *header);
