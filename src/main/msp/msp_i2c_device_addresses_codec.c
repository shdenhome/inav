/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "msp_i2c_device_addresses_codec.h"

#include <string.h>

static uint16_t read16(const uint8_t *bytes)
{
    return (uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8);
}

static uint32_t read32(const uint8_t *bytes)
{
    return (uint32_t)read16(bytes) | ((uint32_t)read16(bytes + 2) << 16);
}

static void write16(uint8_t *bytes, uint16_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
}

static void write32(uint8_t *bytes, uint32_t value)
{
    write16(bytes, (uint16_t)value);
    write16(bytes + 2, (uint16_t)(value >> 16));
}

static bool knownOperation(uint8_t op)
{
    return op <= 5 || (op >= 16 && op <= 21);
}

bool i2cAddressWireDecodeHeader(const uint8_t *bytes, size_t length, i2cAddressWireHeader_t *header)
{
    if (!bytes || !header || length < I2C_ADDRESS_WIRE_HEADER_SIZE ||
        length > I2C_ADDRESS_WIRE_MAX_PAYLOAD || read16(bytes) != 0x3249 || bytes[2] != 1 ||
        !knownOperation(bytes[3]) || bytes[4] > I2C_WIRE_UNSUPPORTED_OP ||
        (bytes[5] & 0x80) || read16(bytes + 30) != 0) {
        return false;
    }
    const i2cAddressWireHeader_t decoded = {
        .op = bytes[3], .status = bytes[4], .flags = bytes[5], .count = read16(bytes + 6),
        .transactionId = read32(bytes + 8), .configGeneration = read32(bytes + 12),
        .persistedGeneration = read32(bytes + 16), .catalogGeneration = read32(bytes + 20),
        .offset = read16(bytes + 24), .total = read16(bytes + 26), .detail = read16(bytes + 28),
        .sessionNonce = (uint64_t)read32(bytes + 32) | ((uint64_t)read32(bytes + 36) << 32),
    };
    *header = decoded;
    return true;
}

bool i2cAddressWireEncodeHeader(uint8_t *bytes, size_t capacity, const i2cAddressWireHeader_t *header)
{
    if (!bytes || !header || capacity < I2C_ADDRESS_WIRE_HEADER_SIZE ||
        !knownOperation(header->op) || header->status > I2C_WIRE_UNSUPPORTED_OP || (header->flags & 0x80)) {
        return false;
    }
    uint8_t encoded[I2C_ADDRESS_WIRE_HEADER_SIZE] = {0};
    write16(encoded, 0x3249);
    encoded[2] = 1;
    encoded[3] = header->op;
    encoded[4] = header->status;
    encoded[5] = header->flags;
    write16(encoded + 6, header->count);
    write32(encoded + 8, header->transactionId);
    write32(encoded + 12, header->configGeneration);
    write32(encoded + 16, header->persistedGeneration);
    write32(encoded + 20, header->catalogGeneration);
    write16(encoded + 24, header->offset);
    write16(encoded + 26, header->total);
    write16(encoded + 28, header->detail);
    write32(encoded + 32, (uint32_t)header->sessionNonce);
    write32(encoded + 36, (uint32_t)(header->sessionNonce >> 32));
    memcpy(bytes, encoded, sizeof(encoded));
    return true;
}

static bool validRecord(const i2cAddressWireRecord_t *record)
{
    return record->endpointId != 0 && record->bus != 0 && record->bus != 0xff &&
        record->address >= 0x08 && record->address <= 0x77;
}

bool i2cAddressWireDecodeRecord(const uint8_t *bytes, size_t length, i2cAddressWireRecord_t *record)
{
    if (!bytes || !record || length != I2C_ADDRESS_WIRE_RECORD_SIZE || bytes[5] != 0) {
        return false;
    }
    const i2cAddressWireRecord_t decoded = {
        .endpointId = read16(bytes), .instance = bytes[2], .bus = bytes[3], .address = bytes[4],
    };
    if (!validRecord(&decoded)) {
        return false;
    }
    *record = decoded;
    return true;
}

bool i2cAddressWireEncodeRecord(uint8_t *bytes, size_t capacity, const i2cAddressWireRecord_t *record)
{
    if (!bytes || !record || capacity < I2C_ADDRESS_WIRE_RECORD_SIZE || !validRecord(record)) {
        return false;
    }
    write16(bytes, record->endpointId);
    bytes[2] = record->instance;
    bytes[3] = record->bus;
    bytes[4] = record->address;
    bytes[5] = 0;
    return true;
}

i2cAddressWireStatus_e i2cAddressWireValidateRequest(uint16_t command,
    const uint8_t *bytes, size_t length, i2cAddressWireHeader_t *header)
{
    if (!bytes || !header || length < I2C_ADDRESS_WIRE_HEADER_SIZE || length > I2C_ADDRESS_WIRE_MAX_PAYLOAD) {
        return I2C_WIRE_BAD_LENGTH;
    }
    if (read16(bytes) != 0x3249 || bytes[2] != 1) {
        return I2C_WIRE_BAD_SCHEMA;
    }
    if (!knownOperation(bytes[3])) {
        return I2C_WIRE_UNSUPPORTED_OP;
    }
    i2cAddressWireHeader_t decoded;
    if (!i2cAddressWireDecodeHeader(bytes, length, &decoded) || decoded.status || decoded.flags ||
        decoded.persistedGeneration || decoded.detail) {
        return I2C_WIRE_BAD_VALUE;
    }
    if ((command != I2C_ADDRESS_WIRE_READ_COMMAND && command != I2C_ADDRESS_WIRE_WRITE_COMMAND) ||
        (command == I2C_ADDRESS_WIRE_READ_COMMAND && decoded.op >= 16) ||
        (command == I2C_ADDRESS_WIRE_WRITE_COMMAND && decoded.op < 16)) {
        return I2C_WIRE_UNSUPPORTED_OP;
    }
    size_t expectedLength = I2C_ADDRESS_WIRE_HEADER_SIZE;
    if (decoded.op == 0) {
        if (decoded.count || decoded.transactionId || decoded.configGeneration || decoded.catalogGeneration ||
            decoded.offset || decoded.total || decoded.sessionNonce) {
            return I2C_WIRE_BAD_VALUE;
        }
    } else if (decoded.op == 1 || decoded.op == 2 || decoded.op == 5) {
        const unsigned limit = decoded.op != 2 ? I2C_ADDRESS_WIRE_MAX_PAGE : I2C_ADDRESS_WIRE_MAX_CHUNK;
        if (!decoded.count || decoded.count > limit || decoded.transactionId || decoded.total) {
            return I2C_WIRE_BAD_VALUE;
        }
    } else if (decoded.op == 4) {
        if (decoded.count || decoded.offset || decoded.total || (decoded.transactionId && !decoded.sessionNonce)) {
            return I2C_WIRE_BAD_VALUE;
        }
    } else {
        if (!decoded.configGeneration || !decoded.catalogGeneration || !decoded.sessionNonce) {
            return I2C_WIRE_BAD_VALUE;
        }
        if (decoded.op == 17) {
            if (!decoded.count || decoded.count > I2C_ADDRESS_WIRE_MAX_CHUNK ||
                decoded.total > I2C_ADDRESS_WIRE_CAPACITY ||
                (uint32_t)decoded.offset + decoded.count > decoded.total) {
                return I2C_WIRE_BAD_OFFSET;
            }
            expectedLength += (size_t)decoded.count * I2C_ADDRESS_WIRE_RECORD_SIZE;
        } else if (decoded.count || decoded.offset) {
            return I2C_WIRE_BAD_VALUE;
        }
        if (decoded.op == 16 || decoded.op == 18) {
            if (decoded.total > I2C_ADDRESS_WIRE_CAPACITY) {
                return I2C_WIRE_CAPACITY_EXCEEDED;
            }
        } else if (decoded.op != 17 && decoded.total) {
            return I2C_WIRE_BAD_VALUE;
        }
        if (decoded.op >= 16 && decoded.op <= 19) {
            if (!decoded.transactionId) {
                return I2C_WIRE_TOKEN_MISMATCH;
            }
        } else if (decoded.transactionId) {
            return I2C_WIRE_BAD_VALUE;
        }
        if (decoded.op == 21) {
            expectedLength += sizeof(uint32_t);
        }
    }
    if (length != expectedLength) {
        return I2C_WIRE_BAD_LENGTH;
    }
    if (decoded.op == 21 && read32(bytes + I2C_ADDRESS_WIRE_HEADER_SIZE) != I2C_ADDRESS_WIRE_RECOVERY_INTENT) {
        return I2C_WIRE_BAD_VALUE;
    }
    *header = decoded;
    return I2C_WIRE_OK;
}
