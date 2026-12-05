/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "msp/msp_i2c_device_addresses_codec.h"

static i2cAddressWireHeader_t request(uint8_t op)
{
    return (i2cAddressWireHeader_t) {
        .op = op, .configGeneration = 0x12345678, .catalogGeneration = 0x01020304,
        .sessionNonce = UINT64_C(0x8877665544332211),
    };
}

static void goldenAndBounds(void)
{
    const uint8_t golden[44] = {
        0x49, 0x32, 1, 21, 0, 0, 0, 0, 0, 0, 0, 0,
        0x78, 0x56, 0x34, 0x12, 0, 0, 0, 0, 4, 3, 2, 1,
        0, 0, 0, 0, 0, 0, 0, 0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
        0x44, 0x46, 0x4c, 0x54,
    };
    uint8_t encoded[46];
    memset(encoded, 0xa5, sizeof(encoded));
    i2cAddressWireHeader_t header = request(21), decoded;
    assert(i2cAddressWireEncodeHeader(encoded + 1, 44, &header));
    memcpy(encoded + 41, golden + 40, 4);
    assert(encoded[0] == 0xa5 && encoded[45] == 0xa5);
    assert(memcmp(encoded + 1, golden, 44) == 0);
    assert(i2cAddressWireDecodeHeader(golden, sizeof(golden), &decoded));
    assert(decoded.sessionNonce == header.sessionNonce && decoded.configGeneration == 0x12345678);
    assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_WRITE_COMMAND, golden, 44, &decoded) == I2C_WIRE_OK);
    for (size_t length = 0; length < 40; length++) {
        memset(&decoded, 0xcc, sizeof(decoded));
        i2cAddressWireHeader_t before;
        memcpy(&before, &decoded, sizeof(before));
        assert(!i2cAddressWireDecodeHeader(golden, length, &decoded));
        assert(memcmp(&before, &decoded, sizeof(before)) == 0);
        memset(encoded, 0xa5, sizeof(encoded));
        assert(!i2cAddressWireEncodeHeader(encoded, length, &header));
        for (size_t i = 0; i < sizeof(encoded); i++) assert(encoded[i] == 0xa5);
    }
    const unsigned malformedOffsets[] = {0, 1, 2, 3, 4, 5, 16, 28, 30, 31, 40};
    for (size_t i = 0; i < sizeof(malformedOffsets) / sizeof(malformedOffsets[0]); i++) {
        uint8_t bad[44];
        memcpy(bad, golden, 44);
        bad[malformedOffsets[i]] ^= 0x80;
        memset(&decoded, 0x55, sizeof(decoded));
        uint8_t before[sizeof(decoded)];
        memcpy(before, &decoded, sizeof(decoded));
        assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_WRITE_COMMAND, bad, 44, &decoded) != I2C_WIRE_OK);
        assert(memcmp(before, &decoded, sizeof(decoded)) == 0);
    }
    assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_READ_COMMAND, golden, 44, &decoded) == I2C_WIRE_UNSUPPORTED_OP);
    assert(i2cAddressWireValidateRequest(0xffff, golden, 44, &decoded) == I2C_WIRE_UNSUPPORTED_OP);
    assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_WRITE_COMMAND, golden, 43, &decoded) == I2C_WIRE_BAD_LENGTH);
    assert(!i2cAddressWireDecodeHeader(NULL, 40, &decoded));
    assert(!i2cAddressWireEncodeHeader(encoded, sizeof(encoded), NULL));
}

static void operationShapes(void)
{
    uint8_t bytes[200] = {0};
    i2cAddressWireHeader_t decoded;
    i2cAddressWireHeader_t header = {0};
    assert(i2cAddressWireEncodeHeader(bytes, sizeof(bytes), &header));
    assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_READ_COMMAND, bytes, 40, &decoded) == I2C_WIRE_OK);
    header = request(3);
    assert(i2cAddressWireEncodeHeader(bytes, sizeof(bytes), &header));
    assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_READ_COMMAND, bytes, 40, &decoded) == I2C_WIRE_OK);
    header.sessionNonce = 0;
    assert(i2cAddressWireEncodeHeader(bytes, sizeof(bytes), &header));
    assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_READ_COMMAND, bytes, 40, &decoded) == I2C_WIRE_BAD_VALUE);
    header = request(1);
    header.count = 5;
    assert(i2cAddressWireEncodeHeader(bytes, sizeof(bytes), &header));
    assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_READ_COMMAND, bytes, 40, &decoded) == I2C_WIRE_OK);
    header.count = 6;
    assert(i2cAddressWireEncodeHeader(bytes, sizeof(bytes), &header));
    assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_READ_COMMAND, bytes, 40, &decoded) != I2C_WIRE_OK);
    header = request(17);
    header.transactionId = 7;
    header.count = 22;
    header.offset = 42;
    header.total = 64;
    assert(i2cAddressWireEncodeHeader(bytes, sizeof(bytes), &header));
    assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_WRITE_COMMAND, bytes, 172, &decoded) == I2C_WIRE_OK);
    const size_t wrongLengths[] = {40, 171, 173, 176, 192, 193, 200};
    for (size_t i = 0; i < sizeof(wrongLengths) / sizeof(wrongLengths[0]); i++) {
        assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_WRITE_COMMAND, bytes, wrongLengths[i], &decoded) == I2C_WIRE_BAD_LENGTH);
    }
    header.offset = UINT16_MAX;
    assert(i2cAddressWireEncodeHeader(bytes, sizeof(bytes), &header));
    assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_WRITE_COMMAND, bytes, 172, &decoded) == I2C_WIRE_BAD_OFFSET);
    const uint8_t tokenOps[] = {16, 18, 19};
    for (size_t i = 0; i < sizeof(tokenOps); i++) {
        header = request(tokenOps[i]);
        assert(i2cAddressWireEncodeHeader(bytes, sizeof(bytes), &header));
        assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_WRITE_COMMAND, bytes, 40, &decoded) == I2C_WIRE_TOKEN_MISMATCH);
        header.transactionId = 1;
        assert(i2cAddressWireEncodeHeader(bytes, sizeof(bytes), &header));
        assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_WRITE_COMMAND, bytes, 40, &decoded) == I2C_WIRE_OK);
    }
    header = request(20);
    assert(i2cAddressWireEncodeHeader(bytes, sizeof(bytes), &header));
    assert(i2cAddressWireValidateRequest(I2C_ADDRESS_WIRE_WRITE_COMMAND, bytes, 40, &decoded) == I2C_WIRE_OK);
}

static void recordValidation(void)
{
    uint8_t bytes[8];
    const uint8_t golden[6] = {2, 1, 3, 2, 0x77, 0};
    i2cAddressWireRecord_t record = {.endpointId = 0x0102, .instance = 3, .bus = 2, .address = 0x77}, decoded;
    memset(bytes, 0xa5, sizeof(bytes));
    assert(i2cAddressWireEncodeRecord(bytes + 1, 6, &record));
    assert(bytes[0] == 0xa5 && bytes[7] == 0xa5 && memcmp(bytes + 1, golden, 6) == 0);
    assert(i2cAddressWireDecodeRecord(golden, 6, &decoded));
    const uint8_t invalidAddresses[] = {0, 7, 0x78, 0x7f, 0x80, 0xff};
    for (size_t i = 0; i < sizeof(invalidAddresses); i++) {
        record.address = invalidAddresses[i];
        memset(bytes, 0xa5, sizeof(bytes));
        assert(!i2cAddressWireEncodeRecord(bytes, sizeof(bytes), &record));
        for (size_t n = 0; n < sizeof(bytes); n++) assert(bytes[n] == 0xa5);
    }
    for (size_t length = 0; length <= 8; length++) {
        if (length == 6) continue;
        memset(&decoded, 0xcc, sizeof(decoded));
        uint8_t before[sizeof(decoded)];
        memcpy(before, &decoded, sizeof(decoded));
        assert(!i2cAddressWireDecodeRecord(bytes, length, &decoded));
        assert(memcmp(before, &decoded, sizeof(decoded)) == 0);
    }
}

static void malformedInputProperty(void)
{
    uint32_t random = 0x1234;
    uint8_t bytes[200];
    for (unsigned iteration = 0; iteration < 50000; iteration++) {
        for (size_t i = 0; i < sizeof(bytes); i++) {
            random ^= random << 13;
            random ^= random >> 17;
            random ^= random << 5;
            bytes[i] = (uint8_t)random;
        }
        if (iteration % 3 == 0) { bytes[0] = 0x49; bytes[1] = 0x32; bytes[2] = 1; }
        const size_t length = iteration % (sizeof(bytes) + 1);
        i2cAddressWireHeader_t header;
        memset(&header, 0x55, sizeof(header));
        uint8_t before[sizeof(header)];
        memcpy(before, &header, sizeof(header));
        const i2cAddressWireStatus_e result = i2cAddressWireValidateRequest(
            iteration % 2 ? I2C_ADDRESS_WIRE_READ_COMMAND : I2C_ADDRESS_WIRE_WRITE_COMMAND, bytes, length, &header);
        if (result != I2C_WIRE_OK) assert(memcmp(before, &header, sizeof(header)) == 0);
    }
}

int main(void)
{
    goldenAndBounds();
    operationShapes();
    recordValidation();
    malformedInputProperty();
    puts("wire codec: golden fixtures, malformed/boundary requests and 50000 seeded malformed cases passed");
    return 0;
}
