/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "platform.h"
#if defined(USE_I2C_DEVICE_ADDRESSES) || defined(I2C_DEVICE_ADDRESS_HOST_TEST)
#include <string.h>
#include "config/i2c_config_flash_proof.h"
/* Reuse the repository's BSD-licensed SHA256 compression/update implementation.
 * Finalize to all 32 bytes, with static padding to keep recovery stack bounded. */
#define MAVLINK_HELPER static inline
#include "mavlink_sha256.h"
#undef MAVLINK_HELPER

static uint8_t provenDigest[32];
static uint8_t observedDigest[32];
static size_t provenLength;
static bool proven;
static bool bootRemembered;

void i2cConfigFlashDigest(const uint8_t *bytes, size_t length, uint8_t digest[32])
{
    static mavlink_sha256_ctx context;
    static uint8_t padding[72];
    mavlink_sha256_init(&context);
    mavlink_sha256_update(&context, bytes, (uint32_t)length);
    const uint32_t lowBits = context.sz[0], highBits = context.sz[1];
    const unsigned offset = (lowBits / 8) % 64;
    const unsigned prefix = offset < 56 ? 56 - offset : 120 - offset;
    memset(padding, 0, sizeof(padding));
    padding[0] = 0x80;
    for (unsigned i = 0; i < 4; i++) {
        padding[prefix + i] = highBits >> (24 - 8 * i);
        padding[prefix + 4 + i] = lowBits >> (24 - 8 * i);
    }
    mavlink_sha256_update(&context, padding, prefix + 8);
    for (unsigned i = 0; i < 8; i++) {
        for (unsigned j = 0; j < 4; j++) { digest[4 * i + j] = context.counter[i] >> (24 - 8 * j); }
    }
}

void i2cConfigFlashProofRemember(const uint8_t *bytes, size_t length)
{
    i2cConfigFlashDigest(bytes, length, provenDigest);
    provenLength = length;
    proven = true;
}

void i2cConfigFlashProofSeedBoot(const uint8_t *bytes, size_t length)
{
    if (!bootRemembered) { i2cConfigFlashProofRemember(bytes, length); bootRemembered = true; }
}

bool i2cConfigFlashProofMatches(const uint8_t *bytes, size_t length)
{
    if (!proven || length != provenLength) { return false; }
    i2cConfigFlashDigest(bytes, length, observedDigest);
    return memcmp(observedDigest, provenDigest, sizeof(provenDigest)) == 0;
}

#ifdef I2C_DEVICE_ADDRESS_HOST_TEST
void i2cConfigFlashProofTestReset(void) { proven = false; bootRemembered = false; provenLength = 0; }
#endif
#endif
