/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Only a semantically validated boot or exact verified write may establish proof.
 * This RAM-only digest detects changed flash; it is not wire authentication. */
void i2cConfigFlashProofRemember(const uint8_t *bytes, size_t length);
void i2cConfigFlashProofSeedBoot(const uint8_t *bytes, size_t length);
bool i2cConfigFlashProofMatches(const uint8_t *bytes, size_t length);
void i2cConfigFlashDigest(const uint8_t *bytes, size_t length, uint8_t digest[32]);
#ifdef I2C_DEVICE_ADDRESS_HOST_TEST
void i2cConfigFlashProofTestReset(void);
#endif
