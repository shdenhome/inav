/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stddef.h>

#include "platform.h"

#include "build/build_config.h"

#include "common/crc.h"
#include "common/utils.h"

#include "config/config_eeprom.h"
#include "config/config_streamer.h"
#include "config/parameter_group.h"

#include "drivers/system.h"
#include "drivers/flash.h"
#include "drivers/pwm_output.h"

#include "fc/config.h"
#include "fc/runtime_config.h"
#ifdef USE_I2C_DEVICE_ADDRESSES
#include "config/i2c_device_addresses.h"
#include "config/i2c_config_flash_proof.h"
#include "drivers/i2c_device_catalog.h"
#include "fc/fc_init.h"
static i2cDeviceAddressInspection_t i2cBootInspection;
static bool controlledI2cAutoWrite;
static bool explicitI2cRecoveryWrite;
const i2cDeviceAddressInspection_t *getI2CAddressBootInspection(void) { return &i2cBootInspection; }
#endif

#if defined(CONFIG_IN_FILE)
    void config_streamer_impl_unlock(void);
#endif

static uint16_t eepromConfigSize;

typedef enum {
    CR_CLASSICATION_SYSTEM   = 0,
    CR_CLASSICATION_PROFILE1 = 1,
    CR_CLASSICATION_PROFILE2 = 2,
    CR_CLASSICATION_PROFILE3 = 3,
    CR_CLASSICATION_PROFILE_LAST = CR_CLASSICATION_PROFILE3,
} configRecordFlags_e;

#define CR_CLASSIFICATION_MASK (0x3)

// Header for the saved copy.
typedef struct {
    uint8_t format;
} PG_PACKED configHeader_t;

// Header for each stored PG.
typedef struct {
    // split up.
    uint16_t size;
    pgn_t pgn;
    uint8_t version;

    // lower 2 bits used to indicate system or profile number, see CR_CLASSIFICATION_MASK
    uint8_t flags;

    uint8_t pg[];
} PG_PACKED configRecord_t;

// Footer for the saved copy.
typedef struct {
    uint16_t terminator;
} PG_PACKED configFooter_t;
// checksum is appended just after footer. It is not included in footer to make checksum calculation consistent

// Used to check the compiler packing at build time.
typedef struct {
    uint8_t byte;
    uint32_t word;
} PG_PACKED packingTest_t;

#if defined(CONFIG_IN_EXTERNAL_FLASH)
bool loadEEPROMFromExternalFlash(void)
{
    const flashPartition_t *flashPartition = flashPartitionFindByType(FLASH_PARTITION_TYPE_CONFIG);
    const flashGeometry_t *flashGeometry = flashGetGeometry();

    uint32_t flashStartAddress = flashPartition->startSector * flashGeometry->sectorSize;

    uint32_t totalBytesRead = 0;
    int bytesRead = 0;

    bool success = false;

    do {
        bytesRead = flashReadBytes(flashStartAddress + totalBytesRead, &eepromData[totalBytesRead], EEPROM_SIZE - totalBytesRead);
        if (bytesRead > 0) {
            totalBytesRead += bytesRead;
            success = (totalBytesRead == EEPROM_SIZE);
        }
    } while (!success && bytesRead > 0);

    return success;
}
#endif /* defined(CONFIG_IN_EXTERNAL_FLASH) */

void initEEPROM(void)
{
    // Verify that this architecture packs as expected.
    BUILD_BUG_ON(offsetof(packingTest_t, byte) != 0);
    BUILD_BUG_ON(offsetof(packingTest_t, word) != 1);
    BUILD_BUG_ON(sizeof(packingTest_t) != 5);

    BUILD_BUG_ON(sizeof(configHeader_t) != 1);
    BUILD_BUG_ON(sizeof(configFooter_t) != 2);
    BUILD_BUG_ON(sizeof(configRecord_t) != 6);

#ifdef STM32H7A3xx
    BUILD_BUG_ON(CONFIG_STREAMER_BUFFER_SIZE != 16);
#elif defined(STM32H743xx)
    BUILD_BUG_ON(CONFIG_STREAMER_BUFFER_SIZE != 32);
#endif

#if defined(CONFIG_IN_EXTERNAL_FLASH)
    bool eepromLoaded = loadEEPROMFromExternalFlash();
    if (!eepromLoaded) {
        // Flash read failed - just die now
        failureMode(FAILURE_FLASH_READ_FAILED);
    }
#elif defined(CONFIG_IN_FILE)
    config_streamer_impl_unlock();
#endif
#ifdef USE_I2C_DEVICE_ADDRESSES
    i2cDeviceAddressInspectEEPROM(&__config_start, (size_t)(&__config_end - &__config_start), EEPROM_CONF_VERSION, &i2cBootInspection);
    i2cDeviceAddressLatchInspection(&i2cBootInspection);
#endif
}

// Scan the EEPROM config. Returns true if the config is valid.
bool isEEPROMContentValid(void)
{
#ifdef USE_I2C_DEVICE_ADDRESSES
    const uint8_t *p = &__config_start;
    size_t remaining = (size_t)(&__config_end - &__config_start);
    if (remaining < sizeof(configHeader_t) + sizeof(configFooter_t) + sizeof(uint16_t)
        || p[0] != EEPROM_CONF_VERSION) {
        return false;
    }
    uint16_t crc = crc16_ccitt_update(0, p, sizeof(configHeader_t));
    p += sizeof(configHeader_t);
    remaining -= sizeof(configHeader_t);
    for (;;) {
        if (remaining < sizeof(uint16_t)) {
            return false;
        }
        const uint16_t size = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
        if (!size) {
            if (remaining < sizeof(configFooter_t) + sizeof(uint16_t)) {
                return false;
            }
            crc = crc16_ccitt_update(crc, p, sizeof(configFooter_t));
            p += sizeof(configFooter_t);
            const uint16_t checkSum = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
            eepromConfigSize = (uint16_t)(p + sizeof(uint16_t) - &__config_start);
            return crc == checkSum;
        }
        if (size < sizeof(configRecord_t) || size > remaining) {
            return false;
        }
        crc = crc16_ccitt_update(crc, p, size);
        p += size;
        remaining -= size;
    }
#else
    const uint8_t *p = &__config_start;
    const configHeader_t *header = (const configHeader_t *)p;

    if (header->format != EEPROM_CONF_VERSION) {
        return false;
    }
    uint16_t crc = crc16_ccitt_update(0, header, sizeof(*header));
    p += sizeof(*header);

    for (;;) {
        const configRecord_t *record = (const configRecord_t *)p;

        if (record->size == 0) {
            // Found the end.  Stop scanning.
            break;
        }

        if (p + sizeof(*record) >= &__config_end) {
            // Too big. Further checking for size doesn't make sense
            return false;
        }

        if (p + record->size >= &__config_end || record->size < sizeof(*record)) {
            // Too big or too small.
            return false;
        }

        crc = crc16_ccitt_update(crc, p, record->size);

        p += record->size;
    }

    const configFooter_t *footer = (const configFooter_t *)p;
    crc = crc16_ccitt_update(crc, footer, sizeof(*footer));
    p += sizeof(*footer);
    const uint16_t checkSum = *(uint16_t *)p;
    p += sizeof(checkSum);
    eepromConfigSize = p - &__config_start;
    return crc == checkSum;
#endif
}

uint16_t getEEPROMConfigSize(void)
{
    return eepromConfigSize;
}

// find config record for reg + classification (profile info) in EEPROM
// return NULL when record is not found
// this function assumes that EEPROM content is valid
static const configRecord_t *findEEPROM(const pgRegistry_t *reg, configRecordFlags_e classification)
{
    const uint8_t *p = &__config_start;
    p += sizeof(configHeader_t);             // skip header
    while (true) {
        const configRecord_t *record = (const configRecord_t *)p;
        // Ensure that the record header fits into config memory, otherwise accessing size and flags may cause a hardfault.
        if (p + sizeof(*record) >= &__config_end) {
            break;
        }

        // Check that record header makes sense
        if (record->size == 0 || p + record->size >= &__config_end || record->size < sizeof(*record)) {
            break;
        }

        // Check if this is the record we're looking for (check for size)
        if (pgN(reg) == record->pgn && (record->flags & CR_CLASSIFICATION_MASK) == classification) {
            return record;
        }

        p += record->size;
    }
    // record not found
    return NULL;
}

// Initialize all PG records from EEPROM.
// This functions processes all PGs sequentially, scanning EEPROM for each one. This is suboptimal,
//   but each PG is loaded/initialized exactly once and in defined order.
bool loadEEPROM(void)
{
#ifdef USE_I2C_DEVICE_ADDRESSES
    if (!isEEPROMContentValid()) {
        return false;
    }
#endif
    PG_FOREACH(reg) {
#ifdef USE_I2C_DEVICE_ADDRESSES
        // The raw inspector/core owns this PG; pgLoad must never normalize invalid bytes.
        if (pgN(reg) == I2C_DEVICE_ADDRESS_PG_ID) {
            continue;
        }
#endif
        configRecordFlags_e cls_start, cls_end;
        if (pgIsSystem(reg)) {
            cls_start = CR_CLASSICATION_SYSTEM;
            cls_end = CR_CLASSICATION_SYSTEM;
        } else {
            cls_start = CR_CLASSICATION_PROFILE1;
            cls_end = CR_CLASSICATION_PROFILE_LAST;
        }
        for (configRecordFlags_e cls = cls_start; cls <= cls_end; cls++) {
            int profileIndex = cls - cls_start;
            const configRecord_t *rec = findEEPROM(reg, cls);
            if (rec) {
                // config from EEPROM is available, use it to initialize PG. pgLoad will handle version mismatch
                pgLoad(reg, profileIndex, rec->pg, rec->size - offsetof(configRecord_t, pg), rec->version);
            } else {
                pgReset(reg, profileIndex);
            }
        }
    }
    return true;
}

static bool writeSettingsToEEPROM(void)
{
    config_streamer_t streamer;
    config_streamer_init(&streamer);

    config_streamer_start(&streamer, (uintptr_t)&__config_start, &__config_end - &__config_start);

    configHeader_t header = {
        .format = EEPROM_CONF_VERSION,
    };

    if (config_streamer_write(&streamer, (uint8_t *)&header, sizeof(header)) < 0) {
        goto failed;
    }
    uint16_t crc = crc16_ccitt_update(0, (uint8_t *)&header, sizeof(header));
    PG_FOREACH(reg) {
        const uint16_t regSize = pgSize(reg);
        configRecord_t record = {
            .size = sizeof(configRecord_t) + regSize,
            .pgn = pgN(reg),
            .version = pgVersion(reg),
            .flags = 0
        };

        if (pgIsSystem(reg)) {
            // write the only instance
            record.flags |= CR_CLASSICATION_SYSTEM;
            if (config_streamer_write(&streamer, (uint8_t *)&record, sizeof(record)) < 0) {
                goto failed;
            }
            crc = crc16_ccitt_update(crc, (uint8_t *)&record, sizeof(record));
            if (config_streamer_write(&streamer, reg->address, regSize) < 0) {
                goto failed;
            }
            crc = crc16_ccitt_update(crc, reg->address, regSize);
        } else {
            // write one instance for each profile
            for (uint8_t profileIndex = 0; profileIndex < MAX_PROFILE_COUNT; profileIndex++) {
                record.flags = 0;

                record.flags |= ((profileIndex + 1) & CR_CLASSIFICATION_MASK);
                if (config_streamer_write(&streamer, (uint8_t *)&record, sizeof(record)) < 0) {
                    goto failed;
                }
                crc = crc16_ccitt_update(crc, (uint8_t *)&record, sizeof(record));
                const uint8_t *address = reg->address + (regSize * profileIndex);
                if (config_streamer_write(&streamer, address, regSize) < 0) {
                    goto failed;
                }
                crc = crc16_ccitt_update(crc, address, regSize);
            }
        }
    }

    configFooter_t footer = {
        .terminator = 0,
    };

    if (config_streamer_write(&streamer, (uint8_t *)&footer, sizeof(footer)) < 0) {
        goto failed;
    }
    crc = crc16_ccitt_update(crc, (uint8_t *)&footer, sizeof(footer));

    // append checksum now
    if (config_streamer_write(&streamer, (uint8_t *)&crc, sizeof(crc)) < 0) {
        goto failed;
    }

    if (config_streamer_flush(&streamer) < 0) {
        goto failed;
    }

    bool success = config_streamer_finish(&streamer) == 0;

    return success;

failed:
    config_streamer_finish(&streamer);
    return false;
}

#ifdef USE_I2C_DEVICE_ADDRESSES
/* The global CRC proves integrity, not that the desired PGs reached flash. Check
 * the exact image emitted by our writer without allocating a second image. */
#if defined(__GNUC__) && !defined(__clang__)
__attribute__((noinline, noclone))
#endif
static bool eepromMatchesRAM(const uint8_t *bytes, size_t imageSize)
{
    size_t cursor = sizeof(configHeader_t);
    PG_FOREACH(reg) {
        const size_t size = pgSize(reg);
        const unsigned profiles = pgIsSystem(reg) ? 1 : MAX_PROFILE_COUNT;
        for (unsigned profile = 0; profile < profiles; profile++) {
            if (cursor > imageSize || imageSize - cursor < sizeof(configRecord_t) ||
                size > imageSize - cursor - sizeof(configRecord_t)) { return false; }
            const uint8_t *record = bytes + cursor;
            const unsigned length = (unsigned)record[0] | ((unsigned)record[1] << 8);
            const unsigned id = (unsigned)record[2] | ((unsigned)record[3] << 8);
            const unsigned classification = pgIsSystem(reg) ? 0 : profile + 1;
            if (length != sizeof(configRecord_t) + size || id != pgN(reg) || record[4] != pgVersion(reg) ||
                record[5] != classification || memcmp(record + sizeof(configRecord_t), reg->address + size * profile, size)) {
                return false;
            }
            cursor += length;
        }
    }
    return imageSize == cursor + sizeof(configFooter_t) + sizeof(uint16_t);
}
#endif

bool writeConfigToEEPROM(void)
{
#ifdef USE_I2C_DEVICE_ADDRESSES
    i2cDeviceAddressError_t error;
    if (!i2cDeviceAddressPersistGuard(ARMING_FLAG(ARMED), i2cRegistryTransactionBusy(), controlledI2cAutoWrite, explicitI2cRecoveryWrite, &error)) {
        return false;
    }
    if (!i2cDeviceAddressGetPendingRaw(i2cDeviceAddressConfigMutable()->raw)) {
        return false;
    }
    const uint32_t generation = i2cDeviceAddressState()->configGeneration;
#endif
#if !defined(SITL_BUILD) && defined(USE_DSHOT)
    // Enable circular DMA so hardware keeps repeating zero-throttle DShot
    // packets during flash writes (which block the CPU for 20-200ms).
    // Without this, ESCs lose signal and may spin up or reboot.
#ifdef USE_I2C_DEVICE_ADDRESSES
    const bool preserveMotorDma = (systemState & SYSTEM_STATE_MOTORS_READY) != 0;
    if (preserveMotorDma) { pwmSetMotorDMACircular(true); }
#else
    pwmSetMotorDMACircular(true);
#endif
#endif

    bool success = false;
    // write it
    for (int attempt = 0; attempt < 3 && !success; attempt++) {
        if (writeSettingsToEEPROM()) {
            success = true;
#ifdef CONFIG_IN_EXTERNAL_FLASH
            // copy it back from flash to the in-memory buffer.
            success = loadEEPROMFromExternalFlash();
#endif
        }
    }

#ifdef USE_I2C_DEVICE_ADDRESSES
    static i2cDeviceAddressInspection_t readback;
#if defined(STM32H7) && defined(CONFIG_IN_FLASH)
    // Inspection must read programmed flash, not cache lines filled by boot inspection.
    const uintptr_t start = (uintptr_t)&__config_start & ~(uintptr_t)31;
    const uintptr_t end = ((uintptr_t)&__config_end + 31) & ~(uintptr_t)31;
    __DSB();
    SCB_InvalidateDCache_by_Addr((uint32_t *)start, (int32_t)(end - start));
    __DSB();
    __ISB();
#endif
    i2cDeviceAddressInspectEEPROM(&__config_start, (size_t)(&__config_end - &__config_start), EEPROM_CONF_VERSION, &readback);
    const bool matches = readback.globalValid && eepromMatchesRAM(&__config_start, readback.imageSize);
    if (controlledI2cAutoWrite) {
        // Quarantine is intentionally not a CLEAN successful pending persist.
        success = success && matches && readback.state == I2C_ADDR_LOAD_INVALID &&
            readback.reason == i2cDeviceAddressState()->reason;
    } else {
        if (readback.globalValid && readback.state != I2C_ADDR_LOAD_INVALID && !matches &&
            !i2cConfigFlashProofMatches(&__config_start, readback.imageSize)) {
            // A CRC-correct unexpected image is not proof of valid I2C semantics.
            // An exact previously validated image, including legacy ABSENT, is safe.
            readback.state = I2C_ADDR_LOAD_INVALID;
            readback.reason = I2C_ADDR_REASON_PERSIST_VERIFY_FAILED;
        }
        const bool verified = i2cDeviceAddressPersistVerified(&readback, success && matches && i2cRegistryDependenciesValid(), generation);
        if (success && verified) { i2cConfigFlashProofRemember(&__config_start, readback.imageSize); }
        success = success && verified;
    }
#endif
#if !defined(SITL_BUILD) && defined(USE_DSHOT)
#ifdef USE_I2C_DEVICE_ADDRESSES
    if (preserveMotorDma) { pwmSetMotorDMACircular(false); }
#else
    pwmSetMotorDMACircular(false);
#endif
#endif
#ifdef USE_I2C_DEVICE_ADDRESSES
    return success;
#else
    if (success && isEEPROMContentValid()) {
        return true;
    }
    failureMode(FAILURE_FLASH_WRITE_FAILED);
    return false;
#endif
}

#ifdef USE_I2C_DEVICE_ADDRESSES
bool writeConfigToEEPROMControlled(void)
{
    controlledI2cAutoWrite = true;
    const bool success = writeConfigToEEPROM();
    controlledI2cAutoWrite = false;
    return success;
}
#endif

#ifdef USE_I2C_DEVICE_ADDRESSES
bool writeConfigToEEPROMForI2cRecovery(void)
{
    if (!i2cDeviceAddressIsRecoveryRequired() || !i2cDeviceAddressState()->recoveryPrepared) { return false; }
    explicitI2cRecoveryWrite = true;
    const bool saved = writeConfigToEEPROM();
    explicitI2cRecoveryWrite = false;
    return saved;
}
#endif

#ifdef USE_I2C_DEVICE_ADDRESSES
void i2cAddressConfirmBootFlash(void)
{
    if (i2cDeviceAddressHasBootSnapshot() && i2cBootInspection.globalValid &&
        i2cBootInspection.state != I2C_ADDR_LOAD_INVALID) {
        i2cConfigFlashProofSeedBoot(&__config_start, i2cBootInspection.imageSize);
    }
}
#endif
