/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "platform.h"
#ifdef USE_I2C_DEVICE_ADDRESSES
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "common/streambuf.h"
#include "common/maths.h"
#include "common/utils.h"
#include "drivers/time.h"
#include "drivers/i2c_device_catalog.h"
#include "config/i2c_device_addresses.h"
#include "fc/config.h"
#include "fc/runtime_config.h"
#include "msp/msp_serial.h"
#include "msp/msp_i2c_device_addresses.h"
#include "msp/msp_i2c_device_addresses_codec.h"

#define CATALOG_GENERATION 1u
static struct {
    uint32_t owner, generation, lastActivity;
    uint64_t nonce;
    bool staging;
    uint32_t token, beginGeneration, stagedActivity;
    uint16_t total, received;
    i2cDeviceAddressRegistry_t candidate;
    uint32_t receiptToken, receiptBegin, receiptGeneration;
    uint16_t receiptTotal;
    uint8_t progress;
} session;

void mspI2cDeviceSessionReset(void) { memset(&session, 0, sizeof(session)); }
void mspI2cDeviceOwnerClosed(uint32_t owner) { if (owner && owner == session.owner) { mspI2cDeviceSessionReset(); } }
void i2cRegistryService(void)
{
    const uint32_t now = millis();
    if (ARMING_FLAG(ARMED) || (session.owner && (uint32_t)(now - session.lastActivity) >= 30000)) {
        mspI2cDeviceSessionReset();
    } else if (session.staging && (uint32_t)(now - session.stagedActivity) >= 10000) {
        session.staging = false;
        session.progress = 4;
    }
}
bool i2cRegistryTransactionBusy(void) { i2cRegistryService(); return session.staging; }
static uint8_t reasonStatus(i2cAddressReason_e reason)
{
    switch (reason) {
    case I2C_ADDR_REASON_CRITICAL: case I2C_ADDR_REASON_LEGACY_OWNER:
    case I2C_ADDR_REASON_CALIBRATION_BINDING: case I2C_ADDR_REASON_ENDPOINT_EVIDENCE_PENDING:
    case I2C_ADDR_REASON_UNVERIFIED_IDENTITY: return I2C_WIRE_READ_ONLY;
    case I2C_ADDR_REASON_ADDRESS_CONFLICT: return I2C_WIRE_CONFLICT;
    case I2C_ADDR_REASON_AMBIGUOUS: return I2C_WIRE_AMBIGUOUS;
    case I2C_ADDR_REASON_CAPACITY_EXCEEDED: return I2C_WIRE_CAPACITY_EXCEEDED;
    default: return I2C_WIRE_VALIDATION_FAILED;
    }
}
static void recordWrite(uint8_t *p, const i2cDeviceAddressEntry_t *entry)
{
    const i2cAddressWireRecord_t wire = { entry->endpointId, entry->instance, entry->bus, entry->address };
    i2cAddressWireEncodeRecord(p, 6, &wire);
}
static uint8_t flags(void)
{
    const i2cDeviceAddressState_t *s = i2cDeviceAddressState();
    return (s->configGeneration != s->persistedGeneration ? 1 : 0)
        | (s->rebootRequired ? 2 : 0) | (session.staging ? 4 : 0)
        | (ARMING_FLAG(ARMED) ? 8 : 0) | (i2cRegistryDependenciesValid() ? 16 : 0)
        | (s->recoveryPrepared ? 32 : 0) | (s->bootInvalidLatched ? 64 : 0);
}

mspResult_e mspI2cDeviceAddresses(mspPacket_t *cmd, mspPacket_t *reply)
{
    i2cRegistryService();
    const size_t inputLength = sbufBytesRemaining(&cmd->buf);
    const uint8_t *input = sbufPtr(&cmd->buf);
    i2cAddressWireHeader_t h;
    if (cmd->flags || !i2cAddressWireDecodeHeader(input, inputLength, &h)) {
        return MSP_RESULT_ERROR;
    }
    uint8_t status = i2cAddressWireValidateRequest(cmd->cmd, input, inputLength, &h);
    const i2cDeviceAddressState_t *s = i2cDeviceAddressState();
    const uint32_t owner = mspSerialGetCurrentOwner();
    i2cDeviceAddressDependencies_t dependencies;
    i2cRegistryGetDependencies(&dependencies);
    i2cDeviceAddressError_t error = {0};
    uint8_t output[I2C_ADDRESS_WIRE_MAX_PAYLOAD] = {0};
    size_t bodyLength = 0;
    uint16_t outCount = 0, outOffset = h.offset, outTotal = 0, detail = 0;
    bool matching = owner && owner == session.owner && h.sessionNonce && h.sessionNonce == session.nonce;
    if (!status && h.op != 0) {
        if (h.catalogGeneration != 0 && h.catalogGeneration != CATALOG_GENERATION) { status = I2C_WIRE_STALE_CATALOG; }
        if (h.op == 3 || h.op >= 16) {
            if (ARMING_FLAG(ARMED)) { status = I2C_WIRE_ARMED; }
            else if (!owner || (h.op >= 16 && !matching)) { status = I2C_WIRE_WRONG_SESSION; }
            else if (h.catalogGeneration != CATALOG_GENERATION) { status = I2C_WIRE_STALE_CATALOG; }
        } else if (h.sessionNonce && !matching) { status = I2C_WIRE_WRONG_SESSION; }
        if (!status && matching) { session.lastActivity = millis(); }
    }
    /* A completed COMMIT receipt precedes old expected-generation rejection. */
    const bool receipt = !status && h.op == 18 && matching && h.transactionId == session.receiptToken
        && h.configGeneration == session.receiptBegin && h.total == session.receiptTotal;
    if (!status && h.op != 0 && !receipt && h.configGeneration && h.configGeneration != s->configGeneration) {
        status = I2C_WIRE_STALE_GENERATION;
    }
    if (!status && h.op >= 16 && (h.configGeneration != s->configGeneration || session.generation != s->configGeneration) && !receipt) {
        status = I2C_WIRE_STALE_GENERATION;
    }
    if (!status && h.op == 3) {
        if (h.configGeneration != s->configGeneration) { status = I2C_WIRE_STALE_GENERATION; }
        else if (matching && session.generation != s->configGeneration) { status = I2C_WIRE_STALE_GENERATION; }
        else if (session.owner && session.owner != owner) { status = I2C_WIRE_BUSY; }
        else {
            if (!matching) { mspI2cDeviceSessionReset(); }
            session.owner = owner; session.nonce = h.sessionNonce;
            session.generation = s->configGeneration; session.lastActivity = millis(); matching = true;
        }
    } else if (!status && h.op == 0) {
        output[40] = 64; output[42] = i2cDeviceCatalogCount(); output[43] = i2cDeviceCatalogCount() >> 8;
        output[44] = 5; output[45] = 22; output[46] = 24; output[47] = 6;
        output[48] = 1; output[49] = 4; output[50] = 0x10; output[51] = 0x27;
        output[52] = (owner ? (i2cDeviceAddressIsRecoveryRequired() ? 13 : 7) : 1) | 16;
        bodyLength = 16;
    } else if (!status && h.op == 5) {
        /* Runtime evidence is read-only and never creates an override capability.
         * In recovery startup no sensor drivers run: an empty list is intentional. */
        outTotal = s->bootInvalidLatched ? 0 : i2cDeviceDetectedCount();
        if (i2cDeviceDetectedOverflow()) {
            status = I2C_WIRE_CAPACITY_EXCEEDED;
            error.reason = I2C_ADDR_REASON_CAPACITY_EXCEEDED;
        } else if (h.offset > outTotal) { status = I2C_WIRE_BAD_OFFSET; }
        else {
            outCount = MIN(h.count, outTotal - h.offset);
            for (unsigned i = 0; i < outCount; i++) {
                i2cDeviceAddressEntry_t e;
                i2cDeviceDetectedGet(h.offset + i, &e);
                uint8_t *p = output + 40 + i * 24;
                p[0] = e.endpointId; p[1] = e.endpointId >> 8;
                p[2] = p[0]; p[3] = p[1]; p[4] = e.endpointId >> 8;
                p[5] = e.instance; p[6] = e.bus;
                p[7] = 4 | 8; // Read-only, actual address known.
                p[14] = p[15] = e.address;
                p[16] = 1;
            }
            bodyLength = outCount * 24;
        }
    } else if (!status && (h.op == 1 || h.op == 2)) {
        outTotal = h.op == 1 ? i2cDeviceCatalogCount() : i2cDeviceAddressPending()->count;
        if (h.offset > outTotal) { status = I2C_WIRE_BAD_OFFSET; }
        else {
            outCount = MIN(h.count, outTotal - h.offset);
            for (unsigned i = 0; i < outCount; i++) {
                uint8_t *p = output + 40 + i * (h.op == 1 ? 24 : 6);
                if (h.op == 2) { recordWrite(p, &i2cDeviceAddressPending()->entries[h.offset + i]); continue; }
                i2cDeviceCatalogEntry_t e;
                i2cDeviceCatalogGet(h.offset + i, &dependencies, &e);
                p[0] = e.key.endpointId; p[1] = e.key.endpointId >> 8;
                p[2] = p[0]; p[3] = p[1]; // Driver dictionary shares stable endpoint model IDs.
                p[4] = e.key.endpointId >> 8; p[5] = e.key.instance; p[6] = e.key.bus;
                p[7] = (e.mutable && !s->bootInvalidLatched ? 1 : 0) | (e.actualKnown ? 8 : 0);
                p[8] = e.defaultCount; memcpy(p + 9, e.defaults, e.defaultCount);
                for (unsigned j = 0; j < i2cDeviceAddressPending()->count; j++) {
                    const i2cDeviceAddressEntry_t *v = &i2cDeviceAddressPending()->entries[j];
                    if (!i2cDeviceAddressCompareKeys(v, &e.key)) { p[13] = v->address; }
                }
                p[14] = p[13] ? p[13] : e.legacyAddress ? e.legacyAddress : e.defaultCount == 1 ? e.defaults[0] : 0;
                p[15] = e.actualKnown ? e.actualAddress : 0;
                p[16] = e.actualKnown ? 1 : e.mutable ? 0 : 4; p[17] = s->bootInvalidLatched ? 8 : e.readOnlyReason;
                p[18] = e.group;
            }
            bodyLength = outCount * (h.op == 1 ? 24 : 6);
        }
    } else if (!status && h.op == 4) {
        if (h.transactionId && (!matching || (h.transactionId != session.token && h.transactionId != session.receiptToken))) {
            status = I2C_WIRE_TOKEN_MISMATCH;
        } else if (h.transactionId && h.transactionId == session.receiptToken) {
            if (session.receiptGeneration != s->configGeneration) { status = I2C_WIRE_STALE_GENERATION; }
            else { outOffset = outTotal = session.receiptTotal; detail = 2; }
        } else {
            outOffset = session.received; outTotal = session.total;
            detail = s->recoveryPersisted ? 6 : s->recoveryPrepared ? 5 : session.progress;
        }
    } else if (!status && h.op >= 16) {
        if ((h.op == 16 || h.op == 17 || h.op == 18) && i2cDeviceAddressIsRecoveryRequired()) { status = I2C_WIRE_VALIDATION_FAILED; }
        else if (receipt) {
            if (session.receiptGeneration != s->configGeneration) { status = I2C_WIRE_STALE_GENERATION; }
        } else if (h.op == 16) {
            if (session.receiptToken && session.receiptToken == h.transactionId) {
                status = I2C_WIRE_TOKEN_MISMATCH;
            } else if (session.staging) {
                if (session.token != h.transactionId) { status = I2C_WIRE_BUSY; }
                else if (session.total != h.total || session.beginGeneration != h.configGeneration) { status = I2C_WIRE_TOKEN_MISMATCH; }
            } else {
                memset(&session.candidate, 0, sizeof(session.candidate));
                session.staging = true; session.token = h.transactionId;
                session.beginGeneration = h.configGeneration; session.total = h.total;
                session.received = 0; session.candidate.count = h.total; session.progress = 1;
            }
            session.stagedActivity = millis();
        } else if (h.op == 17 || h.op == 18) {
            if (!session.staging || session.token != h.transactionId || session.total != h.total) { status = I2C_WIRE_TOKEN_MISMATCH; }
            else if (h.op == 17) {
                if (h.offset > session.received || (h.offset < session.received && h.count > session.received - h.offset)) { status = I2C_WIRE_BAD_OFFSET; }
                else {
                    i2cDeviceAddressEntry_t chunk[22];
                    for (unsigned i = 0; i < h.count && !status; i++) {
                        i2cAddressWireRecord_t r;
                        if (!i2cAddressWireDecodeRecord(input + 40 + 6 * i, 6, &r)) {
                            status = I2C_WIRE_BAD_VALUE;
                            break;
                        }
                        chunk[i] = (i2cDeviceAddressEntry_t){r.endpointId, r.instance, r.bus, r.address};
                        i2cDeviceCatalogEntry_t catalog;
                        if (!i2cDeviceCatalogFind(&chunk[i], &dependencies, &catalog)) { status = I2C_WIRE_UNKNOWN_ENDPOINT; }
                        else if (!catalog.mutable) { status = I2C_WIRE_READ_ONLY; error.reason = catalog.readOnlyReason; }
                        else if (h.offset < session.received &&
                            (i2cDeviceAddressCompareKeys(&chunk[i], &session.candidate.entries[h.offset + i]) ||
                             chunk[i].address != session.candidate.entries[h.offset + i].address)) { status = I2C_WIRE_TOKEN_MISMATCH; }
                    }
                    if (!status && h.offset == session.received) {
                        memcpy(session.candidate.entries + h.offset, chunk, h.count * sizeof(chunk[0]));
                        session.received += h.count;
                    }
                    session.stagedActivity = millis();
                }
            } else if (session.received != session.total) { status = I2C_WIRE_INCOMPLETE; }
            else {
                if (!i2cDeviceAddressCommit(&session.candidate, &dependencies, ARMING_FLAG(ARMED), h.configGeneration, &error)) { status = reasonStatus(error.reason); }
                else {
                    session.generation = s->configGeneration; session.receiptToken = h.transactionId;
                    session.receiptBegin = h.configGeneration; session.receiptGeneration = s->configGeneration;
                    session.receiptTotal = h.total; session.progress = 2;
                }
                session.staging = false;
            }
        } else if (h.op == 19) {
            if (session.staging && h.transactionId != session.token) { status = I2C_WIRE_TOKEN_MISMATCH; }
            else if (!session.staging && session.receiptToken == h.transactionId &&
                session.receiptGeneration == s->configGeneration) { /* ABORT cannot undo a completed COMMIT. */ }
            else if (!session.staging && session.token != h.transactionId) { status = I2C_WIRE_TOKEN_MISMATCH; }
            else { session.staging = false; session.progress = 3; }
        } else if (h.op == 20) {
            if (session.staging) { status = I2C_WIRE_BUSY; }
            else if (s->persistedGeneration != s->configGeneration && !(s->bootInvalidLatched ? writeI2cRecoveryEEPROM() : writeEEPROM())) { status = I2C_WIRE_PERSIST_FAILED; }
        } else if (h.op == 21) {
            if (session.staging) { status = I2C_WIRE_BUSY; }
            else if (!i2cDeviceAddressRecover(&dependencies, ARMING_FLAG(ARMED), h.configGeneration, &error)) { status = reasonStatus(error.reason); }
            else { session.generation = s->configGeneration; }
        }
        outOffset = session.received; outTotal = session.total;
    }
    if (status) {
        outCount = 0; bodyLength = 16; detail = error.reason ? error.reason : s->reason;
        recordWrite(output + 40, &error.keyA); recordWrite(output + 46, &error.keyB);
        output[52] = detail; output[53] = detail >> 8;
        const bool boundStale = session.generation != s->configGeneration ||
            (session.staging && session.beginGeneration != s->configGeneration);
        const bool currentCommitFailed = h.op == 18 && !receipt && h.transactionId == session.token &&
            h.configGeneration == session.beginGeneration;
        if (matching && (currentCommitFailed || status == I2C_WIRE_ARMED ||
            (status == I2C_WIRE_STALE_GENERATION && boundStale))) {
            session.staging = false;
            if (session.progress == 1) { session.progress = 3; }
        }
    }
    h.status = status; h.flags = flags(); h.count = outCount;
    h.configGeneration = s->configGeneration; h.persistedGeneration = s->persistedGeneration;
    h.catalogGeneration = CATALOG_GENERATION; h.offset = outOffset; h.total = outTotal; h.detail = detail;
    if (h.op == 0 || !matching) { h.sessionNonce = 0; }
    i2cAddressWireEncodeHeader(output, sizeof(output), &h);
    if ((size_t)sbufBytesRemaining(&reply->buf) < 40 + bodyLength) { return MSP_RESULT_ERROR; }
    sbufWriteData(&reply->buf, output, 40 + bodyLength);
    return MSP_RESULT_ACK;
}
#endif
