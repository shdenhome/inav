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
#include <stdio.h>
#include <ctype.h>
#include <string.h>

#include "platform.h"

#include "build/debug.h"

#include "common/streambuf.h"
#include "common/utils.h"
#include "common/maths.h"
#include "common/crc.h"

#include "drivers/system.h"
#include "drivers/serial.h"

#include "io/serial.h"
#include "fc/cli.h"

#include "msp/msp.h"
#include "msp/msp_serial.h"
#ifdef USE_I2C_DEVICE_ADDRESSES
#include "msp/msp_i2c_device_addresses.h"
#include "config/i2c_device_addresses.h"
#include "drivers/i2c_device_catalog.h"
#include "fc/config.h"
#include "fc/fc_msp.h"
#include "drivers/serial_usb_vcp.h"
#include "msp/msp_protocol.h"
static uint32_t serialOwnerCounter;
static uint32_t serialCurrentOwner;
uint32_t mspSerialGetCurrentOwner(void) { return serialCurrentOwner; }
#endif

static mspPort_t mspPorts[MAX_MSP_PORT_COUNT];


void resetMspPort(mspPort_t *mspPortToReset, serialPort_t *serialPort)
{
#ifdef USE_I2C_DEVICE_ADDRESSES
    mspI2cDeviceOwnerClosed(mspPortToReset->ownerEpoch);
#endif
    memset(mspPortToReset, 0, sizeof(mspPort_t));
#ifdef USE_I2C_DEVICE_ADDRESSES
    if (serialOwnerCounter != UINT32_MAX) { mspPortToReset->ownerEpoch = ++serialOwnerCounter; }
    // Counter exhaustion disables new sessions until reboot; never reuse an owner.
#endif

    mspPortToReset->port = serialPort;
}

void mspSerialAllocatePorts(void)
{
    uint8_t portIndex = 0;
    serialPortConfig_t *portConfig = findSerialPortConfig(FUNCTION_MSP);
    while (portConfig && portIndex < MAX_MSP_PORT_COUNT) {
        mspPort_t *mspPort = &mspPorts[portIndex];
        if (mspPort->port) {
            portIndex++;
            continue;
        }

        serialPort_t *serialPort = openSerialPort(portConfig->identifier, FUNCTION_MSP, NULL, NULL, baudRates[portConfig->msp_baudrateIndex], MODE_RXTX, SERIAL_NOT_INVERTED);
        if (serialPort) {
            resetMspPort(mspPort, serialPort);
            portIndex++;
        }

        portConfig = findNextSerialPortConfig(FUNCTION_MSP);
    }
}

void mspSerialReleasePortIfAllocated(serialPort_t *serialPort)
{
    for (uint8_t portIndex = 0; portIndex < MAX_MSP_PORT_COUNT; portIndex++) {
        mspPort_t *candidateMspPort = &mspPorts[portIndex];
        if (candidateMspPort->port == serialPort) {
#ifdef USE_I2C_DEVICE_ADDRESSES
            mspI2cDeviceOwnerClosed(candidateMspPort->ownerEpoch);
#endif
            closeSerialPort(serialPort);
            memset(candidateMspPort, 0, sizeof(mspPort_t));
        }
    }
}

static bool mspSerialProcessReceivedData(mspPort_t *mspPort, uint8_t c)
{
    switch (mspPort->c_state) {
        default:
        case MSP_IDLE:      // Waiting for '$' character
            if (c == '$') {
                mspPort->mspVersion = MSP_V1;
                mspPort->c_state = MSP_HEADER_START;
            }
            else {
                return false;
            }
            break;

        case MSP_HEADER_START:  // Waiting for 'M' (MSPv1 / MSPv2_over_v1) or 'X' (MSPv2 native)
            switch (c) {
                case 'M':
                    mspPort->c_state = MSP_HEADER_M;
                    break;
                case 'X':
                    mspPort->c_state = MSP_HEADER_X;
                    break;
                default:
                    mspPort->c_state = MSP_IDLE;
                    break;
            }
            break;

        case MSP_HEADER_M:      // Waiting for '<'
            if (c == '<') {
                mspPort->offset = 0;
                mspPort->checksum1 = 0;
                mspPort->checksum2 = 0;
                mspPort->c_state = MSP_HEADER_V1;
            }
            else {
                mspPort->c_state = MSP_IDLE;
            }
            break;

        case MSP_HEADER_X:
            if (c == '<') {
                mspPort->offset = 0;
                mspPort->checksum2 = 0;
                mspPort->mspVersion = MSP_V2_NATIVE;
                mspPort->c_state = MSP_HEADER_V2_NATIVE;
            }
            else {
                mspPort->c_state = MSP_IDLE;
            }
            break;

        case MSP_HEADER_V1:     // Now receive v1 header (size/cmd), this is already checksummable
            mspPort->inBuf[mspPort->offset++] = c;
            mspPort->checksum1 ^= c;
            if (mspPort->offset == sizeof(mspHeaderV1_t)) {
                mspHeaderV1_t * hdr = (mspHeaderV1_t *)&mspPort->inBuf[0];
                // Check incoming buffer size limit
                if (hdr->size > MSP_PORT_INBUF_SIZE) {
                    mspPort->c_state = MSP_IDLE;
                }
                else if (hdr->cmd == MSP_V2_FRAME_ID) {
                    // MSPv1 payload must be big enough to hold V2 header + extra checksum
                    if (hdr->size >= sizeof(mspHeaderV2_t) + 1) {
                        mspPort->mspVersion = MSP_V2_OVER_V1;
                        mspPort->c_state = MSP_HEADER_V2_OVER_V1;
                    }
                    else {
                        mspPort->c_state = MSP_IDLE;
                    }
                }
                else {
                    mspPort->dataSize = hdr->size;
                    mspPort->cmdMSP = hdr->cmd;
                    mspPort->cmdFlags = 0;
                    mspPort->offset = 0;                // re-use buffer
                    mspPort->c_state = mspPort->dataSize > 0 ? MSP_PAYLOAD_V1 : MSP_CHECKSUM_V1;    // If no payload - jump to checksum byte
                }
            }
            break;

        case MSP_PAYLOAD_V1:
            mspPort->inBuf[mspPort->offset++] = c;
            mspPort->checksum1 ^= c;
            if (mspPort->offset == mspPort->dataSize) {
                mspPort->c_state = MSP_CHECKSUM_V1;
            }
            break;

        case MSP_CHECKSUM_V1:
            if (mspPort->checksum1 == c) {
                mspPort->c_state = MSP_COMMAND_RECEIVED;
            } else {
                mspPort->c_state = MSP_IDLE;
            }
            break;

        case MSP_HEADER_V2_OVER_V1:     // V2 header is part of V1 payload - we need to calculate both checksums now
            mspPort->inBuf[mspPort->offset++] = c;
            mspPort->checksum1 ^= c;
            mspPort->checksum2 = crc8_dvb_s2(mspPort->checksum2, c);
            if (mspPort->offset == (sizeof(mspHeaderV2_t) + sizeof(mspHeaderV1_t))) {
                mspHeaderV2_t * hdrv2 = (mspHeaderV2_t *)&mspPort->inBuf[sizeof(mspHeaderV1_t)];
                mspPort->dataSize = hdrv2->size;

                // Check for potential buffer overflow
                if (hdrv2->size > MSP_PORT_INBUF_SIZE) {
                    mspPort->c_state = MSP_IDLE;
                }
                else {
                    mspPort->cmdMSP = hdrv2->cmd;
                    mspPort->cmdFlags = hdrv2->flags;
                    mspPort->offset = 0;                // re-use buffer
                    mspPort->c_state = mspPort->dataSize > 0 ? MSP_PAYLOAD_V2_OVER_V1 : MSP_CHECKSUM_V2_OVER_V1;
                }
            }
            break;

        case MSP_PAYLOAD_V2_OVER_V1:
            mspPort->checksum2 = crc8_dvb_s2(mspPort->checksum2, c);
            mspPort->checksum1 ^= c;
            mspPort->inBuf[mspPort->offset++] = c;

            if (mspPort->offset == mspPort->dataSize) {
                mspPort->c_state = MSP_CHECKSUM_V2_OVER_V1;
            }
            break;

        case MSP_CHECKSUM_V2_OVER_V1:
            mspPort->checksum1 ^= c;
            if (mspPort->checksum2 == c) {
                mspPort->c_state = MSP_CHECKSUM_V1; // Checksum 2 correct - verify v1 checksum
            } else {
                mspPort->c_state = MSP_IDLE;
            }
            break;

        case MSP_HEADER_V2_NATIVE:
            mspPort->inBuf[mspPort->offset++] = c;
            mspPort->checksum2 = crc8_dvb_s2(mspPort->checksum2, c);
            if (mspPort->offset == sizeof(mspHeaderV2_t)) {
                mspHeaderV2_t * hdrv2 = (mspHeaderV2_t *)&mspPort->inBuf[0];

                // Check for potential buffer overflow
                if (hdrv2->size > MSP_PORT_INBUF_SIZE) {
                    mspPort->c_state = MSP_IDLE;
                }
                else {
                    mspPort->dataSize = hdrv2->size;
                    mspPort->cmdMSP = hdrv2->cmd;
                    mspPort->cmdFlags = hdrv2->flags;
                    mspPort->offset = 0;                // re-use buffer
                    mspPort->c_state = mspPort->dataSize > 0 ? MSP_PAYLOAD_V2_NATIVE : MSP_CHECKSUM_V2_NATIVE;
                }
            }
            break;

        case MSP_PAYLOAD_V2_NATIVE:
            mspPort->checksum2 = crc8_dvb_s2(mspPort->checksum2, c);
            mspPort->inBuf[mspPort->offset++] = c;

            if (mspPort->offset == mspPort->dataSize) {
                mspPort->c_state = MSP_CHECKSUM_V2_NATIVE;
            }
            break;

        case MSP_CHECKSUM_V2_NATIVE:
            if (mspPort->checksum2 == c) {
                mspPort->c_state = MSP_COMMAND_RECEIVED;
            } else {
                mspPort->c_state = MSP_IDLE;
            }
            break;
    }

    return true;
}

bool mspSerialProcessReceivedByte(mspPort_t *mspPort, uint8_t c)
{
    return mspSerialProcessReceivedData(mspPort, c);
}

static uint8_t mspSerialChecksumBuf(uint8_t checksum, const uint8_t *data, int len)
{
    while (len-- > 0) {
        checksum ^= *data++;
    }
    return checksum;
}

#define JUMBO_FRAME_SIZE_LIMIT 255
static int mspSerialSendFrame(mspPort_t *msp, const uint8_t * hdr, int hdrLen, const uint8_t * data, int dataLen, const uint8_t * crc, int crcLen)
{
    // MSP port might be turned into a CLI port, which will make
    // msp->port become NULL.
    serialPort_t *port = msp->port;
    if (!port) {
        return 0;
    }
    // VSP MSP port might be unconnected. To prevent blocking - check if it's connected first
    if (!serialIsConnected(port)) {
        return 0;
    }

    // We are allowed to send out the response if
    //  a) TX buffer is completely empty (we are talking to well-behaving party that follows request-response scheduling;
    //     this allows us to transmit jumbo frames bigger than TX buffer (serialWriteBuf will block, but for jumbo frames we don't care)
    //  b) Response fits into TX buffer
    const int totalFrameLength = hdrLen + dataLen + crcLen;
    if (!isSerialTransmitBufferEmpty(port) && ((int)serialTxBytesFree(port) < totalFrameLength))
        return 0;

    // Transmit frame
    serialBeginWrite(port);
    serialWriteBuf(port, hdr, hdrLen);
    serialWriteBuf(port, data, dataLen);
    serialWriteBuf(port, crc, crcLen);
    serialEndWrite(port);

    return totalFrameLength;
}

#define V1_CHECKSUM_STARTPOS 3

bool mspSerialPrepareFrame(mspPacket_t *packet, mspVersion_e mspVersion, mspEncodedFrame_t *frame)
{
    static const uint8_t mspMagic[MSP_VERSION_COUNT] = MSP_VERSION_MAGIC_INITIALIZER;

    if (!packet || !frame || mspVersion >= MSP_VERSION_COUNT) {
        return false;
    }

    const int dataLen = sbufBytesRemaining(&packet->buf);
    if (dataLen < 0 || dataLen > UINT16_MAX) {
        return false;
    }

    memset(frame, 0, sizeof(*frame));
    frame->header[0] = '$';
    frame->header[1] = mspMagic[mspVersion];
    frame->header[2] = packet->result == MSP_RESULT_ERROR ? '!' : '>';

    int headerLength = 3;
    int trailerLength = 0;

    if (mspVersion == MSP_V1) {
        mspHeaderV1_t *headerV1 = (mspHeaderV1_t *)&frame->header[headerLength];
        headerLength += sizeof(*headerV1);
        headerV1->cmd = packet->cmd;

        if (dataLen >= JUMBO_FRAME_SIZE_LIMIT) {
            mspHeaderJUMBO_t *headerJumbo = (mspHeaderJUMBO_t *)&frame->header[headerLength];
            headerLength += sizeof(*headerJumbo);
            headerV1->size = JUMBO_FRAME_SIZE_LIMIT;
            headerJumbo->size = dataLen;
        } else {
            headerV1->size = dataLen;
        }

        frame->trailer[trailerLength] = mspSerialChecksumBuf(
            0,
            frame->header + V1_CHECKSUM_STARTPOS,
            headerLength - V1_CHECKSUM_STARTPOS);
        frame->trailer[trailerLength] = mspSerialChecksumBuf(
            frame->trailer[trailerLength],
            sbufPtr(&packet->buf),
            dataLen);
        trailerLength++;
    } else if (mspVersion == MSP_V2_OVER_V1) {
        mspHeaderV1_t *headerV1 = (mspHeaderV1_t *)&frame->header[headerLength];
        headerLength += sizeof(*headerV1);

        mspHeaderV2_t *headerV2 = (mspHeaderV2_t *)&frame->header[headerLength];
        headerLength += sizeof(*headerV2);

        const int v1PayloadSize = sizeof(*headerV2) + dataLen + 1;
        headerV1->cmd = MSP_V2_FRAME_ID;

        if (v1PayloadSize >= JUMBO_FRAME_SIZE_LIMIT) {
            mspHeaderJUMBO_t *headerJumbo = (mspHeaderJUMBO_t *)&frame->header[headerLength];
            headerLength += sizeof(*headerJumbo);
            headerV1->size = JUMBO_FRAME_SIZE_LIMIT;
            headerJumbo->size = v1PayloadSize;
        } else {
            headerV1->size = v1PayloadSize;
        }

        headerV2->flags = packet->flags;
        headerV2->cmd = packet->cmd;
        headerV2->size = dataLen;

        frame->trailer[trailerLength] = crc8_dvb_s2_update(0, (uint8_t *)headerV2, sizeof(*headerV2));
        frame->trailer[trailerLength] = crc8_dvb_s2_update(
            frame->trailer[trailerLength],
            sbufPtr(&packet->buf),
            dataLen);
        trailerLength++;

        frame->trailer[trailerLength] = mspSerialChecksumBuf(
            0,
            frame->header + V1_CHECKSUM_STARTPOS,
            headerLength - V1_CHECKSUM_STARTPOS);
        frame->trailer[trailerLength] = mspSerialChecksumBuf(
            frame->trailer[trailerLength],
            sbufPtr(&packet->buf),
            dataLen);
        frame->trailer[trailerLength] = mspSerialChecksumBuf(
            frame->trailer[trailerLength],
            frame->trailer,
            trailerLength);
        trailerLength++;
    } else if (mspVersion == MSP_V2_NATIVE) {
        mspHeaderV2_t *headerV2 = (mspHeaderV2_t *)&frame->header[headerLength];
        headerLength += sizeof(*headerV2);

        headerV2->flags = packet->flags;
        headerV2->cmd = packet->cmd;
        headerV2->size = dataLen;

        frame->trailer[trailerLength] = crc8_dvb_s2_update(0, (uint8_t *)headerV2, sizeof(*headerV2));
        frame->trailer[trailerLength] = crc8_dvb_s2_update(
            frame->trailer[trailerLength],
            sbufPtr(&packet->buf),
            dataLen);
        trailerLength++;
    } else {
        return false;
    }

    frame->headerLength = headerLength;
    frame->payload = sbufPtr(&packet->buf);
    frame->payloadLength = dataLen;
    frame->trailerLength = trailerLength;
    frame->totalLength = headerLength + dataLen + trailerLength;
    return true;
}

int mspSerialFrameCopyRange(const mspEncodedFrame_t *frame, int offset, uint8_t *destination, int destinationSize)
{
    if (!frame || !destination || offset < 0 || destinationSize <= 0 || offset >= frame->totalLength) {
        return 0;
    }

    int copied = 0;
    while (copied < destinationSize && offset + copied < frame->totalLength) {
        const int position = offset + copied;
        const uint8_t *segment;
        int segmentOffset;
        int segmentRemaining;

        if (position < frame->headerLength) {
            segment = frame->header;
            segmentOffset = position;
            segmentRemaining = frame->headerLength - segmentOffset;
        } else if (position < frame->headerLength + frame->payloadLength) {
            segment = frame->payload;
            segmentOffset = position - frame->headerLength;
            segmentRemaining = frame->payloadLength - segmentOffset;
        } else {
            segment = frame->trailer;
            segmentOffset = position - frame->headerLength - frame->payloadLength;
            segmentRemaining = frame->trailerLength - segmentOffset;
        }

        const int copyLength = MIN(destinationSize - copied, segmentRemaining);
        memcpy(destination + copied, segment + segmentOffset, copyLength);
        copied += copyLength;
    }

    return copied;
}

static int mspSerialEncode(mspPort_t *msp, mspPacket_t *packet, mspVersion_e mspVersion)
{
    mspEncodedFrame_t frame;
    if (!mspSerialPrepareFrame(packet, mspVersion, &frame)) {
        return 0;
    }

    return mspSerialSendFrame(
        msp,
        frame.header,
        frame.headerLength,
        frame.payload,
        frame.payloadLength,
        frame.trailer,
        frame.trailerLength);
}

static mspPostProcessFnPtr mspSerialProcessReceivedCommandBuffer(mspPort_t *msp, mspProcessCommandFnPtr mspProcessCommandFn, uint8_t *outBuf, size_t capacity)
{
    mspPacket_t reply = {
        .buf = { .ptr = outBuf, .end = outBuf + capacity, },
        .cmd = -1,
        .flags = 0,
        .result = 0,
    };
    uint8_t *outBufHead = reply.buf.ptr;

    mspPacket_t command = {
        .buf = { .ptr = msp->inBuf, .end = msp->inBuf + msp->dataSize, },
        .cmd = msp->cmdMSP,
        .flags = msp->cmdFlags,
        .result = 0,
    };

    mspPostProcessFnPtr mspPostProcessFn = NULL;
#ifdef USE_I2C_DEVICE_ADDRESSES
    const uint32_t previousOwner = serialCurrentOwner;
    serialCurrentOwner = msp->mspVersion == MSP_V2_NATIVE ? msp->ownerEpoch : 0;
#endif
    const mspResult_e status = mspProcessCommandFn(&command, &reply, &mspPostProcessFn);
#ifdef USE_I2C_DEVICE_ADDRESSES
    serialCurrentOwner = previousOwner;
#endif

    if (status != MSP_RESULT_NO_REPLY) {
        sbufSwitchToReader(&reply.buf, outBufHead); // change streambuf direction
        mspSerialEncode(msp, &reply, msp->mspVersion);
    }

    msp->c_state = MSP_IDLE;
    return mspPostProcessFn;
}

static mspPostProcessFnPtr mspSerialProcessReceivedCommand(mspPort_t *msp, mspProcessCommandFnPtr process)
{
    uint8_t outBuf[MSP_PORT_OUTBUF_SIZE];
    return mspSerialProcessReceivedCommandBuffer(msp, process, outBuf, sizeof(outBuf));
}

mspResult_e mspSerialProcessCommand(mspPort_t *msp, mspProcessCommandFnPtr mspProcessCommandFn, mspPacket_t *reply, mspPostProcessFnPtr *mspPostProcessFn)
{
    mspPacket_t command = {
        .buf = { .ptr = msp->inBuf, .end = msp->inBuf + msp->dataSize, },
        .cmd = msp->cmdMSP,
        .flags = msp->cmdFlags,
        .result = 0,
    };

#ifdef USE_I2C_DEVICE_ADDRESSES
    const uint32_t previousOwner = serialCurrentOwner;
    serialCurrentOwner = 0;
#endif
    const mspResult_e status = mspProcessCommandFn(&command, reply, mspPostProcessFn);
#ifdef USE_I2C_DEVICE_ADDRESSES
    serialCurrentOwner = previousOwner;
#endif
    msp->c_state = MSP_IDLE;
    return status;
}

static void mspEvaluateNonMspData(mspPort_t * mspPort, uint8_t receivedChar)
{
    if (receivedChar == '#') {
        mspPort->pendingRequest = MSP_PENDING_CLI;
        return;
    }
}

static void mspProcessPendingRequest(mspPort_t * mspPort)
{
    // If no request is pending or 100ms guard time has not elapsed - do nothing
    if ((mspPort->pendingRequest == MSP_PENDING_NONE) || (millis() - mspPort->lastActivityMs < 100)) {
        return;
    }

    switch(mspPort->pendingRequest) {
        case MSP_PENDING_CLI:
            if (!cliMode) {
                // When we enter CLI mode - disable this MSP port. Don't care about preserving the port since CLI can only be exited via reboot
#ifdef USE_I2C_DEVICE_ADDRESSES
                mspI2cDeviceOwnerClosed(mspPort->ownerEpoch);
#endif
                cliEnter(mspPort->port);
                mspPort->port = NULL;
            }
            break;

        default:
            break;
    }
}

#ifdef USE_I2C_DEVICE_ADDRESSES
static void mspSerialWaitForUsbReply(serialPort_t *port)
{
    const uint32_t started = millis();
    while (serialIsConnected(port) && !usbVcpIsTransmitIdle() && (uint32_t)(millis() - started) < 100) { }
}

static bool mspSerialConnectionReady(mspPort_t *port)
{
    const uint32_t epoch = port->port->identifier == SERIAL_PORT_USB_VCP ? usbVcpConnectionEpoch() : 1;
    if (!epoch || !serialIsConnected(port->port)) {
        if (port->connectionObserved) { mspI2cDeviceOwnerClosed(port->ownerEpoch); }
        port->connectionObserved = false;
        port->c_state = MSP_IDLE;
        port->pendingRequest = MSP_PENDING_NONE;
        return false;
    }
    if (!port->connectionObserved || port->driverConnectionEpoch != epoch) {
        if (port->driverConnectionEpoch && port->port->identifier == SERIAL_PORT_USB_VCP) { usbVcpDiscardInput(); }
        serialPort_t *serial = port->port;
        resetMspPort(port, serial);
        port->connectionObserved = true;
        port->driverConnectionEpoch = epoch;
    }
    return true;
}
#endif

void mspSerialProcessOnePort(mspPort_t * const mspPort, mspEvaluateNonMspData_e evaluateNonMspData, mspProcessCommandFnPtr mspProcessCommandFn)
{
    mspPostProcessFnPtr mspPostProcessFn = NULL;
#ifdef USE_I2C_DEVICE_ADDRESSES
    if (!mspSerialConnectionReady(mspPort)) { return; }
#endif

    if (serialRxBytesWaiting(mspPort->port)) {
        // There are bytes incoming - abort pending request
        mspPort->lastActivityMs = millis();
        mspPort->pendingRequest = MSP_PENDING_NONE;

        // Process incoming bytes
        while (serialRxBytesWaiting(mspPort->port)) {
            const uint8_t c = serialRead(mspPort->port);
            const bool consumed = mspSerialProcessReceivedData(mspPort, c);

            //SD(fprintf(stderr, "[MSP]: received char: %02x (%c) state: %i\n", c, isprint(c) ? c : '.', mspPort->c_state));
            if (!consumed && evaluateNonMspData == MSP_EVALUATE_NON_MSP_DATA) {
                mspEvaluateNonMspData(mspPort, c);
            }

            if (mspPort->c_state == MSP_COMMAND_RECEIVED) {
#ifdef USE_I2C_DEVICE_ADDRESSES
                if (!mspSerialConnectionReady(mspPort) || mspPort->c_state != MSP_COMMAND_RECEIVED) { break; }
#endif
                mspPostProcessFn = mspSerialProcessReceivedCommand(mspPort, mspProcessCommandFn);
                break; // process one command at a time so as not to block.
            }
        }

        if (mspPostProcessFn) {
#ifdef USE_I2C_DEVICE_ADDRESSES
            if (mspPort->port->identifier == SERIAL_PORT_USB_VCP && mspPort->cmdMSP == MSP_REBOOT) {
                mspSerialWaitForUsbReply(mspPort->port);
            } else
#endif
            { waitForSerialPortToFinishTransmitting(mspPort->port); }
            mspPostProcessFn(mspPort->port);
        }
    }
    else {
        mspProcessPendingRequest(mspPort);
    }
}

/*
 * Process MSP commands from serial ports configured as MSP ports.
 *
 * Called periodically by the scheduler.
 */
void mspSerialProcess(mspEvaluateNonMspData_e evaluateNonMspData, mspProcessCommandFnPtr mspProcessCommandFn)
{
    for (uint8_t portIndex = 0; portIndex < MAX_MSP_PORT_COUNT; portIndex++) {
        mspPort_t * const mspPort = &mspPorts[portIndex];
        if (mspPort->port) {
            mspSerialProcessOnePort(mspPort, evaluateNonMspData, mspProcessCommandFn);
        }
    }
}

void mspSerialInit(void)
{
    memset(mspPorts, 0, sizeof(mspPorts));
    mspSerialAllocatePorts();
}

int mspSerialPushPort(uint16_t cmd, const uint8_t *data, int datalen, mspPort_t *mspPort, mspVersion_e version)
{
    uint8_t pushBuf[MSP_PORT_OUTBUF_SIZE];

    mspPacket_t push = {
        .buf = { .ptr = pushBuf, .end = ARRAYEND(pushBuf), },
        .cmd = cmd,
        .result = 0,
    };

    sbufWriteData(&push.buf, data, datalen);

    sbufSwitchToReader(&push.buf, pushBuf);

    return mspSerialEncode(mspPort, &push, version);
}

int mspSerialPushVersion(uint8_t cmd, const uint8_t *data, int datalen, mspVersion_e version)
{
    int ret = 0;

    for (int portIndex = 0; portIndex < MAX_MSP_PORT_COUNT; portIndex++) {
        mspPort_t * const mspPort = &mspPorts[portIndex];
        if (!mspPort->port) {
            continue;
        }

        // Avoid unconnected ports (only VCP for now)
        if (!serialIsConnected(mspPort->port)) {
            continue;
        }

        ret = mspSerialPushPort(cmd, data, datalen, mspPort, version);
    }
    return ret; // return the number of bytes written
}

int mspSerialPush(uint8_t cmd, const uint8_t *data, int datalen)
{
    return mspSerialPushVersion(cmd, data, datalen, MSP_V1);
}

uint32_t mspSerialTxBytesFree(serialPort_t *port)
{
   return serialTxBytesFree(port);
}

mspPort_t * mspSerialPortFind(const serialPort_t *serialPort)
{
    for (int portIndex = 0; portIndex < MAX_MSP_PORT_COUNT; portIndex++) {
        mspPort_t * mspPort = &mspPorts[portIndex];
        if (mspPort->port == serialPort) {
            return mspPort;
        }
    }
    return NULL;
}

#ifdef USE_I2C_DEVICE_ADDRESSES
static bool recoveryCli;
static char recoveryLine[96];
static unsigned recoveryLength;
static bool recoveryOverflow;
static void recoveryReboot(serialPort_t *port)
{
    mspSerialWaitForUsbReply(port);
    systemReset();
}
void mspSerialInitRecovery(void)
{
    memset(mspPorts, 0, sizeof(mspPorts));
    serialPort_t *port = openSerialPort(SERIAL_PORT_USB_VCP, FUNCTION_MSP, NULL, NULL,
        115200, MODE_RXTX, SERIAL_NOT_INVERTED);
    if (port) { resetMspPort(&mspPorts[0], port); }
}
static void recoveryCommand(serialPort_t *port)
{
    recoveryLine[recoveryLength] = 0;
    if (recoveryOverflow) { serialPrint(port, "ERROR: line too long\r\n"); }
    else if (!strcmp(recoveryLine, "reboot")) { recoveryReboot(port); }
    else if (!strcmp(recoveryLine, "help")) {
        serialPrint(port, "help | status | i2c_device list | i2c_device recover | reboot\r\n");
    } else if (!strcmp(recoveryLine, "status") || !strcmp(recoveryLine, "i2c_device list")) {
        char output[128];
        const i2cDeviceAddressState_t *s = i2cDeviceAddressState();
        snprintf(output, sizeof(output), "I2C quarantine reason=%u generation=%lu persisted=%lu recovery=%u reboot=%u\r\n",
            s->reason, (unsigned long)s->configGeneration, (unsigned long)s->persistedGeneration,
            s->recoveryPrepared, s->rebootRequired);
        serialPrint(port, output);
    } else if (!strcmp(recoveryLine, "i2c_device recover")) {
        i2cDeviceAddressDependencies_t d;
        i2cDeviceAddressError_t error;
        i2cRegistryGetDependencies(&d);
        mspI2cDeviceSessionReset();
        if (i2cDeviceAddressRecover(&d, false, i2cDeviceAddressState()->configGeneration, &error) && writeI2cRecoveryEEPROM()) {
            serialPrint(port, "Recovery persisted and verified; reboot required.\r\n");
        } else { serialPrint(port, "ERROR: recovery not verified; quarantine remains.\r\n"); }
    } else if (recoveryLength) { serialPrint(port, "ERROR: command unavailable in recovery.\r\n"); }
    recoveryLength = 0; recoveryOverflow = false;
    serialPrint(port, "# ");
}
void mspSerialRecoveryProcess(void)
{
    i2cRegistryService();
    mspPort_t *msp = &mspPorts[0];
    if (!msp->port) { return; }
    const uint32_t previousOwner = msp->ownerEpoch;
    if (!mspSerialConnectionReady(msp)) {
        recoveryCli = false; recoveryLength = 0; recoveryOverflow = false;
        return;
    }
    if (previousOwner != msp->ownerEpoch) {
        recoveryCli = false; recoveryLength = 0; recoveryOverflow = false;
    }
    // Bounded service never enters the scheduler, normal CLI, or motor service callbacks.
    for (unsigned budget = 0; budget < 64 && serialRxBytesWaiting(msp->port); budget++) {
        const uint8_t c = serialRead(msp->port);
        if (recoveryCli) {
            const uint32_t lineOwner = msp->ownerEpoch;
            if (!mspSerialConnectionReady(msp) || lineOwner != msp->ownerEpoch) {
                recoveryCli = false; recoveryLength = 0; recoveryOverflow = false; break;
            }
            if (c == 4) {
                if (!recoveryLength && !recoveryOverflow) { recoveryReboot(msp->port); }
                recoveryLength = 0; recoveryOverflow = false;
            } else if (c == '\r' || c == '\n') { recoveryCommand(msp->port); }
            else if (c == 8 || c == 127) { if (recoveryLength) { recoveryLength--; } }
            else if (c >= 32 && c < 127) {
                if (recoveryLength < sizeof(recoveryLine) - 1) { recoveryLine[recoveryLength++] = c; }
                else { recoveryOverflow = true; }
            }
        } else if (msp->c_state == MSP_IDLE && c == '#') {
            recoveryCli = true; serialPrint(msp->port, "\r\nI2C recovery; type help\r\n# ");
        } else {
            mspSerialProcessReceivedData(msp, c);
            if (msp->c_state == MSP_COMMAND_RECEIVED) {
                if (!mspSerialConnectionReady(msp) || msp->c_state != MSP_COMMAND_RECEIVED) {
                    recoveryCli = false; recoveryLength = 0; recoveryOverflow = false; break;
                }
                static uint8_t recoveryReply[176];
                mspPostProcessFnPtr post = mspSerialProcessReceivedCommandBuffer(msp, mspFcProcessRecoveryCommand,
                    recoveryReply, sizeof(recoveryReply));
                if (post) { recoveryReboot(msp->port); }
                break;
            }
        }
    }
}
#endif
