/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Test-only process seam: real MSP/core/codec, synthetic board config and flash. */
#define main standaloneModelTests
#include "msp_test.c"
#undef main
#include <stdlib.h>

int main(void)
{
    reset(false);
    char line[512];
    while (fgets(line, sizeof(line), stdin)) {
        char *end;
        unsigned commandId = strtoul(line, &end, 16);
        if (*end++ != ':') { return 2; }
        size_t length = strcspn(end, "\r\n");
        if (length % 2 || length / 2 > sizeof(input)) { return 3; }
        length /= 2;
        for (size_t i = 0; i < length; i++) {
            char byte[3] = {end[i * 2], end[i * 2 + 1], 0};
            input[i] = (uint8_t)strtoul(byte, NULL, 16);
        }
        mspPacket_t command = {.cmd = commandId}, reply = {0};
        sbufInit(&command.buf, input, input + length);
        sbufInit(&reply.buf, output, output + sizeof(output));
        if (mspI2cDeviceAddresses(&command, &reply) != MSP_RESULT_ACK) { puts("!"); }
        else {
            for (uint8_t *p = output; p < reply.buf.ptr; p++) printf("%02x", *p);
            puts("");
        }
        fflush(stdout);
    }
    return 0;
}
