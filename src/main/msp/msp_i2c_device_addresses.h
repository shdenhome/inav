/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include "msp/msp.h"
#ifdef USE_I2C_DEVICE_ADDRESSES
mspResult_e mspI2cDeviceAddresses(mspPacket_t *cmd, mspPacket_t *reply);
void mspI2cDeviceOwnerClosed(uint32_t owner);
void mspI2cDeviceSessionReset(void);
bool i2cRegistryTransactionBusy(void);
void i2cRegistryService(void);
#endif
