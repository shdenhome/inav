#!/usr/bin/env python3
"""Exercise production CLI and EEPROM readback functions with typed host seams.

Functions are extracted verbatim so these tests cannot accidentally validate a
parallel implementation. This does not execute target flash hardware or UART.
"""
from pathlib import Path
import re
import subprocess
import sys

root = Path(__file__).resolve().parents[4]
support = Path(__file__).resolve().parent
tmp = Path(sys.argv[1])
cli = (root / 'src/main/fc/cli.c').read_text()
cli = cli[cli.index('static bool cliI2cUnsigned('):cli.index('\n#endif\n\nstatic void cliSave', cli.index('static bool cliI2cUnsigned('))]
source = r'''
#define main existingMspTests
#include "msp_test.c"
#undef main
#include <stdlib.h>
#include <stdarg.h>
static char printed[16384];
static size_t used;
static void cliPrintf(const char *format, ...) {
    va_list ap; va_start(ap, format);
    int n = vsnprintf(printed + used, sizeof(printed) - used, format, ap);
    va_end(ap); assert(n >= 0 && (size_t)n < sizeof(printed) - used); used += n;
}
#define cliPrint(x) cliPrintf("%s", (x))
#define cliPrintLine(x) cliPrintf("%s\n", (x))
#define cliPrintErrorLine(x) cliPrintf("ERROR: %s\n", (x))
#define cliPrintHashLine(x) cliPrintf("# %s\n", (x))
#define cliPrintLinef(...) cliPrintf(__VA_ARGS__)
'''+cli+r'''
static void command(const char *text) {
    char line[256]; assert(strlen(text) < sizeof(line)); strcpy(line, text);
    used = 0; printed[0] = 0; cliI2cDevice(line);
}
int main(void) {
    reset(false);
    command("set barometer.bmp280.main bus=2 instance=0 address=0x40");
    assert(i2cDeviceAddressPending()->count == 1 && writes == 0);
    assert(i2cDeviceAddressPending()->entries[0].address == 0x40);
    assert(strstr(printed, "save and reboot"));
    const uint32_t generation = i2cDeviceAddressState()->configGeneration;
    const char *invalid[] = {
        "set 0x0102 bus=2 instance=0 address=64",
        "set 0x0102 bus=2 instance=0 address=0x00",
        "set 0x0102 bus=2 instance=0 address=0x78",
        "set 0x0102 bus=2 instance=0 address=0x80",
        "set 0x0102 bus=2 instance=0 address=0x100",
        "set 0x0102 bus=2 instance=0 address=0x76",
        "set 0x0102 bus=2 instance=0 address=0x77",
        "set 0x0102 bus=2 instance=0 address=0x40 junk",
        "set 0x0102 bus=2 bus=2 instance=0 address=0x40",
        "set 0x0102 bus=2 address=0x40",
        "set 0x0102 bus=3 instance=0 address=0x40",
        "set 0x0102 bus=2 instance=-1 address=0x40",
        "set 0x0102 bus=2 instance=256 address=0x40",
        "set 0x9999 bus=2 instance=0 address=0x40",
        "reset all extra"
    };
    for (unsigned i=0; i<sizeof(invalid)/sizeof(invalid[0]); i++) {
        command(invalid[i]); assert(strstr(printed, "ERROR:"));
        assert(i2cDeviceAddressState()->configGeneration == generation);
        assert(i2cDeviceAddressPending()->count == 1 && i2cDeviceAddressPending()->entries[0].address == 0x40);
    }
    command("dump"); assert(strstr(printed, "i2c_device set 0x0102 bus=2 instance=0 address=0x40"));
    command("list"); assert(strstr(printed, "endpoint=0x0102") && strstr(printed, "actual=unknown"));
    armingFlags = ARMED; command("reset all"); assert(strstr(printed, "ERROR:"));
    assert(i2cDeviceAddressPending()->count == 1); armingFlags = 0;
    i2cAddressWireHeader_t h = request(3); assert(call(h, 40, NULL).status == 0);
    h = request(16); h.transactionId=123; h.total=0; assert(call(h,40,NULL).status==0);
    command("reset all"); assert(strstr(printed, "ERROR:")); assert(i2cDeviceAddressPending()->count==1);
    mspI2cDeviceSessionReset();
    command("reset 0x0102 bus=2 instance=0"); assert(i2cDeviceAddressPending()->count==0);
    command("set 0x0102 bus=2 instance=0 address=0x41"); assert(i2cDeviceAddressPending()->entries[0].address==0x41);
    command("reset all"); assert(i2cDeviceAddressPending()->count==0 && writes==0);
    puts("production CLI: set/reset/dump, malformed parameters, reserved addresses and ARM/busy atomicity passed");
    return 0;
}
'''
(tmp/'cli-test.c').write_text(source)
common=['clang','-std=c11','-D_POSIX_C_SOURCE=200809L','-Wall','-Wextra','-Werror','-g',
        '-fsanitize=address,undefined','-fno-sanitize-recover=all',
        '-DI2C_DEVICE_ADDRESS_HOST_TEST','-DUSE_I2C_DEVICE_ADDRESSES',
        '-I'+str(tmp),'-I'+str(root/'src/main'),'-I'+str(support)]
sources=['config/i2c_device_addresses.c','drivers/i2c_device_catalog.c',
         'msp/msp_i2c_device_addresses_codec.c','msp/msp_i2c_device_addresses.c','common/streambuf.c']
subprocess.run(common+[str(root/'src/main'/s) for s in sources]+[str(tmp/'cli-test.c'),'-o',str(tmp/'cli-test')],check=True)
subprocess.run([str(tmp/'cli-test')],check=True)
eeprom=(root/'src/main/config/config_eeprom.c').read_text()
start=eeprom.index('static bool eepromMatchesRAM(')
function=eeprom[start:eeprom.index('\n#endif',start)]
source=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
typedef struct __attribute__((packed)) { uint8_t format; } configHeader_t;
typedef struct __attribute__((packed)) { uint16_t size,pgn; uint8_t version,flags; uint8_t pg[]; } configRecord_t;
typedef struct __attribute__((packed)) { uint16_t terminator; } configFooter_t;
#define MAX_PROFILE_COUNT 3
static uint8_t image[128], data0[3]={1,2,3}, data1[6]={4,5,6,7,8,9};
#define __config_start image[0]
typedef struct { size_t size; bool system; unsigned id,version; uint8_t *address; } registry_t;
static registry_t registry[]={{3,true,1,2,data0},{2,false,12,4,data1}};
#define PG_FOREACH(reg) for (registry_t *reg=registry;reg<registry+2;reg++)
#define pgSize(reg) ((reg)->size)
#define pgIsSystem(reg) ((reg)->system)
#define pgN(reg) ((reg)->id)
#define pgVersion(reg) ((reg)->version)
'''+function+r'''
static size_t emit(void) {
    memset(image,0,sizeof(image)); image[0]=1; size_t cursor=1;
    PG_FOREACH(reg) {
        for (unsigned p=0;p<(pgIsSystem(reg)?1:MAX_PROFILE_COUNT);p++) {
            size_t length=sizeof(configRecord_t)+pgSize(reg);
            image[cursor]=length; image[cursor+1]=length>>8;
            image[cursor+2]=pgN(reg); image[cursor+3]=pgN(reg)>>8;
            image[cursor+4]=pgVersion(reg); image[cursor+5]=pgIsSystem(reg)?0:p+1;
            memcpy(image+cursor+6,reg->address+p*pgSize(reg),pgSize(reg)); cursor+=length;
        }
    }
    return cursor+4;
}
int main(void) {
    size_t length=emit(); assert(eepromMatchesRAM(image,length));
    for (size_t n=0;n<length;n++) assert(!eepromMatchesRAM(image,n));
    assert(!eepromMatchesRAM(image,length+1));
    for (size_t n=1;n<length-4;n++) { image[n]^=1; assert(!eepromMatchesRAM(image,length)); image[n]^=1; }
    data0[0]^=1; assert(!eepromMatchesRAM(image,length)); data0[0]^=1;
    data1[5]^=1; assert(!eepromMatchesRAM(image,length)); data1[5]^=1;
    assert(eepromMatchesRAM(image,length));
    puts("production EEPROM readback: exact desired PGs/profiles, stale data and all truncation boundaries passed");
    return 0;
}
'''
(tmp/'readback-test.c').write_text(source)
subprocess.run(common+[str(tmp/'readback-test.c'),'-o',str(tmp/'readback-test')],check=True)
subprocess.run([str(tmp/'readback-test')],check=True)

def function_from(path, signature):
    text=(root/path).read_text()
    start=text.index(signature)
    opening=text.index('{',start)
    depth=1
    end=opening+1
    while depth:
        depth += (text[end]=='{')-(text[end]=='}')
        end+=1
    return text[start:end]

bus=function_from('src/main/drivers/bus.c','static bool busDevInit_I2C(')
# Board descriptor mapping is a typed seam; address selection remains production code.
bus=bus.replace('i2cDeviceCatalogKeyForNative(', 'boardMap(')
detect=function_from('src/main/drivers/barometer/barometer_bmp280.c','static bool deviceDetect(')
source=r'''
#define main existingMspTests
#include "msp_test.c"
#undef main
typedef struct {
    unsigned busType, irqPin, devHwType, tag;
    struct { struct { unsigned i2cBus; uint8_t address; } i2c; } busdev;
} busDevice_t;
typedef busDevice_t busDeviceDescriptor_t;
#define IOGetByTag(x) (x)
static bool boardMap(unsigned hardware, unsigned tag, unsigned bus, i2cDeviceAddressEntry_t *key) {
    if (hardware!=2 || tag!=0 || bus!=2) return false;
    *key=(i2cDeviceAddressEntry_t){.endpointId=0x0102,.instance=0,.bus=2}; return true;
}
#define DETECTION_MAX_RETRY_COUNT 5
#define BMP280_CHIP_ID_REG 0xd0
#define BMP280_DEFAULT_CHIP_ID 0x58
#define BME280_DEFAULT_CHIP_ID 0x60
static unsigned reads;
static bool acknowledged;
static uint8_t chipIdentity;
static uint8_t expectedAddress;
static void delay(unsigned milliseconds) { assert(milliseconds==100); }
static bool busRead(busDevice_t *device, unsigned reg, uint8_t *value) {
    assert(device->busdev.i2c.address==expectedAddress && reg==0xd0);
    reads++; *value=chipIdentity; return acknowledged;
}
'''+bus+'\n'+detect+r'''
int main(void) {
    reset(false);
    i2cDeviceAddressRegistry_t registry={.count=1,.entries={{.endpointId=0x0102,.instance=0,.bus=2,.address=0x40}}};
    i2cDeviceAddressInspection_t inspected;
    uint8_t raw[404]; assert(i2cDeviceAddressEncode(&registry,0,raw));
    assert(i2cDeviceAddressDecode(raw,sizeof(raw),0,&inspected)); inspected.globalValid=true;
    i2cDeviceAddressTestReset(); i2cDeviceAddressBootLoad(&inspected,&dependencies);
    busDeviceDescriptor_t descriptor={.devHwType=2,.busdev.i2c={.i2cBus=1,.address=0x76}};
    busDevice_t device;
    assert(busDevInit_I2C(&device,&descriptor) && device.busdev.i2c.address==0x40);
    registry.entries[0].address=0x41;
    i2cDeviceAddressError_t error;
    assert(i2cDeviceAddressCommit(&registry,&dependencies,false,1,&error));
    assert(busDevInit_I2C(&device,&descriptor) && device.busdev.i2c.address==0x40);
    expectedAddress=0x40;
    acknowledged=false; reads=0; assert(!deviceDetect(&device) && reads==5);
    acknowledged=true; chipIdentity=0xff; reads=0; assert(!deviceDetect(&device) && reads==5);
    chipIdentity=0x58; reads=0; assert(deviceDetect(&device) && reads==1);
    chipIdentity=0x60; reads=0; assert(deviceDetect(&device) && reads==1);
    inspected=(i2cDeviceAddressInspection_t){.globalValid=false,.state=I2C_ADDR_LOAD_INVALID};
    assert(!i2cDeviceAddressPersistVerified(&inspected,false,2));
    assert(!i2cDeviceAddressCanArm());
    assert(busDevInit_I2C(&device,&descriptor) && device.busdev.i2c.address==0x40);
    reset(true); assert(!busDevInit_I2C(&device,&descriptor));
    puts("production bus/BMP detector: immutable boot address, identity/ACK rejection, no DEFAULT fallback and post-fault reinit passed");
    return 0;
}
'''
(tmp/'bus-test.c').write_text(source)
subprocess.run(common+[str(root/'src/main'/s) for s in sources]+[str(tmp/'bus-test.c'),'-o',str(tmp/'bus-test')],check=True)
subprocess.run([str(tmp/'bus-test')],check=True)
arm_source=(root/'src/main/fc/fc_core.c').read_text()
arm=arm_source[arm_source.index('void tryArm(void)'):arm_source.index('\nbool fcSetArmState(')]
source=r'''
#define main existingMspTests
#include "msp_test.c"
#undef main
#define USE_DSHOT
#define USE_PROGRAMMING_FRAMEWORK
uint32_t stateFlags;
uint32_t flightModeFlags;
static unsigned scenario, sideEffects;
static int lastDisarmReason, headFreeModeHold;
static struct { struct { int yaw; } values; } attitude;
#define DISARM_NONE 0
#define BOXTURTLE 0
#define LOGIC_CONDITION_GLOBAL_FLAG_OVERRIDE_ARMING_SAFETY 0
#define DSHOT_CMD_SPIN_DIRECTION_REVERSED 0
#define BEEPER_ARMING_GPS_FIX 1
#define BEEPER_ARMING 2
#define DECIDEGREES_TO_DEGREES(x) ((x)/10)
#define IS_RC_MODE_ACTIVE(x) ((void)(x), (scenario & 1))
#define LOGIC_CONDITION_GLOBAL_FLAG(x) ((void)(x), (scenario & 16))
static void updateArmingStatus(void) { }
static bool emergencyArmingCanOverrideArmingDisabled(void) { return scenario & 2; }
static bool areAllMotorsDshot(void) { return scenario & 4; }
static bool emergInflightRearmEnabled(void) { return scenario & 8; }
static bool emergencyArmingIsEnabled(void) { return scenario & 32; }
#undef isArmingDisabled
static bool isArmingDisabled(void) { return scenario & 64; }
static bool navigationIsBlockingArming(bool *used) { *used=false; return false; }
static bool navigationPositionEstimateIsHealthy(void) { return false; }
static void sendDShotCommand(int x) { (void)x; sideEffects++; }
static void resetLandingDetectorActiveState(void) { sideEffects++; }
static void logicConditionReset(void) { sideEffects++; }
static void programmingPidReset(void) { sideEffects++; }
static void resetHeadingHoldTarget(int x) { (void)x; sideEffects++; }
static void beeper(int x) { (void)x; sideEffects++; }
static void statsOnArm(void) { sideEffects++; }
static void beeperConfirmationBeeps(int x) { (void)x; sideEffects++; }
'''+arm+r'''
int main(void) {
    for (unsigned invalid=0; invalid<2; invalid++) {
        for (unsigned flags=0;flags<256;flags++) {
            reset(invalid); scenario=flags; sideEffects=0;
            stateFlags=MULTIROTOR; flightModeFlags=0;
            if (flags&128) armingFlags|=ARMING_DISABLED_FAILSAFE_SYSTEM;
            const bool turtle=(flags&1)&&(flags&2)&&(flags&4);
            const bool normal=(flags&8)||!(flags&64)||(flags&32)||((flags&16)&&!(flags&128));
            tryArm();
            assert(!!ARMING_FLAG(ARMED)==(!invalid&&(turtle||normal)));
            if (invalid) assert(sideEffects==0 && !FLIGHT_MODE(TURTLE_MODE));
        }
    }
    reset(true); armingFlags=ARMED; scenario=255; sideEffects=0; tryArm();
    assert(ARMING_FLAG(ARMED) && sideEffects==0);
    puts("production tryArm: 512 normal/Turtle/emergency/inflight/LC/failsafe combinations and already-armed preservation passed");
    return 0;
}
'''
(tmp/'arm-test.c').write_text(source)
subprocess.run(common+[str(root/'src/main'/s) for s in sources]+[str(tmp/'arm-test.c'),'-o',str(tmp/'arm-test')],check=True)
subprocess.run([str(tmp/'arm-test')],check=True)
profiles='\n'.join(function_from('src/main/fc/config.c','bool setConfig'+stem+'AndWriteEEPROM(') for stem in ['Profile','BatteryProfile','MixerProfile'])
source=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
static uint8_t current[3];
static bool saved;
static unsigned reloads, writes, beeps, suspended;
#define PROFILE_STUB(stem,index) \
static uint8_t getConfig##stem(void) { return current[index]; } \
static bool setConfig##stem(uint8_t value) { bool changed=current[index]!=value; current[index]=value; return changed; }
PROFILE_STUB(Profile,0)
PROFILE_STUB(MixerProfile,2)
static uint8_t getConfigBatteryProfile(void) { return current[1]; }
static bool setConfigBatteryProfile(uint8_t value) {
    bool changed = current[1] != value;
    current[1] = current[0] = value;
    return changed;
}
static bool writeEEPROM(void) { writes++; return saved; }
static void readEEPROM(void) { reloads++; }
static void suspendRxSignal(void) { suspended++; }
static void resumeRxSignal(void) { assert(suspended); suspended--; }
static void beeperConfirmationBeeps(unsigned value) { (void)value; beeps++; }
'''+profiles+r'''
int main(void) {
    bool (*setters[])(uint8_t)={setConfigProfileAndWriteEEPROM,setConfigBatteryProfileAndWriteEEPROM,setConfigMixerProfileAndWriteEEPROM};
    for (unsigned i=0;i<3;i++) {
        current[i]=0; saved=false; writes=reloads=beeps=suspended=0;
        if (i==1) { current[0]=2; }
        assert(!setters[i](1));
        assert(current[i]==0 && writes==1 && reloads==0 && beeps==0 && suspended==0);
        if (i==1) { assert(current[0]==2); }
        saved=true; assert(setters[i](1));
        assert(current[i]==1 && writes==2 && reloads==1 && beeps==1 && suspended==0);
    }
    puts("production profile-save helpers: rejected save restores selection without reload or success, successful save reloads passed");
    return 0;
}
'''
(tmp/'profiles-test.c').write_text(source)
subprocess.run(common+[str(tmp/'profiles-test.c'),'-o',str(tmp/'profiles-test')],check=True)
subprocess.run([str(tmp/'profiles-test')],check=True)

writer=function_from('src/main/config/config_eeprom.c','static bool writeSettingsToEEPROM(void)')
source=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
typedef struct __attribute__((packed)) { uint8_t format; } configHeader_t;
typedef struct __attribute__((packed)) { uint16_t size,pgn; uint8_t version,flags; uint8_t pg[]; } configRecord_t;
typedef struct __attribute__((packed)) { uint16_t terminator; } configFooter_t;
#define MAX_PROFILE_COUNT 3
#define EEPROM_CONF_VERSION 1
#define CR_CLASSICATION_SYSTEM 0
#define CR_CLASSIFICATION_MASK 3
static uint8_t image[128], data0[3], data1[6];
#define __config_start image[0]
#define __config_end image[128]
typedef struct { size_t size; bool system; unsigned id,version; uint8_t *address; } registry_t;
static registry_t registry[]={{3,true,1,2,data0},{2,false,12,4,data1}};
#define PG_FOREACH(reg) for (registry_t *reg=registry;reg<registry+2;reg++)
#define pgSize(reg) ((reg)->size)
#define pgIsSystem(reg) ((reg)->system)
#define pgN(reg) ((reg)->id)
#define pgVersion(reg) ((reg)->version)
typedef struct { bool unlocked; int err; } config_streamer_t;
static unsigned failAt, operations, finishes;
static bool unlocked;
static void config_streamer_init(config_streamer_t *stream) { memset(stream,0,sizeof(*stream)); }
static void config_streamer_start(config_streamer_t *stream, uintptr_t base, int size) { (void)base; (void)size; stream->unlocked=unlocked=true; }
static int config_streamer_write(config_streamer_t *stream, const uint8_t *data, unsigned length) {
    (void)data;(void)length; operations++; if(operations==failAt) stream->err=-1; return stream->err;
}
static int config_streamer_flush(config_streamer_t *stream) { return config_streamer_write(stream,NULL,0); }
static int config_streamer_finish(config_streamer_t *stream) { assert(stream->unlocked); stream->unlocked=unlocked=false; finishes++; return stream->err; }
static uint16_t crc16_ccitt_update(uint16_t crc, const uint8_t *data, unsigned length) { (void)data;(void)length; return crc; }
'''+writer+r'''
int main(void) {
    failAt=0; operations=finishes=0; assert(writeSettingsToEEPROM());
    unsigned total=operations; assert(finishes==1 && !unlocked);
    for (failAt=1;failAt<=total;failAt++) {
        operations=finishes=0; assert(!writeSettingsToEEPROM()); assert(finishes==1 && !unlocked);
    }
    puts("production EEPROM writer: every write/flush failure closes and relocks the streamer passed");
    return 0;
}
'''
(tmp/'writer-test.c').write_text(source)
subprocess.run(common+[str(tmp/'writer-test.c'),'-o',str(tmp/'writer-test')],check=True)
subprocess.run([str(tmp/'writer-test')],check=True)
connection=function_from('src/main/msp/msp_serial.c','static bool mspSerialConnectionReady(')
reset_port=function_from('src/main/msp/msp_serial.c','void resetMspPort(')
source=r'''
#define main existingMspTests
#include "msp_test.c"
#undef main
#define MSP_IDLE 0
#define MSP_PENDING_NONE 0
#define SERIAL_PORT_USB_VCP 20
typedef struct { unsigned identifier; bool connected; } serialPort_t;
typedef struct { serialPort_t *port; uint32_t ownerEpoch; bool connectionObserved; uint32_t driverConnectionEpoch; unsigned c_state,pendingRequest; } mspPort_t;
static uint32_t serialOwnerCounter;
static uint32_t driverEpoch=1;
static unsigned discards;
static uint32_t usbVcpConnectionEpoch(void) { return driverEpoch; }
static void usbVcpDiscardInput(void) { discards++; }
static bool serialIsConnected(serialPort_t *port) { return port->connected; }
'''+reset_port+'\n'+connection+r'''
int main(void) {
    reset(false);
    serialPort_t serial={.identifier=20,.connected=true};
    mspPort_t port={0}; resetMspPort(&port,&serial);
    assert(mspSerialConnectionReady(&port)); owner=port.ownerEpoch;
    i2cAddressWireHeader_t h=request(3); assert(call(h,40,NULL).status==0);
    h=request(16); h.transactionId=7; assert(call(h,40,NULL).status==0);
    assert(i2cRegistryTransactionBusy());
    serial.connected=false; assert(!mspSerialConnectionReady(&port));
    assert(!i2cRegistryTransactionBusy());
    uint32_t previous=port.ownerEpoch;
    serial.connected=true; assert(mspSerialConnectionReady(&port)); assert(port.ownerEpoch!=previous);
    assert(discards==1);
    owner=port.ownerEpoch; h=request(3); assert(call(h,40,NULL).status==0);
    h=request(16); h.transactionId=8; assert(call(h,40,NULL).status==0);
    previous=port.ownerEpoch;
    driverEpoch+=2; // DTR close/open occurred between scheduler polls.
    assert(mspSerialConnectionReady(&port)); assert(port.ownerEpoch!=previous && !i2cRegistryTransactionBusy());
    assert(discards==2);
    driverEpoch=0; assert(!mspSerialConnectionReady(&port));
    puts("production serial connection gate: disconnect/fast DTR reopen expires owner and staging, epoch exhaustion fails closed passed");
    return 0;
}
'''
(tmp/'connection-test.c').write_text(source)
subprocess.run(common+[str(root/'src/main'/s) for s in sources]+[str(tmp/'connection-test.c'),'-o',str(tmp/'connection-test')],check=True)
subprocess.run([str(tmp/'connection-test')],check=True)
# Exercise the compiled production dependency builder, staged setters, MSP
# command bodies and validator. The test hook runs before the validator reads
# the candidate, so final-state rollback could not pass this assertion.
config = (root / 'src/main/fc/config.c').read_text()
production = config[config.index('/* Stable selections mirror'):config.rindex('\n#endif')]
config_header = (root / 'src/main/fc/config.h').read_text()
production = re.search(r'typedef enum \{[^}]*\} features_e;', config_header)[0] + '\n' + production
for name, alias in [('barometer', 'baroSensor_e'), ('compass', 'magSensor_e'),
                    ('pitotmeter', 'pitotSensor_e'), ('rangefinder', 'rangefinderType_e')]:
    header = (root / 'src/main/sensors' / (name + '.h')).read_text()
    definition = re.search(r'typedef enum \{[^}]*\} ' + alias + ';', header)[0]
    production = definition + '\n' + production

msp = (root / 'src/main/fc/fc_msp.c').read_text()
production += '''
static mspResult_e setLegacyMsp(uint16_t command, sbuf_t *src)
{
    const unsigned dataSize = sbufBytesRemaining(src);
    switch (command) {
'''
for name, next_name in [
    ('MSP2_INAV_SET_BATTERY2_CONFIG', 'MSP_SET_MOTOR'),
    ('MSP_SET_SENSOR_CONFIG', 'MSP_SET_NAV_POSHOLD'),
    ('MSP_SET_FEATURE', 'MSP_SET_BOARD_ALIGNMENT'),
    ('MSP_SET_CURRENT_METER_CONFIG', 'MSP_SET_MIXER'),
]:
    start = msp.index('    case ' + name + ':')
    end = msp.index('    case ' + next_name + ':', start)
    production += msp[start:end]
production += '''
    default: return MSP_RESULT_ERROR;
    }
    return MSP_RESULT_ACK;
}
'''
(tmp / 'legacy_config_production.inc').write_text(production)
core_path = 'src/main/config/i2c_device_addresses.c'
core = (root / core_path).read_text()
validator = function_from(core_path, 'bool i2cDeviceAddressValidate(')
observed = validator.replace('\n{', '\n{\n    observeLegacyValidation(d);', 1)
assert observed != validator
declaration = 'extern void observeLegacyValidation(const i2cDeviceAddressDependencies_t *d);'
(tmp / 'legacy_observed_core.c').write_text(core.replace(validator, declaration + '\n' + observed, 1))
subprocess.run(common + [
    '-DUSE_ADC', '-DUSE_INA226', '-DUSE_BATTERY2_INA2XX', str(tmp / 'legacy_observed_core.c'),
    str(root / 'src/main/drivers/i2c_device_catalog.c'), str(root / 'src/main/common/streambuf.c'),
    str(support / 'legacy_config_test.c'), '-o', str(tmp / 'legacy-edit-test')
], check=True)
subprocess.run([str(tmp / 'legacy-edit-test')], check=True)
usb_path='src/main/vcp_hal/usbd_cdc_interface.c'
usb_functions='\n'.join(function_from(usb_path,signature) for signature in [
    'static int8_t CDC_Itf_Init(void)\n{', 'static int8_t CDC_Itf_DeInit(void)\n{',
    'static int8_t CDC_Itf_Control (uint8_t cmd, uint8_t* pbuf, uint16_t length)\n{',
    'uint8_t CDC_TransmitIdle(void)', 'void CDC_DiscardReceivedData(void)'])
callback=function_from('src/main/drivers/serial_usb_vcp.c','static void cdcCtrlLineStateCallback(')
wait=function_from('src/main/msp/msp_serial.c','static void mspSerialWaitForUsbReply(')
source=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#define UNUSED(x) ((void)(x))
#define USBD_OK 0
#define HAL_OK 0
#define CDC_SEND_ENCAPSULATED_COMMAND 0
#define CDC_GET_ENCAPSULATED_RESPONSE 1
#define CDC_SET_COMM_FEATURE 2
#define CDC_GET_COMM_FEATURE 3
#define CDC_CLEAR_COMM_FEATURE 4
#define CDC_SET_LINE_CODING 5
#define CDC_GET_LINE_CODING 6
#define CDC_SET_CONTROL_LINE_STATE 7
#define CDC_SEND_BREAK 8
typedef struct { uint8_t bmRequest,bRequest; uint16_t wValue,wIndex,wLength; } USBD_SetupReqTypedef;
typedef struct { uint32_t bitrate; uint8_t format,paritytype,datatype; } LINE_CODING;
static LINE_CODING LineCoding;
static void (*ctrlLineStateCb)(void *,uint16_t);
static void *ctrlLineStateCbContext;
static void (*baudRateCb)(void *,uint32_t);
static void *baudRateCbContext;
static volatile bool cdcPortOpened=true;
static volatile uint32_t cdcConnectionEpoch=1;
static int TimHandle;
static uint8_t UserTxBuffer[32],UsbRxBuffer[32];
static uint32_t AppRxPtrIn,AppRxPtrOut,UserTxBufPtrIn,UserTxBufPtrOut;
static bool packetReceiveStalled;
typedef struct { uint32_t TxState; } USBD_CDC_HandleTypeDef;
static struct { void *pClassData; } USBD_Device;
static void TIM_Config(void) { }
static int HAL_TIM_Base_Start_IT(int *handle) { (void)handle;return 0; }
static void Error_Handler(void) { assert(false); }
#define USBD_CDC_SetTxBuffer(...) ((void)0)
#define USBD_CDC_SetRxBuffer(...) ((void)0)
#define USBD_CDC_ReceivePacket(...) ((void)0)
static bool usbIsConfigured(void) { return USBD_Device.pClassData!=NULL; }
'''+callback+'\n'+usb_functions+r'''
typedef struct { bool connected; } serialPort_t;
static unsigned ticks,drainAt;
static uint32_t millis(void) { ticks++; if (ticks==drainAt) { UserTxBufPtrOut=UserTxBufPtrIn; ((USBD_CDC_HandleTypeDef *)USBD_Device.pClassData)->TxState=0; } return ticks; }
static bool serialIsConnected(serialPort_t *port) { return port->connected; }
static bool usbVcpIsTransmitIdle(void) { return CDC_TransmitIdle(); }
'''+wait+r'''
int main(void) {
    ctrlLineStateCb=cdcCtrlLineStateCallback;
    assert(CDC_Itf_Init()==0 && ctrlLineStateCb==cdcCtrlLineStateCallback);
    USBD_SetupReqTypedef request={.wValue=0};
    assert(CDC_Itf_Control(7,(uint8_t *)&request,0)==0);
    assert(!cdcPortOpened && cdcConnectionEpoch==2);
    request.wValue=3; CDC_Itf_Control(7,(uint8_t *)&request,0);
    assert(cdcPortOpened && cdcConnectionEpoch==3);
    uint8_t payload[2]={0,0}; CDC_Itf_Control(7,payload,2);
    assert(!cdcPortOpened && cdcConnectionEpoch==4);
    payload[0]=1; CDC_Itf_Control(7,payload,1); assert(cdcConnectionEpoch==4);
    CDC_Itf_Control(7,payload,2); assert(cdcPortOpened && cdcConnectionEpoch==5);
    assert(CDC_Itf_Init()==0 && ctrlLineStateCb==cdcCtrlLineStateCallback);
    CDC_Itf_DeInit(); assert(!cdcPortOpened && cdcConnectionEpoch==6);
    USBD_CDC_HandleTypeDef cdc={0}; USBD_Device.pClassData=&cdc;
    assert(CDC_TransmitIdle()); UserTxBufPtrIn=1; assert(!CDC_TransmitIdle());
    UserTxBufPtrOut=1; cdc.TxState=1; assert(!CDC_TransmitIdle());
    cdc.TxState=0; assert(CDC_TransmitIdle()); USBD_Device.pClassData=NULL; assert(!CDC_TransmitIdle());
    USBD_Device.pClassData=&cdc; AppRxPtrIn=15; AppRxPtrOut=2; packetReceiveStalled=true;
    CDC_DiscardReceivedData(); assert(AppRxPtrOut==15 && !packetReceiveStalled);
    serialPort_t port={.connected=true}; UserTxBufPtrIn=2; cdc.TxState=1;
    ticks=0;drainAt=4; mspSerialWaitForUsbReply(&port); assert(ticks==4);
    UserTxBufPtrIn=3; ticks=0;drainAt=0; mspSerialWaitForUsbReply(&port); assert(ticks<=102 && ticks>=100);
    port.connected=false;ticks=0;mspSerialWaitForUsbReply(&port);assert(ticks==1);
    puts("production HAL CDC: setup-request DTR, callback reinit/deinit, consumer RX discard and bounded queue/in-flight TX drain passed");
    return 0;
}
'''
(tmp/'usb-test.c').write_text(source)
# Buffer arguments in hardware no-op macros remain referenced in real hardware;
# force address use in the host seam too.
source=source.replace('#define USBD_CDC_SetTxBuffer(...) ((void)0)', '#define USBD_CDC_SetTxBuffer(a,b,c) ((void)(a),(void)(b),(void)(c))').replace('#define USBD_CDC_SetRxBuffer(...) ((void)0)', '#define USBD_CDC_SetRxBuffer(a,b) ((void)(a),(void)(b))')
(tmp/'usb-test.c').write_text(source)
subprocess.run(common+[str(tmp/'usb-test.c'),'-o',str(tmp/'usb-test')],check=True)
subprocess.run([str(tmp/'usb-test')],check=True)
calibration='\n'.join([
    function_from('src/main/sensors/battery.c','static const batteryMetersConfig_t *batteryMeasurementCalibration('),
    function_from('src/main/sensors/battery.c','static currentSensor_e batteryCurrentSensorType('),
    function_from('src/main/sensors/battery.c','int16_t getAmperageSample(void)'),
    function_from('src/main/sensors/battery2.c','static const battery2Config_t *battery2MeasurementCalibration('),
    function_from('src/main/sensors/battery2.c','bool isBattery2PowerAvailable(void)')])
source=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "sensors/battery_config_structs.h"
#include "drivers/i2c_device_catalog.h"
static batteryMetersConfig_t meters;
static battery2Config_t battery2;
static i2cDeviceAddressDependencies_t boot;
#define batteryMetersConfig() (&meters)
#define battery2Config() (&battery2)
bool i2cDeviceAddressHasBootSnapshot(void) { return true; }
const i2cDeviceAddressDependencies_t *i2cDeviceAddressBootDependencies(void) { return &boot; }
#define ADC_CURRENT 1
#define ADCVREF 3300
static unsigned adcGetChannel(unsigned channel) { assert(channel==1);return 100; }
static int16_t getAmperage(void) { return 0; }
static int ina226Dev;
static bool ina226Detected;
static bool ina226ReadShuntCurrent(int *device,uint32_t shunt,int16_t *value) { (void)device;(void)shunt;(void)value;return false; }
static bool isBattery2Present(void) { return true; }
'''+calibration+r'''
int main(void) {
    boot.batteryCurrentType=CURRENT_SENSOR_ADC; boot.batteryVoltageType=VOLTAGE_SENSOR_ADC;
    boot.battery2VoltageSensor=boot.battery2CurrentSensor=BATTERY2_SENSOR_I2C;
    boot.battery2VoltageEnabled=boot.battery2CurrentEnabled=true;
    meters.current.type=CURRENT_SENSOR_ADC; meters.current.scale=250; meters.voltage.type=VOLTAGE_SENSOR_ADC; meters.voltage.scale=1100;
    battery2.voltageSensor=battery2.currentSensor=BATTERY2_SENSOR_I2C;
    battery2.voltageScale=1000; battery2.currentScale=2;
    assert(batteryMeasurementCalibration()->voltage.scale==1100);
    assert(battery2MeasurementCalibration()->currentScale==2);
    int16_t original=getAmperageSample(); assert(original>0);
    meters.current.type=CURRENT_SENSOR_NONE; meters.current.scale=0; meters.current.offset=999;
    meters.voltage.type=VOLTAGE_SENSOR_INA226; meters.voltage.scale=8000;
    battery2.voltageSensor=battery2.currentSensor=BATTERY2_SENSOR_CAN;
    battery2.voltageScale=2000; battery2.currentScale=400;
    assert(getAmperageSample()==original);
    assert(batteryMeasurementCalibration()->voltage.scale==1100);
    assert(battery2MeasurementCalibration()->voltageScale==1000 && battery2MeasurementCalibration()->currentScale==2);
    assert(isBattery2PowerAvailable()); // Pending disabled flags must not hide boot power.
    boot.battery2CurrentEnabled=false; assert(!isBattery2PowerAvailable());
    meters.current.type=CURRENT_SENSOR_ADC; meters.current.offset=0; meters.current.scale=0;
    assert(getAmperageSample()==0); // No division fault even with a legacy zero coefficient.
    meters.current.scale=300; assert(getAmperageSample()>0 && getAmperageSample()!=original);
    boot.batteryCurrentType=CURRENT_SENSOR_INA226; boot.ina226Bus=1; boot.ina226Address=0x40;
    meters.current.type=CURRENT_SENSOR_INA226; meters.ina226.i2cBus=1; meters.ina226.i2cAddress=0x40; meters.ina226.shuntResistanceMicroOhm=2000;
    assert(batteryMeasurementCalibration()->ina226.shuntResistanceMicroOhm==2000);
    meters.ina226.i2cAddress=0x41; meters.ina226.shuntResistanceMicroOhm=100;
    assert(batteryMeasurementCalibration()->ina226.shuntResistanceMicroOhm==2000);
    meters.ina226.i2cAddress=0x40; meters.ina226.i2cBus=2;
    assert(batteryMeasurementCalibration()->ina226.shuntResistanceMicroOhm==2000);
    battery2.voltageSensor=battery2.currentSensor=BATTERY2_SENSOR_I2C;
    battery2.voltageEnabled=battery2.currentEnabled=1; boot.battery2CurrentEnabled=1;
    boot.ina2xxAddress=battery2.currentI2cAddress=0x45; battery2.currentScale=2;
    assert(battery2MeasurementCalibration()->currentScale==2);
    battery2.currentI2cAddress=0x44; battery2.currentScale=100;
    assert(battery2MeasurementCalibration()->currentScale==2);
    puts("production measurement calibration: pending source changes preserve boot coefficient units, unchanged-source calibration stays live, zero ADC scale safe and OSD power follows boot passed");
    return 0;
}
'''
(tmp/'calibration-test.c').write_text(source)
subprocess.run(common+['-DUSE_ADC','-DUSE_INA226',str(tmp/'calibration-test.c'),'-o',str(tmp/'calibration-test')],check=True)
subprocess.run([str(tmp/'calibration-test')],check=True)
outer=function_from('src/main/config/config_eeprom.c','bool writeConfigToEEPROM(void)')
matcher=function_from('src/main/config/config_eeprom.c','static bool eepromMatchesRAM(')
source=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "config/i2c_device_addresses.h"
#include "config/i2c_config_flash_proof.h"
#include "drivers/i2c_device_catalog.h"
#include "fc/runtime_config.h"
uint32_t armingFlags;
static uint8_t flash[1024], nextFlash[1024];
#define __config_start flash[0]
#define __config_end flash[1024]
#define EEPROM_CONF_VERSION 1
#define MAX_PROFILE_COUNT 3
static bool controlledI2cAutoWrite,explicitI2cRecoveryWrite,halSuccess;
static i2cDeviceAddressConfig_t pg;
#define i2cDeviceAddressConfigMutable() (&pg)
static i2cDeviceAddressDependencies_t dependencies;
static bool i2cRegistryTransactionBusy(void) { return false; }
static bool i2cRegistryDependenciesValid(void) { i2cDeviceAddressError_t e; return i2cDeviceAddressValidate(i2cDeviceAddressPending(),&dependencies,&e); }
static bool writeSettingsToEEPROM(void) { memcpy(flash,nextFlash,sizeof(flash));return halSuccess; }
typedef struct __attribute__((packed)) { uint8_t format; } configHeader_t;
typedef struct __attribute__((packed)) { uint16_t size,pgn; uint8_t version,flags; uint8_t pg[]; } configRecord_t;
typedef struct __attribute__((packed)) { uint16_t terminator; } configFooter_t;
typedef struct { uint8_t *address; } registry_t;
static registry_t registry={.address=pg.raw};
#define PG_FOREACH(reg) for (registry_t *reg=&registry;reg;reg=NULL)
#define pgSize(reg) ((void)(reg),404u)
#define pgIsSystem(reg) ((void)(reg),true)
#define pgN(reg) ((void)(reg),1054u)
#define pgVersion(reg) ((void)(reg),0u)
'''+matcher+'\n'+outer+r'''
static uint16_t crc16(const uint8_t *data,unsigned length) {
    uint16_t crc=0;
    for(unsigned i=0;i<length;i++) { crc^=(uint16_t)data[i]<<8;for(unsigned bit=0;bit<8;bit++) crc=(crc<<1)^((crc&0x8000)?0x1021:0); }
    return crc;
}
static size_t image(uint8_t *out,const i2cDeviceAddressRegistry_t *value) {
    memset(out,0xff,1024);out[0]=1;size_t cursor=1;
    if(value) {
        out[1]=0x9a;out[2]=1;out[3]=0x1e;out[4]=4;out[5]=0;out[6]=0;
        assert(i2cDeviceAddressEncode(value,0,out+7));cursor+=410;
    }
    out[cursor]=out[cursor+1]=0;uint16_t crc=crc16(out,cursor+2);
    out[cursor+2]=crc;out[cursor+3]=crc>>8;return cursor+4;
}
static void setup(bool legacy) {
    i2cDeviceAddressTestReset();i2cConfigFlashProofTestReset();armingFlags=0;
    dependencies=(i2cDeviceAddressDependencies_t){.targetVerified=true,.reservationsComplete=true,.bmp280AdapterApproved=true,
        .barometer=0x0102,.magnetometer=0xffff,.pitot=0xffff,.rangefinder=0xffff,.ina226Bus=1,.ina226Address=0x40,.ina2xxAddress=0x45};
    i2cDeviceAddressRegistry_t empty={0};size_t length=image(flash,legacy?NULL:&empty);
    i2cDeviceAddressInspection_t inspection;
    i2cDeviceAddressInspectEEPROM(flash,sizeof(flash),1,&inspection);
    assert(inspection.globalValid && inspection.state!=I2C_ADDR_LOAD_INVALID);
    i2cDeviceAddressBootLoad(&inspection,&dependencies);assert(i2cDeviceAddressCanArm());
    i2cConfigFlashProofSeedBoot(flash,length);
}
static void changePending(void) {
    i2cDeviceAddressRegistry_t value={.count=1,.entries={{.endpointId=0x0102,.bus=2,.address=0x40}}};
    i2cDeviceAddressError_t error;
    assert(i2cDeviceAddressCommit(&value,&dependencies,false,1,&error));
}
int main(void) {
    for(unsigned legacy=0;legacy<2;legacy++) {
        setup(legacy);memcpy(nextFlash,flash,sizeof(flash));changePending();halSuccess=false;
        assert(!writeConfigToEEPROM());assert(i2cDeviceAddressCanArm() && !i2cDeviceAddressIsRecoveryRequired());
        assert(i2cDeviceAddressState()->persistedGeneration==1);
    }
    setup(false);changePending();image(nextFlash,i2cDeviceAddressPending());halSuccess=false;
    assert(!writeConfigToEEPROM() && i2cDeviceAddressCanArm());
    assert(i2cDeviceAddressState()->persistedGeneration==1);
    halSuccess=true;assert(writeConfigToEEPROM());assert(i2cDeviceAddressState()->persistedGeneration==2);
    setup(false);changePending();
    i2cDeviceAddressRegistry_t invalid={.count=1,.entries={{.endpointId=0x0102,.bus=2,.address=0x76}}};
    image(nextFlash,&invalid);halSuccess=true;
    assert(!writeConfigToEEPROM() && !i2cDeviceAddressCanArm());
    assert(i2cDeviceAddressIsRecoveryRequired() && i2cDeviceAddressHasBootSnapshot());
    assert(i2cDeviceAddressResolve(0x0102,0,2,0x76)==0x76);
    puts("production shared persist: valid old CLEAN/ABSENT and HAL failure differ from unknown CRC-valid bad registry; exact successful persist refreshes proof passed");
    return 0;
}
'''
(tmp/'persist-test.c').write_text(source)
subprocess.run(common+['-I'+str(root/'lib/main/MAVLink'),str(root/'src/main/config/i2c_device_addresses.c'),str(root/'src/main/drivers/i2c_device_catalog.c'),str(root/'src/main/config/i2c_config_flash_proof.c'),str(tmp/'persist-test.c'),'-o',str(tmp/'persist-test')],check=True)
subprocess.run([str(tmp/'persist-test')],check=True)
# Reuse the production connection gate with text recovery dispatch; inject a
# close/open precisely when the line terminator is consumed.
prefix=(tmp/'connection-test.c').read_text().split('int main(void)')[0]
prefix=prefix.replace('typedef struct { unsigned identifier; bool connected; } serialPort_t;', 'typedef struct serialPort_s { unsigned identifier; bool connected; } serialPort_t;')
source=prefix+r'''
#define MSP_COMMAND_RECEIVED 2
static mspPort_t mspPorts[1];
static bool recoveryCli,recoveryOverflow;
static unsigned recoveryLength;
static char recoveryLine[96];
static const uint8_t *queue;
static unsigned queueLength,queuePosition,toggleAt,resets;
static unsigned serialRxBytesWaiting(serialPort_t *port) { (void)port;return queueLength-queuePosition; }
static uint8_t serialRead(serialPort_t *port) { (void)port;uint8_t c=queue[queuePosition++];if(queuePosition==toggleAt)driverEpoch+=2;return c; }
static void serialPrint(serialPort_t *port,const char *text) { (void)port;(void)text; }
static bool usbVcpIsTransmitIdle(void) { return true; }
static void systemReset(void) { resets++; }
static bool mspSerialProcessReceivedData(mspPort_t *port,uint8_t c) { (void)port;(void)c;return true; }
static mspResult_e mspFcProcessRecoveryCommand(mspPacket_t *cmd,mspPacket_t *reply,mspPostProcessFnPtr *post) { (void)cmd;(void)reply;(void)post;return MSP_RESULT_ERROR; }
static mspPostProcessFnPtr mspSerialProcessReceivedCommandBuffer(mspPort_t *port,mspProcessCommandFnPtr process,uint8_t *out,size_t length) { (void)port;(void)process;(void)out;(void)length;assert(false);return NULL; }
'''+wait+'\n'+function_from('src/main/msp/msp_serial.c','static void recoveryReboot(')+'\n'+function_from('src/main/msp/msp_serial.c','static void recoveryCommand(')+'\n'+function_from('src/main/msp/msp_serial.c','void mspSerialRecoveryProcess(void)')+r'''
static void feed(const char *text,unsigned toggle) { queue=(const uint8_t *)text;queuePosition=0;queueLength=strlen(text);toggleAt=toggle;mspSerialRecoveryProcess(); }
int main(void) {
    reset(true);
    serialPort_t serial={.identifier=20,.connected=true};resetMspPort(&mspPorts[0],&serial);
    const char *line="#i2c_device recover\r";
    feed(line,strlen(line));assert(writes==0 && !i2cDeviceAddressState()->recoveryPrepared);
    feed(line,0);assert(writes==1 && i2cDeviceAddressState()->recoveryPersisted);
    recoveryCli=false;feed("#\x04",2);assert(resets==0);
    recoveryCli=false;feed("#\x04",0);assert(resets==1);
    puts("production recovery CLI: DTR close/open at CR or Ctrl-D rejects old intent; fresh command persists and fresh reboot works passed");
    return 0;
}
'''
(tmp/'recovery-cli-test.c').write_text(source)
subprocess.run(common+[str(root/'src/main'/s) for s in sources]+[str(tmp/'recovery-cli-test.c'),'-o',str(tmp/'recovery-cli-test')],check=True)
subprocess.run([str(tmp/'recovery-cli-test')],check=True)
cli_prefix=(tmp/'cli-test.c').read_text().split('int main(void)')[0]
msp_source=(root/'src/main/fc/fc_msp.c').read_text()
start=msp_source.index('    case MSP_SET_MOTOR:')
motor_case=msp_source[start:msp_source.index('\n    case ',start+1)]
source=cli_prefix+r'''
#include "msp/msp_protocol.h"
#define MAX_SUPPORTED_MOTORS 4
#define PWM_RANGE_MIN 1000
#define PWM_RANGE_MAX 2000
static int16_t motor_disarmed[MAX_SUPPORTED_MOTORS];
#define fastA2I(x) atoi(x)
static bool isEmpty(const char *text) { return !text || !*text; }
static void cliShowParseError(void) { cliPrintErrorLine("parse"); }
static void cliShowArgumentRangeError(const char *name,int low,int high) { (void)low;(void)high;cliPrintErrorLine(name); }
'''+function_from('src/main/fc/cli.c','static void cliMotor(char *cmdline)')+r'''
static mspResult_e motorSetting(sbuf_t *src) {
    unsigned dataSize=sbufBytesRemaining(src);
    switch(MSP_SET_MOTOR) {
'''+motor_case+r'''
    }
    return MSP_RESULT_ACK;
}
int main(void) {
    reset(false);command("list");
    char line[]="0 1500";cliMotor(line);assert(motor_disarmed[0]==1500);
    uint8_t bytes[16];for(unsigned i=0;i<8;i++){bytes[2*i]=0xdc;bytes[2*i+1]=5;}
    sbuf_t input;sbufInit(&input,bytes,bytes+sizeof(bytes));
    assert(motorSetting(&input)==MSP_RESULT_ACK && motor_disarmed[0]==1500);
    i2cDeviceAddressRequireResetReboot();
    for(unsigned i=0;i<MAX_SUPPORTED_MOTORS;i++)motor_disarmed[i]=1000;
    char blocked[]="0 1800";cliMotor(blocked);assert(motor_disarmed[0]==1000);
    sbufInit(&input,bytes,bytes+sizeof(bytes));assert(motorSetting(&input)==MSP_RESULT_ERROR);
    for(unsigned i=0;i<MAX_SUPPORTED_MOTORS;i++)assert(motor_disarmed[i]==1000);
    puts("production motor-test setters: CLI and MSP reject commands after runtime reset until reboot passed");
    return 0;
}
'''
(tmp/'motor-reset-test.c').write_text(source)
subprocess.run(common+[str(root/'src/main'/s) for s in sources]+[str(tmp/'motor-reset-test.c'),'-o',str(tmp/'motor-reset-test')],check=True)
subprocess.run([str(tmp/'motor-reset-test')],check=True)
