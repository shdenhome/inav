/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <cstring>
#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "drivers/adc.h"
#include "drivers/time.h"
#include "sensors/battery.h"
static bool battery2AdcAssigned;
uint16_t adcGetChannel(uint8_t channel)
{
    switch (channel) {
    case ADC_BATTERY2: return 1365; // VB2: 1.1 V at the MCU
    case ADC_CURRENT2: return 819; // CU2: 0.66 V at the MCU
    default: return 0;
    }
}
bool adcIsFunctionAssigned(uint8_t channel)
{
    return battery2AdcAssigned && (channel == ADC_BATTERY2 || channel == ADC_CURRENT2);
}
timeMs_t millis(void) { return 0; }
}

TEST(Battery2InitTest, ReadsF765VoltageDividerAndIndependentCurrentCalibration)
{
    auto *config = battery2ConfigMutable();
    *config = {};
    config->voltageEnabled = config->currentEnabled = 1;
    config->voltageSensor = config->currentSensor = BATTERY2_SENSOR_ADC;
    config->voltageScale = 1100;
    config->currentScale = 250;
    config->currentOffset = 10;
    config->cells = 3;
    config->cellDetect = 430;
    config->cellWarning = 350;
    config->cellCritical = 330;

    battery2AdcAssigned = true;
    battery2Init();
    battery2Update(100000);
    EXPECT_TRUE(isBattery2Present());
    EXPECT_EQ(1210, getBattery2Voltage());
    EXPECT_EQ(2600, getBattery2Amperage());
    battery2AdcAssigned = false;

    battery2Update(100000);
    EXPECT_FALSE(isBattery2Present());
}

TEST(Battery2InitTest, PersistedAdcAndI2cCalibrationsRemainByteForByteUnchanged) {
    for(unsigned type:{BATTERY2_SENSOR_ADC,BATTERY2_SENSOR_I2C}) {
        for(unsigned voltageScale:{1000,2100,1234}) {
            for(unsigned currentScale:{2,100,250,65535}) {
                auto *config=battery2ConfigMutable();memset(config,0,sizeof(*config));
                config->voltageEnabled=config->currentEnabled=1;
                config->voltageSensor=config->currentSensor=type;
                config->voltageScale=voltageScale;config->currentScale=currentScale;
                config->voltageOffset=-37;config->currentOffset=19;
                config->currentI2cAddress=69;config->cells=6;
                config->cellDetect=430;config->cellWarning=350;config->cellCritical=330;
                const battery2Config_t previous=*config;
                battery2Init();
                EXPECT_EQ(memcmp(config,&previous,sizeof(previous)),0)
                    <<"type="<<type<<" voltage="<<voltageScale<<" current="<<currentScale;
                battery2Init(); // Re-initialization must preserve it too.
                EXPECT_EQ(memcmp(config,&previous,sizeof(previous)),0);
            }
        }
    }
}
