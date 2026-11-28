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

#include "platform.h"

#if !defined(SITL_BUILD) && !defined(RP2350)

#include "build/debug.h"
#include "common/log.h"
#include "common/memory.h"

#include "config/feature.h"

#include "fc/config.h"

#include "drivers/io.h"
#include "drivers/io_impl.h"
#include "drivers/timer.h"
#include "drivers/pwm_output.h"
#include "drivers/pwm_mapping.h"
#include "drivers/serial.h"
#include "drivers/serial_uart.h"

#include "sensors/rangefinder.h"

#include "io/serial.h"
#include "io/motor_srxl2.h"
#include "io/servo_sbus.h"

enum {
    MAP_TO_NONE,
    MAP_TO_MOTOR_OUTPUT,
    MAP_TO_SERVO_OUTPUT,
    MAP_TO_LED_OUTPUT
};

#define TIMER_HW_MAX 64
static uint32_t timerHardwareBaseFlags[TIMER_HW_MAX];
static bool timerHardwareBaseFlagsSaved;
static void pwmCalculateAssignmentForMotorCount(timMotorServoHardware_t *out, const uint8_t *proposedModes, uint8_t motorCount);

static pwmInitError_e pwmInitError = PWM_INIT_ERROR_NONE;

static const char * pwmInitErrorMsg[] = {
    /* PWM_INIT_ERROR_NONE */                     "No error",
    /* PWM_INIT_ERROR_TOO_MANY_MOTORS */          "Mixer defines too many motors",
    /* PWM_INIT_ERROR_TOO_MANY_SERVOS */          "Mixer defines too many servos",
    /* PWM_INIT_ERROR_NOT_ENOUGH_MOTOR_OUTPUTS */ "Not enough motor outputs/timers",
    /* PWM_INIT_ERROR_NOT_ENOUGH_SERVO_OUTPUTS */ "Not enough servo outputs/timers",
    /* PWM_INIT_ERROR_TIMER_INIT_FAILED */        "Output timer init failed",
    /* PWM_INIT_ERROR_MOTOR_PROTOCOL_CONFLICT */ "Motor protocol/timer/DMA conflict"
};

static const motorProtocolProperties_t motorProtocolProperties[] = {
    [PWM_TYPE_STANDARD]     = { .usesHwTimer = true,    .isDSHOT = false },
    [PWM_TYPE_ONESHOT125]   = { .usesHwTimer = true,    .isDSHOT = false },
    [PWM_TYPE_MULTISHOT]    = { .usesHwTimer = true,    .isDSHOT = false },
    [PWM_TYPE_BRUSHED]      = { .usesHwTimer = true,    .isDSHOT = false },
    [PWM_TYPE_DSHOT150]     = { .usesHwTimer = true,    .isDSHOT = true },
    [PWM_TYPE_DSHOT300]     = { .usesHwTimer = true,    .isDSHOT = true },
    [PWM_TYPE_DSHOT600]     = { .usesHwTimer = true,    .isDSHOT = true },
    /* Not a timer waveform at all: the ESC hangs off a UART. The entry has to be
     * here even on a target built without the protocol, because the value is
     * stored in configuration and a diff restored from a board that does have it
     * would otherwise index past the end of this array. */
    [PWM_TYPE_SRXL2]        = { .usesHwTimer = false,   .isDSHOT = false },
};

pwmInitError_e getPwmInitError(void)
{
    return pwmInitError;
}

const char * getPwmInitErrorMessage(void)
{
    return pwmInitErrorMsg[pwmInitError];
}

const motorProtocolProperties_t * getMotorProtocolProperties(motorPwmProtocolTypes_e proto)
{
    static const motorProtocolProperties_t unsupported = { false, false };
    return (unsigned)proto < ARRAYLEN(motorProtocolProperties) ? &motorProtocolProperties[proto] : &unsupported;
}

static bool checkPwmTimerConflicts(const timerHardware_t *timHw)
{
    serialPortPins_t uartPins;

#if defined(USE_UART1)
    // MSP is UART1's default next to the VCP and has always given these pins up to the outputs
    const serialPortConfig_t *uart1Config = serialFindPortConfiguration(SERIAL_PORT_USART1);
    uartGetPortPins(UARTDEV_1, &uartPins);
    if (uart1Config && (uart1Config->functionMask & ~FUNCTION_MSP) && (timHw->tag == uartPins.txPin || timHw->tag == uartPins.rxPin)) {
        return true;
    }
#endif

#if defined(USE_UART2)
    uartGetPortPins(UARTDEV_2, &uartPins);
    if (doesConfigurationUsePort(SERIAL_PORT_USART2) && (timHw->tag == uartPins.txPin || timHw->tag == uartPins.rxPin)) {
        return true;
    }
#endif

#if defined(USE_UART3)
    uartGetPortPins(UARTDEV_3, &uartPins);
    if (doesConfigurationUsePort(SERIAL_PORT_USART3) && (timHw->tag == uartPins.txPin || timHw->tag == uartPins.rxPin)) {
        return true;
    }
#endif

#if defined(USE_UART4)
    uartGetPortPins(UARTDEV_4, &uartPins);
    if (doesConfigurationUsePort(SERIAL_PORT_USART4) && (timHw->tag == uartPins.txPin || timHw->tag == uartPins.rxPin)) {
        return true;
    }
#endif

#if defined(USE_UART5)
    uartGetPortPins(UARTDEV_5, &uartPins);
    if (doesConfigurationUsePort(SERIAL_PORT_USART5) && (timHw->tag == uartPins.txPin || timHw->tag == uartPins.rxPin)) {
        return true;
    }
#endif

#if defined(USE_UART6)
    uartGetPortPins(UARTDEV_6, &uartPins);
    if (doesConfigurationUsePort(SERIAL_PORT_USART6) && (timHw->tag == uartPins.txPin || timHw->tag == uartPins.rxPin)) {
        return true;
    }
#endif

#if defined(USE_UART7)
    uartGetPortPins(UARTDEV_7, &uartPins);
    if (doesConfigurationUsePort(SERIAL_PORT_USART7) && (timHw->tag == uartPins.txPin || timHw->tag == uartPins.rxPin)) {
        return true;
    }
#endif

#if defined(USE_UART8)
    uartGetPortPins(UARTDEV_8, &uartPins);
    if (doesConfigurationUsePort(SERIAL_PORT_USART8) && (timHw->tag == uartPins.txPin || timHw->tag == uartPins.rxPin)) {
        return true;
    }
#endif

#if defined(USE_SOFTSERIAL1)
    if (featureConfigured(FEATURE_SOFTSERIAL)) {
        const timerHardware_t *ssrx = timerGetByTag(IO_TAG(SOFTSERIAL_1_RX_PIN), TIM_USE_ANY);
        const timerHardware_t *sstx = timerGetByTag(IO_TAG(SOFTSERIAL_1_TX_PIN), TIM_USE_ANY);
        if ((ssrx != NULL && ssrx->tim == timHw->tim) || (sstx != NULL && sstx->tim == timHw->tim)) {
            return true;
        }
    }
#endif

#if defined(USE_SOFTSERIAL2)
    if (featureConfigured(FEATURE_SOFTSERIAL)) {
        const timerHardware_t *ssrx = timerGetByTag(IO_TAG(SOFTSERIAL_2_RX_PIN), TIM_USE_ANY);
        const timerHardware_t *sstx = timerGetByTag(IO_TAG(SOFTSERIAL_2_TX_PIN), TIM_USE_ANY);
        if ((ssrx != NULL && ssrx->tim == timHw->tim) || (sstx != NULL && sstx->tim == timHw->tim)) {
            return true;
        }
    }
#endif

#if defined(USE_LED_STRIP)
    if (featureConfigured(FEATURE_LED_STRIP)) {
        for (int i = 0; i < timerHardwareCount; i++) {
            if (timHw->tim == timerHardware[i].tim && timerHardware[i].usageFlags & TIM_USE_LED) {
				return true;
            }
        }

        //const timerHardware_t * ledTimHw = timerGetByTag(IO_TAG(WS2811_PIN), TIM_USE_ANY);
        //if (ledTimHw != NULL && timHw->tim == ledTimHw->tim) {
        //    return true;
        //}
    }
#endif

#if defined(USE_ADC)
#if defined(ADC_CHANNEL_1_PIN)
    if (timHw->tag == IO_TAG(ADC_CHANNEL_1_PIN)) {
        return true;
    }
#endif
#if defined(ADC_CHANNEL_2_PIN)
    if (timHw->tag == IO_TAG(ADC_CHANNEL_2_PIN)) {
        return true;
    }
#endif
#if defined(ADC_CHANNEL_3_PIN)
    if (timHw->tag == IO_TAG(ADC_CHANNEL_3_PIN)) {
        return true;
    }
#endif
#if defined(ADC_CHANNEL_4_PIN)
    if (timHw->tag == IO_TAG(ADC_CHANNEL_4_PIN)) {
        return true;
    }
#endif
#if defined(ADC_CHANNEL_5_PIN)
    if (timHw->tag == IO_TAG(ADC_CHANNEL_5_PIN)) {
        return true;
    }
#endif
#if defined(ADC_CHANNEL_6_PIN)
    if (timHw->tag == IO_TAG(ADC_CHANNEL_6_PIN)) {
        return true;
    }
#endif
#endif

    return false;
}

static void timerHardwareOverride(timerHardware_t * timer, bool isCanonicalBeeperPad, bool isCanonicalLedPad) {
    switch (timerOverrides(timer2id(timer->tim))->outputMode) {
        case OUTPUT_MODE_MOTORS:
            timer->usageFlags &= ~(TIM_USE_SERVO|TIM_USE_LED|TIM_USE_BEEPER);
            timer->usageFlags |= TIM_USE_MOTOR;
            break;
        case OUTPUT_MODE_SERVOS:
            timer->usageFlags &= ~(TIM_USE_MOTOR|TIM_USE_LED|TIM_USE_BEEPER);
            timer->usageFlags |= TIM_USE_SERVO;
            break;
        case OUTPUT_MODE_LED:
            // Other channels of this timer share its period register, so they can't
            // be repurposed as motor/servo/BEEPER either. Only the first (canonical)
            // pad is the one ws2811LedStripInit() actually wires up; siblings can still
            // drive a GPIO-only PINIO (binary on/off, no PWM), since that doesn't need
            // the timer's fixed WS2811-bitrate period.
            timer->usageFlags &= ~(TIM_USE_MOTOR|TIM_USE_SERVO|TIM_USE_BEEPER|TIM_USE_LED);
            timer->usageFlags |= TIM_USE_PINIO;
            if (isCanonicalLedPad) {
                timer->usageFlags &= ~TIM_USE_PINIO;
                timer->usageFlags |= TIM_USE_LED;
            }
            break;
        case OUTPUT_MODE_PINIO:
            timer->usageFlags &= ~(TIM_USE_MOTOR|TIM_USE_SERVO|TIM_USE_LED|TIM_USE_BEEPER);
            timer->usageFlags |= TIM_USE_PINIO;
            break;
        case OUTPUT_MODE_BEEPER:
            // Other channels of this timer share its period register, so they can't
            // be repurposed as motor/servo/LED either. They can still drive a GPIO-only
            // PINIO (binary on/off, no PWM), since that doesn't need the timer's period.
            timer->usageFlags &= ~(TIM_USE_MOTOR|TIM_USE_SERVO|TIM_USE_LED|TIM_USE_BEEPER);
            timer->usageFlags |= TIM_USE_PINIO;
            if (isCanonicalBeeperPad) {
                timer->usageFlags &= ~TIM_USE_PINIO;
                timer->usageFlags |= TIM_USE_BEEPER;
            }
            break;
    }
}

bool pwmHasMotorOnTimer(timMotorServoHardware_t * timOutputs, HAL_Timer_t *tim)
{
    for (int i = 0; i < timOutputs->maxTimMotorCount; ++i) {
        if (timOutputs->timMotors[i]->tim == tim) {
            return true;
        }
    }

    return false;
}

bool pwmHasServoOnTimer(timMotorServoHardware_t * timOutputs, HAL_Timer_t *tim)
{
    for (int i = 0; i < timOutputs->maxTimServoCount; ++i) {
        if (timOutputs->timServos[i]->tim == tim) {
            return true;
        }
    }

    return false;
}

uint8_t pwmClaimTimer(HAL_Timer_t *tim, uint32_t usageFlags) {
    uint8_t changed = 0;
    for (int idx = 0; idx < timerHardwareCount; idx++) {
        timerHardware_t *timHw = &timerHardware[idx];
        if (timHw->tim == tim && timHw->usageFlags != usageFlags) {
            timHw->usageFlags = usageFlags;
            changed++;
        }
    }

    return changed;
}

static void pwmAssignOutput(timMotorServoHardware_t *timOutputs, timerHardware_t *timHw, int type)
{
    switch (type) {
        case MAP_TO_MOTOR_OUTPUT:
            timHw->usageFlags &= TIM_USE_MOTOR;
            timOutputs->timMotors[timOutputs->maxTimMotorCount++] = timHw;
            pwmClaimTimer(timHw->tim, timHw->usageFlags);
            break;
        case MAP_TO_SERVO_OUTPUT:
            timHw->usageFlags &= TIM_USE_SERVO;
            timOutputs->timServos[timOutputs->maxTimServoCount++] = timHw;
            pwmClaimTimer(timHw->tim, timHw->usageFlags);
            break;
        case MAP_TO_LED_OUTPUT:
            // Unlike motor/servo, do NOT pwmClaimTimer() here: that propagates
            // this pad's flags to every sibling pad sharing the physical timer,
            // which is correct for motor/servo (a multi-channel timer should
            // offer multiple motor/servo outputs) but wrong for LED — only this
            // one canonical pad is ever driven, and propagating TIM_USE_LED would
            // overwrite siblings' correct TIM_USE_PINIO/BEEPER (from the earlier
            // canonical-pad pass in timerHardwareOverride()) back to a false LED flag.
            timHw->usageFlags &= TIM_USE_LED;
            break;
        default:
            break;
    }
}

// Both profiles reserve the complete target range, as computeServoCount() does.
static uint8_t pwmConfiguredServoCount(void)
{
    uint8_t minServo = 255, maxServo = 0;
    bool anyServo = false;
    for (int j = 0; j < MAX_MIXER_PROFILE_COUNT; j++) {
        for (int i = 0; i < MAX_SERVO_RULES; i++) {
            if (mixerServoMixersByIndex(j)[i].rate == 0) break;
            uint8_t ch = mixerServoMixersByIndex(j)[i].targetChannel;
            if (ch < minServo) minServo = ch;
            if (ch > maxServo) maxServo = ch;
            anyServo = true;
        }
    }
    return anyServo ? (uint8_t)(1 + maxServo - minServo) : 0;

}

static void pwmBuildTimerOutputListForMotorCount(timMotorServoHardware_t *timOutputs, uint8_t motorCount)
{
    timOutputs->maxTimMotorCount = 0;
    timOutputs->maxTimServoCount = 0;

    if (!timerHardwareBaseFlagsSaved && timerHardwareCount <= TIMER_HW_MAX) {
        for (int i = 0; i < timerHardwareCount; i++) timerHardwareBaseFlags[i] = timerHardware[i].usageFlags;
        timerHardwareBaseFlagsSaved = true;
    }

    const uint8_t servoCount = pwmConfiguredServoCount();

    // Apply all timerOverrides upfront so flag state is stable for both passes
    bool beeperClaimed[HARDWARE_TIMER_DEFINITION_COUNT] = { false };
    bool ledClaimed[HARDWARE_TIMER_DEFINITION_COUNT] = { false };
    for (int idx = 0; idx < timerHardwareCount; idx++) {
        timerHardware_t *timHw = &timerHardware[idx];
        uint8_t timId = timer2id(timHw->tim);
        bool isCanonicalBeeperPad = false;
        if (timerOverrides(timId)->outputMode == OUTPUT_MODE_BEEPER && !beeperClaimed[timId]) {
            beeperClaimed[timId] = true;
            isCanonicalBeeperPad = true;
        }
        bool isCanonicalLedPad = false;
        if (timerOverrides(timId)->outputMode == OUTPUT_MODE_LED && !ledClaimed[timId]) {
            ledClaimed[timId] = true;
            isCanonicalLedPad = true;
        }
        timerHardwareOverride(timHw, isCanonicalBeeperPad, isCanonicalLedPad);
    }

    // Assign outputs in priority order: dedicated first, then auto.
    // Within each pass, array order (S1, S2, ...) is preserved.
    // Motors and servos cannot share a timer, enforced by pwmHasMotorOnTimer/pwmHasServoOnTimer.
    for (int priority = 0; priority < 2; priority++) {
        uint8_t motorIdx = timOutputs->maxTimMotorCount;

        for (int idx = 0; idx < timerHardwareCount; idx++) {
            timerHardware_t *timHw = &timerHardware[idx];
            outputMode_e mode = timerOverrides(timer2id(timHw->tim))->outputMode;
            bool isDedicated = (priority == 0);

            if (checkPwmTimerConflicts(timHw)) {
                if (priority == 0) {
                    LOG_WARNING(PWM, "Timer output %d skipped", idx);
                }
                continue;
            }

            // Motors: dedicated (OUTPUT_MODE_MOTORS) first, then auto
            if (TIM_IS_MOTOR(timHw->usageFlags) && motorIdx < motorCount
                    && !pwmHasServoOnTimer(timOutputs, timHw->tim)
                    && (isDedicated ? mode == OUTPUT_MODE_MOTORS : mode != OUTPUT_MODE_MOTORS)) {
                pwmAssignOutput(timOutputs, timHw, MAP_TO_MOTOR_OUTPUT);
                motorIdx++;
                continue;
            }

            // Servos: dedicated (OUTPUT_MODE_SERVOS) first, then auto
            if (TIM_IS_SERVO(timHw->usageFlags) && timOutputs->maxTimServoCount < servoCount
                    && !pwmHasMotorOnTimer(timOutputs, timHw->tim)
                    && (isDedicated ? mode == OUTPUT_MODE_SERVOS : mode != OUTPUT_MODE_SERVOS)) {
                pwmAssignOutput(timOutputs, timHw, MAP_TO_SERVO_OUTPUT);
                continue;
            }

            // LEDs: only on the auto pass, and only if timer is uncontested
            if (!isDedicated && TIM_IS_LED(timHw->usageFlags)
                    && !pwmHasMotorOnTimer(timOutputs, timHw->tim)
                    && !pwmHasServoOnTimer(timOutputs, timHw->tim)) {
                pwmAssignOutput(timOutputs, timHw, MAP_TO_LED_OUTPUT);
            }
        }
    }
}

void pwmBuildTimerOutputList(timMotorServoHardware_t *timOutputs)
{
    pwmBuildTimerOutputListForMotorCount(timOutputs, getMotorCount());
}

// The runtime count deliberately never changes during a VTOL transition. Candidate
// configuration validation instead reads the union of the pending mixer profiles.
static uint8_t pwmConfiguredMotorCount(void)
{
    uint8_t count = 0;
    for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        bool used = false;
        for (int j = 0; j < MAX_MIXER_PROFILE_COUNT; j++) {
            used |= mixerMotorMixersByIndex(j)[i].throttle != 0.0f;
        }
        if (!used) break;
        count++;
    }
    return count;
}

static bool motorsUseHardwareTimers(void)
{
    return getMotorProtocolProperties(motorConfig()->motorPwmProtocol)->usesHwTimer;
}

static bool servosUseHardwareTimers(void)
{
    return servoConfig()->servo_protocol == SERVO_TYPE_PWM ||
        servoConfig()->servo_protocol == SERVO_TYPE_SBUS_PWM;
}

static bool pwmServoCapacityValid(const timMotorServoHardware_t *outputs, unsigned required)
{
    if (!servosUseHardwareTimers()) return true;
    if (required > MAX_SERVOS) return false;
    unsigned available = outputs->maxTimServoCount;
    if (servoConfig()->servo_protocol == SERVO_TYPE_SBUS_PWM) available = MAX(available, (unsigned)SERVO_SBUS_MAX_SERVOS);
    return required <= available;
}

// Capabilities are conservative: all output pads of a group must support DMA.
// Dynamic reservations and cross-group collisions are checked by the driver at init.
uint16_t pwmTimerMotorProtocolMask(uint8_t timerIndex)
{
    bool found = false;
#if defined(USE_DSHOT) && !defined(BRUSHED_MOTORS)
    bool dmaCapable = true;
#endif
    for (int i = 0; i < timerHardwareCount; i++) {
        if (timer2id(timerHardware[i].tim) != timerIndex) continue;
        found = true;
#if defined(USE_DSHOT) && !defined(BRUSHED_MOTORS)
        if (!dmaGetByTag(timerHardware[i].dmaTag)) dmaCapable = false;
#endif
    }
    if (!found) return 0;
#ifdef BRUSHED_MOTORS
    return 0; // inherited compile-time brushed protocol only
#else
    uint16_t mask = 1 << PWM_TYPE_STANDARD;
#if defined(USE_DSHOT) && !defined(BRUSHED_MOTORS)
    if (dmaCapable) mask |= (1 << PWM_TYPE_DSHOT150) | (1 << PWM_TYPE_DSHOT300) | (1 << PWM_TYPE_DSHOT600);
#endif
    return mask;
#endif
}

void pwmGetOutputCapacity(pwmOutputCapacity_t *capacity, const uint8_t *proposedModes)
{
    timMotorServoHardware_t outputs = {0};
    capacity->motorsRequired = pwmConfiguredMotorCount();
    capacity->servosRequired = pwmConfiguredServoCount();
    pwmCalculateAssignmentForMotorCount(&outputs, proposedModes, capacity->motorsRequired);
    capacity->motorsAvailable = motorsUseHardwareTimers() ? outputs.maxTimMotorCount : capacity->motorsRequired;
    capacity->servosAvailable = outputs.maxTimServoCount;
    unsigned limit = servosUseHardwareTimers() ? outputs.maxTimServoCount : MAX_SERVOS;
    if (servoConfig()->servo_protocol == SERVO_TYPE_SBUS_PWM) limit = MAX(limit, (unsigned)SERVO_SBUS_MAX_SERVOS);
    capacity->servoCapacity = MIN(limit, (unsigned)MAX_SERVOS);
}

bool pwmTimerMotorProtocolsValidate(const uint8_t *protocols)
{
    if (!protocols || timerHardwareCount > TIMER_HW_MAX) return false;
    bool anyOverride = false;
    for (unsigned i = 0; i < HARDWARE_TIMER_DEFINITION_COUNT; i++) {
        if (protocols[i] == TIMER_MOTOR_PROTOCOL_DEFAULT) continue;
        anyOverride = true;
        if (protocols[i] >= 16 || !(pwmTimerMotorProtocolMask(i) & (1 << protocols[i]))) return false;
    }
    // A UART-only legacy configuration does not use per-timer motor routing.
    if (!motorsUseHardwareTimers()) return !anyOverride;
    if (motorConfig()->motorPwmProtocol > PWM_TYPE_SRXL2) return false;

    const uint8_t motorCount = pwmConfiguredMotorCount();
    if (motorCount > MAX_MOTORS) return false;
    timMotorServoHardware_t outputs = {0};
    uint8_t modes[HARDWARE_TIMER_DEFINITION_COUNT];
    for (unsigned i = 0; i < HARDWARE_TIMER_DEFINITION_COUNT; i++) modes[i] = timerOverrides(i)->outputMode;
    pwmCalculateAssignmentForMotorCount(&outputs, modes, motorCount);
    if (motorCount > outputs.maxTimMotorCount || !pwmServoCapacityValid(&outputs, pwmConfiguredServoCount())) return false;
    if (!anyOverride) return true; // retain uniform legacy protocol support after capacity checks
    int first = -1;
    int dshot = -1;
    bool hasAnalog = false;
    bool mixed = false;
    for (int i = 0; i < motorCount; i++) {
        const timerHardware_t *hw = outputs.timMotors[i];
        const uint8_t override = protocols[timer2id(hw->tim)];
        const uint8_t protocol = override == TIMER_MOTOR_PROTOCOL_DEFAULT ? motorConfig()->motorPwmProtocol : override;
        if (first < 0) first = protocol;
        mixed |= first != protocol;
        if (getMotorProtocolProperties(protocol)->isDSHOT) {
#ifndef USE_DSHOT
            return false;
#else
            if (dshot >= 0 && dshot != protocol) return false;
            dshot = protocol;
            if (!(pwmTimerMotorProtocolMask(timer2id(hw->tim)) & (1 << protocol))) return false;
#endif
        } else {
            hasAnalog = true;
            if (mixed && protocol != PWM_TYPE_STANDARD) return false;
        }
    }
    if (mixed) {
        // Only STANDARD plus a single DShot speed is a V1 combination.
        if (dshot < 0 || !hasAnalog || featureConfigured(FEATURE_REVERSIBLE_MOTORS)) return false;
        for (int i = 0; i < motorCount; i++) {
            uint8_t protocol = protocols[timer2id(outputs.timMotors[i]->tim)];
            if (protocol == TIMER_MOTOR_PROTOCOL_DEFAULT) protocol = motorConfig()->motorPwmProtocol;
            if (protocol != PWM_TYPE_STANDARD && !getMotorProtocolProperties(protocol)->isDSHOT) return false;
        }
    }
    return true;
}

static void pwmInitMotors(timMotorServoHardware_t * timOutputs)
{
    const int motorCount = getMotorCount();

    // Check if too many motors
    if (motorCount > MAX_MOTORS) {
        pwmInitError = PWM_INIT_ERROR_TOO_MANY_MOTORS;
        LOG_ERROR(PWM, "Too many motors. Mixer requested %d, max %d", motorCount, MAX_MOTORS);
        return;
    }

    // Preserve a precise servo-capacity error before generic protocol validation.
    if (!pwmServoCapacityValid(timOutputs, getServoCount())) {
        pwmInitError = PWM_INIT_ERROR_NOT_ENOUGH_SERVO_OUTPUTS;
        return;
    }

    uint8_t protocols[HARDWARE_TIMER_DEFINITION_COUNT];
    for (unsigned i = 0; i < HARDWARE_TIMER_DEFINITION_COUNT; i++) protocols[i] = timerMotorProtocols(i)->protocol;
    if (!pwmTimerMotorProtocolsValidate(protocols)) {
        pwmInitError = PWM_INIT_ERROR_MOTOR_PROTOCOL_CONFLICT;
        return;
    }

    // Do the pre-configuration. For motors w/o hardware timers this should be sufficient
    pwmMotorPreconfigure();

#ifdef USE_MOTOR_SRXL2
    /*
     * SRXL2 carries one ESC per port, so the mixer's motor count has to be met by
     * that many assigned ports. A motor with no port has nowhere to send its
     * command and no timer output to fall back on, and dropping it silently would
     * mean arming a twin that can only drive one side.
     */
    if (motorConfig()->motorPwmProtocol == PWM_TYPE_SRXL2 && srxl2MotorCount() < motorCount) {
        pwmInitError = PWM_INIT_ERROR_NOT_ENOUGH_MOTOR_OUTPUTS;
        LOG_ERROR(PWM, "Not enough SRXL2 ports. Mixer requested %d, ports %d", motorCount, srxl2MotorCount());
        return;
    }
#endif

    // Now if we need to configure individual motor outputs - do that
    if (!motorsUseHardwareTimers()) {
        LOG_INFO(PWM, "Skipped timer init for motors");
        return;
    }

    // If mixer requests more motors than we have timer outputs - throw an error
    if (motorCount > timOutputs->maxTimMotorCount) {
        pwmInitError = PWM_INIT_ERROR_NOT_ENOUGH_MOTOR_OUTPUTS;
        LOG_ERROR(PWM, "Not enough motor outputs. Mixer requested %d, outputs %d", motorCount, timOutputs->maxTimMotorCount);
        return;
    }

    // Finally initialize individual motor outputs
    for (int idx = 0; idx < motorCount; idx++) {
        const timerHardware_t *timHw = timOutputs->timMotors[idx];
        if (!pwmMotorConfig(timHw, idx, feature(FEATURE_PWM_OUTPUT_ENABLE))) {
            pwmInitError = PWM_INIT_ERROR_TIMER_INIT_FAILED;
            LOG_ERROR(PWM, "Timer allocation failed for motor %d", idx);
            return;
        }
    }
}

static void pwmInitServos(timMotorServoHardware_t * timOutputs)
{
    const int servoCount = getServoCount();

    if (!isMixerUsingServos()) {
        LOG_INFO(PWM, "Mixer does not use servos");
        return;
    }

    // Check if too many servos
    if (servoCount > MAX_SERVOS) {
        pwmInitError = PWM_INIT_ERROR_TOO_MANY_SERVOS;
        LOG_ERROR(PWM, "Too many servos. Mixer requested %d, max %d", servoCount, MAX_SERVOS);
        return;
    }

    // Do the pre-configuration. This should configure non-timer PWM drivers
    pwmServoPreconfigure();

    // Check if we need to init timer output for servos
    if (!servosUseHardwareTimers()) {
        // External PWM servo driver
        LOG_INFO(PWM, "Skipped timer init for servos - using external servo driver");
        return;
    }


    // If mixer requests more servos than we have timer outputs - throw an error
    uint16_t maxServos = timOutputs->maxTimServoCount;
    if (servoConfig()->servo_protocol == SERVO_TYPE_SBUS_PWM) {
        maxServos = MAX(SERVO_SBUS_MAX_SERVOS, timOutputs->maxTimServoCount);
    }

    if (servoCount > maxServos) {
        pwmInitError = PWM_INIT_ERROR_NOT_ENOUGH_SERVO_OUTPUTS;
        LOG_ERROR(PWM, "Too many servos. Mixer requested %d, timer outputs %d", servoCount, timOutputs->maxTimServoCount);
        return;
    }

    // Configure individual servo outputs
    for (int idx = 0; idx < MIN(servoCount, timOutputs->maxTimServoCount); idx++) {
        const timerHardware_t *timHw = timOutputs->timServos[idx];

        if (!pwmServoConfig(timHw, idx, servoConfig()->servoPwmRate, servoConfig()->servoCenterPulse, feature(FEATURE_PWM_OUTPUT_ENABLE))) {
            pwmInitError = PWM_INIT_ERROR_TIMER_INIT_FAILED;
            LOG_ERROR(PWM, "Timer allocation failed for servo %d", idx);
            return;
        }
    }
}


static timMotorServoHardware_t timOutputsStatic;

bool pwmMotorAndServoInit(void)
{
    pwmBuildTimerOutputList(&timOutputsStatic);
    pwmInitMotors(&timOutputsStatic);
    if (pwmInitError == PWM_INIT_ERROR_NONE) pwmInitServos(&timOutputsStatic);
    if (pwmInitError != PWM_INIT_ERROR_NONE) {
        pwmShutdownPulsesForAllMotors(MIN(getMotorCount(), MAX_MOTORS));
        pwmDisableMotors();
    }
    return (pwmInitError == PWM_INIT_ERROR_NONE);
}

const timMotorServoHardware_t *pwmGetOutputAssignment(void)
{
    return &timOutputsStatic;
}

// Upper bound for timerHardware[] size across all supported targets.
// timerHardwareCount is a runtime value; this constant prevents a VLA on the MSP
// task stack. Targets with 22+ entries (e.g. OMNIBUSF4) need more than MAX_PWM_OUTPUTS.
// Simulate pwmBuildTimerOutputList() with proposed overrides without modifying live state.
// IMPORTANT: Must only be called from the main loop / MSP task — not ISR-safe.
// timerHardware[].usageFlags are modified in-place during the simulation; this function
// saves and restores them so hardware state is identical on exit.
static void pwmCalculateAssignmentForMotorCount(timMotorServoHardware_t *out, const uint8_t *proposedModes, uint8_t motorCount)
{
    if (timerHardwareCount > TIMER_HW_MAX) {
        return; // Safety guard: target exceeds the buffer — increase TIMER_HW_MAX
    }

    // Snapshot timerHardware flags — pwmBuildTimerOutputList() modifies them in-place
    // via timerHardwareOverride() and pwmClaimTimer().
    uint32_t savedFlags[TIMER_HW_MAX];
    for (int i = 0; i < timerHardwareCount; i++) {
        savedFlags[i] = timerHardware[i].usageFlags;
        if (timerHardwareBaseFlagsSaved) timerHardware[i].usageFlags = timerHardwareBaseFlags[i];
    }

    // Snapshot timerOverrides config so the proposed values can be applied temporarily.
    uint8_t savedModes[HARDWARE_TIMER_DEFINITION_COUNT];
    for (int i = 0; i < HARDWARE_TIMER_DEFINITION_COUNT; i++) {
        savedModes[i] = timerOverrides(i)->outputMode;
    }

    for (int i = 0; i < HARDWARE_TIMER_DEFINITION_COUNT; i++) {
        timerOverridesMutable(i)->outputMode = proposedModes[i];
    }

    pwmBuildTimerOutputListForMotorCount(out, motorCount);

    for (int i = 0; i < HARDWARE_TIMER_DEFINITION_COUNT; i++) {
        timerOverridesMutable(i)->outputMode = savedModes[i];
    }
    for (int i = 0; i < timerHardwareCount; i++) {
        timerHardware[i].usageFlags = savedFlags[i];
    }
}

void pwmCalculateAssignment(timMotorServoHardware_t *out, const uint8_t *proposedModes)
{
    pwmCalculateAssignmentForMotorCount(out, proposedModes, getMotorCount());
}

#endif
