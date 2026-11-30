#include "motor_controller.h"
#include "config.h"
#include "pwm_compat.h"
#include <driver/gpio.h>
#include <math.h>

namespace {
volatile int32_t counts[4] = {};
volatile uint8_t previousState[4] = {};
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
DRAM_ATTR const int8_t transitions[16] = {
    0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
float targets[4] = {}, speeds[4] = {}, integral[4] = {};
float previousError[4] = {}, previousDerivative[4] = {};
int8_t activePin[4] = {-1,-1,-1,-1};
int8_t encoderSign[4] = {}, targetSign[4] = {};
uint32_t noFeedback[4] = {}, reverseFeedback[4] = {}, directionSince[4] = {};
uint8_t fault = 0, faultWheel = 0, calibrated = 0;
int8_t calWheel = -1;
uint8_t calPhase = 0;
int32_t calForward = 0, calReverse = 0;
uint32_t calSince = 0, lastUpdate = 0;
uint8_t lastCalWheel = 0;
uint16_t calDuty = CAL_DUTY;
uint16_t closedDutyLimit[4] = {MOTOR_TEST_DUTY_LIMIT,MOTOR_TEST_DUTY_LIMIT,
                              MOTOR_TEST_DUTY_LIMIT,MOTOR_TEST_DUTY_LIMIT};
bool starting[4] = {};
uint32_t startupSince[4] = {};
bool restarting[4] = {}, startupHolding[4] = {};
uint8_t startupProgress[4] = {};
uint32_t startupLastProgress[4] = {};
float startupBaseDuty[4] = {};
uint16_t restartCount[4] = {};
int16_t appliedDuty[4] = {};
int64_t telemetryCounts[4] = {};
uint32_t telemetryElapsed = 0;
bool telemetrySkipSample = true;
MotorTelemetry telemetry = {};

void IRAM_ATTR encoderISR(void *arg) {
    const uint8_t i = static_cast<uint8_t>(reinterpret_cast<uintptr_t>(arg));
    portENTER_CRITICAL_ISR(&encoderMux);
    const uint8_t state = (gpio_get_level(static_cast<gpio_num_t>(ENCODER_A[i])) << 1) |
                         gpio_get_level(static_cast<gpio_num_t>(ENCODER_B[i]));
    counts[i] += transitions[(previousState[i] << 2) | state];
    previousState[i] = state;
    portEXIT_CRITICAL_ISR(&encoderMux);
}
void resetPID(uint8_t i) {
    integral[i] = previousError[i] = previousDerivative[i] = 0;
    noFeedback[i] = reverseFeedback[i] = 0;
    targetSign[i] = 0;
    starting[i] = false;
    restarting[i] = startupHolding[i] = false;
    startupProgress[i] = 0;
}
float startupBaseline() {
    return MOTOR_PWM_DEAD_ZONE*MOTOR_PWM_MAX/MOTOR_PID_OUTPUT_MAX;
}
void beginStartup(uint8_t i, uint32_t now, bool restart) {
    starting[i]=true; restarting[i]=restart;
    startupHolding[i]=false; startupProgress[i]=0;
    startupSince[i]=startupLastProgress[i]=now;
    // Only a same-direction restart inherits the last duty. A reversal uses
    // the initial baseline, never the previous opposite-direction output.
    startupBaseDuty[i]=restart?fabsf(appliedDuty[i]):startupBaseline();
    if (restart && restartCount[i]<65535) ++restartCount[i];
    // Do not reset noFeedback/reverseFeedback: recovery cannot mask a fault.
}
void updateTelemetry(const int32_t snapshot[4], uint32_t elapsed, uint32_t now) {
    telemetry.lastPeriodMs=elapsed;
    if (telemetrySkipSample) { telemetrySkipSample=false; return; }
    telemetryElapsed+=elapsed;
    for (uint8_t i=0;i<4;++i)
        telemetryCounts[i]+=static_cast<int64_t>(snapshot[i])*encoderSign[i];
    if (telemetryElapsed<MOTOR_TELEMETRY_WINDOW_MS) return;
    const float countsPerMeter=MOTOR_ENCODER_COUNTS_REV/(PI*MOTOR_WHEEL_DIAMETER_M);
    for (uint8_t i=0;i<4;++i) {
        telemetry.averageMps[i]=static_cast<float>(telemetryCounts[i])/
            (countsPerMeter*(telemetryElapsed/1000.0f));
        telemetryCounts[i]=0;
    }
    telemetry.windowMs=telemetryElapsed;
    telemetry.endMs=now;
    telemetry.valid=true;
    telemetryElapsed=0;
}
void stopOutputs() {
    for (uint8_t i=0; i<4; ++i) {
        if (activePin[i] >= 0) pwmDetachPin(activePin[i]);
        activePin[i] = -1;
        appliedDuty[i] = 0;
        pinMode(MOTOR_PWM_A[i], OUTPUT); digitalWrite(MOTOR_PWM_A[i], LOW);
        pinMode(MOTOR_PWM_B[i], OUTPUT); digitalWrite(MOTOR_PWM_B[i], LOW);
    }
}
void trip(uint8_t code, uint8_t i) {
    if (!fault) { fault = code; faultWheel = i+1; }
    calibrated = 0;
    motorControllerStopImmediately();
}
bool duty(uint8_t i, int value) {
    if (fault) return false;
    const int limit = calWheel==i ? calDuty : closedDutyLimit[i];
    value = constrain(value, -limit, limit);
    const int logicalDuty=value;
    if (MOTOR_INVERT[i]) value = -value;
    if (!value) {
        if (activePin[i] >= 0 && !pwmWritePin(activePin[i], i, 0)) {
            trip(1,i); return false;
        }
        appliedDuty[i]=0;
        return true;
    }
    // Same polarity as the physically verified keyboard program.
    const uint8_t desired = value > 0 ? MOTOR_PWM_B[i] : MOTOR_PWM_A[i];
    const uint8_t other = value > 0 ? MOTOR_PWM_A[i] : MOTOR_PWM_B[i];
    if (activePin[i] != desired) {
        if (activePin[i] >= 0) pwmDetachPin(activePin[i]);
        activePin[i] = -1;
        pinMode(other, OUTPUT); digitalWrite(other, LOW);
        if (!pwmAttachPin(desired,i,MOTOR_PWM_FREQUENCY_HZ,MOTOR_PWM_RESOLUTION_BITS)) {
            trip(1,i); return false;
        }
        activePin[i] = desired;
    }
    if (!pwmWritePin(desired,i,abs(value))) { trip(1,i); return false; }
    appliedDuty[i]=logicalDuty;
    return true;
}
}

void motorControllerBegin() {
    stopOutputs();
    motorControllerResetTelemetry();
    for (uint8_t i=0;i<4;++i) {
        pinMode(ENCODER_A[i],INPUT_PULLUP); pinMode(ENCODER_B[i],INPUT_PULLUP);
        previousState[i] = (digitalRead(ENCODER_A[i])<<1) | digitalRead(ENCODER_B[i]);
        attachInterruptArg(ENCODER_A[i],encoderISR,reinterpret_cast<void *>(static_cast<uintptr_t>(i)),CHANGE);
        attachInterruptArg(ENCODER_B[i],encoderISR,reinterpret_cast<void *>(static_cast<uintptr_t>(i)),CHANGE);
    }
    lastUpdate=millis();
}
void motorControllerStopImmediately() {
    if (calWheel >= 0) calibrated &= ~(1U<<calWheel);
    calWheel=-1;
    stopOutputs();
    for (uint8_t i=0;i<4;++i) { targets[i]=0; resetPID(i); }
}
bool motorControllerReady() { return !fault && calWheel<0 && calibrated==15; }
bool motorControllerCalibrating() { return calWheel>=0; }
uint8_t motorControllerFault() { return fault; }
uint8_t motorControllerFaultWheel() { return faultWheel; }
uint8_t motorControllerCalibratedMask() { return calibrated; }
float motorControllerSpeed(uint8_t i) { return i<4?speeds[i]:0; }
int8_t motorControllerEncoderSign(uint8_t i) { return i<4?encoderSign[i]:0; }
uint8_t motorControllerLastCalibrationWheel() { return lastCalWheel; }
uint16_t motorControllerLastCalibrationDuty() { return calDuty; }
int32_t motorControllerCalibrationForward() { return calForward; }
int32_t motorControllerCalibrationReverse() { return calReverse; }
uint16_t motorControllerDutyLimit(uint8_t i) { return i<4?closedDutyLimit[i]:0; }
int16_t motorControllerAppliedDuty(uint8_t i) { return i<4?appliedDuty[i]:0; }
uint8_t motorControllerRunState(uint8_t i) {
    if (i>=4 || !motorControllerReady() || fabsf(targets[i])<0.0001f) return MOTOR_STOPPED;
    return starting[i]?(restarting[i]?MOTOR_RESTART:MOTOR_STARTUP):MOTOR_CLOSED_LOOP;
}
uint16_t motorControllerRestartCount(uint8_t i) { return i<4?restartCount[i]:0; }
float motorControllerTarget(uint8_t i) { return i<4?targets[i]:0; }
void motorControllerResetTelemetry() {
    telemetry={}; telemetryElapsed=0; telemetrySkipSample=true;
    for (uint8_t i=0;i<4;++i) { telemetryCounts[i]=0; restartCount[i]=0; }
    // Discard the first partial sampling interval so data preceding TEST
    // cannot be included. Never clear the live ISR counts or PID timers here.
}
void motorControllerGetTelemetry(MotorTelemetry &result) { result=telemetry; }
bool motorControllerRestoreCalibration(const int8_t signs[4], const uint16_t limits[4]) {
    if (fault || calWheel>=0) return false;
    for (uint8_t i=0;i<4;++i) {
        if (appliedDuty[i] || targets[i]!=0 || (signs[i]!=1 && signs[i]!=-1) ||
            limits[i]<MOTOR_TEST_DUTY_LIMIT || limits[i]>MOTOR_PWM_MAX)
            return false;
    }
    motorControllerStopImmediately();
    motorControllerResetTelemetry();
    // Retain validated encoder polarity; old saved PWM ceilings do not cap drive output.
    for (uint8_t i=0;i<4;++i) { encoderSign[i]=signs[i]; closedDutyLimit[i]=MOTOR_PWM_MAX; speeds[i]=0; }
    calibrated=15;
    return true;
}
void motorControllerClearFault() {
    motorControllerStopImmediately();
    fault=faultWheel=calibrated=0;
    for (uint8_t i=0;i<4;++i) { encoderSign[i]=0; closedDutyLimit[i]=MOTOR_TEST_DUTY_LIMIT; }
    lastCalWheel=0; calForward=calReverse=0; calDuty=CAL_DUTY;
}
bool motorControllerStartCalibration(uint8_t i, uint8_t percent) {
    if (i>=4 || fault || calWheel>=0 || percent<20 || percent>CAL_MAX_PERCENT) return false;
    motorControllerStopImmediately();
    motorControllerResetTelemetry();
    calibrated &= ~(1U<<i); encoderSign[i]=0;
    portENTER_CRITICAL(&encoderMux);
    for (uint8_t j=0;j<4;++j) counts[j]=0;
    portEXIT_CRITICAL(&encoderMux);
    calWheel=i; calPhase=0; calForward=calReverse=0;
    lastCalWheel=i+1;
    calDuty=percent==50?CAL_DUTY:MOTOR_PWM_MAX*percent/100U;
    calSince=lastUpdate=millis();
    return duty(i,calDuty);
}
void motorControllerSetTargets(float a,float b,float c,float d) {
    const float values[4]={a,b,c,d};
    for (uint8_t i=0;i<4;++i)
        targets[i]=motorControllerReady() && isfinite(values[i]) ?
            values[i]:0;
}
void motorControllerUpdate() {
    const uint32_t now=millis(), elapsed=now-lastUpdate;
    if (elapsed<MOTOR_CONTROL_PERIOD_MS) return;
    lastUpdate=now;
    bool driving=calWheel>=0;
    for (uint8_t i=0;i<4;++i) driving |= fabsf(targets[i])>0.0001f;
    if (driving && elapsed>100) { trip(5,0); return; }
    int32_t snapshot[4];
    portENTER_CRITICAL(&encoderMux);
    for (uint8_t i=0;i<4;++i) { snapshot[i]=counts[i]; counts[i]=0; }
    portEXIT_CRITICAL(&encoderMux);
    const float dt=elapsed/1000.0f;
    const float countsPerMeter=MOTOR_ENCODER_COUNTS_REV/(PI*MOTOR_WHEEL_DIAMETER_M);
    for (uint8_t i=0;i<4;++i) speeds[i]=snapshot[i]*encoderSign[i]/(countsPerMeter*dt);
    updateTelemetry(snapshot,elapsed,now);
    if (fault) return;
    if (calWheel>=0) {
        const uint8_t i=calWheel;
        for (uint8_t j=0;j<4;++j) if (j!=i && abs(snapshot[j])>4) { trip(6,j); return; }
        if (calPhase==0) calForward+=snapshot[i];
        if (calPhase==2) calReverse+=snapshot[i];
        const uint32_t phaseTime=(calPhase==0 || calPhase==2)?CAL_RUN_MS:CAL_PAUSE_MS;
        if (now-calSince>=phaseTime) {
            if (!duty(i,0)) return;
            ++calPhase; calSince=now;
            if (calPhase==2) { duty(i,-static_cast<int>(calDuty)); }
            else if (calPhase==4) {
                if (abs(calForward)<8 || abs(calReverse)<8 ||
                    ((calForward>0)==(calReverse>0))) { trip(2,i); return; }
                encoderSign[i]=calForward>0?1:-1;
                // Calibration verifies polarity at bounded duty; closed-loop
                // driving may use the full PWM range after it succeeds.
                closedDutyLimit[i]=MOTOR_PWM_MAX;
                calibrated |= 1U<<i;
                calWheel=-1; stopOutputs();
            }
        }
        return;
    }
    for (uint8_t i=0;i<4;++i) {
        if (!motorControllerReady() || fabsf(targets[i])<0.0001f) {
            resetPID(i); if (!duty(i,0)) return; continue;
        }
        const int8_t sign=targets[i]>0?1:-1;
        if (sign!=targetSign[i]) {
            resetPID(i); targetSign[i]=sign; directionSince[i]=now;
            beginStartup(i,now,false);
            // Set the new direction before an early feedback/hold path can
            // return; never leave an old opposite-direction duty applied.
            if (!duty(i,sign*lroundf(startupBaseline()))) return;
        }
        const int32_t feedback=snapshot[i]*encoderSign[i];
        // Count lack of feedback from the start, including the breakaway ramp.
        // A restart must never reset this timer and mask a disconnected encoder.
        if (!snapshot[i]) noFeedback[i]+=elapsed;
        else noFeedback[i]=0;
        if (now-directionSince[i]>250 && feedback*sign<0) reverseFeedback[i]+=elapsed;
        else reverseFeedback[i]=0;
        if (noFeedback[i]>=MOTOR_STALL_MS) { trip(3,i); return; }
        if (reverseFeedback[i]>=MOTOR_REVERSE_MS) { trip(4,i); return; }
        if (!starting[i] && noFeedback[i]>=MOTOR_RESTART_ZERO_MS) {
            beginStartup(i,now,true);
        }
        // Nominal-count error preserves the 10ms tuning while making P/D
        // independent of the number of milliseconds in this sample window.
        const float dtRatio=elapsed/static_cast<float>(MOTOR_CONTROL_PERIOD_MS);
        const float error=(targets[i]-speeds[i])*countsPerMeter*
            (MOTOR_CONTROL_PERIOD_MS/1000.0f);
        if (starting[i]) {
            const int32_t progress=feedback*sign;
            // Count net progress across ticks: 1+1 is as valid as 2+0. A
            // backwards pulse cannot add evidence that the wheel has started.
            startupProgress[i]=static_cast<uint8_t>(constrain(
                static_cast<int64_t>(startupProgress[i])+progress,
                static_cast<int64_t>(0),static_cast<int64_t>(MOTOR_START_CONFIRM_COUNTS)));
            if (progress>0) {
                startupHolding[i]=true;
                startupLastProgress[i]=now;
            }
            if (startupProgress[i]>=MOTOR_START_CONFIRM_COUNTS) {
                const float seed=fmaxf(sign*appliedDuty[i],0.0f)*
                    MOTOR_PID_OUTPUT_MAX/MOTOR_PWM_MAX-MOTOR_PWM_DEAD_ZONE;
                integral[i]=sign*fmaxf(seed,0.0f);
                previousError[i]=error; previousDerivative[i]=0;
                starting[i]=restarting[i]=startupHolding[i]=false;
                // Exact duty continuity on this tick. Feedback, including
                // overspeed reduction, resumes on the next control tick.
                continue;
            }
            // Freeze at first movement instead of boosting until two pulses
            // happen to fall in one tick. A stalled confirmation may retry
            // from the held output, with the original fault timer intact.
            if (startupHolding[i]) {
                if (now-startupLastProgress[i]<MOTOR_RESTART_ZERO_MS) continue;
                beginStartup(i,now,true);
            }
            const float ramp=(closedDutyLimit[i]-startupBaseline())*
                ((now-startupSince[i])/static_cast<float>(MOTOR_START_RAMP_MS));
            const int startPwm=lroundf(fminf(startupBaseDuty[i]+ramp,closedDutyLimit[i]));
            if (!duty(i,sign*startPwm)) return;
            continue;
        }
        const float derivative=(error-previousError[i])/dtRatio;
        const float increment=MOTOR_PID_KP*(error-previousError[i])+MOTOR_PID_KI*error*dtRatio+
            MOTOR_PID_KD*(derivative-previousDerivative[i]);
        const float limit=closedDutyLimit[i]*MOTOR_PID_OUTPUT_MAX/MOTOR_PWM_MAX-MOTOR_PWM_DEAD_ZONE;
        // Coast when overspeed; do not electrically reverse to brake.
        integral[i]=sign>0?constrain(integral[i]+increment,0.0f,limit):
                           constrain(integral[i]+increment,-limit,0.0f);
        previousDerivative[i]=derivative; previousError[i]=error;
        const float amount=fabsf(integral[i]);
        const int pwm=amount>0?lroundf((amount+MOTOR_PWM_DEAD_ZONE)*MOTOR_PWM_MAX/MOTOR_PID_OUTPUT_MAX):0;
        if (!duty(i,sign*pwm)) return;
    }
}
