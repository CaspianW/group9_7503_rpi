#include "command_interface.h"
#include <Arduino.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "motor_controller.h"
#include "chassis_controller.h"
#include "lifter_controller.h"
#include "calibration_store.h"

namespace {
HardwareSerial controlUart(2);
Stream *port = nullptr;
char rx[96], tx[2048];
size_t used=0, head=0, tail=0;
bool discard=false, wasCalibrating=false;
uint8_t reportedFault=0;
uint32_t lastByte=0;
bool testActive=false;
float testVx=0, testVy=0, testWz=0;
uint32_t testStart=0, testDuration=0, testRefresh=0, testWindowEnd=0;
bool testHaveReport=false;

void sendLine(const char *s) {
    const size_t n=strlen(s);
    const size_t freeSpace=(tail+sizeof(tx)-head-1)%sizeof(tx);
    if (freeSpace<n+2) return; // Drop telemetry, never block motor control.
    for (size_t i=0;i<n;++i) { tx[head]=s[i]; head=(head+1)%sizeof(tx); }
    tx[head]='\r'; head=(head+1)%sizeof(tx);
    tx[head]='\n'; head=(head+1)%sizeof(tx);
}
void flushTx() {
    if (head==tail) return;
    if (CONTROL_USE_USB_CDC && !Serial) { tail=head; return; }
    int space=CONTROL_USE_USB_CDC?Serial.availableForWrite():controlUart.availableForWrite();
    if (space<=0) return;
    size_t n=head>tail?head-tail:sizeof(tx)-tail;
    if (n>64) n=64;
    if (n>static_cast<size_t>(space)) n=space;
    const size_t sent=port->write(reinterpret_cast<const uint8_t *>(tx+tail),n);
    tail=(tail+sent)%sizeof(tx);
}
void stopAll() {
    testActive=false;
    chassisControllerSetEnabled(false);
    lifterControllerEmergencyHold();
}
void wheelDiagnostics(bool test, const MotorTelemetry &sample) {
    char text[120];
    const char *prefix=test?"TEST":"MOTOR";
    snprintf(text,sizeof(text),"%s_AVG,%lu,%.4f,%.4f,%.4f,%.4f",prefix,
        static_cast<unsigned long>(sample.valid?sample.windowMs:0),
        sample.averageMps[0],sample.averageMps[1],sample.averageMps[2],sample.averageMps[3]);
    sendLine(text);
    snprintf(text,sizeof(text),"%s_START,%u,%u,%u,%u",prefix,
        motorControllerRunState(0),motorControllerRunState(1),
        motorControllerRunState(2),motorControllerRunState(3));
    sendLine(text);
    snprintf(text,sizeof(text),"%s_RESTARTS,%u,%u,%u,%u",prefix,
        motorControllerRestartCount(0),motorControllerRestartCount(1),
        motorControllerRestartCount(2),motorControllerRestartCount(3));
    sendLine(text);
    snprintf(text,sizeof(text),"%s_TARGET,%.4f,%.4f,%.4f,%.4f",prefix,
        motorControllerTarget(0),motorControllerTarget(1),
        motorControllerTarget(2),motorControllerTarget(3));
    sendLine(text);
    if (test) {
        snprintf(text,sizeof(text),"TEST_SAMPLE,%lu,%lu",
            static_cast<unsigned long>(sample.endMs-testStart),
            static_cast<unsigned long>(sample.lastPeriodMs));
    } else {
        // Age identifies stale last-completed averages immediately after STOP.
        snprintf(text,sizeof(text),"MOTOR_SAMPLE,%lu,%lu",
            static_cast<unsigned long>(sample.lastPeriodMs),
            static_cast<unsigned long>(sample.valid?millis()-sample.endMs:0));
    }
    sendLine(text);
}
void status() {
    char text[200];
    snprintf(text,sizeof(text),"STATUS,%d,%d,%u,%u,%.1f",
        chassisControllerIsEnabled(),chassisControllerIsSafetyInhibited(),
        lifterControllerGetStatus(),lifterControllerGetFault(),lifterControllerGetAngleDeg());
    sendLine(text);
    snprintf(text,sizeof(text),"MOTOR,%u,%u,%u,%d,%d,%d,%d,%d,%.4f,%.4f,%.4f,%.4f",
        motorControllerFault(),motorControllerFaultWheel(),motorControllerCalibratedMask(),
        motorControllerCalibrating(),motorControllerEncoderSign(0),motorControllerEncoderSign(1),
        motorControllerEncoderSign(2),motorControllerEncoderSign(3),
        motorControllerSpeed(0),motorControllerSpeed(1),motorControllerSpeed(2),motorControllerSpeed(3));
    sendLine(text);
    snprintf(text,sizeof(text),"CAL_RESULT,%u,%u,%ld,%ld",
        motorControllerLastCalibrationWheel(),motorControllerLastCalibrationDuty(),
        static_cast<long>(motorControllerCalibrationForward()),
        static_cast<long>(motorControllerCalibrationReverse()));
    sendLine(text);
    snprintf(text,sizeof(text),"PWM_LIMIT,%u,%u,%u,%u",
        motorControllerDutyLimit(0),motorControllerDutyLimit(1),
        motorControllerDutyLimit(2),motorControllerDutyLimit(3));
    sendLine(text);
    snprintf(text,sizeof(text),"PWM_APPLIED,%d,%d,%d,%d",
        motorControllerAppliedDuty(0),motorControllerAppliedDuty(1),
        motorControllerAppliedDuty(2),motorControllerAppliedDuty(3));
    sendLine(text);
    snprintf(text,sizeof(text),"CAL_STORAGE,%s",calibrationStoreStatus());
    sendLine(text);
    MotorTelemetry sample;
    motorControllerGetTelemetry(sample);
    wheelDiagnostics(false,sample);
}
void updateTest() {
    if (!testActive) return;
    const uint32_t now=millis();
    if (now-testStart>=testDuration) {
        stopAll(); sendLine("EVENT,TEST_DONE"); status(); return;
    }
    if (!chassisControllerIsEnabled() || !motorControllerReady() ||
        chassisControllerIsSafetyInhibited() || now-testRefresh>100 ||
        (CONTROL_USE_USB_CDC && !Serial)) {
        stopAll(); sendLine("EVENT,TEST_ABORTED"); return;
    }
    if (now-testRefresh>=50) {
        testRefresh=now;
        if (!chassisControllerSetCommand(testVx,testVy,testWz)) {
            stopAll(); sendLine("EVENT,TEST_ABORTED"); return;
        }
    }
    MotorTelemetry sample;
    motorControllerGetTelemetry(sample);
    // Report each freshly completed 200ms counting window once. This also
    // avoids printing old/partial averages at the first TEST report deadline.
    if (sample.valid && (!testHaveReport || sample.endMs!=testWindowEnd)) {
        testHaveReport=true; testWindowEnd=sample.endMs;
        char text[100];
        snprintf(text,sizeof(text),"TEST_WHEELS,%.4f,%.4f,%.4f,%.4f",
            motorControllerSpeed(0),motorControllerSpeed(1),motorControllerSpeed(2),motorControllerSpeed(3));
        sendLine(text);
        wheelDiagnostics(true,sample);
        snprintf(text,sizeof(text),"TEST_PWM,%d,%d,%d,%d",
            motorControllerAppliedDuty(0),motorControllerAppliedDuty(1),
            motorControllerAppliedDuty(2),motorControllerAppliedDuty(3));
        sendLine(text);
    }
}
bool number(const char *s,float &value) {
    if (!*s) return false;
    errno=0; char *end=nullptr;
    value=strtof(s,&end);
    return !errno && end!=s && *end=='\0' && isfinite(value);
}
void process(char *line) {
    // Preserve empty fields: strtok would silently skip consecutive commas.
    char *args[6]={line}; size_t n=1;
    for (char *p=line;*p;++p) {
        if (*p==',') {
            *p='\0';
            if (n==6) { stopAll(); sendLine("ERR,FORMAT"); return; }
            args[n++]=p+1;
        }
    }
    const char *cmd=args[0];
    if (!strcmp(cmd,"A")) {
        unsigned angle=0;
        if (n!=2 || !*args[1]) { sendLine("ERR,A_RANGE"); return; }
        for (const char *digit=args[1]; *digit; ++digit) {
            if (*digit<'0' || *digit>'9') { sendLine("ERR,A_RANGE"); return; }
            angle=angle*10+(*digit-'0');
            if (angle>LIFTER_LOWERED_ANGLE_DEG) { sendLine("ERR,A_RANGE"); return; }
        }
        if (angle<LIFTER_RAISED_ANGLE_DEG) { sendLine("ERR,A_RANGE"); return; }
        if (testActive) stopAll();
        if (motorControllerCalibrating()) { sendLine("ERR,CAL_ACTIVE"); return; }
        sendLine(lifterControllerSetAngle(angle)?"OK,A":"ERR,A_STATE"); return;
    }
    for (size_t i=0;i<n;++i) if (!*args[i]) { stopAll(); sendLine("ERR,EMPTY_FIELD"); return; }
    if (!strcmp(cmd,"STOP") && n==1) {
        stopAll(); sendLine("OK,STOP"); return;
    }
    if (!strcmp(cmd,"PING") && n==1) { sendLine("PONG"); return; }
    if (!strcmp(cmd,"STATUS") && n==1) { status(); return; }
    if (!strcmp(cmd,"SAVE_CAL") && n==1) {
        sendLine(calibrationStoreSave()?"OK,SAVE_CAL":"ERR,SAVE_CAL_STATE_OR_FLASH");
        return;
    }
    if (!strcmp(cmd,"ERASE_CAL") && n==1) {
        stopAll();
        motorControllerClearFault();
        sendLine(calibrationStoreErase()?"OK,ERASE_CAL_RECALIBRATE":"ERR,CAL_FLASH");
        return;
    }
    if (!strcmp(cmd,"TEST") && n==5) {
        float x,y,z,duration;
        if (!number(args[1],x)||!number(args[2],y)||!number(args[3],z)||!number(args[4],duration) ||
            // Timed diagnostics retain their bounded test envelope.
            fabsf(x)>.50f || fabsf(y)>.50f || fabsf(z)>.80f ||
            duration<100 || duration>3000 || floorf(duration)!=duration) {
            stopAll(); sendLine("ERR,TEST_RANGE"); return;
        }
        // A running test cannot be extended by repeating TEST packets.
        if (testActive || chassisControllerIsEnabled() || !motorControllerReady() ||
            chassisControllerIsSafetyInhibited()) {
            sendLine("ERR,TEST_STATE"); return;
        }
        motorControllerResetTelemetry();
        chassisControllerSetEnabled(true);
        if (!chassisControllerSetCommand(x,y,z)) {
            stopAll(); sendLine("ERR,TEST_STATE"); return;
        }
        testVx=x; testVy=y; testWz=z;
        testDuration=static_cast<uint32_t>(duration);
        testStart=testRefresh=millis(); testHaveReport=false;
        testActive=true;
        sendLine("OK,TEST_STARTED"); return;
    }
    if ((!strcmp(cmd,"V") || !strcmp(cmd,"CMD_VEL")) && n==4) {
        if (testActive) { stopAll(); sendLine("ERR,TEST_CANCELLED_SEND_E_FIRST"); return; }
        float x,y,z;
        if (!number(args[1],x)||!number(args[2],y)||!number(args[3],z)) {
            stopAll(); sendLine("ERR,V_FORMAT"); return;
        }
        sendLine(chassisControllerSetCommand(x,y,z)?"OK,V":"ERR,NOT_ENABLED"); return;
    }
    if ((!strcmp(cmd,"E") || !strcmp(cmd,"ENABLE")) && n==2 &&
        (!strcmp(args[1],"0") || !strcmp(args[1],"1"))) {
        const bool enable=*args[1]=='1';
        if (!enable) testActive=false;
        if (enable && testActive) { sendLine("ERR,TEST_ACTIVE"); return; }
        if (enable && (!motorControllerReady() || chassisControllerIsSafetyInhibited())) {
            sendLine("ERR,NOT_READY_OR_INHIBITED"); return;
        }
        chassisControllerSetEnabled(enable); sendLine("OK,E"); return;
    }
    if (!strcmp(cmd,"CAL") && (n==2 || n==3) && strlen(args[1])==1 &&
        *args[1]>='1' && *args[1]<='4') {
        uint8_t percent=50;
        if (n==3) {
            if (strlen(args[2])!=2 || args[2][0]<'0' || args[2][0]>'9' ||
                args[2][1]<'0' || args[2][1]>'9') {
                stopAll(); sendLine("ERR,CAL_PERCENT_20_TO_90"); return;
            }
            percent=(args[2][0]-'0')*10+args[2][1]-'0';
            if (percent<20 || percent>CAL_MAX_PERCENT) {
                stopAll(); sendLine("ERR,CAL_PERCENT_20_TO_90"); return;
            }
        }
        if (chassisControllerIsEnabled() || chassisControllerIsSafetyInhibited() ||
            motorControllerCalibrating() || motorControllerFault()) {
            sendLine("ERR,CAL_STATE"); return;
        }
        // A new calibration invalidates the old saved hardware assumptions.
        if (!calibrationStoreErase()) { sendLine("ERR,CAL_FLASH"); return; }
        const bool ok=motorControllerStartCalibration(*args[1]-'1',percent);
        wasCalibrating=ok;
        sendLine(ok?"OK,CAL_STARTED":"ERR,CAL_START"); return;
    }
    if (!strcmp(cmd,"CLEAR") && n==1) {
        if (chassisControllerIsEnabled() || motorControllerCalibrating()) {
            sendLine("ERR,CLEAR_STATE"); return;
        }
        motorControllerClearFault();
        calibrationStoreBegin();  // Revalidate saved CRC and hardware signature.
        sendLine(motorControllerReady()?"OK,CLEAR_CAL_RESTORED":"OK,CLEAR_RECALIBRATE"); return;
    }
    if ((!strcmp(cmd,"L") || !strcmp(cmd,"LIFT")) && n==2 &&
        strlen(args[1])==1 && *args[1]>='0' && *args[1]<='3') {
        if (testActive) stopAll();
        if (motorControllerCalibrating()) { sendLine("ERR,CAL_ACTIVE"); return; }
        sendLine(lifterControllerCommand(*args[1]-'0')?"OK,L":"ERR,L_STATE"); return;
    }
    stopAll(); sendLine("ERR,COMMAND_OR_FORMAT");
}
}

void commandInterfaceBegin() {
    if (CONTROL_USE_USB_CDC) {
        Serial.begin(CONTROL_SERIAL_BAUD); port=&Serial;
#if ARDUINO_USB_CDC_ON_BOOT
        Serial.setTxTimeoutMs(0);
#endif
    } else {
        controlUart.setRxBufferSize(256);
        controlUart.begin(CONTROL_SERIAL_BAUD,SERIAL_8N1,CONTROL_UART_RX_GPIO,CONTROL_UART_TX_GPIO);
        port=&controlUart;
    }
    sendLine("READY,YAHBOOM_ESP32_CONTROL,8");
    sendLine("TEST,vx,vy,wz,ms (100..3000ms); STOP CANCELS");
    sendLine("CAL,wheel[,percent] 20..90; DEFAULT 50; WHEELS UP");
    sendLine(motorControllerReady()?"CAL_RESTORED; BASE DISABLED":"CAL,1..4 REQUIRED; THEN SAVE_CAL");
}
void commandInterfaceUpdate() {
    if (!port) return;
    updateTest();
    // Bound serial work so watchdog/control updates run under heavy RX load.
    for (size_t budget=0;budget<128 && port->available()>0;++budget) {
        const char c=static_cast<char>(port->read());
        lastByte=millis();
        if (c=='\r') continue;
        if (c=='\n') {
            if (discard) sendLine("ERR,LINE_DISCARDED");
            else if (used) { rx[used]='\0'; process(rx); }
            used=0; discard=false; continue;
        }
        if (discard) continue;
        if (static_cast<uint8_t>(c)<32 || static_cast<uint8_t>(c)>126 || used>=sizeof(rx)-1) {
            discard=true; stopAll(); continue;
        }
        rx[used++]=c;
    }
    if (used && !discard && millis()-lastByte>250) {
        stopAll(); discard=true; sendLine("ERR,PARTIAL_LINE_TIMEOUT");
    }
    if (wasCalibrating && !motorControllerCalibrating()) {
        sendLine(motorControllerFault()?"EVENT,CAL_FAILED":"EVENT,CAL_FINISHED_OR_STOPPED");
        status();
    }
    wasCalibrating=motorControllerCalibrating();
    if (reportedFault!=motorControllerFault()) {
        reportedFault=motorControllerFault();
        if (reportedFault) {
            stopAll();
            // Keep the saved calibration; the latched fault still blocks drive.
            sendLine("EVENT,MOTOR_FAULT"); status();
        }
    }
    flushTx();
}
