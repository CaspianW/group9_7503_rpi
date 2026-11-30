#include "calibration_store.h"
#include "config.h"
#include "motor_controller.h"
#include "chassis_controller.h"
#include "lifter_controller.h"
#include <Preferences.h>
#include <stddef.h>
#include <string.h>

namespace {
Preferences storage;
bool opened=false;
const char *state="NOT_OPEN";
constexpr uint32_t MAGIC=0x59424341, VERSION=1;
struct Record {
    uint32_t magic, version, hardware;
    int8_t signs[4];
    uint16_t limits[4];
    uint32_t crc;
};
static_assert(sizeof(Record)==28,"Calibration record format changed");
uint32_t checksum(const void *data,size_t size) {
    uint32_t crc=0xFFFFFFFFu;
    const uint8_t *bytes=static_cast<const uint8_t *>(data);
    for(size_t i=0;i<size;++i) {
        crc^=bytes[i];
        for(int j=0;j<8;++j) crc=(crc>>1)^((crc&1)?0xEDB88320u:0u);
    }
    return ~crc;
}
uint32_t hardwareSignature() {
    // Deliberately excludes velocity limits, acceleration and PID tuning:
    // changing those does not alter wiring/encoder polarity.
    uint32_t hash=2166136261u;
    auto add=[&hash](uint32_t value) {
        for(int b=0;b<4;++b) { hash=(hash^(value&255u))*16777619u; value>>=8; }
    };
    add(CALIBRATION_HARDWARE_REVISION);
    add(MOTOR_COUNT); add(MOTOR_PWM_FREQUENCY_HZ); add(MOTOR_PWM_RESOLUTION_BITS);
    for(uint8_t i=0;i<4;++i) {
        add(MOTOR_PWM_A[i]); add(MOTOR_PWM_B[i]); add(ENCODER_A[i]); add(ENCODER_B[i]);
        add(MOTOR_INVERT[i]);
    }
    return hash;
}
bool idle() {
    const uint8_t lift=lifterControllerGetStatus();
    return !chassisControllerIsEnabled() && !motorControllerCalibrating() &&
        lift!=LIFTER_STATUS_RAISING && lift!=LIFTER_STATUS_LOWERING &&
        lift!=LIFTER_STATUS_WAITING_BASE_STOP;
}
}

const char *calibrationStoreStatus() { return state; }
void calibrationStoreBegin() {
    if (!idle()) { state="BUSY"; return; }
    if (opened) storage.end();
    opened=storage.begin("yb-wheel-cal",false);
    if (!opened) { state="IO_ERROR"; return; }
    if (!storage.isKey("record")) { state="NONE"; return; }
    Record record={};
    if (storage.getBytesLength("record")!=sizeof(record) ||
        storage.getBytes("record",&record,sizeof(record))!=sizeof(record)) {
        state="INVALID"; return;
    }
    if(record.magic!=MAGIC || record.version!=VERSION ||
       record.hardware!=hardwareSignature() ||
       record.crc!=checksum(&record,offsetof(Record,crc))) {
        state="INVALID"; return;
    }
    state=motorControllerRestoreCalibration(record.signs,record.limits)?"LOADED":"INVALID";
}
bool calibrationStoreSave() {
    if(!idle() || !motorControllerReady()) return false;
    if(!opened) { state="IO_ERROR"; return false; }
    Record record={};
    record.magic=MAGIC; record.version=VERSION; record.hardware=hardwareSignature();
    for(uint8_t i=0;i<4;++i) {
        record.signs[i]=motorControllerEncoderSign(i);
        record.limits[i]=motorControllerDutyLimit(i);
    }
    record.crc=checksum(&record,offsetof(Record,crc));
    Record verify={};
    if(storage.putBytes("record",&record,sizeof(record))!=sizeof(record) ||
       storage.getBytes("record",&verify,sizeof(verify))!=sizeof(verify) ||
       memcmp(&record,&verify,sizeof(record))) {
        state="IO_ERROR"; return false;
    }
    state="SAVED"; return true;
}
bool calibrationStoreErase() {
    if(!idle()) return false;
    if(!opened) { state="IO_ERROR"; return false; }
    if(storage.isKey("record") && !storage.remove("record")) {
        state="IO_ERROR"; return false;
    }
    state="ERASED"; return true;
}
