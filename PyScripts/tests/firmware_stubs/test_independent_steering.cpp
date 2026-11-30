#include <cassert>
#include <cmath>
#include <map>
#include <string>
#include "Arduino.h"
#include "esc_control.h"
#include "steering_control.h"
#include "automatic_steering.h"
#include "independent_steering.h"
#include "imu_sensor.h"
#include "line_sensor.h"

FakeSerial Serial;
bool servoAttachSucceeds=true;
std::map<int,int> pwmOutputs;
unsigned long clockMs=10000;
unsigned long millis(){return clockMs;}
unsigned long micros(){return clockMs*1000;}
bool rcHigh=false;
int digitalRead(int){return rcHigh?HIGH:LOW;}
extern void rcInterrupt();
bool lineAvailable=false;
long encoderCount=0;
long readEncoderPosition(){return encoderCount;}
bool readLineSensorFrame(LineSensorFrame& frame){
    frame={0,uint32_t(clockMs),0x18,0x18};
    return lineAvailable;
}
bool imuActive=false,imuValid=true,calibrating=false;
MPU6050Sample sample={};
void beginMPU6050Sensor(){imuActive=true;sample.calibrated=false;calibrating=false;}
void endMPU6050Sensor(){imuActive=false;}
void handleMPU6050SensorCommand(char c){if(c=='Z')calibrating=true;}
bool readMPU6050Sample(MPU6050Sample& out){out=sample;return imuActive&&imuValid&&uint32_t(clockMs-sample.timeMs)<=100;}
MPU6050SensorStatus mpu6050SensorStatus(){return {imuActive,imuValid,calibrating,0,"test"};}
void step(int count=1){for(int i=0;i<count;++i){clockMs+=10;sample.timeMs=clockMs;updateESC();updateAutomaticSteering();updateIndependentSteering();}}
void packet(const char* p){assert(handleIndependentSteeringPacket(p));}
void checkedPacket(const std::string& body){
    uint16_t crc=0xffff;
    for(unsigned char c:body) {
        crc^=uint16_t(c)<<8;
        for(int i=0;i<8;++i) crc=uint16_t((crc<<1)^((crc&0x8000)?0x1021:0));
    }
    packet((body+","+std::to_string(crc)).c_str());
}

int main(){
    initESC();sample.azG=-1;sample.valid=true;
    Serial.capacity=0;packet("A1,2,100,80,400,1");
    assert(independentSteeringBlocking()&&pwmOutputs[12]==1500);
    assert(Serial.output.find("ASSIST_ACK")==std::string::npos);
    Serial.capacity=128;step();
    assert(Serial.output.find("[ASSIST_ACK] id=100 action=1 source=2 ok=1 lim=80 slew=400 dir=1")!=std::string::npos);
    packet("A2,100,1,0.5");step(10);
    assert(pwmOutputs[12]==1540); // Shared gateway slew, limit and direction.
    packet("A2,99,2,-1");packet("A2,100,1,-1");packet("A2,100,2,nan");
    step(16);assert(pwmOutputs[12]==1500); // Wrong session, duplicate, NaN never refresh watchdog.
    setESCThrottle(1800);updateESC();assert(pwmOutputs[14]==1500);
    packet("A2,100,3,1");step();assert(pwmOutputs[12]==1500); // Fault is latched.
    packet("A0,99");assert(independentSteeringBlocking());
    packet("A0,100");assert(!independentSteeringBlocking());
    packet("A1,2,101,80,400,-1");packet("A2,101,1,1");step(10);
    assert(pwmOutputs[12]==1460);
    packet("A3,101");assert(pwmOutputs[12]==1500);
    stopAutomaticSteering();assert(!independentSteeringBlocking());
    packet("A1,1,102,80,400,1");assert(imuActive);
    sample.correctedGzDps=0;step();assert(calibrating);
    sample.calibrated=true;calibrating=false;step();
    packet("A2,102,1,.5");sample.correctedGzDps=10;Serial.output.clear();step(10);
    assert(pwmOutputs[12]==1540);
    assert(Serial.output.find(",-10.000")!=std::string::npos); // Z down: positive sensor rate means negative left-positive rate.
    sample.azG=1;step();assert(pwmOutputs[12]==1500);
    setESCThrottle(1800);updateESC();assert(pwmOutputs[14]==1500);
    packet("A0,102");assert(!imuActive);
    sample.azG=-1;packet("A1,1,103,80,400,1");
    step();assert(calibrating);calibrating=false;sample.calibrated=false;step();
    setESCThrottle(1800);updateESC();assert(pwmOutputs[14]==1500); // Rejected calibration never arms propulsion.
    packet("A0,103");
    // Explicit IMU travel bypasses the legacy +/-300 cap, retaining gateway slew/watchdog.
    Serial.output.clear();packet("A1,1,106,370,400,1,1130,1850");
    assert(Serial.output.find("lim=370 slew=400 dir=1 low=1130 high=1850")!=std::string::npos);
    step();assert(calibrating);sample.calibrated=true;calibrating=false;sample.correctedGzDps=0;step();
    unsigned int counter=0;
    const auto hold=[&](int id,float demand,int repeats) {
        for(int i=0;i<repeats;++i) {
            char text[64];snprintf(text,sizeof(text),"A2,%d,%u,%.3f",id,++counter,demand);packet(text);step(5);
        }
    };
    hold(106,1,25);assert(pwmOutputs[12]==1850);
    hold(106,-1,45);assert(pwmOutputs[12]==1130);
    hold(106,0,25);assert(pwmOutputs[12]==1500);
    packet("A0,106");
    assert(writeAutomaticSteeringPulse(1900) && pwmOutputs[12]==1800); // Ordinary travel unchanged.
    centerSteeringOutput();
    packet("A1,1,107,370,400,-1,1130,1850");
    step();sample.calibrated=true;calibrating=false;step();counter=0;
    hold(107,1,25);assert(pwmOutputs[12]==1130);
    hold(107,-1,45);assert(pwmOutputs[12]==1850);
    packet("A0,107");
    packet("A1,1,108,400,400,1,1000,2000");assert(!independentSteeringBlocking());
    packet("A1,2,109,370,400,1,1130,1850");assert(independentSteeringBlocking());counter=0;
    hold(109,1,25);assert(pwmOutputs[12]==1850);
    hold(109,-1,45);assert(pwmOutputs[12]==1130);
    step(26);assert(pwmOutputs[12]==1500); // Camera still stops on stale host demand.
    packet("A0,109");
    assert(writeAutomaticSteeringPulse(1900) && pwmOutputs[12]==1800);centerSteeringOutput();
    packet("A1,2,104,80,400,1");packet("A2,104,1,1");step(4);
    stopAutomaticSteering();assert(!independentSteeringBlocking()&&pwmOutputs[12]==1500);
    packet("A1,2,105,80,400,1");packet("A2,105,1,1");step(3);
    for(int i=0;i<4;++i){rcHigh=true;rcInterrupt();clockMs+=2;rcHigh=false;rcInterrupt();clockMs+=18;updateESC();updateIndependentSteering();}
    assert(!independentSteeringBlocking()&&pwmOutputs[12]==1500&&pwmOutputs[14]==2000);
    // Calibrate and arm fusion at zero propulsion. Authored motion needs
    // two fresh vision frames, a valid local scan, valid CRC and fresh lease.
    setESCSteeringInhibit(false); lineAvailable=true; sample.correctedGzDps=0;
    packet("A1,3,110,140,400,1,1130,1850");
    assert(independentSteeringBlocking());
    checkedPacket("A6,110,0.012,0.25,0,0.001,0.30");
    checkedPacket("A5,110,1,0.500");
    step();sample.calibrated=true;calibrating=false;step(3);
    checkedPacket("A4,110,1,"+std::to_string(clockMs-10)+",0.01,0,0.95");
    step(2);
    checkedPacket("A4,110,2,"+std::to_string(clockMs-10)+",0.01,0,0.95");
    step(2);
    assert(pwmOutputs[14]==1500);
    packet("A5,110,2,0.500,123");
    packet("A2,110,2,1");
    packet("A4,110,3,1,0.01,0,0.95,1");
    checkedPacket("A4,110,2,"+std::to_string(clockMs-10)+",0.01,0,0.95");
    setESCThrottle(1800);step();
    assert(pwmOutputs[14]==1500);
    checkedPacket("A5,110,2,0.500");step();
    assert(pwmOutputs[14]==1500); // The speed request ramps from zero.
    assert(Serial.output.find("[FUT],110,2,10,10000,10,10,0,2,6,3\n")!=std::string::npos);
    step(3);
    assert(pwmOutputs[14]>1500&&pwmOutputs[14]<=1640);
    assert(Serial.output.find("[FLOG],110,")!=std::string::npos);
    lineAvailable=false;step(16);
    assert(pwmOutputs[12]==1500&&pwmOutputs[14]==1500);
    checkedPacket("A5,110,3,0.500");step();
    assert(pwmOutputs[14]==1500);
    packet("A0,110");
    step();
    assert(Serial.output.find(",449,fusion_route_lost\n")!=std::string::npos);
    assert(Serial.output.find(",0,disabled\n")!=std::string::npos);
}

MPU6050CalibrationStatus mpu6050CalibrationStatus(){return {0,0,0,0,1,"zero_timeout"};}
