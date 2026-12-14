#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <Adafruit_DRV2605.h>
#include <ctype.h>
#include <stdio.h>
#include <string.h>

constexpr int LEFT_SDA=21, LEFT_SCL=22, RIGHT_SDA=32, RIGHT_SCL=33;
constexpr int ROW_FIRST=2, ROW_LAST=5, THRESHOLD_MM=1800;
constexpr int MIN_VALID=3, MIN_NEAR=2, CONFIRM_FRAMES=2;
constexpr int RATE_HZ=10, SETTLING_FRAMES=5;
constexpr bool FLIP_COLUMNS=true;
constexpr uint8_t MOTOR_LEVEL=110, MOTOR_CLAMP=0x88;
constexpr uint32_t ON_MS=200, RUN_MS=10000, STALE_MS=500, TIMEOUT_MS=2000;

enum Direction : uint8_t { UNKNOWN, NONE, LEFT, CENTRE, RIGHT, MULTIPLE };
enum Pattern : uint8_t { P_UNKNOWN, OFF, SLOW, MEDIUM, FAST };
struct ZoneStats { int minimum=-1, second=-1, valid=0, near=0; };
struct State { Direction direction=UNKNOWN; Pattern pattern=P_UNKNOWN; };
struct MotorStats {
  bool on=false, haveRise=false;
  uint32_t lastRise=0, rises=0, onSamples=0, periodSamples=0;
  uint32_t onMin=0, onMax=0, periodMin=0, periodMax=0;
};
// Explicit declarations avoid Arduino prototype ordering issues with custom types.
const char *directionName(Direction d);
const char *patternName(Pattern p);
bool sameState(State a, State b);
bool isDetection(Direction d);
uint32_t periodFor(Pattern p);
Pattern patternFor(int distance);
Direction directionFor(char p);
void collectZones(ZoneStats z[3]);
Direction classify(const ZoneStats z[3]);
int patternDistance(Direction d, const ZoneStats z[3]);
void confirmState(State next);
void sendMotor(Adafruit_DRV2605 &driver, MotorStats &stats, char side,
               bool on, const char *reason);
void configureMotor(Adafruit_DRV2605 &driver);
void printTiming(char side, const MotorStats &s);
void beginRun(bool manual, char pos, int reference, Pattern testPattern);

TwoWire rightBus(1);
SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData data;
Adafruit_DRV2605 motorLeft, motorRight;
MotorStats leftStats, rightStats;
State rawState, stableState, candidateState, pulseState;
Direction expectedDirection=NONE;
Pattern expectedPattern=OFF;
bool running=false, manualMode=false, measuring=false, sensorReady=false;
bool staleReported=false;
char position='N', input[80];
size_t inputLength=0;
bool inputOverflow=false;
int referenceMM=0, settling=0, confirmations=0;
uint32_t runID=0, commandStart=0, measureStart=0, lastGoodFrame=0, pulseStart=0;
uint32_t frames=0, matchingFrames=0, directionMismatch=0, patternMismatch=0;
uint32_t unknownFrames=0, stateSwitches=0, readErrors=0;

const char *directionName(Direction d) {
  switch(d) {
    case NONE:return "NONE"; case LEFT:return "LEFT"; case CENTRE:return "CENTRE";
    case RIGHT:return "RIGHT"; case MULTIPLE:return "MULTIPLE"; default:return "UNKNOWN";
  }
}
const char *patternName(Pattern p) {
  switch(p) {
    case OFF:return "OFF"; case SLOW:return "SLOW"; case MEDIUM:return "MEDIUM";
    case FAST:return "FAST"; default:return "UNKNOWN";
  }
}
const char *modeName() { return manualMode?"MANUAL":"AUTO"; }
bool sameState(State a, State b) { return a.direction==b.direction && a.pattern==b.pattern; }
bool isDetection(Direction d) { return d==LEFT || d==CENTRE || d==RIGHT || d==MULTIPLE; }
uint32_t periodFor(Pattern p) {
  return p==SLOW?2000:(p==MEDIUM?1000:(p==FAST?500:0));
}
Pattern patternFor(int distance) {
  if(distance<0)return P_UNKNOWN;
  if(distance>=THRESHOLD_MM)return OFF;
  if(distance>=1200)return SLOW;
  if(distance>=600)return MEDIUM;
  return FAST;
}
Direction directionFor(char p) { return p=='L'?LEFT:(p=='C'?CENTRE:RIGHT); }

void recordRange(uint32_t value, uint32_t count, uint32_t &low, uint32_t &high) {
  if(count==1 || value<low)low=value;
  if(count==1 || value>high)high=value;
}
void sendMotor(Adafruit_DRV2605 &driver, MotorStats &stats, char side,
               bool on, const char *reason) {
  if(stats.on==on)return;
  uint32_t sentAt=millis();
  driver.setRealtimeValue(on?MOTOR_LEVEL:0);
  if(on) {
    if(stats.haveRise) {
      ++stats.periodSamples;
      recordRange(sentAt-stats.lastRise,stats.periodSamples,stats.periodMin,stats.periodMax);
    }
    stats.lastRise=sentAt; stats.haveRise=true; ++stats.rises;
  } else {
    ++stats.onSamples;
    recordRange(sentAt-stats.lastRise,stats.onSamples,stats.onMin,stats.onMax);
  }
  stats.on=on;
  Serial.printf("# EDGE run=%lu mode=%s time_ms=%lu elapsed_ms=%lu motor=%c command=%d pattern=%s reason=%s\n",
    (unsigned long)runID,modeName(),(unsigned long)sentAt,
    (unsigned long)(sentAt-(measuring?measureStart:commandStart)),side,on,
    patternName(pulseState.pattern),reason);
}
void stopMotors(const char *reason) {
  sendMotor(motorLeft,leftStats,'L',false,reason);
  sendMotor(motorRight,rightStats,'R',false,reason);
  pulseState=State{};
}
void resetDecision() {
  rawState=stableState=candidateState=State{}; confirmations=0;
}
void updateMotors() {
  uint32_t now=millis();
  bool fresh=manualMode || (uint32_t)(now-lastGoodFrame)<=STALE_MS;
  if(!running || !measuring || !fresh || !isDetection(stableState.direction) ||
      periodFor(stableState.pattern)==0) { stopMotors("INACTIVE_OR_UNKNOWN"); return; }
  if(!sameState(pulseState,stableState)) {
    stopMotors("STATE_CHANGE");
    pulseState=stableState; pulseStart=millis();
  }
  bool on=((uint32_t)(millis()-pulseStart)%periodFor(pulseState.pattern))<ON_MS;
  Direction d=pulseState.direction;
  sendMotor(motorLeft,leftStats,'L',on && (d==LEFT || d==CENTRE || d==MULTIPLE),"PATTERN");
  sendMotor(motorRight,rightStats,'R',on && (d==RIGHT || d==CENTRE || d==MULTIPLE),"PATTERN");
}

void collectZones(ZoneStats z[3]) {
  for(int row=ROW_FIRST;row<=ROW_LAST;++row)for(int col=0;col<8;++col) {
    int sourceCol=FLIP_COLUMNS?7-col:col;
    int zone=row*8+sourceCol, target=zone*VL53L5CX_NB_TARGET_PER_ZONE;
    int distance=data.distance_mm[target];
    if(data.nb_target_detected[zone]==0 || data.target_status[target]!=5 || distance<=0)continue;
    int sector=col<=2?0:(col<=4?1:2);
    ZoneStats &s=z[sector]; ++s.valid;
    if(s.minimum<0 || distance<s.minimum) {s.second=s.minimum;s.minimum=distance;}
    else if(s.second<0 || distance<s.second)s.second=distance;
    if(distance<THRESHOLD_MM)++s.near;
  }
}
Direction classify(const ZoneStats z[3]) {
  bool l=z[0].valid>=MIN_VALID && z[0].near>=MIN_NEAR;
  bool c=z[1].valid>=MIN_VALID && z[1].near>=MIN_NEAR;
  bool r=z[2].valid>=MIN_VALID && z[2].near>=MIN_NEAR;
  if(c)return CENTRE;
  if(l && r)return MULTIPLE;
  if(l)return LEFT;
  if(r)return RIGHT;
  return z[0].valid>=MIN_VALID && z[1].valid>=MIN_VALID && z[2].valid>=MIN_VALID?NONE:UNKNOWN;
}
int patternDistance(Direction d, const ZoneStats z[3]) {
  if(d==LEFT)return z[0].second;
  if(d==CENTRE)return z[1].second;
  if(d==RIGHT)return z[2].second;
  if(d==MULTIPLE)return z[0].second<z[2].second?z[0].second:z[2].second;
  return -1;
}
void confirmState(State next) {
  rawState=next;
  if(next.direction==UNKNOWN || next.pattern==P_UNKNOWN) {resetDecision();return;}
  if(!sameState(candidateState,next)) {candidateState=next;confirmations=1;}
  else if(confirmations<CONFIRM_FRAMES)++confirmations;
  if(confirmations>=CONFIRM_FRAMES)stableState=candidateState;
}

void printTiming(char side,const MotorStats &s) {
  Serial.printf("# TIMING run=%lu motor=%c rising_commands=%lu on_intervals=%lu on_min_ms=%lu on_max_ms=%lu periods=%lu period_min_ms=%lu period_max_ms=%lu\n",
    (unsigned long)runID,side,(unsigned long)s.rises,(unsigned long)s.onSamples,
    (unsigned long)s.onMin,(unsigned long)s.onMax,(unsigned long)s.periodSamples,
    (unsigned long)s.periodMin,(unsigned long)s.periodMax);
}
void finishRun(const char *reason) {
  stopMotors(reason); running=false;
  Serial.printf("# SUMMARY run=%lu mode=%s reason=%s duration_ms=%lu frames=%lu matching_frames=%lu direction_mismatch=%lu pattern_mismatch=%lu unknown_frames=%lu state_switches=%lu read_errors=%lu\n",
    (unsigned long)runID,modeName(),reason,
    (unsigned long)(measuring?(uint32_t)(millis()-measureStart):0),
    (unsigned long)frames,(unsigned long)matchingFrames,(unsigned long)directionMismatch,
    (unsigned long)patternMismatch,(unsigned long)unknownFrames,
    (unsigned long)stateSwitches,(unsigned long)readErrors);
  printTiming('L',leftStats);printTiming('R',rightStats);
  Serial.println("# NOTE: flags/timestamps describe commands; note physical vibration separately.");
}
void serviceRun() {
  if(!running)return;
  uint32_t now=millis();
  if(measuring && (uint32_t)(now-measureStart)>=RUN_MS) {finishRun("COMPLETE");return;}
  if(!manualMode && (uint32_t)(now-lastGoodFrame)>TIMEOUT_MS) {finishRun("SENSOR_TIMEOUT");return;}
  if(!manualMode && (uint32_t)(now-lastGoodFrame)>STALE_MS && !staleReported) {
    resetDecision();stopMotors("STALE_DATA");staleReported=true;
    Serial.printf("# STALE run=%lu time_ms=%lu\n",(unsigned long)runID,(unsigned long)now);
  }
  updateMotors();
}
void printHelp() {
  Serial.println("# Commands: RUN C 1600 | RUN C 1000 | RUN C 500 | RUN L 1600 | RUN R 500 | RUN N 0");
  Serial.println("# Manual checks: TEST C SLOW | TEST L MEDIUM | TEST R FAST. STOP or S; HELP or H.");
  Serial.println("# AUTO uses measured distances, five settling frames then 10 seconds. MANUAL bypasses the sensor.");
}
void beginRun(bool manual,char pos,int reference,Pattern testPattern) {
  stopMotors("NEW_RUN");manualMode=manual;position=pos;referenceMM=reference;++runID;
  frames=matchingFrames=directionMismatch=patternMismatch=unknownFrames=stateSwitches=readErrors=0;
  leftStats=MotorStats{};rightStats=MotorStats{};resetDecision();
  expectedDirection=pos=='N' || (!manual && reference>=THRESHOLD_MM)?NONE:directionFor(pos);
  expectedPattern=manual?testPattern:(expectedDirection==NONE?OFF:patternFor(reference));
  commandStart=lastGoodFrame=millis();staleReported=false;
  settling=manual?0:SETTLING_FRAMES;measuring=manual;measureStart=commandStart;
  if(manual)stableState={expectedDirection,expectedPattern};
  running=true;
  Serial.printf("# RUN id=%lu experiment=14 mode=%s position=%c reference_mm=%d expected_direction=%s expected_pattern=%s threshold_mm=1800 flip_columns=1 rows=2-5 rate_hz=10 min_valid=3 min_near=2 confirm_frames=2 joint_confirmation=1 settling_frames=%d duration_ms=10000 motor_level=110 on_ms=200 slow_period_ms=2000 medium_period_ms=1000 fast_period_ms=500 pattern_distance=second_smallest_active_sector\n",
    (unsigned long)runID,modeName(),position,referenceMM,directionName(expectedDirection),patternName(expectedPattern),settling);
  if(manual)Serial.println("# MANUAL sensor_driven=0; frames/matching counts are not sensor-validation results.");
  else Serial.println("run,sample,mode,position,reference_mm,time_ms,elapsed_ms,left_min_mm,centre_min_mm,right_min_mm,left_valid,centre_valid,right_valid,left_near,centre_near,right_near,pattern_distance_mm,raw_direction,stable_direction,raw_pattern,selected_pattern,expected_direction,expected_pattern,direction_match,pattern_match,command_left,command_right");
  updateMotors();
}
void handleCommand(char *line) {
  for(char *p=line;*p;++p)*p=toupper((unsigned char)*p);
  if(!strcmp(line,"HELP") || !strcmp(line,"H")) {printHelp();return;}
  if(!strcmp(line,"STOP") || !strcmp(line,"S")) {
    if(running)finishRun("STOPPED");else stopMotors("STOPPED");return;
  }
  if(running) {Serial.println("# Run active; wait for SUMMARY or send STOP.");return;}
  char verb[8],pos,word[12],extra;int distance;
  if(sscanf(line,"%7s %c %d %c",verb,&pos,&distance,&extra)==3 && !strcmp(verb,"RUN")) {
    if(!strchr("LCRN",pos) || distance<0 || distance>10000 ||
        (pos=='N' && distance!=0) || (pos!='N' && distance==0)) {
      Serial.println("# Invalid RUN. Examples: RUN C 1600; RUN N 0.");return;
    }
    if(!sensorReady) {Serial.println("# Sensor unavailable; automatic recording disabled. Manual TEST remains available.");return;}
    beginRun(false,pos,distance,OFF);return;
  }
  if(sscanf(line,"%7s %c %11s %c",verb,&pos,word,&extra)==3 && !strcmp(verb,"TEST") && strchr("LCR",pos)) {
    Pattern p=!strcmp(word,"SLOW")?SLOW:(!strcmp(word,"MEDIUM")?MEDIUM:(!strcmp(word,"FAST")?FAST:P_UNKNOWN));
    if(p!=P_UNKNOWN) {beginRun(true,pos,-1,p);return;}
  }
  Serial.println("# Invalid command. Use RUN C 1600 or TEST C SLOW, with Newline.");
}
void readCommands() {
  while(Serial.available()) {
    char c=Serial.read();if(c=='\r')continue;
    if(c=='\n') {
      input[inputLength]='\0';
      if(inputOverflow)Serial.println("# Oversized command discarded.");
      else if(inputLength)handleCommand(input);
      inputLength=0;inputOverflow=false;
    } else if(inputLength<sizeof(input)-1 && !inputOverflow)input[inputLength++]=c;
    else inputOverflow=true;
  }
}
void processFrame(uint32_t time) {
  if(!running || manualMode)return;
  ZoneStats z[3];collectZones(z);
  State previous=stableState;
  Direction d=classify(z);int selectedDistance=patternDistance(d,z);
  Pattern p=d==NONE?OFF:(d==UNKNOWN?P_UNKNOWN:patternFor(selectedDistance));
  confirmState({d,p});
  if(settling>0) {--settling;return;}
  bool first=!measuring;
  if(first) {
    measuring=true;measureStart=time;
    Serial.printf("# MEASURE_BEGIN run=%lu time_ms=%lu\n",(unsigned long)runID,(unsigned long)time);
  }
  if((uint32_t)(time-measureStart)>=RUN_MS) {finishRun("COMPLETE");return;}
  if(!first && !sameState(previous,stableState))++stateSwitches;
  updateMotors();++frames;
  bool unknown=stableState.direction==UNKNOWN || stableState.pattern==P_UNKNOWN;
  bool dirOK=stableState.direction==expectedDirection, patternOK=stableState.pattern==expectedPattern;
  if(unknown)++unknownFrames;
  else {if(!dirOK)++directionMismatch;if(!patternOK)++patternMismatch;if(dirOK && patternOK)++matchingFrames;}
  Serial.printf("%lu,%lu,%s,%c,%d,%lu,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%s,%s,%s,%s,%s,%s,%s,%s,%d,%d\n",
    (unsigned long)runID,(unsigned long)frames,modeName(),position,referenceMM,
    (unsigned long)time,(unsigned long)(time-measureStart),z[0].minimum,z[1].minimum,z[2].minimum,
    z[0].valid,z[1].valid,z[2].valid,z[0].near,z[1].near,z[2].near,selectedDistance,
    directionName(rawState.direction),directionName(stableState.direction),
    patternName(rawState.pattern),patternName(stableState.pattern),directionName(expectedDirection),
    patternName(expectedPattern),unknown?"NA":(dirOK?"YES":"NO"),
    unknown?"NA":(patternOK?"YES":"NO"),leftStats.on,rightStats.on);
}

void configureMotor(Adafruit_DRV2605 &driver) {
  driver.useERM();driver.writeRegister8(0x17,MOTOR_CLAMP);
  driver.writeRegister8(0x1D,(driver.readRegister8(0x1D)|0x20)&~0x08);
  driver.setMode(DRV2605_MODE_REALTIME);driver.setRealtimeValue(0);
}
void fatal(const char *message) {Serial.println(message);while(true)delay(100);}
void setup() {
  Serial.begin(115200);delay(1000);
  Wire.begin(LEFT_SDA,LEFT_SCL);Wire.setClock(400000);
  rightBus.begin(RIGHT_SDA,RIGHT_SCL);rightBus.setClock(400000);
  if(!motorLeft.begin(&Wire))fatal("# ERROR: left DRV2605L not found on GPIO21/22.");
  configureMotor(motorLeft);
  if(!motorRight.begin(&rightBus))fatal("# ERROR: right DRV2605L not found on GPIO32/33.");
  configureMotor(motorRight);
  Serial.println("# Initialising VL53L5CX; please wait.");
  sensorReady=sensor.begin(0x29,rightBus);
  if(sensorReady) {
    // This call must follow begin() in the SparkFun library.
    sensor.setWireMaxPacketSize(128);
    sensorReady=sensor.setResolution(64) && sensor.setRangingFrequency(RATE_HZ) && sensor.startRanging();
  }
  if(!sensorReady)Serial.println("# ERROR: sensor initialisation failed. Manual TEST works; automatic RUN is disabled.");
  Serial.println("# Experiment 14 ready. Place target BEFORE RUN. Outputs are off between trials.");
  printHelp();
}
void loop() {
  readCommands();serviceRun();
  // Skip sensor I2C traffic during manual timing checks.
  if(sensorReady && !manualMode && sensor.isDataReady()) {
    bool ok=sensor.getRangingData(&data);uint32_t time=millis();
    serviceRun();
    if(running && ok) {
      lastGoodFrame=time;staleReported=false;processFrame(time);
    } else if(running && !ok) {
      ++readErrors;resetDecision();stopMotors("READ_ERROR");
      Serial.printf("# READ_ERROR run=%lu time_ms=%lu\n",(unsigned long)runID,(unsigned long)time);
    }
  }
  serviceRun();delay(1);
}
