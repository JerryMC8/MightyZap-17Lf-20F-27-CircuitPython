/*
  P1AM-200 + P1AM-SERIAL  — mightyZAP 17Lf-20F-27 Console TOTAL
  - Control por Modbus RTU (holding/input registers)
  - Comandos para RAM/ROM (ID, baud, límites, PID, CM, IO/LED, acciones, indirectos, RAW)
  - Rutinas: sweep, sweepmm, cycle (abortables con 'q')
  - Muestra Accel/Decel en setup() y en stat
*/

#include <P1AM_Serial.h>
#include <ArduinoRS485.h>
#include <ArduinoModbus.h>
#include <ctype.h>
#include <math.h>

// ===== Bus / dispositivo =====
ModbusRTUClientClass MZ(Port1);
uint8_t  MZ_ID = 1;
uint32_t BAUD  = 115200;     // Cambiable con 'baudbps'/'baudraw' + 'restart'
//uint32_t BAUD = 38400;
bool     verbose = false;

// ===== ROM (no volátil) =====
const uint16_t REG_ID                 = 0x0004;
const uint16_t REG_BAUD               = 0x0005;
const uint16_t REG_ALARM_LED          = 0x0009;
const uint16_t REG_ALARM_SHUTDOWN     = 0x000A;
const uint16_t REG_SHORT_STROKE       = 0x000B;
const uint16_t REG_LONG_STROKE        = 0x000C;
const uint16_t REG_START_CM           = 0x000D;
const uint16_t REG_END_CM             = 0x000E;
const uint16_t REG_ACCEL              = 0x000F;
const uint16_t REG_DECEL              = 0x0010;
const uint16_t REG_MIN_CAL            = 0x0011;
const uint16_t REG_MAX_CAL            = 0x0012;
const uint16_t REG_MOTOR_OP_RATE      = 0x0013; // -1000..1000 (signed)
const uint16_t REG_SPEED_LIMIT        = 0x0014; // 0..1000
const uint16_t REG_CURRENT_LIMIT      = 0x0015; // 0..1600 mA
const uint16_t REG_CURR_I             = 0x0016; // 0..255
const uint16_t REG_CURR_P             = 0x0017; // 0..255
const uint16_t REG_SPEED_D            = 0x0018; // 0..255
const uint16_t REG_SPEED_I            = 0x0019; // 0..255
const uint16_t REG_SPEED_P            = 0x001A; // 0..255
const uint16_t REG_FORCEOFF_LEVEL     = 0x001D; // 1=Brake,2=Coast
// Indirect Address 0..9
const uint16_t REG_IND_ADDR0          = 0x0028; // ..0x0031
// Extended I/O Setting 0..3
const uint16_t REG_EXTIO0             = 0x0032; // ..0x0035
// Action 0..4 (bloques 0x003C..0x006D)
const uint16_t REG_ACT0_TYPE          = 0x003C; // base acción 0 (cada acción ocupa 10 words)

// ===== RAM (volátil) =====
const uint16_t REG_FORCE_ONOFF        = 0x00C8; // 0=Off,1=On
const uint16_t REG_PAUSE              = 0x00C9; // toggle 0/1
const uint16_t REG_STOP               = 0x00CA; // edge=1
const uint16_t REG_LED_COLOR          = 0x00CB; // bits (user)
const uint16_t REG_HW_ERROR           = 0x00CC; // R
const uint16_t REG_GOAL_POS           = 0x00CD; // 0..10000
const uint16_t REG_GOAL_SPEED         = 0x00D0; // 0..1000
const uint16_t REG_GOAL_CURRENT       = 0x00D1; // 0..1600 mA
const uint16_t REG_PRESENT_POS        = 0x00D2; // R
const uint16_t REG_PRESENT_CURRENT    = 0x00D3; // R
const uint16_t REG_PRESENT_PWM        = 0x00D5; // R (signed)
const uint16_t REG_PRESENT_VOLT       = 0x00D6; // R (0.1V)
const uint16_t REG_MOVING             = 0x00D7; // R 0/1
const uint16_t REG_PRESENT_OVERLOAD   = 0x00D9; // R 0..100 %
const uint16_t REG_ACTION_ENABLE      = 0x00DC; // 0/1
const uint16_t REG_RESET              = 0x00E6; // W 1
const uint16_t REG_RESTART            = 0x00E7; // W 1
// Indirect Data 0..9
const uint16_t REG_IND_DATA0          = 0x00F0; // ..0x00F9

// ===== Estado =====
uint16_t shortStroke=0, longStroke=0, speedLim=1000, currLim=800;
uint16_t goalSpeed=0, goalCurrent=0;
float    stroke_mm = 27.0; // para 17Lf-20F-27; ajustable por comando

// ===== Utils =====
long parseNum(const String &t){
  String s=t; s.trim();
  if (s.startsWith("0x") || s.startsWith("0X")) return strtol(s.c_str(), nullptr, 16);
  return s.toInt();
}
void printHex(uint16_t v){ char b[7]; snprintf(b, sizeof(b), "0x%04X", v); Serial.print(b); }

bool readBlock(uint16_t reg, uint16_t n, uint16_t *out, bool inputRegs=false) {
  if (!MZ.requestFrom(MZ_ID, inputRegs? INPUT_REGISTERS : HOLDING_REGISTERS, reg, n)) return false;
  int i=0; while (MZ.available() && i<(int)n) out[i++] = MZ.read();
  return i==(int)n;
}
bool writeReg(uint16_t reg, uint16_t val) {
  return MZ.holdingRegisterWrite(MZ_ID, reg, val);
}

uint16_t clampPos(int32_t pos){
  if (longStroke>shortStroke){
    if (pos<shortStroke) pos=shortStroke;
    if (pos>longStroke)  pos=longStroke;
  }
  if (pos < 0) pos = 0;
  if (pos > 65535) pos = 65535;
  return (uint16_t)pos;
}
uint16_t mm2cnt(float mm){
  float cnt = (mm * 10000.0f) / stroke_mm;
  if (cnt < 0) cnt = 0;
  if (cnt > 65535.0f) cnt = 65535.0f;
  return (uint16_t)(cnt + 0.5f);
}
float cnt2mm(uint16_t cnt){ return (float)cnt * stroke_mm / 10000.0f; }

bool moveAndWait(uint16_t pos, uint16_t tol, uint32_t toutMs){
  if (goalSpeed){
    uint16_t gs = goalSpeed; if (gs>speedLim) gs = speedLim;
    writeReg(REG_GOAL_SPEED, gs);
  }
  if (goalCurrent){
    uint16_t gc = goalCurrent; if (gc>currLim) gc = currLim;
    writeReg(REG_GOAL_CURRENT, gc);
  }
  if (!writeReg(REG_GOAL_POS, pos)) return false;

  uint32_t t0=millis();
  while (millis()-t0 < toutMs){
    uint16_t p=0,mv=1;
    if (readBlock(REG_PRESENT_POS,1,&p) && readBlock(REG_MOVING,1,&mv)) {
      if (abs((int32_t)p-(int32_t)pos)<=tol && mv==0) return true;
    }
    delay(20);
  }
  return false;
}

void dumpHR(uint16_t addr, uint16_t cnt){
  const uint16_t CH=16; uint16_t p=addr;
  while (cnt){
    uint16_t take = (cnt>CH)?CH:cnt; uint16_t buf[CH];
    if (!readBlock(p,take,buf)){ Serial.println(F("ERR read")); return; }
    for (uint16_t i=0;i<take;i++){
      Serial.print(F("  [")); printHex(p+i); Serial.print(F("] = "));
      Serial.print(buf[i]); Serial.print(F(" (")); printHex(buf[i]); Serial.println(F(")"));
    }
    p+=take; cnt-=take;
  }
}

void printStatus(){
  uint16_t p=0,i=0,v=0,mv=0,pwm=0,ol=0;
  readBlock(REG_PRESENT_POS,1,&p);
  readBlock(REG_PRESENT_CURRENT,1,&i);
  readBlock(REG_PRESENT_VOLT,1,&v);
  readBlock(REG_MOVING,1,&mv);
  readBlock(REG_PRESENT_PWM,1,&pwm);
  readBlock(REG_PRESENT_OVERLOAD,1,&ol);
  Serial.print(F("Pos=")); Serial.print(p); Serial.print(F(" (")); Serial.print(cnt2mm(p),3); Serial.print(F(" mm)"));
  Serial.print(F(" | I=")); Serial.print(i); Serial.print(F(" mA"));
  Serial.print(F(" | V=")); Serial.print(v/10.0f); Serial.print(F(" V"));
  Serial.print(F(" | PWM=")); Serial.print((int16_t)pwm);
  Serial.print(F(" | Over%=")); Serial.print(ol);
  Serial.print(F(" | Moving=")); Serial.println(mv);
}

// ===== NUEVO: util para abortar por teclado ('q') =====
bool userAbortRequested() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c=='q' || c=='Q') return true;
  }
  return false;
}

// ===== NUEVO: espera con dwell y chequeos =====
bool waitAtTarget(uint16_t posTarget, uint16_t tol, uint32_t timeoutMs, uint32_t dwellMs) {
  if (!moveAndWait(posTarget, tol, timeoutMs)) return false;
  uint32_t t0 = millis();
  while (millis() - t0 < dwellMs) {
    if (userAbortRequested()) return false;
    delay(5);
  }
  return true;
}

// ===== NUEVO: rutina ABS ida-y-vuelta en cuentas =====
bool runSweepCnt(uint16_t p0, uint16_t p1, uint16_t reps, uint16_t tol, uint32_t toutMs, uint32_t dwellMs) {
  p0 = clampPos(p0);
  p1 = clampPos(p1);
  if (p0==p1) return false;

  // Asegura límites actuales
  readBlock(REG_SHORT_STROKE,1,&shortStroke);
  readBlock(REG_LONG_STROKE ,1,&longStroke);

  if (verbose) {
    Serial.print(F("[sweep] p0=")); Serial.print(p0);
    Serial.print(F(" p1=")); Serial.print(p1);
    Serial.print(F(" reps=")); Serial.print(reps);
    Serial.print(F(" tol="));  Serial.print(tol);
    Serial.print(F(" toutMs="));Serial.print(toutMs);
    Serial.print(F(" dwellMs="));Serial.println(dwellMs);
  }

  // Mueve a p0 una vez
  if (userAbortRequested()) return false;
  if (!waitAtTarget(p0, tol, toutMs, dwellMs)) return false;

  for (uint16_t k=0; k<reps; ++k) {
    if (userAbortRequested()) { Serial.println(F("ABORT")); return false; }

    // p0 -> p1
    if (!waitAtTarget(p1, tol, toutMs, dwellMs)) { Serial.println(F("ERR leg p0->p1")); return false; }
    if (userAbortRequested()) { Serial.println(F("ABORT")); return false; }

    // p1 -> p0
    if (!waitAtTarget(p0, tol, toutMs, dwellMs)) { Serial.println(F("ERR leg p1->p0")); return false; }

    if (verbose) {
      Serial.print(F("  rep ")); Serial.print(k+1); Serial.print(F("/")); Serial.println(reps);
    }
  }
  return true;
}

// ===== NUEVO: rutina ABS en mm =====
bool runSweepMM(float mm0, float mm1, uint16_t reps, uint16_t tolCnt, uint32_t toutMs, uint32_t dwellMs) {
  uint16_t p0 = clampPos(mm2cnt(mm0));
  uint16_t p1 = clampPos(mm2cnt(mm1));
  return runSweepCnt(p0, p1, reps, tolCnt, toutMs, dwellMs);
}

// ===== NUEVO: rutina RELATIVA (alternando sentidos) =====
bool runCycleRel(int32_t dCnt, uint16_t reps, uint16_t tol, uint32_t toutMs, uint32_t dwellMs) {
  uint16_t p=0;
  if (!readBlock(REG_PRESENT_POS,1,&p)) { Serial.println(F("ERR read pos")); return false; }

  int8_t dir = +1;
  for (uint16_t k=0; k<reps; ++k) {
    if (userAbortRequested()) { Serial.println(F("ABORT")); return false; }
    int32_t tgt = (int32_t)p + dir*dCnt;
    uint16_t nx = clampPos(tgt);
    if (!waitAtTarget(nx, tol, toutMs, dwellMs)) {
      Serial.println(F("ERR leg relative"));
      return false;
    }
    p = nx;
    dir = -dir;
    if (verbose) {
      Serial.print(F("  rep ")); Serial.print(k+1); Serial.print(F("/")); Serial.println(reps);
    }
  }
  return true;
}

String line;

void help(){
  Serial.println(F("=== mightyZAP 17Lf Console TOTAL ==="));
  Serial.println(F("PWR/State: on | off | pause | stop | read | err | over"));
  Serial.println(F("Move: g <cnt> | gmm <mm> | j <dCnt> | jmm <dmm> | s <0..1000> | c <0..1600> | mw <cnt> <tol> <ms> | home"));
  Serial.println(F("Config ROM: accel <0..1000> | decel <0..1000> | cm <start 0..255> <end 0..255>"));
  Serial.println(F("            limit speed <0..1000> | limit current <0..1600> | mrate <-1000..1000>"));
  Serial.println(F("            pidc <P 0..255> <I 0..255> | pids <P 0..255> <I 0..255> <D 0..255> | folevel <1|2>"));
  Serial.println(F("            stroke <mm> | id <n> | baudraw <val> | baudbps <9600|19200|38400|57600|115200>"));
  Serial.println(F("            short <val> | long <val>"));
  Serial.println(F("I/O/LED:    led <mask> | io <idx 0..3> <val>"));
  Serial.println(F("Acciones:   act <0|1> | actset <idx 0..4> <fieldOffs> <v1> [v2 ...]"));
  Serial.println(F("Indirect:   indmap <slot 0..9> <addr> | indread [n] | indwrite <v1> [v2 ...]"));
  Serial.println(F("RAW:        r <addr> [count] | ri <addr> [count] | w <addr> <val> | wm <addr> <v1> <v2> ... | dump <a0> <a1>"));
  Serial.println(F("Rutinas:    sweep <cnt0> <cnt1> <reps> [tol] [msTout] [dwellMs]"));
  Serial.println(F("            sweepmm <mm0> <mm1> <reps> [tol] [msTout] [dwellMs]"));
  Serial.println(F("            cycle <dCnt> <reps> [tol] [msTout] [dwellMs]   (alternando +d/-d)"));
  Serial.println(F("System:     reset | restart | limits | stat | verbose <0|1> | help"));
  Serial.println(F("*Durante una rutina, presiona 'q' para ABORTAR*"));
}

void setup(){
  Serial.begin(115200);
  delay(200);
  Serial.println(F("\n[P1AM-200 + P1AM-SERIAL] mightyZAP 17Lf – Consola TOTAL"));

  serial_port_config(1, RS485_MODE);
  if (!MZ.begin(BAUD)) { Serial.println(F("ERR MZ.begin")); while(1){} }
  MZ.setTimeout(150);

  // Leer límites base y accel/decel
  readBlock(REG_SHORT_STROKE,1,&shortStroke);
  readBlock(REG_LONG_STROKE ,1,&longStroke);
  readBlock(REG_SPEED_LIMIT ,1,&speedLim);
  readBlock(REG_CURRENT_LIMIT,1,&currLim);
  uint16_t acc=0, dec=0;
  readBlock(REG_ACCEL,1,&acc);
  readBlock(REG_DECEL,1,&dec);

  Serial.print(F("Short="));   Serial.print(shortStroke);
  Serial.print(F(" Long="));    Serial.print(longStroke);
  Serial.print(F(" SpdLim="));  Serial.print(speedLim);
  Serial.print(F(" CurLim="));  Serial.print(currLim);
  Serial.print(F(" | Accel=")); Serial.print(acc);
  Serial.print(F(" | Decel=")); Serial.print(dec);
  Serial.print(F(" | stroke_mm=")); Serial.println(stroke_mm,2);

  help();
}

// ===== Comandos =====
void handle(String cmd){
  // tokeniza
  String tok[24]; int nt=0;
  for (int i=0;i<(int)cmd.length();){
    while (i<(int)cmd.length() && isspace(cmd[i])) i++;
    if (i>=(int)cmd.length()) break;
    int j=i; while (j<(int)cmd.length() && !isspace(cmd[j])) j++;
    tok[nt++] = cmd.substring(i,j);
    if (nt==24) break; i=j;
  }
  if (!nt) return;
  for (int k=0;k<nt;k++) tok[k].toLowerCase();
  auto num=[&](int k){ return parseNum(tok[k]); };

  String op=tok[0];
  if (op=="help"){ help(); return; }
  if (op=="verbose"&&nt>=2){ verbose=(num(1)!=0); Serial.println(String("verbose=")+verbose); return; }

  // Estado / potencia
  if (op=="on"){ Serial.println(writeReg(REG_FORCE_ONOFF,1)?F("Power ON"):F("ERR power")); return; }
  if (op=="off"){ Serial.println(writeReg(REG_FORCE_ONOFF,0)?F("Power OFF"):F("ERR power")); return; }
  if (op=="pause"){ Serial.println(writeReg(REG_PAUSE,1)?F("Pause=toggle"):F("ERR pause")); return; }
  if (op=="stop"){ Serial.println(writeReg(REG_STOP,1)?F("Stop sent"):F("ERR stop")); return; }
  if (op=="read"){ printStatus(); return; }
  if (op=="err"){ uint16_t e=0; if (readBlock(REG_HW_ERROR,1,&e)) { Serial.print(F("HW_ERROR=")); Serial.println(e); } else Serial.println(F("ERR read")); return; }
  if (op=="over"){ uint16_t o=0; if (readBlock(REG_PRESENT_OVERLOAD,1,&o)) { Serial.print(F("Overload%=")); Serial.println(o); } else Serial.println(F("ERR read")); return; }

  // Límites/estado
  if (op=="limits"){
    readBlock(REG_SHORT_STROKE,1,&shortStroke);
    readBlock(REG_LONG_STROKE ,1,&longStroke);
    readBlock(REG_SPEED_LIMIT ,1,&speedLim);
    readBlock(REG_CURRENT_LIMIT,1,&currLim);
    Serial.print(F("Short=")); Serial.print(shortStroke);
    Serial.print(F(" Long="));  Serial.print(longStroke);
    Serial.print(F(" SpdLim="));Serial.print(speedLim);
    Serial.print(F(" CurLim="));Serial.println(currLim);
    return;
  }
  if (op=="stat"){
    uint16_t acc=0, dec=0;
    readBlock(REG_ACCEL,1,&acc);
    readBlock(REG_DECEL,1,&dec);

    Serial.print(F("GoalSpeed="));     Serial.print(goalSpeed?goalSpeed:speedLim);
    Serial.print(F(" | GoalCurrent=")); Serial.print(goalCurrent?goalCurrent:currLim);
    Serial.print(F(" | Short="));      Serial.print(shortStroke);
    Serial.print(F(" | Long="));       Serial.print(longStroke);
    Serial.print(F(" | stroke_mm="));  Serial.print(stroke_mm,2);
    Serial.print(F(" | Accel="));      Serial.print(acc);
    Serial.print(F(" | Decel="));      Serial.println(dec);
    return;
  }

  // --- Movimiento
  if (op=="g" && nt>=2){
    uint16_t pos = clampPos(num(1));
    if (goalSpeed){
      uint16_t gs = goalSpeed; if (gs>speedLim) gs=speedLim;
      writeReg(REG_GOAL_SPEED, gs);
    }
    if (goalCurrent){
      uint16_t gc = goalCurrent; if (gc>currLim) gc=currLim;
      writeReg(REG_GOAL_CURRENT, gc);
    }
    bool ok = writeReg(REG_GOAL_POS,pos);
    if (ok) { Serial.print(F("Goal=")); Serial.println(pos); }
    else    { Serial.println(F("ERR")); }
    return;
  }

  if (op=="gmm" && nt>=2){
    uint16_t pos = clampPos(mm2cnt(tok[1].toFloat()));
    bool ok = writeReg(REG_GOAL_POS,pos);
    if (ok) { Serial.print(F("Goal(mm)=")); Serial.println(tok[1]); }
    else    { Serial.println(F("ERR")); }
    return;
  }

  if (op=="j" && nt>=2){
    uint16_t p=0;
    if(!readBlock(REG_PRESENT_POS,1,&p)){ Serial.println(F("ERR read pos")); return; }
    uint16_t nx = clampPos((int32_t)p + (int32_t)num(1));
    bool ok = writeReg(REG_GOAL_POS,nx);
    if (ok) { Serial.print(F("Jog->")); Serial.println(nx); }
    else    { Serial.println(F("ERR")); }
    return;
  }

  if (op=="jmm" && nt>=2){
    uint16_t p=0;
    if(!readBlock(REG_PRESENT_POS,1,&p)){ Serial.println(F("ERR read pos")); return; }
    uint16_t nx = clampPos((int32_t)p + (int32_t)mm2cnt(tok[1].toFloat()));
    bool ok = writeReg(REG_GOAL_POS,nx);
    if (ok) { Serial.print(F("Jog(mm)->")); Serial.println(tok[1]); }
    else    { Serial.println(F("ERR")); }
    return;
  }

  if (op=="s" && nt>=2){
    long sVal = num(1);
    if (sVal <= 0) { Serial.println(F("Vel invalida")); return; }
    if (sVal > 1000) sVal = 1000;
    goalSpeed = (uint16_t)sVal;
    uint16_t gs = goalSpeed; if (gs>speedLim) gs = speedLim;
    writeReg(REG_GOAL_SPEED, gs);
    Serial.print(F("GoalSpeed=")); Serial.println(goalSpeed);
    return;
  }

  if (op=="c" && nt>=2){
    long cVal = num(1);
    if (cVal <= 0) { Serial.println(F("Corr invalida")); return; }
    if (cVal > 1600) cVal = 1600;
    goalCurrent = (uint16_t)cVal;
    uint16_t gc = goalCurrent; if (gc>currLim) gc = currLim;
    writeReg(REG_GOAL_CURRENT, gc);
    Serial.print(F("GoalCurrent=")); Serial.println(goalCurrent);
    return;
  }

  if (op=="mw" && nt>=4){
    uint16_t pos=clampPos(num(1)); uint16_t tol=(uint16_t)num(2); uint32_t ms=(uint32_t)num(3);
    Serial.println(moveAndWait(pos,tol,ms)?F("OK in-position"):F("TIMEOUT/ERR"));
    return;
  }

  if (op=="home"){
    uint16_t pos=clampPos(shortStroke); bool ok=moveAndWait(pos,5,5000);
    Serial.println(ok?F("Homed"):F("Home failed")); return;
  }

  // Config ROM
  if (op=="accel" && nt>=2){
    long v=num(1); if (v<0) v=0; if (v>1000) v=1000;
    Serial.println(writeReg(REG_ACCEL,(uint16_t)v)?F("OK accel"):F("ERR")); return;
  }
  if (op=="decel" && nt>=2){
    long v=num(1); if (v<0) v=0; if (v>1000) v=1000;
    Serial.println(writeReg(REG_DECEL,(uint16_t)v)?F("OK decel"):F("ERR")); return;
  }
  if (op=="cm" && nt>=3){
    long st=num(1); if (st<0) st=0; if (st>255) st=255;
    long en=num(2); if (en<0) en=0; if (en>255) en=255;
    if (st<=en){ Serial.println(F("WARN: StartCM debe ser > EndCM")); }
    bool ok=writeReg(REG_START_CM,(uint16_t)st) && writeReg(REG_END_CM,(uint16_t)en);
    Serial.println(ok?F("OK CM"):F("ERR"));
    return;
  }
  if (op=="limit" && nt>=3){
    if (tok[1]=="speed"){
      long v=num(2); if (v<0) v=0; if (v>1000) v=1000;
      bool ok=writeReg(REG_SPEED_LIMIT,(uint16_t)v); if(ok) speedLim=(uint16_t)v;
      Serial.println(ok?F("OK SpeedLimit"):F("ERR")); return;
    }
    if (tok[1]=="current"){
      long v=num(2); if (v<0) v=0; if (v>1600) v=1600;
      bool ok=writeReg(REG_CURRENT_LIMIT,(uint16_t)v); if(ok) currLim=(uint16_t)v;
      Serial.println(ok?F("OK CurrentLimit"):F("ERR")); return;
    }
  }
  if (op=="mrate" && nt>=2){
    long sv=num(1); if (sv<-1000) sv=-1000; if (sv>1000) sv=1000;
    uint16_t u=(uint16_t)(int16_t)sv;
    Serial.println(writeReg(REG_MOTOR_OP_RATE,u)?F("OK MotorRate"):F("ERR")); return;
  }
  if (op=="pidc" && nt>=3){
    long P=num(1); if (P<0) P=0; if (P>255) P=255;
    long I=num(2); if (I<0) I=0; if (I>255) I=255;
    bool ok=writeReg(REG_CURR_P,(uint16_t)P) && writeReg(REG_CURR_I,(uint16_t)I);
    Serial.println(ok?F("OK PID Current"):F("ERR")); return;
  }
  if (op=="pids" && nt>=4){
    long P=num(1); if (P<0) P=0; if (P>255) P=255;
    long I=num(2); if (I<0) I=0; if (I>255) I=255;
    long D=num(3); if (D<0) D=0; if (D>255) D=255;
    bool ok=writeReg(REG_SPEED_P,(uint16_t)P) && writeReg(REG_SPEED_I,(uint16_t)I) && writeReg(REG_SPEED_D,(uint16_t)D);
    Serial.println(ok?F("OK PID Speed"):F("ERR")); return;
  }
  if (op=="folevel" && nt>=2){
    long v=num(1); if (v<1 || v>2){ Serial.println(F("1=Brake,2=Coast")); return; }
    Serial.println(writeReg(REG_FORCEOFF_LEVEL,(uint16_t)v)?F("OK ForceOffLevel"):F("ERR")); return;
  }
  if (op=="stroke" && nt>=2){ stroke_mm = tok[1].toFloat(); Serial.print(F("stroke_mm=")); Serial.println(stroke_mm,3); return; }
  if (op=="id" && nt>=2){
    uint16_t v=(uint16_t)num(1);
    bool ok = writeReg(REG_ID,v);
    Serial.println(ok?F("OK ID"):F("ERR"));
    if (ok && v<=247) MZ_ID=(uint8_t)v;
    return;
  }
  if (op=="baudraw" && nt>=2){
    uint16_t raw=(uint16_t)num(1);
    Serial.println(writeReg(REG_BAUD,raw)?F("OK Baud(raw)"):F("ERR"));
    Serial.println(F(">> Reinicia el actuador (restart) para aplicar."));
    return;
  }
  if (op=="baudbps" && nt>=2){
    uint32_t b=(uint32_t)num(1); uint16_t raw=0;
    if (b==115200) raw=8; else if (b==57600) raw=16; else if (b==38400) raw=32; else if (b==19200) raw=64; else if (b==9600) raw=128;
    if (!raw){ Serial.println(F("bps inválidos")); return; }
    if (!writeReg(REG_BAUD,raw)){ Serial.println(F("ERR write baud")); return; }
    Serial.print(F("OK Baud(raw)=")); Serial.println(raw);
    Serial.println(F(">> Ejecuta 'restart' para aplicar en el actuador."));
    return;
  }

  // LED / I/O
  if (op=="led" && nt>=2){ uint16_t m=(uint16_t)num(1); Serial.println(writeReg(REG_LED_COLOR,m)?F("OK LED"):F("ERR")); return; }
  if (op=="io" && nt>=3){
    uint16_t idx=(uint16_t)num(1); if (idx>3){ Serial.println(F("idx 0..3")); return; }
    uint16_t v=(uint16_t)num(2); Serial.println(writeReg(REG_EXTIO0+idx,v)?F("OK EXTIO"):F("ERR"));
    Serial.println(F(">> Puede requerir 'restart' del actuador para aplicar.")); return;
  }
  if (op=="short" && nt>=2) {
  long v = num(1);
  if (v < 0) v = 0;
  if (v > 10000) v = 10000;  // tope razonable
  bool ok = writeReg(REG_SHORT_STROKE, (uint16_t)v);
  if (ok) {
    shortStroke = (uint16_t)v;
    Serial.print(F("OK ShortStroke="));
    Serial.println(shortStroke);
    Serial.println(F(">> Ejecuta 'restart' para aplicar en el actuador."));
  } else {
    Serial.println(F("ERR short"));
  }
  return;
}

if (op=="long" && nt>=2) {
  long v = num(1);
  if (v < 0) v = 0;
  if (v > 10000) v = 10000;
  bool ok = writeReg(REG_LONG_STROKE, (uint16_t)v);
  if (ok) {
    longStroke = (uint16_t)v;
    Serial.print(F("OK LongStroke="));
    Serial.println(longStroke);
    Serial.println(F(">> Ejecuta 'restart' para aplicar en el actuador."));
  } else {
    Serial.println(F("ERR long"));
  }
  return;
}


  // Acciones
  if (op=="act" && nt>=2){ uint16_t v=(uint16_t)num(1); Serial.println(writeReg(REG_ACTION_ENABLE,(v?1:0))?F("OK ActionEnable"):F("ERR")); return; }
  if (op=="actset" && nt>=4){
    // actset <idx 0..4> <fieldOffset> <vals...>  (bloque base 0x3C + idx*10 words)
    uint16_t idx=(uint16_t)num(1); uint16_t offs=(uint16_t)num(2);
    if (idx>4){ Serial.println(F("idx 0..4")); return; }
    uint16_t base = REG_ACT0_TYPE + idx*10; // cada acción 10 palabras
    for (int k=3;k<nt;k++){
      if (!writeReg(base+offs+(k-3),(uint16_t)num(k))){ Serial.println(F("ERR actset")); return; }
    }
    Serial.println(F("OK actset (recuerda 'act 1' para ejecutar)"));
    return;
  }

  // Indirect
  if (op=="indmap" && nt>=3){
    uint16_t slot=(uint16_t)num(1); if (slot>9){ Serial.println(F("slot 0..9")); return; }
    uint16_t addr=(uint16_t)num(2);
    Serial.println(writeReg(REG_IND_ADDR0+slot,addr)?F("OK indmap"):F("ERR")); return;
  }
  if (op=="indread"){
    uint16_t n = (nt>=2)? (uint16_t)num(1) : 10; if (n>10) n=10;
    uint16_t buf[10]; if (!readBlock(REG_IND_DATA0,n,buf)){ Serial.println(F("ERR indread")); return; }
    for (uint16_t i=0;i<n;i++){ Serial.print(F("IND[")); Serial.print(i); Serial.print(F("]=")); Serial.println(buf[i]); }
    return;
  }
  if (op=="indwrite" && nt>=2){
    for (int k=1;k<nt;k++){ if (!writeReg(REG_IND_DATA0+(k-1),(uint16_t)num(k))){ Serial.println(F("ERR indwrite")); return; } }
    Serial.print(F("OK indwrite n=")); Serial.println(nt-1); return;
  }

  // ===== Rutinas de movimiento =====
  if (op=="sweep" && nt>=4) {
    uint16_t cnt0 = clampPos((uint16_t)num(1));
    uint16_t cnt1 = clampPos((uint16_t)num(2));
    uint16_t reps = (uint16_t)num(3);
    uint16_t tol  = (nt>=5)? (uint16_t)num(4) : 5;        // tol por defecto 5 cuentas
    uint32_t tout = (nt>=6)? (uint32_t)num(5) : 5000;     // timeout 5 s por tramo
    uint32_t dwell= (nt>=7)? (uint32_t)num(6) : 100;      // dwell 100 ms por extremo

    bool ok = runSweepCnt(cnt0, cnt1, reps, tol, tout, dwell);
    Serial.println(ok?F("OK sweep"):F("ERR/ABORT sweep"));
    return;
  }

  if (op=="sweepmm" && nt>=4) {
    float mm0 = tok[1].toFloat();
    float mm1 = tok[2].toFloat();
    uint16_t reps = (uint16_t)num(3);
    uint16_t tol  = (nt>=5)? (uint16_t)num(4) : 5;
    uint32_t tout = (nt>=6)? (uint32_t)num(5) : 5000;
    uint32_t dwell= (nt>=7)? (uint32_t)num(6) : 100;

    bool ok = runSweepMM(mm0, mm1, reps, tol, tout, dwell);
    Serial.println(ok?F("OK sweepmm"):F("ERR/ABORT sweepmm"));
    return;
  }

  if (op=="cycle" && nt>=3) {
    int32_t dCnt = (int32_t)num(1);
    uint16_t reps = (uint16_t)num(2);
    uint16_t tol  = (nt>=4)? (uint16_t)num(3) : 5;
    uint32_t tout = (nt>=5)? (uint32_t)num(4) : 5000;
    uint32_t dwell= (nt>=6)? (uint32_t)num(5) : 100;

    bool ok = runCycleRel(dCnt, reps, tol, tout, dwell);
    Serial.println(ok?F("OK cycle"):F("ERR/ABORT cycle"));
    return;
  }

  // Acceso crudo
  if (op=="r" && nt>=2){ uint16_t addr=(uint16_t)num(1); uint16_t cnt=(nt>=3)?(uint16_t)num(2):1; dumpHR(addr,cnt); return; }

  // FIX ri: usa 'take' correctamente
  if (op=="ri" && nt>=2){
    uint16_t addr=(uint16_t)num(1);
    uint16_t cnt =(nt>=3)? (uint16_t)num(2) : 1;
    const uint16_t CH=16;
    uint16_t p=addr;

    while (cnt){
      uint16_t take = (cnt>CH)? CH : cnt;
      uint16_t buf[CH];
      if (!readBlock(p,take,buf,true)){
        Serial.println(F("ERR IR"));
        return;
      }
      for(uint16_t i=0;i<take;i++){
        Serial.print(F("  (IR)[")); printHex(p+i); Serial.print(F("] = "));
        Serial.println(buf[i]);
      }
      p += take;
      cnt -= take;
    }
    return;
  }

  if (op=="w" && nt>=3){
    uint16_t addr=(uint16_t)num(1); uint16_t val=(uint16_t)num(2);
    bool ok=writeReg(addr,val);
    Serial.print(ok?F("OK "):F("ERR "));
    Serial.print(F("W[")); printHex(addr); Serial.print(F("]="));
    Serial.println(val);
    return;
  }
  if (op=="wm" && nt>=3){
    uint16_t addr=(uint16_t)num(1);
    for (int k=2;k<nt;k++){
      if(!writeReg(addr+(k-2),(uint16_t)num(k))){ Serial.println(F("ERR wm")); return; }
    }
    Serial.print(F("OK WM regs=")); Serial.println(nt-2); return;
  }
  if (op=="dump" && nt>=3){
    uint16_t a0=(uint16_t)num(1); uint16_t a1=(uint16_t)num(2); if (a1<a0){ Serial.println(F("rangos invertidos")); return; }
    dumpHR(a0,a1-a0+1); return;
  }

  // Sistema
  if (op=="reset"){ Serial.println(writeReg(REG_RESET,1)?F("OK reset (actuador reiniciará)"):F("ERR reset")); return; }
  if (op=="restart"){ Serial.println(writeReg(REG_RESTART,1)?F("OK restart"):F("ERR restart")); return; }

  Serial.println(F("?? comando no reconocido (help)"));
}

void loop(){
  // Procesa comandos de línea
  while (Serial.available()){
    char c=(char)Serial.read();
    if (c=='\r' || c=='\n'){
      if (line.length()){
        handle(line);
        line="";
      }
    } else {
      line+=c;
    }
  }
}

