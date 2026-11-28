#include <Arduino.h>
#include <MsTimer2.h>
#include <EEPROM.h>
#include "peripheral.h"
#include "runlog.h"

// =====================================================================
//  parameters
// =====================================================================

// EEPROM address of motion parameters
#define EEPROM_KP   0 // Kp*80
#define EEPROM_KD   1 // Kd*20
#define EEPROM_VN   2 // vNormal*100
#define EEPROM_LR   3 // LRratio*100
#define EEPROM_TF   4 // tm1cm
#define EEPROM_TT   5 // tm10deg
#define EEPROM_VMIN 6 // vMin*100 (int8, -100..0)

// default values (used when EEPROM is not written)
#define DEFAULT_KP      0.5
#define DEFAULT_KD      2.0
#define DEFAULT_VN      0.3
#define DEFAULT_LR      1.4
#define DEFAULT_TM1CM   90
#define DEFAULT_TM10DEG 4

float Kp;              // P gain of line trace
float Kd;              // D gain of line trace
float vBase;           // base speed of line trace (command 'v' / EEPROM)
float vNormal;         // current speed of line trace (changed by color commands)
float vVerySlow, vSlow, vFast, vVeryFast; // relative to vBase
float vMin;            // min speed of inner wheel in line trace (<0: inner wheel reverses on sharp curves)
float LRratio;         // right motor PWM ratio (used in setMotorSpeed)
uint8_t tm1cm;         // [ms] to go 1cm at V_MOTION
uint8_t tm10deg;       // [ms] to turn 1deg at V_MOTION (name is kept for compatibility of command 'g')

#define V_MOTION 0.3   // speed of turn / go forward (U-turn, turn at cross, micro:bit commands)

// line trace
#define REVERSE_LINE_TH 1.5 // |line| >= this: inner wheel may reverse down to vMin
#define LOST_TURN_TH    1.0 // line lost with |last line| > this: turn to that side to find the line
#define TIME_NOLINE     50  // [x10ms] line lost for this time -> stop
#define RUNLOG_MIN_SAVE 8   // save run log only if enough samples (avoid overwriting by lifting robot after reset)

// cross detection
#define CROSS_ON_N        2    // [samples] all PDs black must continue (noise rejection)
#define CROSS_OFF_N       3    // [samples] non-cross must continue to re-arm (no double detection)
#define CROSS_CENTER_TH   0.8  // filtered |line| must be below this before the cross
#define CROSS_AVG_K       0.25 // low-pass coefficient for lineAbsAvg
#define DELAY_AFTER_CROSS 30   // [x10ms] go forward after the cross before turning (wheel axis to the center)

// turn with line search (U-turn / left/right at cross)
//   1) blind turn for MIN_DEG (the line under the sensors at the start is ignored)
//   2) continue turning until the inner photo reflectors (L1/R1) see the line, up to MAX_DEG
//   then the line trace takes over.
#define TURN_UTURN_MIN_DEG 120 // [deg]
#define TURN_UTURN_MAX_DEG 270 // [deg]
#define TURN_CROSS_MIN_DEG 50  // [deg] (the forward branch of the cross must be passed)
#define TURN_CROSS_MAX_DEG 150 // [deg]
#define TURN_FOUND_N       2   // [samples] line must be seen continuously to finish the turn

// color command
#define COLOR_MARK_TH  10 // [samples] filtered color must continue to be accepted as a mark
#define COLOR_END_TH   20 // [samples] white/black must continue to terminate a color command
#define COLOR_FILTER_N 5  // window size of majority filter for raw color
#define GREEN_SPIKE_TH 3  // [samples] green after black/white shorter than this is ignored
                          // (corner of black area is often misclassified as green)
#define MAX_COLOR_CMD  10
#define PAUSE_TIME     300 // [x10ms]
// the U-turn marker (RBR) is a palindrome: after the U-turn the robot runs over the same marker
// again and would detect U-turn again. color commands are ignored for this time after the U-turn.
#define COLOR_IGNORE_AFTER_UTURN 150 // [x10ms]

// color mark command (3=R / 4=G / 5=B)
#define COLOR_CMD_VERY_SLOW        "435" // GRB
#define COLOR_CMD_SLOW             "345" // RGB
#define COLOR_CMD_NORMAL           "343" // RGR
#define COLOR_CMD_FAST             "543" // BGR
#define COLOR_CMD_VERY_FAST        "534" // BRG
#define COLOR_CMD_PAUSE            "535" // BRB
#define COLOR_CMD_LEFT_AT_CROSS    "453" // GBR
#define COLOR_CMD_FORWARD_AT_CROSS "545" // BGB
#define COLOR_CMD_RIGHT_AT_CROSS   "454" // GBG
#define COLOR_CMD_UTURN            "353" // RBR
#define COLOR_CMD_GO_BACK          "434" // GRG
// pending commands: JUMP_LEFT, JUMP_FORWARD, JUMP_RIGHT, JUMP_HURRICANE, ZIGZAG, SPIN

// micro:bit command motion
#define SKATE_CYCLE 100 // [x10ms]
#define ZIGZAG_STEP 100 // [x10ms] half cycle
#define ZIGZAG_TURN 50  // [x10ms] turn time

// battery
#define LOW_BATTERY_TH_HL     3.5 // [V], with LDO of Vdrop=0.2V
#define LOW_BATTERY_TH_LH     4.0 // [V], with LDO of Vdrop=0.2V
#define N_SUM_BATTERY_VOLTAGE 50

// =====================================================================
//  state
// =====================================================================

// motion types (micro:bit command mode, and turns in line trace mode)
#define MOTION_NONE       0
#define MOTION_FWD        1
#define MOTION_BWD        2
#define MOTION_TURN_LEFT  3
#define MOTION_TURN_RIGHT 4
#define MOTION_ZIGZAG     5
#define MOTION_SKATE      6

// command at the next cross
#define CROSS_NONE         0
#define CROSS_WAIT_FORWARD 1 // waiting for the cross
#define CROSS_WAIT_LEFT    2
#define CROSS_WAIT_RIGHT   3
#define CROSS_PASS_LEFT    4 // cross detected: going forward, then turn
#define CROSS_PASS_RIGHT   5

uint8_t fLineTrace = 1; // line trace mode (0: micro:bit command mode)
uint8_t fMotion = MOTION_NONE;
uint8_t fPause = 0;
uint8_t crossCmd = CROSS_NONE;
uint8_t dirTrace = 0;   // 1: go back
uint8_t fDebug = 0;     // debug output of sensor data (1-5: color logging, 6: all sensor values)

volatile uint16_t tm10ms = 0; // motion timer, decremented in timerISR (use readTm10ms() / setTm10ms())
volatile uint8_t tmIgnoreColorCmd = 0;

// line trace
float vL = 0.0, vR = 0.0;   // left/right motor speed
float line_previous = 0;    // last VALID line value (kept while line is lost)
uint8_t fLinePrevValid = 0; // line_previous was measured in the previous loop
uint8_t fNoLine = 0;
uint8_t cntNoLine = 0;      // [x10ms] counted in timerISR while fNoLine
uint8_t fLogSaved = 0;      // run log already saved for this line lost

// cross detection
uint8_t fCross = 0;      // cross detected (re-armed after CROSS_OFF_N)
uint8_t cntCrossOn = 0;  // [samples] cross condition continued
uint8_t cntCrossOff = 0; // [samples] non-cross condition continued
float lineAbsAvg = 0.0;  // low-pass filtered |line| (center check before cross)

// turn
uint16_t tmTurnSearch = 0; // line search is enabled when tm10ms <= this
uint8_t cntTurnFound = 0;
uint8_t fTurnIsUturn = 0;

// color command
char ColorCmds[MAX_COLOR_CMD + 1];
uint16_t ColorSegLen[MAX_COLOR_CMD]; // length (samples) of each color segment
uint8_t nColorCmd = 0;
uint8_t pColor = COLOR_WHITE;
uint8_t nColorContinuous = 0;
uint8_t colorHist[COLOR_FILTER_N];
uint8_t pColorHist = 0;
uint8_t filteredColor = COLOR_WHITE;
uint8_t colorBeforeGreen = COLOR_WHITE; // last non-green raw color
uint8_t nGreen = 0;                     // consecutive raw green samples

// micro:bit command motion
double leftDevi = 1.0, rightDevi = 1.0;
uint8_t tSkate = 0;
uint8_t stateZigzag = 0;

// LED message (blink timing is counted in timerISR, LED is written in updateLEDmsg() in loop)
uint8_t stLEDmsg = LEDMSG_NONE;
volatile uint8_t fLEDmsg = 0;      // blink phase (0-9)
volatile uint8_t fLEDupdate = 0;   // blink phase changed: LED must be written
uint8_t cntLEDmsg = 0;

// battery
float sumBatteryVoltage = 0.0;
uint8_t nSumBatteryVoltage = 0;
float BatteryVoltage = 0.0;

// serial
#define N_BUF 64
char buf[N_BUF];
uint8_t pBuf = 0;

// =====================================================================
//  timer (every 10ms)
// =====================================================================

void timerISR()
{
	if (tm10ms > 0) tm10ms--;
	if (tmIgnoreColorCmd > 0) tmIgnoreColorCmd--;
	if (fMotion == MOTION_SKATE){
		leftDevi = 1.0 + 0.3 * sin((double)tSkate / (double)SKATE_CYCLE * 2 * 3.14);
		rightDevi = 1.0 - 0.3 * sin((double)tSkate / (double)SKATE_CYCLE * 2 * 3.14);
		tSkate = (tSkate + 1) % SKATE_CYCLE;
	}
	if (fMotion == MOTION_ZIGZAG){
		stateZigzag = (stateZigzag + 1) % (ZIGZAG_STEP * 2);
	}
	// LED is NOT written here: setLED (NeoPixel show) in ISR breaks the data when the main loop
	// is also writing the LED (readSensor shows the detected color)
	if (stLEDmsg != LEDMSG_NONE){
		if (++cntLEDmsg > 10){
			cntLEDmsg = 0;
			fLEDmsg = (fLEDmsg + 1) % 10;
			fLEDupdate = 1;
		}
	}
	if (fNoLine == 1){
		if (cntNoLine < TIME_NOLINE) cntNoLine++;
	}
	else cntNoLine = 0;
}

// tm10ms is 16bit and changed in ISR: access atomically
uint16_t readTm10ms()
{
	noInterrupts();
	uint16_t t = tm10ms;
	interrupts();
	return(t);
}

void setTm10ms(uint16_t t)
{
	noInterrupts();
	tm10ms = t;
	interrupts();
}

// =====================================================================
//  utilities
// =====================================================================

// color logging mode (Dk, Dr, Dg, Dy, Dw): motors stopped, messages suppressed
// ('D' alone = fDebug 6: sensor values are printed while running normally)
uint8_t isColorLogging()
{
	return(fDebug >= 1 && fDebug <= 5);
}

void logln(const __FlashStringHelper *s)
{
	if (!isColorLogging()) Serial.println(s);
}

// set base speed (current speed is also reset to it)
void setBaseSpeed(float v)
{
	vBase = v;
	vNormal = v;
	vVerySlow = v * 0.5;
	vSlow = v * 0.6;
	vFast = v * 1.5;
	vVeryFast = v * 2.0;
}

void loadParams()
{
	uint8_t b;
	b = EEPROM.read(EEPROM_KP); Kp = (b < 255) ? b / 80.0 : DEFAULT_KP;
	b = EEPROM.read(EEPROM_KD); Kd = (b < 255) ? b / 20.0 : DEFAULT_KD;
	b = EEPROM.read(EEPROM_VN); setBaseSpeed((b < 100) ? b / 100.0 : DEFAULT_VN);
	b = EEPROM.read(EEPROM_LR); LRratio = (b < 255) ? b / 100.0 : DEFAULT_LR;
	b = EEPROM.read(EEPROM_TF); tm1cm = (b < 255) ? b : DEFAULT_TM1CM;
	b = EEPROM.read(EEPROM_TT); tm10deg = (b < 255) ? b : DEFAULT_TM10DEG;
	int8_t m = (int8_t)EEPROM.read(EEPROM_VMIN);
	vMin = (m >= -100 && m <= 0) ? m / 100.0 : MIN_V;
}

void saveParams()
{
	EEPROM.write(EEPROM_KP, (uint8_t)(Kp * 80));
	EEPROM.write(EEPROM_KD, (uint8_t)(Kd * 20));
	EEPROM.write(EEPROM_VN, (uint8_t)(vBase * 100)); // not the speed changed by color commands
	EEPROM.write(EEPROM_LR, (uint8_t)(LRratio * 100));
	EEPROM.write(EEPROM_TF, tm1cm);
	EEPROM.write(EEPROM_TT, tm10deg);
	EEPROM.write(EEPROM_VMIN, (uint8_t)(int8_t)(vMin * 100 - 0.5));
}

void printParams()
{
	Serial.print(F("Kp(k)=")); Serial.print(Kp);
	Serial.print(F(" Kd(K)=")); Serial.print(Kd);
	Serial.print(F(" V(v)=")); Serial.print(vBase);
	Serial.print(F(" Vnow=")); Serial.print(vNormal);
	Serial.print(F(" LRr(r)=")); Serial.print(LRratio);
	Serial.print(F(" tm1cm(f)=")); Serial.print(tm1cm);
	Serial.print(F(" tm10deg(g)=")); Serial.print(tm10deg);
	Serial.print(F(" Vmin(m)=")); Serial.print(vMin);
	Serial.print(F(" log(L)=")); Serial.println(runlogDecim);
}

float getBatteryVoltage()
{
	return(analogRead(A6) * (3.3 / 0.6) / 1023.0); // Vbat = VDD * 0.6
}

void updateBattery()
{
	sumBatteryVoltage += getBatteryVoltage();
	if (++nSumBatteryVoltage < N_SUM_BATTERY_VOLTAGE) return;
	BatteryVoltage = sumBatteryVoltage / N_SUM_BATTERY_VOLTAGE;
	sumBatteryVoltage = 0;
	nSumBatteryVoltage = 0;
	if (stLEDmsg != LEDMSG_LOW_BATTERY){
		if (BatteryVoltage <= LOW_BATTERY_TH_HL) stLEDmsg = LEDMSG_LOW_BATTERY;
	}
	else{
		if (BatteryVoltage >= LOW_BATTERY_TH_LH) stLEDmsg = LEDMSG_NONE;
	}
}

// blink LED message (low battery / line lost / micro:bit mode)
void updateLEDmsg()
{
	if (fLEDupdate == 0) return;
	fLEDupdate = 0;
	uint8_t phase = fLEDmsg;
	if (stLEDmsg == LEDMSG_LOW_BATTERY){
		if ((phase % 2) == 1) setLED(20, 0, 0); // red
		else setLED(0, 0, 0);
	}
	else if (stLEDmsg == LEDMSG_LOST_LINE){
		if ((phase % 2) == 1) setLED(20, 20, 0); // yellow
		else setLED(0, 0, 0);
	}
	else if (stLEDmsg == LEDMSG_MICROBIT){
		if (phase > 5) setLED(10, 0, 10); // purple
		else setLED(0, 0, 0);
	}
}

// =====================================================================
//  color command (noise rejection)
// =====================================================================

uint8_t isColorMark(uint8_t c)
{
	return(c == COLOR_RED || c == COLOR_GREEN || c == COLOR_BLUE);
}

// reset color filter and color command buffer
void resetColorDetection()
{
	for (uint8_t i = 0; i < COLOR_FILTER_N; i++) colorHist[i] = COLOR_WHITE;
	pColorHist = 0;
	filteredColor = COLOR_WHITE;
	pColor = COLOR_WHITE;
	nColorContinuous = 0;
	nColorCmd = 0;
	colorBeforeGreen = COLOR_WHITE;
	nGreen = 0;
}

// remove short green spike after black/white
// (replaced by the preceding color: black -> black, white -> white)
// green after red/blue (inside a color mark sequence) is passed through
uint8_t removeGreenSpike(uint8_t c)
{
	if (c != COLOR_GREEN){
		nGreen = 0;
		colorBeforeGreen = c;
		return(c);
	}
	if (nGreen < 255) nGreen++;
	if ((colorBeforeGreen == COLOR_BLACK || colorBeforeGreen == COLOR_WHITE) && nGreen < GREEN_SPIKE_TH){
		return(colorBeforeGreen);
	}
	return(c);
}

// majority filter of raw color: isolated misclassification is ignored
// (tie keeps previous result for hysteresis)
uint8_t filterColor(uint8_t c)
{
	uint8_t cnt[COLOR_CROSS + 1];
	colorHist[pColorHist] = c;
	pColorHist = (pColorHist + 1) % COLOR_FILTER_N;
	for (uint8_t i = 0; i <= COLOR_CROSS; i++) cnt[i] = 0;
	for (uint8_t i = 0; i < COLOR_FILTER_N; i++){
		if (colorHist[i] <= COLOR_CROSS) cnt[colorHist[i]]++;
	}
	uint8_t best = filteredColor;
	for (uint8_t i = 0; i <= COLOR_CROSS; i++){
		if (cnt[i] > cnt[best]) best = i;
	}
	filteredColor = best;
	return(best);
}

// remove one color segment from the command buffer
void removeColorSeg(uint8_t idx)
{
	for (uint8_t i = idx; i < nColorCmd - 1; i++){
		ColorCmds[i] = ColorCmds[i + 1]; ColorSegLen[i] = ColorSegLen[i + 1];
	}
	nColorCmd--;
}

// remove spurious color segments (e.g. mixed color at mark boundary)
// shortest segments are removed until 3 colors remain
void pruneColorCmds()
{
	while (nColorCmd > 3){
		uint8_t iMin = 0;
		for (uint8_t i = 1; i < nColorCmd; i++){
			if (ColorSegLen[i] < ColorSegLen[iMin]) iMin = i;
		}
		removeColorSeg(iMin);
		// merge neighbors of same color (e.g. R,x,R -> R)
		if (iMin > 0 && iMin < nColorCmd && ColorCmds[iMin - 1] == ColorCmds[iMin]){
			ColorSegLen[iMin - 1] += ColorSegLen[iMin];
			removeColorSeg(iMin);
		}
	}
}

// =====================================================================
//  line trace motions
// =====================================================================

// start turn with line search (dir = MOTION_TURN_LEFT / MOTION_TURN_RIGHT)
void startTurn(uint8_t dir, uint16_t minDeg, uint16_t maxDeg, uint8_t fUturn)
{
	uint16_t tMax = (uint16_t)tm10deg * maxDeg / 10;
	uint16_t tMin = (uint16_t)tm10deg * minDeg / 10;
	tmTurnSearch = (tMax > tMin) ? (tMax - tMin) : 0;
	cntTurnFound = 0;
	fTurnIsUturn = fUturn;
	fMotion = dir;
	fNoLine = 0; cntNoLine = 0;
	setTm10ms(tMax);
}

// hand over to line trace after a turn / pause: clear state measured before the motion
// (otherwise d_line is computed against line_previous before the motion -> big D kick)
void resetLineTraceState(float linePrev)
{
	line_previous = linePrev; // used only when the line is lost: search to this side
	fLinePrevValid = 0;       // no D term for the first sample
	fNoLine = 0; cntNoLine = 0;
	vL = vNormal; vR = vNormal;
	fCross = 1; cntCrossOn = 0; cntCrossOff = 0; // re-arm cross detection only after leaving the cross
	resetColorDetection();
}

void endTurn(uint8_t fFound)
{
	uint8_t fLeft = (fMotion == MOTION_TURN_LEFT);
	if (!isColorLogging()){
		Serial.print(F("turn end, line ")); Serial.println(fFound ? F("found") : F("NOT found"));
	}
	fMotion = MOTION_NONE;
	crossCmd = CROSS_NONE;
	// the line comes from the turning side: if lost just after the turn, keep searching to that side
	resetLineTraceState(fLeft ? -2.0 : 2.0);
	if (fTurnIsUturn) tmIgnoreColorCmd = COLOR_IGNORE_AFTER_UTURN;
	fTurnIsUturn = 0;
}

// U-turn / turn at cross
void turnStep()
{
	fNoLine = 0; cntNoLine = 0;
	if (fMotion == MOTION_TURN_LEFT) setMotorSpeed(-V_MOTION, V_MOTION);
	else setMotorSpeed(V_MOTION, -V_MOTION);
	uint16_t t = readTm10ms();
	if (t == 0){
		// not found within MAX_DEG: line trace (stops after TIME_NOLINE if lost)
		endTurn(0);
		return;
	}
	if (t > tmTurnSearch) return; // blind turn
	// line search: inner photo reflectors (L1/R1) see black
	SensorData sd = readSensor();
	if (sd.pd & (PD_BIT_L1 | PD_BIT_R1)){
		if (++cntTurnFound >= TURN_FOUND_N) endTurn(1);
	}
	else cntTurnFound = 0;
}

void pauseStep()
{
	fNoLine = 0; cntNoLine = 0;
	setMotorSpeed(0, 0);
	if (readTm10ms() == 0){
		fPause = 0;
		resetLineTraceState(line_previous);
	}
}

// go forward after the cross (wheel axis to the center of the cross), then turn
void passCrossStep()
{
	fNoLine = 0; cntNoLine = 0;
	if (readTm10ms() > 0) setMotorSpeed(V_MOTION, V_MOTION);
	else startTurn((crossCmd == CROSS_PASS_LEFT) ? MOTION_TURN_LEFT : MOTION_TURN_RIGHT,
	               TURN_CROSS_MIN_DEG, TURN_CROSS_MAX_DEG, 0);
}

// returns 1 if a motion (turn / pause) is started
uint8_t executeColorCommand(const char *cmd)
{
	if (strcmp(cmd, COLOR_CMD_VERY_SLOW) == 0){ logln(F("CMD:veryslow")); vNormal = vVerySlow; }
	else if (strcmp(cmd, COLOR_CMD_SLOW) == 0){ logln(F("CMD:slow")); vNormal = vSlow; }
	else if (strcmp(cmd, COLOR_CMD_NORMAL) == 0){ logln(F("CMD:normal")); vNormal = vBase; }
	else if (strcmp(cmd, COLOR_CMD_FAST) == 0){ logln(F("CMD:fast")); vNormal = vFast; }
	else if (strcmp(cmd, COLOR_CMD_VERY_FAST) == 0){ logln(F("CMD:veryfast")); vNormal = vVeryFast; }
	else if (strcmp(cmd, COLOR_CMD_LEFT_AT_CROSS) == 0){ logln(F("CMD:left at cross")); crossCmd = CROSS_WAIT_LEFT; }
	else if (strcmp(cmd, COLOR_CMD_FORWARD_AT_CROSS) == 0){ logln(F("CMD:forward at cross")); crossCmd = CROSS_WAIT_FORWARD; }
	else if (strcmp(cmd, COLOR_CMD_RIGHT_AT_CROSS) == 0){ logln(F("CMD:right at cross")); crossCmd = CROSS_WAIT_RIGHT; }
	else if (strcmp(cmd, COLOR_CMD_GO_BACK) == 0){ logln(F("CMD:go back")); dirTrace = 1 - dirTrace; }
	else if (strcmp(cmd, COLOR_CMD_PAUSE) == 0){
		logln(F("CMD:pause"));
		fPause = 1;
		setTm10ms(PAUSE_TIME);
		return(1);
	}
	else if (strcmp(cmd, COLOR_CMD_UTURN) == 0){
		logln(F("CMD:u-turn"));
		startTurn(MOTION_TURN_LEFT, TURN_UTURN_MIN_DEG, TURN_UTURN_MAX_DEG, 1);
		return(1);
	}
	return(0);
}

// color command detection. returns 1 if a motion (turn / pause) is started
uint8_t detectColorCommand(uint8_t color)
{
	if (color == pColor){
		if (nColorContinuous < 255) nColorContinuous++;
	}
	else nColorContinuous = 0;
	pColor = color;
	if (nColorContinuous <= COLOR_MARK_TH) return(0); // spike noise

	if (isColorMark(color)){
		if (nColorCmd > 0 && ColorCmds[nColorCmd - 1] == '0' + color){
			// same mark continues (also after short white/black glitch)
			if (ColorSegLen[nColorCmd - 1] < 65535) ColorSegLen[nColorCmd - 1]++;
		}
		else{
			// new color mark
			if (nColorCmd == MAX_COLOR_CMD) nColorCmd = 0; // buffer full, discard
			ColorCmds[nColorCmd] = '0' + color;
			ColorSegLen[nColorCmd] = nColorContinuous;
			nColorCmd++;
		}
		return(0);
	}
	if (nColorCmd == 0 || nColorContinuous <= COLOR_END_TH) return(0);

	// end of color command (white/black continued enough)
	pruneColorCmds();
	ColorCmds[nColorCmd] = '\0';
	if (!isColorLogging()){
		Serial.print(nColorCmd); Serial.print('*'); Serial.println(ColorCmds);
	}
	uint8_t fStarted = 0;
	if (nColorCmd == 3){
		if (tmIgnoreColorCmd > 0) logln(F("CMD ignored (after u-turn)"));
		else fStarted = executeColorCommand(ColorCmds);
	}
	nColorCmd = 0;
	return(fStarted);
}

// P/D control of line trace and line lost handling
void controlLine(float line, uint8_t fLineValid, float d_line)
{
	uint8_t fSaveLog = 0;
	if (!fLineValid){
		// lost = all photo reflectors (and color sensor) see white
		if (fNoLine == 0){
			// just lost: if the line was at the side, turn to that side to find it again.
			// if it was near the center (color mark, gap), keep the current motion.
			if (line_previous > LOST_TURN_TH){ vL = vNormal; vR = vMin; }
			else if (line_previous < -LOST_TURN_TH){ vL = vMin; vR = vNormal; }
			if (!isColorLogging()) runlogRecord(0.0, vL, vR, 1);
		}
		fNoLine = 1; // cntNoLine is counted in timerISR
		if (cntNoLine == TIME_NOLINE){
			// line lost for a while, stop
			vL = 0.0; vR = 0.0;
			if (stLEDmsg != LEDMSG_LOW_BATTERY) stLEDmsg = LEDMSG_LOST_LINE;
			if (fLogSaved == 0){ fLogSaved = 1; fSaveLog = 1; }
		}
	}
	else{
		fNoLine = 0;
		fLogSaved = 0;
		if (stLEDmsg != LEDMSG_LOW_BATTERY) stLEDmsg = LEDMSG_NONE;
		// P control (line > 0: line at right, turn right)
		vL = vNormal; vR = vNormal;
		if (line > 0.0) vR -= Kp * line;
		else if (line < 0.0) vL += Kp * line;
		// D control (line moving to right -> turn right more)
		vL += d_line * Kd;
		vR -= d_line * Kd;
		// inner wheel may reverse (vMin < 0) only when the line is at an outer sensor (sharp curve).
		// near the center it stops at 0, otherwise the robot rocks back and forth on a straight line.
		float vLow = (fabs(line) >= REVERSE_LINE_TH) ? vMin : 0.0;
		vL = constrain(vL, vLow, MAX_V);
		vR = constrain(vR, vLow, MAX_V);
		if (!isColorLogging()) runlogRecord(line, vL, vR, 0);
	}

	if (isColorLogging()){
		setMotorSpeed(0, 0);
		return;
	}
	if (dirTrace == 0) setMotorSpeed(vL, vR);
	else setMotorSpeed(-vR, -vL);
	// save run log while stopped (blocking < 1s)
	if (fSaveLog && runlogCount() >= RUNLOG_MIN_SAVE){
		runlogSave(RUNLOG_REASON_LOST, Kp, Kd, vNormal, vMin);
	}
}

// cross = ALL photo reflectors (L2, L1, R1, R2) see black at the same time,
//         for CROSS_ON_N samples, while the robot was on the line center just before.
// (a thick line covers L1+C+R1, and on a curve it spreads to ONE outer sensor.
//  a cross bar spreads to BOTH sides symmetrically.)
void detectCross(const SensorData &sd, uint8_t fLineValid)
{
	uint8_t fCrossCand = fLineValid && ((sd.pd & PD_BIT_ALL) == PD_BIT_ALL);
	if (fCrossCand){
		cntCrossOff = 0;
		if (cntCrossOn < 255) cntCrossOn++;
	}
	else{
		cntCrossOn = 0;
		if (cntCrossOff < 255) cntCrossOff++;
		if (cntCrossOff >= CROSS_OFF_N) fCross = 0; // re-arm after the cross is passed
		// filtered |line| before the cross (not updated on the cross itself)
		if (fLineValid) lineAbsAvg += (fabs(sd.line) - lineAbsAvg) * CROSS_AVG_K;
	}
	if (!(fCrossCand && cntCrossOn >= CROSS_ON_N && fCross == 0 && lineAbsAvg < CROSS_CENTER_TH)) return;

	fCross = 1;
	if (!isColorLogging()){
		Serial.print(F("cross ")); Serial.print(crossCmd);
		Serial.print(' '); Serial.println(lineAbsAvg);
	}
	if (crossCmd == CROSS_WAIT_LEFT){
		logln(F("turn left at cross"));
		crossCmd = CROSS_PASS_LEFT;
		setTm10ms(DELAY_AFTER_CROSS);
	}
	else if (crossCmd == CROSS_WAIT_RIGHT){
		logln(F("turn right at cross"));
		crossCmd = CROSS_PASS_RIGHT;
		setTm10ms(DELAY_AFTER_CROSS);
	}
	else if (crossCmd == CROSS_WAIT_FORWARD){
		logln(F("go forward at cross"));
		crossCmd = CROSS_NONE;
	}
}

void lineTraceStep()
{
	SensorData sd = readSensor();
	uint8_t color = filterColor(removeGreenSpike(sd.color)); // noise rejection (color command only)

	// differential of line value
	// (only between two valid samples: avoids a spike when the line is found again after lost)
	uint8_t fLineValid = (sd.line > LINE_LOST_VALUE);
	float d_line = (fLineValid && fLinePrevValid) ? (sd.line - line_previous) : 0.0;
	if (fLineValid) line_previous = sd.line;
	fLinePrevValid = fLineValid;

	if (detectColorCommand(color)) return; // turn / pause started
	controlLine(sd.line, fLineValid, d_line);
	detectCross(sd, fLineValid);
}

// line trace mode: only ONE of the motions is executed in a loop
// (the line trace must not overwrite the motor speed during turn / pause / passing cross)
void lineTraceMode()
{
	if (fMotion == MOTION_TURN_LEFT || fMotion == MOTION_TURN_RIGHT) turnStep();
	else if (fPause) pauseStep();
	else if (crossCmd == CROSS_PASS_LEFT || crossCmd == CROSS_PASS_RIGHT) passCrossStep();
	else lineTraceStep();
}

void startLineTrace()
{
	fLineTrace = 1;
	fMotion = MOTION_NONE; fPause = 0; crossCmd = CROSS_NONE;
	resetColorDetection();
	runlogReset();
	fLogSaved = 0;
	fLinePrevValid = 0; line_previous = 0.0;
	cntCrossOn = 0; lineAbsAvg = 0.0;
}

void stopLineTrace()
{
	fLineTrace = 0;
	fMotion = MOTION_NONE;
	setMotorSpeed(0, 0);
}

// =====================================================================
//  micro:bit command mode
// =====================================================================

void microbitMode()
{
	enableSensorLED(0);
	if (fMotion != MOTION_NONE && readTm10ms() == 0) fMotion = MOTION_NONE; // motion finished
	float l = 0.0, r = 0.0;
	switch(fMotion){
		case MOTION_TURN_RIGHT: l = V_MOTION;  r = -V_MOTION; break;
		case MOTION_TURN_LEFT:  l = -V_MOTION; r = V_MOTION;  break;
		case MOTION_FWD:        l = V_MOTION;  r = V_MOTION;  break;
		case MOTION_BWD:        l = -V_MOTION; r = -V_MOTION; break;
		case MOTION_ZIGZAG:
			if (stateZigzag < ZIGZAG_TURN){ l = V_MOTION; r = -V_MOTION; } // turn right
			else if (stateZigzag >= ZIGZAG_STEP && stateZigzag < ZIGZAG_STEP + ZIGZAG_TURN){ l = -V_MOTION; r = V_MOTION; } // turn left
			else{ l = V_MOTION; r = V_MOTION; } // go straight
			break;
		case MOTION_SKATE: l = V_MOTION * leftDevi; r = V_MOTION * rightDevi; break;
	}
	setMotorSpeed(l, r);
}

// =====================================================================
//  serial command
// =====================================================================

int16_t getParam(char *s)
{
	if ((s[0] >= '0' && s[0] <= '9') || s[0] == '-') return(atoi(s));
	else return(0);
}

void handleCommand(char *s)
{
	int16_t param;
	switch(s[0]){
		// ---- parameters ----
		case 'P': printParams(); break;
		case 'k': Kp = atof(&s[1]); Serial.println(Kp); break;
		case 'K': Kd = atof(&s[1]); Serial.println(Kd); break;
		case 'r': LRratio = atof(&s[1]); Serial.println(LRratio); break;
		case 'v': setBaseSpeed(atof(&s[1])); Serial.println(vBase); break;
		case 'f': tm1cm = atoi(&s[1]); Serial.println(tm1cm); break;
		case 'g': tm10deg = atoi(&s[1]); Serial.println(tm10deg); break;
		case 'm':
			vMin = constrain(atof(&s[1]), -1.0, 0.0);
			Serial.println(vMin);
			break;
		case '!': saveParams(); Serial.println(F("parameters saved.")); break;

		// ---- line trace / debug ----
		case 'T': startLineTrace(); break;
		case 't': stopLineTrace(); break;
		case 'D':
			if (s[1] == 'k') fDebug = 2;
			else if (s[1] == 'r') fDebug = 3;
			else if (s[1] == 'g') fDebug = 4;
			else if (s[1] == 'y') fDebug = 5;
			else if (s[1] == 'w') fDebug = 1;
			else fDebug = 6;
			break;
		case 'd': fDebug = 0; break;
		// run log: L = dump saved log, Ls = stop & save now, L0 = off, L1-L9 = record every n-th loop
		case 'L':
			if (s[1] == '\0') runlogDump();
			else if (s[1] == 's'){
				stopLineTrace();
				runlogSave(RUNLOG_REASON_MANUAL, Kp, Kd, vNormal, vMin);
				Serial.println(F("log saved. send 'T' to restart."));
			}
			else if (s[1] >= '0' && s[1] <= '9'){
				runlogDecim = s[1] - '0'; runlogReset();
				Serial.println(runlogDecim);
			}
			break;
		// calibration of photo reflectors & color sensor (driven by calibrate.py)
		case 'C':
			if (s[1] != '\0') break;
			runCalibration();
			stopLineTrace(); // stay stopped after calibration (send 'T' to restart line trace)
			resetColorDetection();
			Serial.println(F("line trace stopped. send 'T' to restart."));
			break;
		case 'c':
			if (s[1] == '\0') printCalibration();
			break;

		// ---- micro:bit command ----
		case '$':
			Serial.println(F("enter micro:bit command mode"));
			stopLineTrace();
			stLEDmsg = LEDMSG_MICROBIT;
			break;
		case '#':
			Serial.println(F("exit micro:bit command mode"));
			startLineTrace();
			stLEDmsg = LEDMSG_NONE;
			break;
		case 'R': // Rxx: turn right(+) or left(-) xx degree
			fLineTrace = 0;
			param = getParam(s + 1);
			if (param > 0){
				fMotion = MOTION_TURN_RIGHT;
				setTm10ms(tm10deg * param / 10);
				Serial.println(readTm10ms());
			}
			else{
				fMotion = MOTION_TURN_LEFT;
				setTm10ms(tm10deg * (-param) / 10);
			}
			break;
		case 'B': fMotion = MOTION_NONE; break; // stop
		case 'F': // Fxx: go straight xx cm (- : backward)
			param = getParam(s + 1);
			if (param > 0){
				fMotion = MOTION_FWD;
				setTm10ms(tm1cm * param / 10);
			}
			else{
				fMotion = MOTION_BWD;
				setTm10ms(tm1cm * (-param) / 10);
			}
			break;
		case 'Z': // Zxx: zig-zag xx cm
			param = getParam(s + 1);
			fMotion = MOTION_ZIGZAG;
			stateZigzag = 0;
			setTm10ms(param * 20); // tentative
			break;
		case 'S': // Sxx: skate xx cm
			param = getParam(s + 1);
			fMotion = MOTION_SKATE;
			tSkate = 0;
			setTm10ms(param * 20); // tentative
			break;
	}
}

void processSerial()
{
	while (Serial.available()){
		char c = Serial.read();
		if (c <= 0) continue; // ignore non-ASCII characters
		if (c == '\r' || c == '\n'){
			buf[pBuf] = '\0';
			pBuf = 0;
			handleCommand(buf);
		}
		else{
			buf[pBuf++] = c;
			if (pBuf == N_BUF) pBuf = 0;
		}
	}
}

// =====================================================================
//  main
// =====================================================================

void setup()
{
	uint8_t resetCause = MCUSR; // reset cause (bit0:power-on, 1:external, 2:brown-out, 3:watchdog)
	MCUSR = 0;
	Serial.begin(9600);
	Serial.print(F("#BOOT,")); Serial.println(resetCause); // used by calibrate.py to detect reset

	loadParams();
	runlogReset();
	loadCalibration(); // PD white/black & color coefficients (defaults are used if not calibrated)

	Serial.print(F("Kp=")); Serial.print(Kp);
	Serial.print(F(" Kd=")); Serial.print(Kd);
	Serial.print(F(" Vn=")); Serial.print(vNormal);
	Serial.print(F(" LR=")); Serial.print(LRratio);
	Serial.print(F(" Vmin=")); Serial.println(vMin);
	Serial.print(F("build ")); Serial.println(F(__DATE__ " " __TIME__)); // to check which firmware is running
	init_peripheral();
	resetColorDetection();
	MsTimer2::set(10, timerISR); // every 10ms
	MsTimer2::start();
}

void loop()
{
	updateBattery();
	if (fLineTrace == 1) lineTraceMode();
	else microbitMode();
	updateLEDmsg();
	processSerial();
}
