#include "runlog.h"
#include <EEPROM.h>

// EEPROM address map (0-6: motion parameters in main.cpp, 16-140: calibration.cpp)
#define EEPROM_LOG_MAGIC  256
#define EEPROM_LOG_N      257
#define EEPROM_LOG_DECIM  258
#define EEPROM_LOG_KP     259 // Kp*80
#define EEPROM_LOG_KD     260 // Kd*20
#define EEPROM_LOG_VN     261 // vNormal*100
#define EEPROM_LOG_VMIN   262 // vMin*100 (int8)
#define EEPROM_LOG_REASON 263
#define EEPROM_LOG_DATA   264 // RUNLOG_N * 4 bytes (264-423 for RUNLOG_N=40)
#define LOG_MAGIC 0xA6

#define LINE_SCALE 50.0  // line [-2.0, 2.0] -> int8 [-100, 100]
#define V_SCALE    100.0 // v [-1.27, 1.27] -> int8

// one sample: line, vL, vR (int8, scaled), dt [ms] since previous sample (uint8, saturated)
// lost marker: line = -128
#define LINE_LOST (-128)

uint8_t runlogDecim = 2;

static int8_t  logBuf[RUNLOG_N][4];
static uint8_t logHead = 0;  // next write position
static uint8_t logCount = 0;
static uint8_t decimCnt = 0;
static uint32_t lastMs = 0;

static int8_t toI8(float v, float scale)
{
	float x = v * scale;
	if (x > 127.0) x = 127.0;
	else if (x < -127.0) x = -127.0;
	return (int8_t)(x >= 0 ? x + 0.5 : x - 0.5);
}

void runlogReset()
{
	logHead = 0; logCount = 0; decimCnt = 0; lastMs = millis();
}

void runlogRecord(float line, float vL, float vR, uint8_t lost)
{
	if (runlogDecim == 0) return;
	if (lost == 0){
		if (++decimCnt < runlogDecim) return;
	}
	decimCnt = 0;
	uint32_t now = millis();
	uint32_t dt = now - lastMs;
	lastMs = now;
	int8_t *p = logBuf[logHead];
	p[0] = lost ? LINE_LOST : toI8(line, LINE_SCALE);
	p[1] = toI8(vL, V_SCALE);
	p[2] = toI8(vR, V_SCALE);
	p[3] = (int8_t)(uint8_t)(dt > 255 ? 255 : dt);
	logHead = (logHead + 1) % RUNLOG_N;
	if (logCount < RUNLOG_N) logCount++;
}

uint8_t runlogCount(){ return logCount; }

// blocking: about 3.4ms per changed byte (< 1s). call only while motors are stopped.
void runlogSave(uint8_t reason, float Kp, float Kd, float vNormal, float vMin)
{
	EEPROM.update(EEPROM_LOG_MAGIC, 0); // invalidate during writing
	uint8_t start = (logHead + RUNLOG_N - logCount) % RUNLOG_N; // oldest sample
	for (uint8_t i = 0; i < logCount; i++){
		int8_t *p = logBuf[(start + i) % RUNLOG_N];
		for (uint8_t j = 0; j < 4; j++) EEPROM.update(EEPROM_LOG_DATA + i * 4 + j, (uint8_t)p[j]);
	}
	EEPROM.update(EEPROM_LOG_N, logCount);
	EEPROM.update(EEPROM_LOG_DECIM, runlogDecim);
	EEPROM.update(EEPROM_LOG_KP, (uint8_t)(Kp * 80));
	EEPROM.update(EEPROM_LOG_KD, (uint8_t)(Kd * 20));
	EEPROM.update(EEPROM_LOG_VN, (uint8_t)(vNormal * 100));
	EEPROM.update(EEPROM_LOG_VMIN, (uint8_t)toI8(vMin, V_SCALE));
	EEPROM.update(EEPROM_LOG_REASON, reason);
	EEPROM.update(EEPROM_LOG_MAGIC, LOG_MAGIC);
}

// CSV output:
//   #RUNLOG,<reason>,<n>,<decim>,<Kp>,<Kd>,<vNormal>,<vMin>
//   t_ms,line,vL,vR,lost
//   ...
//   #END
void runlogDump()
{
	if (EEPROM.read(EEPROM_LOG_MAGIC) != LOG_MAGIC){
		Serial.println(F("#RUNLOG,none"));
		return;
	}
	uint8_t n = EEPROM.read(EEPROM_LOG_N);
	if (n > RUNLOG_N) n = RUNLOG_N;
	Serial.print(F("#RUNLOG,")); Serial.print(EEPROM.read(EEPROM_LOG_REASON));
	Serial.print(','); Serial.print(n);
	Serial.print(','); Serial.print(EEPROM.read(EEPROM_LOG_DECIM));
	Serial.print(','); Serial.print(EEPROM.read(EEPROM_LOG_KP) / 80.0);
	Serial.print(','); Serial.print(EEPROM.read(EEPROM_LOG_KD) / 20.0);
	Serial.print(','); Serial.print(EEPROM.read(EEPROM_LOG_VN) / 100.0);
	Serial.print(','); Serial.println((int8_t)EEPROM.read(EEPROM_LOG_VMIN) / V_SCALE);
	Serial.println(F("t_ms,line,vL,vR,lost"));
	uint32_t t = 0;
	for (uint8_t i = 0; i < n; i++){
		int8_t line = (int8_t)EEPROM.read(EEPROM_LOG_DATA + i * 4);
		int8_t vl   = (int8_t)EEPROM.read(EEPROM_LOG_DATA + i * 4 + 1);
		int8_t vr   = (int8_t)EEPROM.read(EEPROM_LOG_DATA + i * 4 + 2);
		uint8_t dt  = EEPROM.read(EEPROM_LOG_DATA + i * 4 + 3);
		if (i > 0) t += dt;
		Serial.print(t); Serial.print(',');
		Serial.print(line == LINE_LOST ? 0.0 : line / LINE_SCALE); Serial.print(',');
		Serial.print(vl / V_SCALE); Serial.print(',');
		Serial.print(vr / V_SCALE); Serial.print(',');
		Serial.println(line == LINE_LOST ? 1 : 0);
	}
	Serial.println(F("#END"));
}
