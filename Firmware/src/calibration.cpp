// Calibration of photo reflectors (PD_L2/L1/R1/R2) and color classifier
//
// The whole procedure is driven by the PC script (calibrate.py):
// prompts, averaging of PD values and training of the color model are done on PC,
// and the MCU only measures raw data and saves the results to EEPROM.
// (color samples do not fit into 2KB SRAM of ATmega328, so they are streamed to PC)
//
// "C" (in normal mode) enters calibration mode -> "#CAL"
//
// Commands in calibration mode: "[<seq>:]<command>[*HH]"
//   *HH : XOR checksum of the characters before '*' (hex). mandatory if <seq> is given
//     (optional for manual commands). If it does not match or is missing, the command is
//     NOT executed and "#NAK,<line>" is returned.
//   <seq> (0-255, optional) : sequence number for retransmission control.
//     "#ACK,<seq>,<command>" is returned immediately after reception (before execution).
//     If the same <seq> as the last command is received again (= retransmission),
//     the command is NOT executed again and "#ACK,<seq>,DUP" is returned.
//
//   MP<n>                 : measure photo reflectors n times
//                           -> n lines of "P,L2,L1,R1,R2" and "#END,<n>,<freeRAM>,<I2C timeouts>"
//   MC<n>                 : measure color sensor n times (every 50ms)
//                           -> n lines of "D,R/W*100,G/W*100,B/W*100,W" and "#END,..."
//   SB,L2,L1,R1,R2        : stage PD black values        -> "OK,SB,..." (echo)
//   SW,L2,L1,R1,R2        : stage PD white values        -> "OK,SW,..." (echo)
//   SC,<class>,w0,w1,w2,w3,bias : stage color coefficients of class (0..4)
//                                 -> "OK,SC,<class>,..." (echo)
//   SAVE                  : apply staged values & write EEPROM (can be repeated)
//                           -> "#SAVED,PD=<0|1>,COLOR=<0|1>"
//   PING                  : -> "#PONG,<uptime ms>,<freeRAM>,<total I2C timeouts>,
//                                  <received non-ASCII bytes>,<dropped chars of too long lines>,
//                                  <commands rejected by checksum>"
//   X                     : exit calibration mode -> "#EXIT"
//   errors                -> "ERR,<received line>"
//   empty lines are ignored (PC sends "\r\n" before each command to terminate garbage)
//
// Every line sent in calibration mode ends with "*HH" (XOR checksum of the characters
// before '*', hex) so that the PC can detect corrupted lines.

#include <Arduino.h>
#include <EEPROM.h>
#include <stdlib.h>
#include "peripheral.h"

// EEPROM address map (0-5 are used for motion parameters in main.cpp)
#define EEPROM_CAL_PD_MAGIC    16
#define EEPROM_CAL_PD          17  // uint16_t black[4], white[4] : 16 bytes (17-32)
#define EEPROM_CAL_COLOR_MAGIC 40
#define EEPROM_CAL_COLOR       41  // float[5][5] : 100 bytes (41-140)
#define CAL_MAGIC              0x5A

#define PD_MIN_CONTRAST   20    // white - black must be larger than this
#define CAL_MAX_SAMPLES   5000
#define COLOR_PERIOD_MS   50    // integration time of VEML6040 = 40ms
#define CAL_LINE_LEN      96

static char lastTerm = 0;
static uint16_t i2cTimeoutTotal = 0;
static uint16_t rxBadTotal = 0;   // received non-ASCII bytes (= corrupted by framing error etc.)
static uint16_t rxOverTotal = 0;  // characters dropped by too long line
static uint16_t rxNakTotal = 0;   // commands rejected by checksum error

// ---- EEPROM ----

static uint8_t validPD(const uint16_t b[N_PD], const uint16_t w[N_PD])
{
	for (uint8_t i = 0; i < N_PD; i++) if (w[i] > 1023 || w[i] < b[i] + PD_MIN_CONTRAST) return(0);
	return(1);
}

void loadCalibration()
{
	if (EEPROM.read(EEPROM_CAL_PD_MAGIC) == CAL_MAGIC){
		uint16_t b[N_PD], w[N_PD];
		EEPROM.get(EEPROM_CAL_PD, b);
		EEPROM.get(EEPROM_CAL_PD + sizeof(b), w);
		if (validPD(b, w)){
			memcpy(pdBlack, b, sizeof(b)); memcpy(pdWhite, w, sizeof(w));
		}
	}
	if (EEPROM.read(EEPROM_CAL_COLOR_MAGIC) == CAL_MAGIC){
		float w[N_COLOR_CLASS][N_COLOR_COEF];
		EEPROM.get(EEPROM_CAL_COLOR, w);
		uint8_t ok = 1;
		for (uint8_t c = 0; c < N_COLOR_CLASS; c++)
			for (uint8_t i = 0; i < N_COLOR_COEF; i++)
				if (isnan(w[c][i]) || isinf(w[c][i])) ok = 0;
		if (ok) memcpy(colorWeights, w, sizeof(w));
	}
}

// ---- output with checksum ----

static uint8_t csum;

static void outS(const char *s){ while (*s){ csum ^= *s; Serial.write(*s++); } }
static void outF(const __FlashStringHelper *fs)
{
	const char *p = (const char *)fs;
	char c;
	while ((c = pgm_read_byte(p++)) != 0){ csum ^= c; Serial.write(c); }
}
static void outC(char c){ csum ^= c; Serial.write(c); }
static void outU(uint32_t v){ char t[11]; ultoa(v, t, 10); outS(t); }
static void outI(int16_t v){ char t[7]; itoa(v, t, 10); outS(t); }
static void outFloat(float v, uint8_t prec){ char t[16]; dtostrf(v, 1, prec, t); outS(t); }
static void beginLine(){ csum = 0; }
static void endLine()
{
	const char hex[] = "0123456789ABCDEF";
	Serial.write('*'); Serial.write(hex[csum >> 4]); Serial.write(hex[csum & 0x0f]);
	Serial.println();
}

static int16_t freeRam()
{
	extern int __heap_start, *__brkval;
	int v;
	return (int16_t)((int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval));
}

static void sendPD(const __FlashStringHelper *head, const uint16_t v[N_PD])
{
	beginLine(); outF(head);
	for (uint8_t i = 0; i < N_PD; i++){ outC(','); outU(v[i]); }
	endLine();
}

static void sendCoefRow(uint8_t c, const float w[N_COLOR_COEF])
{
	beginLine(); outF(F("OK,SC,")); outU(c);
	for (uint8_t i = 0; i < N_COLOR_COEF; i++){ outC(','); outFloat(w[i], 6); }
	endLine();
}

static void sendErr(const char *line)
{
	beginLine(); outF(F("ERR,")); outS(line); endLine();
}

// human readable dump (normal mode command 'c')
void printCalibration()
{
	Serial.print(F("PD calib: ")); Serial.println(EEPROM.read(EEPROM_CAL_PD_MAGIC) == CAL_MAGIC ? F("EEPROM") : F("default"));
	Serial.print(F("PD black(L2,L1,R1,R2)"));
	for (uint8_t i = 0; i < N_PD; i++){ Serial.print(','); Serial.print(pdBlack[i]); }
	Serial.println();
	Serial.print(F("PD white(L2,L1,R1,R2)"));
	for (uint8_t i = 0; i < N_PD; i++){ Serial.print(','); Serial.print(pdWhite[i]); }
	Serial.println();
	Serial.print(F("color calib: ")); Serial.println(EEPROM.read(EEPROM_CAL_COLOR_MAGIC) == CAL_MAGIC ? F("EEPROM") : F("default"));
	for (uint8_t c = 0; c < N_COLOR_CLASS; c++){
		Serial.print(F("W,")); Serial.print(c);
		for (uint8_t i = 0; i < N_COLOR_COEF; i++){ Serial.print(','); Serial.print(colorWeights[c][i], 6); }
		Serial.println();
	}
}

// ---- serial input ----

// read one line (blocking). CR, LF and CRLF are all accepted as one terminator.
static void readLine(char *buf)
{
	uint8_t p = 0;
	while (1){
		if (!Serial.available()) continue;
		char c = Serial.read();
		if (c == '\n' && lastTerm == '\r'){ lastTerm = 0; continue; } // LF of CRLF
		if (c == '\r' || c == '\n'){
			lastTerm = c;
			buf[p] = '\0';
			return;
		}
		lastTerm = 0;
		if (c <= 0) rxBadTotal++;  // corrupted byte (e.g. '\n' received as 0x8A)
		else if (p < CAL_LINE_LEN - 1) buf[p++] = c;
		else rxOverTotal++;
	}
}

// parse n comma separated integers. returns 1 on success
static uint8_t parseInts(char *p, uint16_t v[], uint8_t n)
{
	char *e;
	for (uint8_t i = 0; i < n; i++){
		if (*p != ',') return(0);
		p++;
		long x = strtol(p, &e, 10);
		if (e == p || x < 0 || x > 1023) return(0);
		v[i] = (uint16_t)x;
		p = e;
	}
	return(*p == '\0');
}

// parse ",<class>,w0,w1,w2,w3,bias". returns class index or -1
static int8_t parseCoef(char *p, float w[N_COLOR_COEF])
{
	char *e;
	if (*p != ',') return(-1);
	p++;
	long c = strtol(p, &e, 10);
	if (e == p || c < 0 || c >= N_COLOR_CLASS) return(-1);
	p = e;
	for (uint8_t i = 0; i < N_COLOR_COEF; i++){
		if (*p != ',') return(-1);
		p++;
		w[i] = strtod(p, &e);
		if (e == p || isnan(w[i]) || isinf(w[i])) return(-1);
		p = e;
	}
	if (*p != '\0') return(-1);
	return((int8_t)c);
}

// ---- measurement ----

static uint16_t parseCount(const char *p)
{
	long n = atol(p);
	if (n <= 0) n = 1;
	if (n > CAL_MAX_SAMPLES) n = CAL_MAX_SAMPLES;
	return((uint16_t)n);
}

static void sendEnd(uint16_t n, uint16_t nTimeout)
{
	beginLine(); outF(F("#END,")); outU(n); outC(','); outI(freeRam()); outC(','); outU(nTimeout);
	endLine();
}

static void measurePD(uint16_t n)
{
	uint16_t v[N_PD];
	setLED(0, 0, 0); // LED off during measurement (not to disturb sensors)
	delay(100);
	for (uint16_t k = 0; k < n; k++){
		readPDRaw(v);
		sendPD(F("P"), v);
		delay(5);
	}
	setLED(0, 0, 10);
	sendEnd(n, 0);
}

static void measureColor(uint16_t n)
{
	float f[4];
	uint16_t nTimeout = 0;
	setLED(0, 0, 0);
	delay(100); // flush color sensor integration
	checkI2CTimeout();
	uint32_t t = millis();
	for (uint16_t k = 0; k < n; k++){
		t += COLOR_PERIOD_MS;
		while ((int32_t)(millis() - t) < 0) ; // fixed period (n * 50ms in total)
		readColorFeatures(f);
		if (checkI2CTimeout()){
			// I2C bus error: this sample is not valid
			nTimeout++; i2cTimeoutTotal++;
			beginLine(); outF(F("#WARN,I2C_TIMEOUT,")); outU(k); endLine();
			continue;
		}
		beginLine(); outC('D');
		for (uint8_t i = 0; i < 3; i++){ outC(','); outFloat(f[i], 3); }
		outC(','); outU((uint16_t)f[3]);
		endLine();
	}
	setLED(0, 0, 10);
	sendEnd(n, nTimeout);
}

// ---- calibration mode (command server for calibrate.py) ----

void runCalibration()
{
	char buf[CAL_LINE_LEN];
	uint16_t stB[N_PD], stW[N_PD];                       // staged PD values
	float stC[N_COLOR_CLASS][N_COLOR_COEF];              // staged coefficients
	uint8_t stPD = 0;                                    // bit0: black, bit1: white
	uint8_t stColor = 0;                                 // bit mask of classes
	int16_t lastSeq = -1;                                // sequence number of last command

	setMotorSpeed(0, 0);
	stLEDmsg = LEDMSG_NONE;
	enableSensorLED(1);
	setLED(0, 0, 10); // blue: calibration mode
	while (Serial.available()) Serial.read();
	lastTerm = 0;
	beginLine(); outF(F("#CAL")); endLine();

	while (1){
		readLine(buf);
		if (buf[0] == '\0') continue;

		// optional checksum "*HH" at the end: corrupted command is NOT executed
		uint8_t hasCsum = 0;
		{
			uint8_t len = strlen(buf);
			if (len >= 3 && buf[len - 3] == '*'){
				hasCsum = 1;
				uint8_t x = 0;
				for (uint8_t i = 0; i < len - 3; i++) x ^= buf[i];
				char *e;
				uint8_t rx = (uint8_t)strtoul(buf + len - 2, &e, 16);
				if (*e != '\0' || rx != x){
					rxNakTotal++;
					beginLine(); outF(F("#NAK,")); outS(buf); endLine();
					continue;
				}
				buf[len - 3] = '\0';
			}
		}

		// optional sequence number "<seq>:"
		char *cmd = buf;
		{
			char *e;
			long s = strtol(buf, &e, 10);
			if (e != buf && *e == ':' && s >= 0 && s <= 255){
				if (!hasCsum){
					// commands with seq (from PC) must have checksum: '*' or a digit was lost
					rxNakTotal++;
					beginLine(); outF(F("#NAK,")); outS(buf); endLine();
					continue;
				}
				cmd = e + 1;
				beginLine(); outF(F("#ACK,")); outU(s); outC(',');
				if (s == lastSeq){ outF(F("DUP")); endLine(); continue; } // retransmission
				outS(cmd); endLine();
				lastSeq = s;
			}
		}

		if (cmd[0] == 'M' && cmd[1] == 'P') measurePD(parseCount(cmd + 2));
		else if (cmd[0] == 'M' && cmd[1] == 'C') measureColor(parseCount(cmd + 2));
		else if (cmd[0] == 'S' && (cmd[1] == 'B' || cmd[1] == 'W') && cmd[2] == ','){
			uint16_t *dst = (cmd[1] == 'B') ? stB : stW;
			if (!parseInts(cmd + 2, dst, N_PD)){ sendErr(buf); continue; }
			stPD |= (cmd[1] == 'B') ? 1 : 2;
			sendPD(cmd[1] == 'B' ? F("OK,SB") : F("OK,SW"), dst);
		}
		else if (cmd[0] == 'S' && cmd[1] == 'C'){
			float row[N_COLOR_COEF];
			int8_t c = parseCoef(cmd + 2, row);
			if (c < 0){ sendErr(buf); continue; }
			memcpy(stC[c], row, sizeof(row));
			stColor |= (1 << c);
			sendCoefRow(c, row);
		}
		else if (strcmp(cmd, "SAVE") == 0){
			// staged values are kept, so SAVE can be safely retransmitted
			uint8_t savedPD = 0, savedColor = 0;
			if (stPD == 3 && validPD(stB, stW)){
				memcpy(pdBlack, stB, sizeof(stB)); memcpy(pdWhite, stW, sizeof(stW));
				EEPROM.put(EEPROM_CAL_PD, pdBlack);
				EEPROM.put(EEPROM_CAL_PD + sizeof(pdBlack), pdWhite);
				EEPROM.write(EEPROM_CAL_PD_MAGIC, CAL_MAGIC);
				savedPD = 1;
			}
			if (stColor == (1 << N_COLOR_CLASS) - 1){
				memcpy(colorWeights, stC, sizeof(stC));
				EEPROM.put(EEPROM_CAL_COLOR, colorWeights);
				EEPROM.write(EEPROM_CAL_COLOR_MAGIC, CAL_MAGIC);
				savedColor = 1;
			}
			beginLine(); outF(F("#SAVED,PD=")); outU(savedPD); outF(F(",COLOR=")); outU(savedColor); endLine();
		}
		else if (strcmp(cmd, "PING") == 0){
			beginLine(); outF(F("#PONG,")); outU(millis()); outC(','); outI(freeRam()); outC(','); outU(i2cTimeoutTotal);
			outC(','); outU(rxBadTotal); outC(','); outU(rxOverTotal); outC(','); outU(rxNakTotal);
			endLine();
		}
		else if (strcmp(cmd, "X") == 0) break;
		else sendErr(buf);
	}
	setLED(0, 0, 0);
	beginLine(); outF(F("#EXIT")); endLine();
}
