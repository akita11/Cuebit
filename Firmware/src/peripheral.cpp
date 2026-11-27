
#include <Arduino.h>
#include "Wire.h"
#include "veml6040.h"
#include <Adafruit_NeoPixel.h>

#include "peripheral.h"

// https://github.com/thewknd/VEML6040/
VEML6040 RGBWSensor;

#define R_B    5 // PD5
#define R_A    6 // PD6
#define L_A    9 // PB1
#define L_B    10 // PB2
#define LEDC   3 // for WS2812
#define LED_EN 2 // PD2
#define PD_R2  A3
#define PD_R1  A2
#define PD_L1  A1
#define PD_L2  A0

// for wide sensor (default values, overwritten by calibration data in EEPROM)
//                         L2,  L1,  R1,  R2
uint16_t pdBlack[N_PD] = { 35,  45,  42,  36};
uint16_t pdWhite[N_PD] = {350, 400, 342, 360};
// W of color sensor for lineValue of the center (measured 2026/11/24: black ~8700, white 15200-17300)
// WHITE_COLOR is set below the darkest white so that white surface gives 0.
#define BLACK_COLOR 9000
#define WHITE_COLOR 15000
#define LINE_LOST_TH 0.1 // sum of lineValue below this = line lost

#define MAX_PWM_L 255
#define MAX_PWM_R 255

Adafruit_NeoPixel pixel(2, LEDC, NEO_GRB + NEO_KHZ800);

void init_peripheral()
{
  pixel.begin(); pixel.clear();
	pinMode(LED_EN, OUTPUT);
	setLED(20, 0, 0);
	setMotorSpeed(0.0, 0.0);
	enableSensorLED(0);
  Wire.begin(); 
	RGBWSensor.setConfiguration(VEML6040_IT_40MS + VEML6040_AF_AUTO + VEML6040_SD_ENABLE);
  if(!RGBWSensor.begin()) {
    Serial.println("VEML6040 init error");
    while(1){ setLED(20, 0, 0); delay(100); setLED(0, 0, 0); delay(100); }
  }
	// avoid hang-up of I2C bus (Wire has no timeout by default): 25ms, reset TWI at timeout
	Wire.setWireTimeout(25000, true);
}

// returns 1 if I2C timeout occurred since last call
uint8_t checkI2CTimeout()
{
	if (Wire.getWireTimeoutFlag()){
		Wire.clearWireTimeoutFlag();
		return(1);
	}
	return(0);
}

void enableSensorLED(uint8_t f)
{
	if (f == 1) digitalWrite(LED_EN, HIGH);
	else digitalWrite(LED_EN, LOW);
}

uint16_t convMotorPWM(uint8_t max_pwm, float v){
	if (v > 1.0) return(max_pwm);
	else return((uint16_t)(max_pwm * v));
}

// vL/vR : -1 - +1 / +=FWD, -=BWD
void setMotorSpeed(float vL, float vR)
{
	if (vL > 0){
		analogWrite(L_A, convMotorPWM(MAX_PWM_L, vL));	analogWrite(L_B, 0);
	}
	else{
		analogWrite(L_A, 0); analogWrite(L_B, -convMotorPWM(MAX_PWM_L, vL));
	}
	if (vR > 0){
		analogWrite(R_A, convMotorPWM(MAX_PWM_R, vR * LRratio));	analogWrite(R_B, 0);
	}
	else{
		analogWrite(R_A, 0); analogWrite(R_B, -convMotorPWM(MAX_PWM_R, vR * LRratio));
	}
}

void setLED(uint8_t r, uint8_t g, uint8_t b)
{
	pixel.setPixelColor(0,  pixel.Color(r, g, b)); pixel.setPixelColor(1,  pixel.Color(r, g, b)); pixel.show();
}

	/*
	float weights[5][5] = {
		{-0.215193,  0.158631,  0.447248,  0.000700, -24.586008},
		{-0.478091, -0.265669,  0.986931, -0.001539,  21.651707},
		{ 0.355452, -0.928157, -0.255726,  0.000547,  32.428762},
		{-0.102398,  0.391205, -0.465644, -0.000426,  10.497819},
		{ 0.440230,  0.643990, -0.712809,  0.000718, -39.992280}
	};
	*/
// data in 251211 (default values, overwritten by calibration data in EEPROM)
float colorWeights[N_COLOR_CLASS][N_COLOR_COEF] = {
	{-0.511273, 0.538672, 0.358886, 0.000558, -26.676748},
	{-0.172642, -0.442766, 0.599960, -0.001610, 35.171817},
	{0.912427, -0.697076, -0.323679, 0.000352, -1.350221},
	{-0.687868, 0.318697, -0.092341, 0.000292, 19.035786},
	{0.459356, 0.282473, -0.542826, 0.000408, -26.180634}
};

uint8_t classify(float R, float G, float B, float W) {
	float input[4] = {R, G, B, W};
	float scores[N_COLOR_CLASS];

	for (int c = 0; c < N_COLOR_CLASS; c++) {
		scores[c] = colorWeights[c][4]; // bias
		for (int i = 0; i < 4; i++) {
			scores[c] += input[i] * colorWeights[c][i];
		}
	}

	int maxIndex = 0;
	for (int c = 1; c < N_COLOR_CLASS; c++) {
		if (scores[c] > scores[maxIndex]) {
			maxIndex = c;
		}
	}

	if (maxIndex == 0) return(COLOR_WHITE);
	else if (maxIndex == 1) return(COLOR_BLACK);
	else if (maxIndex == 2) return(COLOR_RED);
	else if (maxIndex == 3) return(COLOR_GREEN);
	else return(COLOR_BLUE);
}

// BLACK(1.0) - WHITE(0.0)
float lineValue(uint16_t val, uint16_t vBlack, uint16_t vWhite){
	float v;
	if (val < vBlack) v = 1.0;
	else if (val > vWhite) v = 0.0;
	else v = (float)(vWhite - val) / (float)(vWhite - vBlack);
	return(v);
}

// raw photo reflector values (order: L2, L1, R1, R2)
void readPDRaw(uint16_t v[N_PD])
{
	v[PD_IDX_L2] = analogRead(PD_L2);
	v[PD_IDX_L1] = analogRead(PD_L1);
	v[PD_IDX_R1] = analogRead(PD_R1);
	v[PD_IDX_R2] = analogRead(PD_R2);
}

// color sensor features used for classification
// f[0..2] = R/W*100, G/W*100, B/W*100, f[3] = W
void readColorFeatures(float f[4])
{
	uint16_t sensorR = RGBWSensor.getRed();
	uint16_t sensorG = RGBWSensor.getGreen();
	uint16_t sensorB = RGBWSensor.getBlue();
	uint16_t sensorW = RGBWSensor.getWhite();
	float w = (sensorW == 0) ? 1.0 : (float)sensorW; // avoid division by zero
	f[0] = (float)sensorR / w * 100.0;
	f[1] = (float)sensorG / w * 100.0;
	f[2] = (float)sensorB / w * 100.0;
	f[3] = (float)sensorW;
}

SensorData readSensor()
{
	SensorData sd;
	uint8_t sensorInfo = COLOR_NONE;
	uint16_t sensorW;

	enableSensorLED(1);
//	delay(2);

	float s = 0.0;
	float v;
	sd.line = 0.0;
	sd.pd = 0;
	v = lineValue(analogRead(PD_L2), pdBlack[PD_IDX_L2], pdWhite[PD_IDX_L2]); sd.line += v * (-2); s += v; if (v >= PD_BLACK_TH) sd.pd |= PD_BIT_L2;
	v = lineValue(analogRead(PD_L1), pdBlack[PD_IDX_L1], pdWhite[PD_IDX_L1]); sd.line += v * (-1); s += v; if (v >= PD_BLACK_TH) sd.pd |= PD_BIT_L1;
	v = lineValue(analogRead(PD_R1), pdBlack[PD_IDX_R1], pdWhite[PD_IDX_R1]); sd.line += v * (+1); s += v; if (v >= PD_BLACK_TH) sd.pd |= PD_BIT_R1;
	v = lineValue(analogRead(PD_R2), pdBlack[PD_IDX_R2], pdWhite[PD_IDX_R2]); sd.line += v * (+2); s += v; if (v >= PD_BLACK_TH) sd.pd |= PD_BIT_R2;

	// normalized color features
	float cf[4];
	readColorFeatures(cf);
	float sensorRf = cf[0], sensorGf = cf[1], sensorBf = cf[2];
	sensorW = (uint16_t)cf[3];
//	enableSensorLED(0);

/*
	if (sensorW > WHITE_COLOR) sensorInfo = COLOR_WHITE;
	else sensorInfo = classify(sensorRf, sensorGf, sensorBf, sensorW);
*/
	sensorInfo = classify(sensorRf, sensorGf, sensorBf, sensorW); // model including W 
	sd.color = sensorInfo;
	if (stLEDmsg == LEDMSG_NONE){
		if (sensorInfo == COLOR_BLACK) setLED(0, 0, 0);
		else if (sensorInfo == COLOR_RED) setLED(10, 0, 0);
		else if (sensorInfo == COLOR_GREEN) setLED(0, 10, 0);
//		else if (sensorInfo == COLOR_BLUE) setLED(0, 0, 10); // blue (old)
		else if (sensorInfo == COLOR_BLUE) setLED(6, 6, 0); // yellow
		else if (sensorInfo == COLOR_WHITE) setLED(10, 10, 10);
	}
	
	// center sensor: always added as a continuous value (weight 0, affects only the denominator).
	// (old: added only when not classified WHITE -> line jumped e.g. -0.5 <-> -1.0 at the line edge)
	// on a color mark the center is regarded as "on the line" (yellow mark has W close to white,
	// and the photo reflectors (IR) may see the mark as white)
	if (sensorInfo == COLOR_RED || sensorInfo == COLOR_GREEN || sensorInfo == COLOR_BLUE) s += 1.0;
	else s += lineValue(sensorW, BLACK_COLOR, WHITE_COLOR);
//	if (s == 0.0) sd.line = -10.0;
	// lost threshold: PD noise on white is ~0.01 (calibration 2026/11/24), so a low threshold is safe.
	// (old 0.3: line between two sensors (both ~0.1-0.2) was regarded as lost)
	if (s < LINE_LOST_TH) sd.line = LINE_LOST_VALUE;
	else sd.line = sd.line / s;
	sd.width = s;
	if (fDebug > 0){
	 	Serial.print(sensorRf); Serial.print(",");
	 	Serial.print(sensorGf); Serial.print(",");
	 	Serial.print(sensorBf); Serial.print(",");
	 	Serial.print(sensorW); Serial.print(",");
		if (fDebug == 6){
	 		Serial.print("|,");
		 	Serial.print(analogRead(PD_R2)); Serial.print(',');
		 	Serial.print(analogRead(PD_R1)); Serial.print(',');
	 		Serial.print(analogRead(PD_L1)); Serial.print(',');
	 		Serial.print(analogRead(PD_L2)); Serial.print(",|,");
			Serial.print(lineValue(analogRead(PD_R2), pdBlack[PD_IDX_R2], pdWhite[PD_IDX_R2])); Serial.print(',');
			Serial.print(lineValue(analogRead(PD_R1), pdBlack[PD_IDX_R1], pdWhite[PD_IDX_R1])); Serial.print(',');
			Serial.print(lineValue(analogRead(PD_L1), pdBlack[PD_IDX_L1], pdWhite[PD_IDX_L1])); Serial.print(',');
			Serial.print(lineValue(analogRead(PD_L2), pdBlack[PD_IDX_L2], pdWhite[PD_IDX_L2])); Serial.print(',');
			Serial.print(lineValue(sensorW, BLACK_COLOR, WHITE_COLOR));
			Serial.print(",|,"); Serial.print(sd.line);
			Serial.print(','); Serial.print(sd.width);
			Serial.print('/'); Serial.print(sd.color);
//			Serial.print('|'); Serial.print(vL); Serial.print(','); Serial.println(vR);
			Serial.print(','); Serial.print(BatteryVoltage);
			Serial.println("");
		}
		else if (fDebug >= 1 && fDebug <= 5) Serial.println(fDebug); // with color label
	}
	return(sd);
}
