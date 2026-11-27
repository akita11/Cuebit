#define COLOR_NONE	0
#define COLOR_WHITE 1
#define COLOR_BLACK 2
#define COLOR_RED	  3
#define COLOR_GREEN 4
#define COLOR_BLUE  5
#define COLOR_CROSS 6

#define MAX_V 1.0
#define MIN_V 0.0

#define LINE_LOST_VALUE -10.0 // SensorData.line when the line is lost (valid line: -2.0 .. +2.0)

typedef struct{
	uint8_t color;
	float line;   // line position (-2.0: left .. +2.0: right), LINE_LOST_VALUE if lost
	float width;
	uint8_t pd; // photo reflectors seeing black (lineValue >= PD_BLACK_TH), PD_BIT_xx
} SensorData;

#define PD_BLACK_TH 0.5
#define PD_BIT_L2 0x01
#define PD_BIT_L1 0x02
#define PD_BIT_R1 0x04
#define PD_BIT_R2 0x08
#define PD_BIT_ALL (PD_BIT_L2 | PD_BIT_L1 | PD_BIT_R1 | PD_BIT_R2)

extern void init_peripheral();
extern void enableSensorLED(uint8_t f);
extern void setMotorSpeed(float vL, float vR);
extern void setLED(uint8_t r, uint8_t g, uint8_t b);
extern SensorData readSensor();
extern uint8_t fDebug;
extern float vL, vR;
extern float LRratio;

#define LEDMSG_NONE 0
#define LEDMSG_LOW_BATTERY 1
#define LEDMSG_LOST_LINE 2
#define LEDMSG_MICROBIT 3

extern uint8_t stLEDmsg;
extern float BatteryVoltage;

// ---- calibration data (defaults in peripheral.cpp, overwritten from EEPROM at boot) ----
// photo reflector index
#define N_PD      4
#define PD_IDX_L2 0
#define PD_IDX_L1 1
#define PD_IDX_R1 2
#define PD_IDX_R2 3
extern uint16_t pdBlack[N_PD];
extern uint16_t pdWhite[N_PD];

// linear model for color classification
//   score[c] = w[c][0]*R + w[c][1]*G + w[c][2]*B + w[c][3]*W + w[c][4]
//   class index : 0=WHITE, 1=BLACK, 2=RED, 3=GREEN, 4=BLUE(yellow mark)
#define N_COLOR_CLASS 5
#define N_COLOR_COEF  5
extern float colorWeights[N_COLOR_CLASS][N_COLOR_COEF];

// raw sensor access (used by calibration)
extern void readPDRaw(uint16_t v[N_PD]);          // L2, L1, R1, R2
extern void readColorFeatures(float f[4]);        // R/W*100, G/W*100, B/W*100, W
extern uint8_t checkI2CTimeout();                 // 1 if I2C timeout occurred (flag is cleared)

// calibration.cpp
extern void loadCalibration();
extern void runCalibration(); // command server for calibrate.py (see calibration.cpp)
extern void printCalibration();
