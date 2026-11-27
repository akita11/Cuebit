#ifndef RUNLOG_H
#define RUNLOG_H

#include <Arduino.h>

// Run log for line trace tuning
//  - the last RUNLOG_N samples (line, vL, vR, dt) are kept in a RAM ring buffer
//  - recording pauses while the line is lost (one "lost" marker is recorded),
//    so the buffer holds the motion just before the robot left the line
//  - the buffer is saved to EEPROM when the robot stops by line lost (or by 'Ls'),
//    and survives the reset caused by opening the serial port
//  - 'L' dumps the saved log as CSV

// 4 bytes/sample in RAM. keep small: free RAM during calibration is only ~330 bytes without this log
#define RUNLOG_N 40

#define RUNLOG_REASON_LOST   1 // stopped by line lost
#define RUNLOG_REASON_MANUAL 2 // 'Ls' command

extern uint8_t runlogDecim; // record every n-th loop (0 = log disabled)

void runlogReset();
void runlogRecord(float line, float vL, float vR, uint8_t lost);
uint8_t runlogCount();
void runlogSave(uint8_t reason, float Kp, float Kd, float vNormal, float vMin);
void runlogDump();

#endif
