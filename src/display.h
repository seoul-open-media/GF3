#ifndef DISPLAY_H
#define DISPLAY_H

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>

// External reference to display object
extern Adafruit_SSD1306 display;

// Cached motor values for display
extern float cachedM1Abs;
extern float cachedM1Current;
extern float cachedM1Temp;

extern float cachedM6Abs;
extern float cachedM6Current;
extern float cachedM6Temp;

// Function declarations
void initDisplay();
void queryMotorsForDisplay();  // Query motors and update cached values for display
void updateDisplay();  // Will query motors directly
void displayStatus(const char* message);
void displayError(const char* error);
void displayDebug(const char* message);  // Show debug message on OLED
void scanI2C();  // I2C scanner for debugging

#endif
