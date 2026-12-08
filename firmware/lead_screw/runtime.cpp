#include "runtime.h"
#include "config.h"

FastAccelStepperEngine engine;
FastAccelStepper *stepper = nullptr;
ESP32Encoder encoder;
Preferences prefs;

float speedMM = DEFAULT_SPEED_MM;
float accelMM = DEFAULT_ACCEL_MM;

bool motorEnabled = false;
bool homed = false;
bool movingPositive = true;
bool wasRunning = false;

long moveTarget = 0;
bool haveTarget = false;

bool logEnabled = true;
bool logStarted = false;
long reportStep = 1;
long lastMark = 0;
long lastCount = 0;

long savedEnc = 0;
long savedPos = 0;
bool savedHomed = false;
bool pendingSave = false;
unsigned long lastChangeMs = 0;

volatile bool stopRequested = false;
bool stopReported = false;
volatile bool stopFromRadio = false;
bool stepLossAlert = false;
