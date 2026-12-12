#include "RMCS2303drive.h"

RMCS2303 rmcs;

const byte BASE_ID = 6;
const byte LINK_ID = 7;
const long BASE_CPR = 2069464;
const long LINK_CPR = 310000;

const long PI_BAUD = 115200;
const long DRIVE_BAUD = 9600;

const int INP_CONTROL_MODE = 513;
const int PP_GAIN = 32;
const int PI_GAIN = 16;
const int VF_GAIN = 32;
const int LPR = 334;
const int ACCELERATION = 5000;
const long BASE_SPEED = 3000;
const long LINK_SPEED = 1000;

const float BASE_MIN_DEG = -90.0;
const float BASE_MAX_DEG = 90.0;
const float LINK_MIN_DEG = -90.0;
const float LINK_MAX_DEG = 90.0;

const unsigned long FEEDBACK_MS = 100;

char rxBuf[48];
byte rxLen = 0;
unsigned long lastFeedback = 0;

long degToCounts(float deg, long cpr) {
  return (long)(deg * (float)cpr / 360.0);
}

float countsToDeg(long counts, long cpr) {
  return (float)counts * 360.0 / (float)cpr;
}

void moveTo(float d1, float d2) {
  d1 = constrain(d1, BASE_MIN_DEG, BASE_MAX_DEG);
  d2 = constrain(d2, LINK_MIN_DEG, LINK_MAX_DEG);
  rmcs.Absolute_position(BASE_ID, degToCounts(d1, BASE_CPR));
  rmcs.Absolute_position(LINK_ID, degToCounts(d2, LINK_CPR));
  Serial.print("A,");
  Serial.print(d1, 2);
  Serial.print(',');
  Serial.println(d2, 2);
}

void holdHere() {
  long p1 = rmcs.Position_Feedback(BASE_ID);
  long p2 = rmcs.Position_Feedback(LINK_ID);
  rmcs.Absolute_position(BASE_ID, p1);
  rmcs.Absolute_position(LINK_ID, p2);
  Serial.println("A,HOLD");
}

void handleLine(char *line) {
  if (line[0] == 'J' && line[1] == ',') {
    char *first = line + 2;
    char *comma = strchr(first, ',');
    if (comma == NULL) {
      Serial.println("E,BAD_J");
      return;
    }
    *comma = '\0';
    moveTo(atof(first), atof(comma + 1));
  } else if (line[0] == 'S') {
    holdHere();
  } else if (line[0] == 'H') {
    moveTo(0.0, 0.0);
  } else if (line[0] == 'P') {
    Serial.println("READY");
  } else {
    Serial.println("E,UNKNOWN");
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      if (rxLen > 0) {
        handleLine(rxBuf);
      }
      rxLen = 0;
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    } else {
      rxLen = 0;
      Serial.println("E,OVERFLOW");
    }
  }
}

void sendFeedback() {
  long p1 = rmcs.Position_Feedback(BASE_ID);
  long p2 = rmcs.Position_Feedback(LINK_ID);
  Serial.print("F,");
  Serial.print(countsToDeg(p1, BASE_CPR), 2);
  Serial.print(',');
  Serial.println(countsToDeg(p2, LINK_CPR), 2);
}

void setup() {
  Serial.begin(PI_BAUD);
  rmcs.Serial_selection(0);
  rmcs.Serial0(PI_BAUD);
  rmcs.begin(&Serial1, DRIVE_BAUD);
  rmcs.WRITE_PARAMETER(BASE_ID, INP_CONTROL_MODE, PP_GAIN, PI_GAIN, VF_GAIN, LPR, ACCELERATION, BASE_SPEED);
  rmcs.READ_PARAMETER(BASE_ID);
  rmcs.WRITE_PARAMETER(LINK_ID, INP_CONTROL_MODE, PP_GAIN, PI_GAIN, VF_GAIN, LPR, ACCELERATION, LINK_SPEED);
  rmcs.READ_PARAMETER(LINK_ID);
  Serial.println("READY");
}

void loop() {
  readSerial();
  if (millis() - lastFeedback >= FEEDBACK_MS) {
    lastFeedback = millis();
    sendFeedback();
  }
}
