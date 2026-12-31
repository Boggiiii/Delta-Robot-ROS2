// Delta robot firmware for the Arduino UNO: moves the three servos to the angles
// received over serial and echoes the commanded angles back.
#include <Servo.h>

Servo servo1;
Servo servo2;
Servo servo3;

double target_angle[3];
String inputText = "";  // newest complete command
String rxBuffer = "";   // command that is still arriving
const unsigned int MAX_COMMAND_LENGTH = 32;  // the longest valid one is 16

void setup() {
  servo1.attach(5);
  servo2.attach(6);
  servo3.attach(7);
  Serial.begin(115200);
  rxBuffer.reserve(MAX_COMMAND_LENGTH);
  servo1.write(0);
  servo2.write(0);
  servo3.write(0);
}

// Same 0-180 deg to pulse mapping as Servo::write(), without its whole-degree
// steps: 1 us is about 0.1 deg.
int degToUs(double angle_deg) {
  return (int)lround(MIN_PULSE_WIDTH + angle_deg * (MAX_PULSE_WIDTH - MIN_PULSE_WIDTH) / 180.0);
}

// Commanded angle; Servo::read() would round down to a whole degree.
double readDeg(Servo &servo) {
  return (servo.readMicroseconds() - MIN_PULSE_WIDTH) * 180.0 / (MAX_PULSE_WIDTH - MIN_PULSE_WIDTH);
}

void loop() {
  // Empty the 64-byte RX buffer every time, but only use complete lines: a command
  // can arrive in parts. Commands are setpoints, so only the newest one counts.
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      inputText = rxBuffer.length() < MAX_COMMAND_LENGTH ? rxBuffer : String("");
      rxBuffer = "";
    } else if (rxBuffer.length() < MAX_COMMAND_LENGTH) {
      rxBuffer += c;
    }
  }

  if (inputText != "") {
    // A valid command has exactly two commas.
    int commas = 0;
    for (unsigned int i = 0; i < inputText.length(); i++) {
      if (inputText[i] == ',') commas++;
    }

    bool valid = string2double(inputText, target_angle, 3);
    double phi_1 = target_angle[0];
    double phi_2 = target_angle[1];
    double phi_3 = target_angle[2];

    if (commas != 2 || !valid) {
      // Garbled command: ignore, hold the last position.
    } else if (phi_1 < 0.0 || phi_2 < 0.0 || phi_3 < 0.0 || phi_1 > 90.0 || phi_2 > 90.0 || phi_3 > 90.0) {
      // Outside the servos' mechanical range: ignore, hold the last position.
    } else {
      servo1.writeMicroseconds(degToUs(phi_1));
      servo2.writeMicroseconds(degToUs(phi_2));
      servo3.writeMicroseconds(degToUs(phi_3));
    }
  }
  // Fixed 18-byte frame "J:AA.A,BB.B,CC.C\r\n"; sprintf has no %f on AVR.
  char s[5];
  Serial.print("J:");
  dtostrf(readDeg(servo1), 4, 1, s);
  Serial.print(s);
  Serial.print(",");
  dtostrf(readDeg(servo2), 4, 1, s);
  Serial.print(s);
  Serial.print(",");
  dtostrf(readDeg(servo3), 4, 1, s);
  Serial.print(s);
  Serial.println();
  inputText = "";
  delay(20);
}

// Parses comma-separated numbers into an array of the given size. Returns false if
// any of them is not a number: atof() would read it as 0, a valid angle.
bool string2double(String str, double* numbers, int size) {
  const char* text = str.c_str();
  for (int i = 0; i < size; i++) {
    char* end;
    numbers[i] = strtod(text, &end);
    if (end == text || !isfinite(numbers[i])) return false;
    while (*end == ' ' || *end == '\r') end++;
    if (*end != (i < size - 1 ? ',' : '\0')) return false;
    text = end + 1;
  }
  return true;
}
