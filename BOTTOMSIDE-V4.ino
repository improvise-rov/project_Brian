//========================================================================================
//This program is for BOTTOMSIDE interpretation.
//It is a code written by Seth Malcolm, Senior Member of Engineering and Development.
//The program is based on previous programs written by S. Tubbs, Mentor.
//========================================================================================

#include <ESP32Servo.h>

//Tether Serial Pins
#define RXD2 16
#define TXD2 17

Servo esc1_SF;
Servo esc2_PV;
Servo esc3_PF;
Servo esc4_PR;
Servo esc5_SR;
Servo esc6_SV;

//Motor Pins
#define PIN_T1_SF 13 //Starboard Rear
#define PIN_T2_PV 14 //Port Vertical
#define PIN_T3_PF 27 //Port Front
#define PIN_T4_PR 26 //Port Rear
#define PIN_T5_SR 25 //Starboard Front
#define PIN_T6_SV 33 //Starboard Vertical

//Inputs
int rawT1 = 0, rawT2 = 0, rawT3 = 0, rawT4 = 0, rawT5 = 0, rawT6 = 0;

//Setting up input packet
String inputPacket = "";

//System motion Variables (-100 to +100 scale)

int surge = 0; //Forward (+)/Backward (-)
int sway = 0;//Right (+)/Left (-)
int yaw = 0;//Clockwise (+)/Counter-clockwise (-)
int heave = 0;//Ascend (+)/Descend (-)
int grip = 0; //Manipulator: +1 = clockwise, -1 = anticlockwise, 0 = hold
unsigned long lastPacketMs = 0; //Time of the last good tether packet

//--------------------------------------------------------
//Manipulator - call every time through loop()
//--------------------------------------------------------

void manipulator() {
  const int SERVO_PIN = 18;
  const int SERVO_MIN_ANGLE = 0;    //Set these to the gripper's real limits
  const int SERVO_MAX_ANGLE = 180;  //so the servo never stalls
  const int SERVO_START_ANGLE = 90;
  const float SERVO_SPEED_DPS = 90.0;  //Degrees per second while a button is held
  const int SERVO_MIN_PULSE_US = 500;
  const int SERVO_MAX_PULSE_US = 2400;
  const bool REVERSE_DIRECTION = false;

  //static = these keep their values between calls
  static Servo manipulatorServo;
  static float currentAngle = SERVO_START_ANGLE;
  static unsigned long lastUpdateMs = 0;
  static bool started = false;

  //One-time servo setup on the first call
  if (!started) {
    manipulatorServo.setPeriodHertz(50);
    manipulatorServo.attach(SERVO_PIN, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
    manipulatorServo.write(SERVO_START_ANGLE);
    lastUpdateMs = millis();
    started = true;
  }

  unsigned long now = millis();
  float dtSeconds = (now - lastUpdateMs) / 1000.0f;
  lastUpdateMs = now;
  if (dtSeconds > 0.1f) dtSeconds = 0.0f; //Don't jump after a long gap

  //Hold position if the tether goes quiet
  if (now - lastPacketMs > 500) grip = 0;

  if (grip == 0) return;

  int direction = REVERSE_DIRECTION ? -grip : grip;
  currentAngle += direction * SERVO_SPEED_DPS * dtSeconds;
  currentAngle = constrain(currentAngle, (float)SERVO_MIN_ANGLE, (float)SERVO_MAX_ANGLE);
  manipulatorServo.write((int)currentAngle);
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  esc1_SF.setPeriodHertz(50);
  esc2_PV.setPeriodHertz(50);
  esc3_PF.setPeriodHertz(50);
  esc4_PR.setPeriodHertz(50);
  esc5_SR.setPeriodHertz(50);
  esc6_SV.setPeriodHertz(50);

  esc1_SF.attach(PIN_T1_SF, 1100, 1900);
  esc2_PV.attach(PIN_T2_PV, 1100, 1900);
  esc3_PF.attach(PIN_T3_PF, 1100, 1900);
  esc4_PR.attach(PIN_T4_PR, 1100, 1900);
  esc5_SR.attach(PIN_T5_SR, 1100, 1900);
  esc6_SV.attach(PIN_T6_SV, 1100, 1900);

  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);

  //Mandatory 3 Second neutral arming period

  Serial.println("Arming all 6 ESCs at neutral signal of 1500us. Please standby.");
  armAllESCs();
  delay(3000);
  Serial.println("ESCs successfully armed. System active. !!Deployment available!!");
}

void armAllESCs() {
  esc1_SF.write(90);
  esc2_PV.write(90);
  esc3_PF.write(90);
  esc4_PR.write(90);
  esc5_SR.write(90);
  esc6_SV.write(90);
}

void loop() {
  manipulator();

  if (Serial2.available() > 0) {
    String inputPacket = Serial2.readStringUntil('\n');

    if (sscanf(inputPacket.c_str(), "%d,%d,%d,%d,%d", &surge, &sway, &yaw, &heave, &grip) == 5) {
      lastPacketMs = millis();

      rawT1 = surge - sway - yaw;
      rawT3 = surge + sway + yaw;
      rawT4 = surge - sway + yaw;
      rawT5 = surge + sway - yaw;
      rawT2 = heave;
      rawT6 = -heave;

      int maxInput = max({abs(rawT1), abs(rawT3), abs(rawT4), abs(rawT5), 100});

      rawT1 = (rawT1 * 100) / maxInput;
      rawT3 = (rawT3 * 100) / maxInput;
      rawT4 = (rawT4 * 100) / maxInput;
      rawT5 = (rawT5 * 100) / maxInput;

      int pwmT1 = map(rawT1, -100, 100, 0, 180);
      int pwmT2 = map(rawT2, -100, 100, 0, 180);
      int pwmT3 = map(rawT3, -100, 100, 0, 180);
      int pwmT4 = map(rawT4, -100, 100, 0, 180);
      int pwmT5 = map(rawT5, -100, 100, 0, 180);
      int pwmT6 = map(rawT6, -100, 100, 0, 180);

      esc1_SF.write(pwmT1);
      esc2_PV.write(pwmT2);
      esc3_PF.write(pwmT3);
      esc4_PR.write(pwmT4);
      esc5_SR.write(pwmT5);
      esc6_SV.write(pwmT6);

      Serial.printf("ESC Angles -> SF:%d | PV:%d | PF:%d | PR:%d | SR:%d | SV:%d\n",
        pwmT1, pwmT2, pwmT3, pwmT4, pwmT5, pwmT6);
    }
  }
}