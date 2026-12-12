//========================================================================================
//This program is for TOPSIDE controls.
//It is a code written by Seth Malcolm, Senior Member of Engineering and Development.
//The program is based on previous programs written by S. Tubbs, Mentor.
//========================================================================================

#include <Bluepad32.h>

//Tether Serial Pins
#define RXD2 16
#define TXD2 17

ControllerPtr myController[BP32_MAX_GAMEPADS];

int surge = 0, sway = 0, yaw = 0, heave = 0;
int grip = 0; //Manipulator: +1 = clockwise (R1), -1 = anticlockwise (L1), 0 = hold

void processPilotInputs (ControllerPtr ctl) {
  //BluePad32 axis values range from -512 to +512
  //Remapped to -100 to +100 for percentage based mixing

  //1: Surge (Left Stick (Y-axis))
  surge = map(-ctl->axisY(), -512, 512, -100, 100);

  //2: Sway (Left Stick (X-axis))
  sway = map(ctl->axisX(), -512, 512, -100, 100);

  //3: Yaw (Right Stick (X-axis))
  yaw = map(ctl->axisRX(), -512, 512, -100, 100);

  //4: Heave (Right Stick (Y-axis))
  heave = map(-ctl->axisRY(), -512, 512, -100, 100);

  //Deadzones
  if (abs(surge) < 10) surge = 0;
  if (abs(sway) < 10) sway = 0;
  if (abs(yaw) < 10) yaw = 0;
  if (abs(heave) < 10) heave = 0;
}


//--------------------------------------------------------
//Manipulator - reads the shoulder buttons
//--------------------------------------------------------

void manipulator(ControllerPtr ctl) {
  grip = 0; //Neither or both buttons = hold position
  if (ctl->r1() && !ctl->l1()) grip = 1;
  if (ctl->l1() && !ctl->r1()) grip = -1;
}

void onConnectedController(ControllerPtr ctl) {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (myController[i] == nullptr) {
      myController[i] = ctl;
      Serial.println("Controller Connected");
      break;
    }
  }
}

void onDisconnectedController(ControllerPtr ctl) {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
  
    if (myController[i] == ctl) {
      myController[i] = nullptr;
      Serial.println("Controller Disconnected");
      //Failsafe: stop horizontal motion, ascend, hold manipulator
      surge = 0;
      sway = 0;
      yaw = 0;
      heave = 100;
      grip = 0;
      Serial2.printf("%d,%d,%d,%d,%d\n", surge, sway, yaw, heave, grip);
      break;
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);

  BP32.setup(&onConnectedController, &onDisconnectedController);
  //BP32.forgetBluetoothKeys();
}

void loop() {
  BP32.update();
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    ControllerPtr ctl = myController[i];

    if (ctl && ctl->isConnected()) {
      processPilotInputs(ctl);
      manipulator(ctl);

      Serial2.printf("%d,%d,%d,%d,%d\n", surge, sway, yaw, heave, grip);
      Serial.printf("TX Tether Packet -> Surge:%d | Sway:%d | Yaw:%d | Heave:%d | Grip:%d\n",
        surge, sway, yaw, heave, grip);

      delay(20);
    }
  }
}