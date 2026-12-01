#include <Arduino.h>
#include <Wire.h>
#include <PCA9685.h>

PCA9685 pca(0x40);

const uint8_t NUM_SERVOS = 12;
const int16_t SMALL_STEP = 10;
const int16_t BIG_STEP   = 50;
const uint16_t MIN_US = 700;    // wide limits so badly-mounted legs can still reach
const uint16_t MAX_US = 2300;

uint16_t centers[12] = {1500, 1500, 1700, 1500, 1500, 1630, 1440, 1500, 1200, 1500, 1560, 1290};

int8_t dir[NUM_SERVOS] = {-1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1};

bool    waitingForAnswer = false;  
bool    testingAll       = false;  

// Names so the Serial Monitor tells you exactly what you're adjusting.
const char* const LEG_NAMES[4]   = {"front left", "front right", "back right", "back left"};
const char* const JOINT_NAMES[3] = {"hip", "upper leg", "lower leg"};
const char* const JOINT_GOAL[3]  = {"point STRAIGHT OUT sideways",
                                    "make it LEVEL",
                                    "point STRAIGHT DOWN"};

uint8_t leg = 0;    // 0-3 (shown to you as 1-4)
uint8_t joint = 0;  // 0=hip 1=upper 2=lower

// With your wiring, channel = leg * 3 + joint
uint8_t channel() { return leg * 3 + joint; }

uint16_t usToTicks(uint16_t us) { return (uint32_t)us * 4096 / 20000; }
void moveServo(uint8_t ch, uint16_t us) { pca.setPWM(ch, usToTicks(us)); }

void showSelected() {
  uint8_t ch = channel();
  Serial.print(F(">> "));
  Serial.print(LEG_NAMES[leg]);
  Serial.print(F(" "));
  Serial.print(JOINT_NAMES[joint]);
  Serial.print(F(" (channel "));
  Serial.print(ch);
  Serial.print(F(") = "));
  Serial.print(centers[ch]);
  Serial.print(F(" us   goal: "));
  Serial.println(JOINT_GOAL[joint]);
}

// Quick wiggle so you can see which servo is selected
void wiggle() {
  uint8_t ch = channel();
  moveServo(ch, centers[ch] + 100); delay(200);
  moveServo(ch, centers[ch] - 100); delay(200);
  moveServo(ch, centers[ch]);
}

void nudge(int16_t amount) {
  uint8_t ch = channel();
  centers[ch] = constrain((int32_t)centers[ch] + amount, MIN_US, MAX_US);
  moveServo(ch, centers[ch]);
  showSelected();
  if (centers[ch] == MIN_US || centers[ch] == MAX_US) {
    Serial.println(F("   !! Hit the limit. Unscrew the servo horn and re-mount it"));
    Serial.println(F("      closer to the goal position, then press 'r' and fine-tune."));
  }
}

// ---------------------------------------------------------------------
//  DIRECTION TEST
//  Moves the selected servo a bit (+150 us), then asks what it did.
//  Your y/n answer sets dir[] so the walking code turns it the right way.
// ---------------------------------------------------------------------
void startDirectionTest() {
  uint8_t ch = channel();
  Serial.println();
  showSelected();
  moveServo(ch, centers[ch] + 150);   // move it ~15 degrees and HOLD
  if (joint == 0)
    Serial.println(F("   Did the FOOT move toward the FRONT of the robot?  (y / n)"));
  else if (joint == 1)
    Serial.println(F("   Did the UPPER LEG move UP?  (y / n)"));
  else
    Serial.println(F("   Did the FOOT swing OUTWARD, away from the body?  (y / n)"));
  waitingForAnswer = true;
}

void finishDirectionTest(bool yes) {
  uint8_t ch = channel();
  moveServo(ch, centers[ch]);  // back to center
  int8_t d = yes ? 1 : -1;
  // Hips on the BACK legs count "toward the back" as positive in the math,
  // so flip the answer for them (legs 3 and 4 = back right, back left).
  if (joint == 0 && (leg == 2 || leg == 3)) d = -d;
  dir[ch] = d;
  Serial.print(F("   -> dir = "));
  Serial.println(d);
  waitingForAnswer = false;

  if (testingAll) {               // move on to the next servo
    if (joint < 2) joint++;
    else if (leg < 3) { leg++; joint = 0; }
    else {
      testingAll = false;
      Serial.println(F("All 12 tested! Press 'p' to print the lines."));
      return;
    }
    delay(300);
    startDirectionTest();
  }
}

void allToCenters() {
  for (uint8_t ch = 0; ch < NUM_SERVOS; ch++) {
    moveServo(ch, centers[ch]);
    delay(100);  // one at a time to avoid a power dip
  }
}

void printCenters() {
  Serial.println(F("Paste these 2 lines into walk.cpp (replace the old ones):"));
  Serial.print(F("uint16_t centers[12] = {"));
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    Serial.print(centers[i]);
    if (i < NUM_SERVOS - 1) Serial.print(F(", "));
  }
  Serial.println(F("};"));
  Serial.print(F("int8_t dir[12] = {"));
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    Serial.print(dir[i]);
    if (i < NUM_SERVOS - 1) Serial.print(F(", "));
  }
  Serial.println(F("};"));
}

void setup() {
  Serial.begin(9600);
  Wire.begin();
  if (!pca.begin()) {
    Serial.println(F("PCA9685 NOT found - check SDA/SCL/VCC/GND wires"));
    while (true) {}
  }
  pca.setFrequency(50);
  allToCenters();

  Serial.println(F("Calibration v2 ready."));
  Serial.println(F("Pick a leg (1-4) and joint (h/u/l), then use + - ] [ to adjust."));
  Serial.println(F("Order that works best: all 4 hips first, then upper legs, then lower legs."));
  showSelected();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();

  // While a direction test is waiting, only y / n count.
  if (waitingForAnswer) {
    if (c == 'y' || c == 'Y') finishDirectionTest(true);
    else if (c == 'n' || c == 'N') finishDirectionTest(false);
    return;
  }

  switch (c) {
    case 'd': startDirectionTest(); break;
    case 'a':
      Serial.println(F("Testing all 12 servos. Watch each one and answer y / n."));
      leg = 0; joint = 0; testingAll = true;
      startDirectionTest();
      break;
    case '1': case '2': case '3': case '4':
      leg = c - '1'; showSelected(); wiggle(); break;
    case 'h': joint = 0; showSelected(); wiggle(); break;
    case 'u': joint = 1; showSelected(); wiggle(); break;
    case 'l': joint = 2; showSelected(); wiggle(); break;
    case '+': case '=': nudge(+SMALL_STEP); break;
    case '-': case '_': nudge(-SMALL_STEP); break;
    case ']': nudge(+BIG_STEP); break;
    case '[': nudge(-BIG_STEP); break;
    case 'r': centers[channel()] = 1500; moveServo(channel(), 1500); showSelected(); break;
    case 'c': Serial.println(F("All servos -> centers")); allToCenters(); break;
    case 'p': printCenters(); break;
    default: break;  // ignore Enter etc.
  }
}