#include <Arduino.h>
#include <Wire.h>
#include <PCA9685.h>

PCA9685 pca(0x40);

uint16_t centers[12] = {1500, 1500, 1700, 1500, 1500, 1630, 1440, 1500, 1200, 1500, 1560, 1290};

int8_t dir[12] = {1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1};

const float US_PER_DEG = 10.3;

const uint16_t MIN_US = 600;
const uint16_t MAX_US = 2400;

const uint8_t servo_ch[4][3] = {
  {4, 5, 3},     // leg 0: front right
  {7, 8, 6},     // leg 1: back right
  {1, 2, 0},     // leg 2: front left
  {10, 11, 9}    // leg 3: back left
};

const float length_a    = 55;     // upper leg
const float length_b    = 77.5;   // lower leg
const float length_c    = 27.5;   // hip (coxa)
const float length_side = 71;     // body width
const float z_absolute  = -28;

// x = sideways, y = forward/back, z = up/down (negative = below body)
const float z_default = -50;   // foot height when standing
const float z_up      = -30;   // foot height when a leg is lifted
const float z_boot    = z_absolute;  // foot height when sitting
const float x_default = 62;    // how far out the feet sit from the body
const float x_offset  = 0;
const float y_start   = 0;
const float y_step    = 40;    // step length (mm). Smaller = shorter steps

// Speeds: how many mm a foot moves every 20 ms. Bigger = faster.
float move_speed;               // current speed (set by each motion)
float speed_multiple   = 1;     // multiply ALL speeds 
float spot_turn_speed  = 4;
float leg_move_speed   = 8;
float body_move_speed  = 3;
const float stand_seat_speed = 1;

const float KEEP = 255;   
const float pi = 3.1415926;

//  where each foot is right now, and where we want it to go.
//  [leg][0=x, 1=y, 2=z]
float site_now[4][3];
float site_expect[4][3];
float temp_speed[4][3];   // per-axis speed so the foot moves in a straight line

const float temp_a = sqrt(pow(2 * x_default + length_side, 2) + pow(y_step, 2));
const float temp_b = 2 * (y_start + y_step) + length_side;
const float temp_c = sqrt(pow(2 * x_default + length_side, 2) + pow(2 * y_start + y_step + length_side, 2));
const float temp_alpha = acos((pow(temp_a, 2) + pow(temp_b, 2) - pow(temp_c, 2)) / 2 / temp_a / temp_b);
const float turn_x1 = (temp_a - length_side) / 2;
const float turn_y1 = y_start + y_step / 2;
const float turn_x0 = turn_x1 - temp_b * cos(temp_alpha);
const float turn_y0 = temp_b * sin(temp_alpha) - turn_y1 - length_side;

const uint8_t TRIG_PIN = 2;        
const uint8_t ECHO_PIN = 3;        
const float   OBSTACLE_CM = 15;      // closer than this = "something's in the way"

bool autoMode = false;               

void set_site(int leg, float x, float y, float z);
void wait_all_reach();
void servo_service();
void stand();
void sit();
void step_forward(unsigned int step);
void step_back(unsigned int step);
void turn_left(unsigned int step);
void turn_right(unsigned int step);
void hand_wave(int i);
void hand_shake(int i);
float readDistanceCm();
float readDistanceStable();
void runAutoStep();

// microseconds -> PCA9685 ticks (4096 ticks per 20,000 us cycle at 50 Hz)
uint16_t usToTicks(uint16_t us) {
  return (uint32_t)us * 4096 / 20000;
}

// turn one joint by 'degrees' away from its calibration pose.
// dir[] flips servos that are mounted the other way round.
void writeJoint(uint8_t leg, uint8_t joint, float degrees) {
  if (isnan(degrees)) return;  // math couldn't reach that spot: skip, don't jerk

  uint8_t ch = servo_ch[leg][joint];
  float us = centers[ch] + dir[ch] * degrees * US_PER_DEG;
  us = constrain(us, MIN_US, MAX_US);
  pca.setPWM(ch, usToTicks((uint16_t)us));
}

void setup() {
  Serial.begin(9600);
  Serial.println(F("Robot starting..."));

  Wire.begin();
  Wire.setClock(400000);   // faster I2C so 12 servo updates fit in 20 ms
  if (!pca.begin()) {
    Serial.println(F("PCA9685 NOT found - check SDA/SCL/VCC/GND wires"));
    while (true) {}
  }
  pca.setFrequency(50);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // start in the "sitting" pose.
  set_site(0, x_default - x_offset, y_start + y_step, z_boot);
  set_site(1, x_default - x_offset, y_start + y_step, z_boot);
  set_site(2, x_default + x_offset, y_start, z_boot);
  set_site(3, x_default + x_offset, y_start, z_boot);
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 3; j++)
      site_now[i][j] = site_expect[i][j];

  // send the first positions ONE LEG AT A TIME to avoid a power spike.
  for (int leg = 0; leg < 4; leg++) {
    servo_service();
    delay(150);
  }

  Serial.println(F("Ready! s=stand d=sit f=forward b=back l=left r=right"));
  Serial.println(F("       w=wave h=shake u=distance a=auto x=stop"));
}

void loop() {
  if (autoMode) {
    if (Serial.available()) {          // any key stops AUTO mode
      while (Serial.available()) Serial.read();   // throw away the key(s)
      autoMode = false;
      Serial.println(F("AUTO stopped"));
      return;
    }
    runAutoStep();
    return;
  }

  if (!Serial.available()) return;
  char c = Serial.read();

  switch (c) {
    case 's': Serial.println(F("Stand"));        stand();           break;
    case 'd': Serial.println(F("Sit"));          sit();             break;
    case 'f': Serial.println(F("Forward"));      stand(); step_forward(3); break;
    case 'b': Serial.println(F("Back"));         stand(); step_back(3);    break;
    case 'l': Serial.println(F("Turn left"));    stand(); turn_left(3);    break;
    case 'r': Serial.println(F("Turn right"));   stand(); turn_right(3);   break;
    case 'w': Serial.println(F("Wave"));         stand(); hand_wave(3);    break;
    case 'h': Serial.println(F("Shake"));        stand(); hand_shake(3);   break;
    case 'u': {
      float cm = readDistanceStable();
      if (cm < 0) Serial.println(F("Distance: nothing detected"));
      else { Serial.print(F("Distance: ")); Serial.print(cm); Serial.println(F(" cm")); }
      return;
    }
    case 'a':
      Serial.println(F("AUTO mode on - press any key to stop"));
      stand();
      autoMode = true;
      return;
    case 'x': return;  // nothing to stop
    default: return;   // ignore Enter and other keys
  }
  Serial.println(F("Done"));
}

// one reading; returns distance in cm, or -1 if nothing came back.
float readDistanceCm() {
  // Send a 10-microsecond "ping"
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000);
  if (duration == 0) return -1;
  return duration * 0.0343 / 2;
}

// takes 3 readings and returns the median so one bad reading can't fool the robot
float readDistanceStable() {
  float r[3];
  for (int i = 0; i < 3; i++) {
    r[i] = readDistanceCm();
    delay(30);  // let the old echo die out before the next ping
  }
  // sort the 3 values (tiny bubble sort), then take the middle
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2 - i; j++)
      if (r[j] > r[j + 1]) { float t = r[j]; r[j] = r[j + 1]; r[j + 1] = t; }
  return r[1];
}
void runAutoStep() {
  float cm = readDistanceStable();
  Serial.print(F("Distance: "));
  if (cm < 0) Serial.println(F("clear"));
  else { Serial.print(cm); Serial.println(F(" cm")); }

  // -1 means no echo, which almost always means "nothing close"
  if (cm > 0 && cm < OBSTACLE_CM) {
    Serial.println(F("Obstacle! Turning left"));
    turn_left(2);
  } else {
    step_forward(1);
  }
}

// set where one foot should go
void set_site(int leg, float x, float y, float z) {
  float length_x = 0, length_y = 0, length_z = 0;

  if (x != KEEP) length_x = x - site_now[leg][0];
  if (y != KEEP) length_y = y - site_now[leg][1];
  if (z != KEEP) length_z = z - site_now[leg][2];

  float length = sqrt(pow(length_x, 2) + pow(length_y, 2) + pow(length_z, 2));
  if (length == 0) length = 1;  

  // split speed across x/y/z so the foot travels in a straight line
  temp_speed[leg][0] = length_x / length * move_speed * speed_multiple;
  temp_speed[leg][1] = length_y / length * move_speed * speed_multiple;
  temp_speed[leg][2] = length_z / length * move_speed * speed_multiple;

  if (x != KEEP) site_expect[leg][0] = x;
  if (y != KEEP) site_expect[leg][1] = y;
  if (z != KEEP) site_expect[leg][2] = z;
}

bool leg_reached(int leg) {
  return site_now[leg][0] == site_expect[leg][0] &&
         site_now[leg][1] == site_expect[leg][1] &&
         site_now[leg][2] == site_expect[leg][2];
}

// keep updating the servos every 20 ms until all 4 feet have arrived.
void wait_all_reach() {
  static unsigned long last_update = 0;
  while (!(leg_reached(0) && leg_reached(1) && leg_reached(2) && leg_reached(3))) {
    if (millis() - last_update >= 20) {   // 20 ms = 50 updates per second
      last_update = millis();
      servo_service();
    }
  }
  servo_service();  // one final update so every servo is exactly on target
}

void cartesian_to_polar(float &alpha, float &beta, float &gamma, float x, float y, float z) {
  float v, w;
  w = (x >= 0 ? 1 : -1) * (sqrt(pow(x, 2) + pow(y, 2)));
  v = w - length_c;
  alpha = atan2(z, v) + acos((pow(length_a, 2) - pow(length_b, 2) + pow(v, 2) + pow(z, 2)) / 2 / length_a / sqrt(pow(v, 2) + pow(z, 2)));
  beta = acos((pow(length_a, 2) + pow(length_b, 2) - pow(v, 2) - pow(z, 2)) / 2 / length_a / length_b);
  gamma = (w >= 0) ? atan2(y, x) : atan2(-y, -x);
  // radians -> degrees
  alpha = alpha / pi * 180;
  beta  = beta  / pi * 180;
  gamma = gamma / pi * 180;
}

void polar_to_servo(int leg, float alpha, float beta, float gamma) {
  writeJoint(leg, 0, alpha);
  writeJoint(leg, 1, beta - 90);
  writeJoint(leg, 2, gamma);
}

// move every foot one small step toward its target, then update servos.
void servo_service() {
  float alpha, beta, gamma;
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 3; j++) {
      if (abs(site_now[i][j] - site_expect[i][j]) >= abs(temp_speed[i][j]))
        site_now[i][j] += temp_speed[i][j];
      else
        site_now[i][j] = site_expect[i][j];
    }
    cartesian_to_polar(alpha, beta, gamma, site_now[i][0], site_now[i][1], site_now[i][2]);
    polar_to_servo(i, alpha, beta, gamma);
  }
}

bool is_stand() {
  return site_now[0][2] == z_default;
}

void sit() {
  move_speed = stand_seat_speed;
  for (int leg = 0; leg < 4; leg++) set_site(leg, KEEP, KEEP, z_boot);
  wait_all_reach();
}

void stand() {
  if (is_stand()) return;   // already standing
  move_speed = stand_seat_speed;
  for (int leg = 0; leg < 4; leg++) set_site(leg, KEEP, KEEP, z_default);
  wait_all_reach();
}

void step_forward(unsigned int step) {
  move_speed = leg_move_speed;
  while (step-- > 0) {
    if (site_now[2][1] == y_start) {
      // legs 2 & 1 move
      set_site(2, x_default + x_offset, y_start, z_up);              wait_all_reach();
      set_site(2, x_default + x_offset, y_start + 2 * y_step, z_up); wait_all_reach();
      set_site(2, x_default + x_offset, y_start + 2 * y_step, z_default); wait_all_reach();

      move_speed = body_move_speed;   // shift the body forward
      set_site(0, x_default + x_offset, y_start, z_default);
      set_site(1, x_default + x_offset, y_start + 2 * y_step, z_default);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      wait_all_reach();

      move_speed = leg_move_speed;
      set_site(1, x_default + x_offset, y_start + 2 * y_step, z_up); wait_all_reach();
      set_site(1, x_default + x_offset, y_start, z_up);              wait_all_reach();
      set_site(1, x_default + x_offset, y_start, z_default);         wait_all_reach();
    } else {
      // legs 0 & 3 move
      set_site(0, x_default + x_offset, y_start, z_up);              wait_all_reach();
      set_site(0, x_default + x_offset, y_start + 2 * y_step, z_up); wait_all_reach();
      set_site(0, x_default + x_offset, y_start + 2 * y_step, z_default); wait_all_reach();

      move_speed = body_move_speed;
      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start, z_default);
      set_site(3, x_default + x_offset, y_start + 2 * y_step, z_default);
      wait_all_reach();

      move_speed = leg_move_speed;
      set_site(3, x_default + x_offset, y_start + 2 * y_step, z_up); wait_all_reach();
      set_site(3, x_default + x_offset, y_start, z_up);              wait_all_reach();
      set_site(3, x_default + x_offset, y_start, z_default);         wait_all_reach();
    }
  }
}

void step_back(unsigned int step) {
  move_speed = leg_move_speed;
  while (step-- > 0) {
    if (site_now[3][1] == y_start) {
      // legs 3 & 0 move
      set_site(3, x_default + x_offset, y_start, z_up);                   wait_all_reach();
      set_site(3, x_default + x_offset, y_start + 2 * y_step, z_up);      wait_all_reach();
      set_site(3, x_default + x_offset, y_start + 2 * y_step, z_default); wait_all_reach();

      move_speed = body_move_speed;
      set_site(0, x_default + x_offset, y_start + 2 * y_step, z_default);
      set_site(1, x_default + x_offset, y_start, z_default);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      wait_all_reach();

      move_speed = leg_move_speed;
      set_site(0, x_default + x_offset, y_start + 2 * y_step, z_up); wait_all_reach();
      set_site(0, x_default + x_offset, y_start, z_up);              wait_all_reach();
      set_site(0, x_default + x_offset, y_start, z_default);         wait_all_reach();
    } else {
      // legs 1 & 2 move
      set_site(1, x_default + x_offset, y_start, z_up);              wait_all_reach();
      set_site(1, x_default + x_offset, y_start + 2 * y_step, z_up); wait_all_reach();
      set_site(1, x_default + x_offset, y_start + 2 * y_step, z_default); wait_all_reach();

      move_speed = body_move_speed;
      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start + 2 * y_step, z_default);
      set_site(3, x_default + x_offset, y_start, z_default);
      wait_all_reach();

      move_speed = leg_move_speed;
      set_site(2, x_default + x_offset, y_start + 2 * y_step, z_up); wait_all_reach();
      set_site(2, x_default + x_offset, y_start, z_up);              wait_all_reach();
      set_site(2, x_default + x_offset, y_start, z_default);         wait_all_reach();
    }
  }
}

void turn_left(unsigned int step) {
  move_speed = spot_turn_speed;
  while (step-- > 0) {
    if (site_now[3][1] == y_start) {
      // legs 3 & 1 move
      set_site(3, x_default + x_offset, y_start, z_up); wait_all_reach();

      set_site(0, turn_x1 - x_offset, turn_y1, z_default);
      set_site(1, turn_x0 - x_offset, turn_y0, z_default);
      set_site(2, turn_x1 + x_offset, turn_y1, z_default);
      set_site(3, turn_x0 + x_offset, turn_y0, z_up);
      wait_all_reach();

      set_site(3, turn_x0 + x_offset, turn_y0, z_default); wait_all_reach();

      set_site(0, turn_x1 + x_offset, turn_y1, z_default);
      set_site(1, turn_x0 + x_offset, turn_y0, z_default);
      set_site(2, turn_x1 - x_offset, turn_y1, z_default);
      set_site(3, turn_x0 - x_offset, turn_y0, z_default);
      wait_all_reach();

      set_site(1, turn_x0 + x_offset, turn_y0, z_up); wait_all_reach();

      set_site(0, x_default + x_offset, y_start, z_default);
      set_site(1, x_default + x_offset, y_start, z_up);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      wait_all_reach();

      set_site(1, x_default + x_offset, y_start, z_default); wait_all_reach();
    } else {
      // legs 0 & 2 move
      set_site(0, x_default + x_offset, y_start, z_up); wait_all_reach();

      set_site(0, turn_x0 + x_offset, turn_y0, z_up);
      set_site(1, turn_x1 + x_offset, turn_y1, z_default);
      set_site(2, turn_x0 - x_offset, turn_y0, z_default);
      set_site(3, turn_x1 - x_offset, turn_y1, z_default);
      wait_all_reach();

      set_site(0, turn_x0 + x_offset, turn_y0, z_default); wait_all_reach();

      set_site(0, turn_x0 - x_offset, turn_y0, z_default);
      set_site(1, turn_x1 - x_offset, turn_y1, z_default);
      set_site(2, turn_x0 + x_offset, turn_y0, z_default);
      set_site(3, turn_x1 + x_offset, turn_y1, z_default);
      wait_all_reach();

      set_site(2, turn_x0 + x_offset, turn_y0, z_up); wait_all_reach();

      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start, z_up);
      set_site(3, x_default + x_offset, y_start, z_default);
      wait_all_reach();

      set_site(2, x_default + x_offset, y_start, z_default); wait_all_reach();
    }
  }
}

void turn_right(unsigned int step) {
  move_speed = spot_turn_speed;
  while (step-- > 0) {
    if (site_now[2][1] == y_start) {
      // legs 2 & 0 move
      set_site(2, x_default + x_offset, y_start, z_up); wait_all_reach();

      set_site(0, turn_x0 - x_offset, turn_y0, z_default);
      set_site(1, turn_x1 - x_offset, turn_y1, z_default);
      set_site(2, turn_x0 + x_offset, turn_y0, z_up);
      set_site(3, turn_x1 + x_offset, turn_y1, z_default);
      wait_all_reach();

      set_site(2, turn_x0 + x_offset, turn_y0, z_default); wait_all_reach();

      set_site(0, turn_x0 + x_offset, turn_y0, z_default);
      set_site(1, turn_x1 + x_offset, turn_y1, z_default);
      set_site(2, turn_x0 - x_offset, turn_y0, z_default);
      set_site(3, turn_x1 - x_offset, turn_y1, z_default);
      wait_all_reach();

      set_site(0, turn_x0 + x_offset, turn_y0, z_up); wait_all_reach();

      set_site(0, x_default + x_offset, y_start, z_up);
      set_site(1, x_default + x_offset, y_start, z_default);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      wait_all_reach();

      set_site(0, x_default + x_offset, y_start, z_default); wait_all_reach();
    } else {
      // legs 1 & 3 move
      set_site(1, x_default + x_offset, y_start, z_up); wait_all_reach();

      set_site(0, turn_x1 + x_offset, turn_y1, z_default);
      set_site(1, turn_x0 + x_offset, turn_y0, z_up);
      set_site(2, turn_x1 - x_offset, turn_y1, z_default);
      set_site(3, turn_x0 - x_offset, turn_y0, z_default);
      wait_all_reach();

      set_site(1, turn_x0 + x_offset, turn_y0, z_default); wait_all_reach();

      set_site(0, turn_x1 - x_offset, turn_y1, z_default);
      set_site(1, turn_x0 - x_offset, turn_y0, z_default);
      set_site(2, turn_x1 + x_offset, turn_y1, z_default);
      set_site(3, turn_x0 + x_offset, turn_y0, z_default);
      wait_all_reach();

      set_site(3, turn_x0 + x_offset, turn_y0, z_up); wait_all_reach();

      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start, z_default);
      set_site(3, x_default + x_offset, y_start, z_up);
      wait_all_reach();

      set_site(3, x_default + x_offset, y_start, z_default); wait_all_reach();
    }
  }
}

// lean the body so a front leg can lift without tipping over.
void body_left(int i) {
  set_site(0, site_now[0][0] + i, KEEP, KEEP);
  set_site(1, site_now[1][0] + i, KEEP, KEEP);
  set_site(2, site_now[2][0] - i, KEEP, KEEP);
  set_site(3, site_now[3][0] - i, KEEP, KEEP);
  wait_all_reach();
}

void body_right(int i) {
  set_site(0, site_now[0][0] - i, KEEP, KEEP);
  set_site(1, site_now[1][0] - i, KEEP, KEEP);
  set_site(2, site_now[2][0] + i, KEEP, KEEP);
  set_site(3, site_now[3][0] + i, KEEP, KEEP);
  wait_all_reach();
}

void hand_wave(int i) {
  float x_tmp, y_tmp, z_tmp;
  move_speed = 1;
  int leg = (site_now[3][1] == y_start) ? 2 : 0;   // which front leg waves
  if (leg == 2) body_right(15); else body_left(15);

  x_tmp = site_now[leg][0]; y_tmp = site_now[leg][1]; z_tmp = site_now[leg][2];
  move_speed = body_move_speed;
  for (int j = 0; j < i; j++) {
    set_site(leg, turn_x1, turn_y1, 50); wait_all_reach();
    set_site(leg, turn_x0, turn_y0, 50); wait_all_reach();
  }
  set_site(leg, x_tmp, y_tmp, z_tmp); wait_all_reach();
  move_speed = 1;
  if (leg == 2) body_left(15); else body_right(15);
}

void hand_shake(int i) {
  float x_tmp, y_tmp, z_tmp;
  move_speed = 1;
  int leg = (site_now[3][1] == y_start) ? 2 : 0;
  if (leg == 2) body_right(15); else body_left(15);

  x_tmp = site_now[leg][0]; y_tmp = site_now[leg][1]; z_tmp = site_now[leg][2];
  move_speed = body_move_speed;
  for (int j = 0; j < i; j++) {
    set_site(leg, x_default - 30, y_start + 2 * y_step, 55); wait_all_reach();
    set_site(leg, x_default - 30, y_start + 2 * y_step, 10); wait_all_reach();
  }
  set_site(leg, x_tmp, y_tmp, z_tmp); wait_all_reach();
  move_speed = 1;
  if (leg == 2) body_left(15); else body_right(15);
}