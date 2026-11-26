#include <Arduino.h>
#include <Wire.h>
#include <PCA9685.h>

PCA9685 pca(0x40);

const uint8_t NUM_SERVOS = 12;
const uint16_t CENTER_US = 1500; 
const int16_t STEP_US = 10; 
const uint16_t MIN_US = 1200;
const uint16_t MAX_US = 1800;

uint16_t centerPositions[NUM_SERVOS] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};

uint8_t selected = 0; 

uint16_t usToTicks(uint16_t us) {
  return (uint32_t)us * 4096 / 20000;
}

void moveServo(uint8_t channel, uint16_t us) {
  pca.setPWM(channel, usToTicks(us));
}

void goToCenter(uint8_t channel) {
    moveServo(channel, centerPositions[channel]);
}

void wiggle(uint8_t channel) {
    moveServo(channel, centerPositions[channel] + 100);
    delay(200); 
    moveServo(channel, centerPositions[channel] - 100);
    delay(200); 
    goToCenter(channel);
}

void printCenterPositions() {
    Serial.println(F("Current center positions (in microseconds):"));
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        Serial.print(centerPositions[i]);
        Serial.print(F(" "));
    }
    Serial.println();  
}

void printSelected() {
    Serial.print(F("Selected servo: "));
    Serial.print(selected);
    Serial.print(F(" Center position: "));
    Serial.print(centerPositions[selected]);
    Serial.println(F(" us"));
}

void setup() {
    Serial.begin(9600);
    Wire.begin();
    if (!pca.begin()) {
        Serial.println(F("PCA9685 not found: How did you forget to connect it...?"));
        while (1);
    }
    pca.setFrequency(50);

    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        goToCenter(i);
        delay(150); 
    }
    Serial.println(F("Servo center adjustment ready. Use '0'-'9', 'a', 'b' to select servo, '+'/'-' to adjust, 'r' to reset, 'p' to print positions."));
}

void loop() {
    if (!Serial.available()) {
        return;
    }

    char c = Serial.read();

    if (c>='0' && c<='9') {
        selected = c - '0'; 
        printSelected(); 
        wiggle(selected);
    }
    else if (c=='a' || c=='b') {
        if (c=='a') {
            selected = 10; 
        }
        else {
            selected = 11; 
        }
        printSelected();
        wiggle(selected);
    }
    else if (c=='+') {
        centerPositions[selected] = constrain(centerPositions[selected] + STEP_US, MIN_US, MAX_US);
        goToCenter(selected);
        printSelected();
    }
    else if (c=='-') {
        centerPositions[selected] = constrain(centerPositions[selected] - STEP_US, MIN_US, MAX_US);
        goToCenter(selected);
        printSelected();
    }
    else if (c=='r') {
        centerPositions[selected] = CENTER_US;
        printSelected();
    }
    else if (c=='p') {
        printCenterPositions();
    }
}