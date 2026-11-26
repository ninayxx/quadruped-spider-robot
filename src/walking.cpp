#include <Arduino.h>
#include <Wire.h>
#include <PCA9685.h>

PCA9685 pca(0x40);

uint16_t centerPositions[12] = {1500, 1500, 1700, 1480, 1500, 1630, 1440, 1500, 1200, 1500, 1560, 1290};

uint16_t usToTicks(uint16_t us) {
  return (uint32_t)us * 4096 / 20000;
}

void moveServo(uint8_t channel, uint16_t us) {
  pca.setPWM(channel, usToTicks(us));
}

void goToCenter(uint8_t channel) {
    moveServo(channel, centerPositions[channel]);
}

void setup() {
    Serial.begin(9600);
    Wire.begin();
    if (!pca.begin()) {
        Serial.println(F("PCA9685 not found: How did you forget to connect it...?"));
        while (1);
    }
    pca.setFrequency(50);

    for (uint8_t i = 0; i < 12; i++) {
        goToCenter(i);
        delay(150); 
    }
}

void loop() {
}