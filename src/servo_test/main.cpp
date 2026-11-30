#include <Arduino.h>
// servo_test - the pot turns the servo directly. Open the serial monitor at 115200.
//  * Turn the pot to the MIDDLE: the number should read about 90 and the arrow should point STRAIGHT AHEAD of the board.
//  * If it doesn't, take the arrow off the servo horn and put it back so it points straight ahead at 90.
//  * Turn to 0 and 180: the arrow should swing the same amount to the left and to the right (90 degrees each way).
//  * If the arrow swings MORE than 90 degrees each way, narrow SERVO_MIN_US / SERVO_MAX_US; if LESS, widen them
//    (use the same numbers in node_twoway/main.cpp afterwards).
#include "config.h"

#define SERVO_MIN_US 600
#define SERVO_MAX_US 2400

#if ESP_ARDUINO_VERSION_MAJOR >= 3
#define SERVO_ATTACH() ledcAttach(PIN_SERVO, 50, 16)
#define SERVO_WRITE(d) ledcWrite(PIN_SERVO, d)
#else
#define SERVO_ATTACH()               \
    do                               \
    {                                \
        ledcSetup(2, 50, 16);        \
        ledcAttachPin(PIN_SERVO, 2); \
    } while (0)
#define SERVO_WRITE(d) ledcWrite(2, d)
#endif

float potSm = 0;
uint32_t lastPrint = 0;

void servoDeg(int d)
{
    d = constrain(d, 0, 180);
    int us = map(d, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
    SERVO_WRITE((uint32_t)us * 65536UL / 20000UL);
}

void setup()
{
    Serial.begin(115200);
    delay(500);
    SERVO_ATTACH();
    servoDeg(90);
    Serial.println("servo_test: turn the pot. 90 = straight ahead.");
}

void loop()
{
    potSm += ((float)analogRead(PIN_POT) - potSm) * 0.2f;
    int angle = map((int)potSm, 0, 4095, 0, 180);
    servoDeg(angle);
    if (millis() - lastPrint > 300)
    {
        lastPrint = millis();
        Serial.printf("servo angle = %d\n", angle);
    }
    delay(10);
}