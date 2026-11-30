#include <Arduino.h>
// gps_test - shows what the GPS module is doing. Open the serial monitor at 115200.
//  * "chars" must keep going up. If it stays 0, the GPS is not connected to GPIO 35 (check TXD -> GPIO 35, VCC, GND).
//  * "sats" shows how many satellites it sees; "fix" becomes YES when it has a position.
#include "config.h"
#include "gps.h"

uint32_t lastPrint = 0;

void setup()
{
    Serial.begin(115200);
    delay(800);
    gpsPower(true);
    gpsBegin();
    Serial.printf("GPS test: listening on GPIO %d at 9600 baud\n", PIN_GPS_RX);
}

void loop()
{
    gpsFeed();
    if (millis() - lastPrint > 2000)
    {
        lastPrint = millis();
        Serial.printf("chars=%lu  sentences=%lu  sats=%d  fix=%s  lat=%.5f lon=%.5f\n",
                      (unsigned long)gps.charsProcessed(), (unsigned long)gps.sentencesWithFix(),
                      gps.satellites.isValid() ? (int)gps.satellites.value() : -1,
                      gpsHasFix() ? "YES" : "no", gps.location.lat(), gps.location.lng());
        if (gps.charsProcessed() < 10)
            Serial.println("  -> no data from the GPS: check TXD -> GPIO 35, VCC, GND");
    }
}