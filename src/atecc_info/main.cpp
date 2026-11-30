#include <Arduino.h>
// atecc_info - READ-ONLY. Safe on lab/kit chips: never writes config, never locks, never creates a key.
// Prints lock status + serial number + the public key (paste into include/peer_keys.h) and signs/verifies one test message.
// If the chip is not fully locked it tells you to ask a TA and stops.
#define USE_ATECC 1 // this program is only about the chip
#include "config.h"
#include "packet.h"
#include "secure.h"

void setup()
{
    Serial.begin(115200);
    delay(1500);
    Wire.begin(PIN_SDA, PIN_SCL); // default 100 kHz, which the chip's wake-up needs
    if (!atecc.begin(0x60, Wire, Serial))
    {
        Serial.println("ATECC608A not found. Check the Qwiic cable / SDA 21 / SCL 22 / 3V3 / GND.");
        while (1)
            delay(1000);
    }
    atecc.readConfigZone(false); // a read: changes nothing
    Serial.print("Serial number: ");
    for (int i = 0; i < 9; i++)
        Serial.printf("%02X", atecc.serialNumber[i]);
    Serial.printf("\n  config zone locked: %s\n  data/OTP locked   : %s\n  slot 0 locked     : %s\n",
                  atecc.configLockStatus ? "yes" : "NO", atecc.dataOTPLockStatus ? "yes" : "NO", atecc.slot0LockStatus ? "yes" : "NO");
    if (!(atecc.configLockStatus && atecc.dataOTPLockStatus && atecc.slot0LockStatus))
    {
        Serial.println("ATECC608A NOT PROVISIONED - ask a TA (do not lock it yourself)");
        while (1)
            delay(1000);
    }
    if (!atecc.generatePublicKey(0, false))
    {
        Serial.println("Could not read the public key for slot 0.");
        while (1)
            delay(1000);
    }
    Serial.println("\nDevice public key (P-256, X||Y, slot 0) as a C array for include/peer_keys.h:");
    Serial.println("static const uint8_t PUBKEY_THIS_NODE[64] = {");
    for (int i = 0; i < 64; i++)
    {
        Serial.printf("0x%02X%s", atecc.publicKey64Bytes[i], i == 63 ? "" : ",");
        if (i % 16 == 15)
            Serial.println();
    }
    Serial.println("};");
    uint8_t pub[64];
    memcpy(pub, atecc.publicKey64Bytes, 64);
    uint8_t body[PLAIN_LEN] = {0};
    body[0] = 0xAB; // sign + verify one test message (does not change the chip)
    bool signedOk = secSign(body, body + BODY_LEN);
    bool good = signedOk && secVerify(body, body + BODY_LEN, pub);
    body[3] ^= 1;
    bool bad = signedOk && secVerify(body, body + BODY_LEN, pub);
    Serial.printf("\nSelf-test: signature verifies = %s, tampered message verifies = %s  ->  %s\n", good ? "yes" : "NO", bad ? "YES (BAD)" : "no", (good && !bad) ? "PASSED" : "FAILED");
}
void loop() {}