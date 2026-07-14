#include <Arduino.h>
#include <BluetoothSerial.h>

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled. Use a base ESP32 board (not S2/C3) and the arduino framework.
#endif

// ---------------------------------------------------------------------------
// RoboDog ESP32 bridge
//
// Both legs are now driven by a single Mega 2560, so this board just does a
// transparent byte relay between Classic Bluetooth SPP (shows up as a normal
// COM port on your computer once paired) and one hardware UART to that Mega.
// All command parsing (leg addressing, tuning, etc.) lives on the Mega - see
// its printHelp() for the command reference, reachable by sending "?".
//
// Wiring (ESP32 <-> Mega's Serial1, pins 18/19), through the level shifter:
//   ESP32 TX2 (pin 17) -> Mega RX1 (pin 19)     [safe to wire directly too,
//                                                 but routed through the
//                                                 shifter for symmetry]
//   ESP32 RX2 (pin 16) <- Mega TX1 (pin 18) THROUGH THE LEVEL SHIFTER.
//     ESP32 GPIOs are 3.3V-only and NOT 5V tolerant - the Mega's 5V TX line
//     will damage the pin if wired directly.
//   Common GND between the ESP32 and the Mega.
//
// Only 2 of the level shifter's 4 channels are used now (one Mega instead
// of two) - HV1/LV1 and HV2/LV2.
// ---------------------------------------------------------------------------

BluetoothSerial SerialBT;

HardwareSerial MegaLink(2); // UART2, board's labeled RX2/TX2 pins

const uint8_t MEGA_RX = 16;
const uint8_t MEGA_TX = 17;
const unsigned long MEGA_BAUD = 115200;
const char *BT_DEVICE_NAME = "RoboDog";

void setup() {
  Serial.begin(115200); // USB debug console
  SerialBT.begin(BT_DEVICE_NAME);
  MegaLink.begin(MEGA_BAUD, SERIAL_8N1, MEGA_RX, MEGA_TX);

  Serial.println(F("RoboDog ESP32 bridge ready"));
  Serial.print(F("Pair over Bluetooth as: "));
  Serial.println(BT_DEVICE_NAME);
}

void loop() {
  while (SerialBT.available()) {
    MegaLink.write(SerialBT.read());
  }
  while (MegaLink.available()) {
    SerialBT.write(MegaLink.read());
  }
}
