#if !defined(ESP32)
#pragma error("ESP32 only")
#endif

#include <Arduino.h>
#include <Preferences.h>
#include "LoRaWAN.hpp"
#include "GPS.h"
#include "PH4502C.h"
#include "GravityTDS1.h"

RTC_DATA_ATTR uint16_t bootCount = 0;

// LoRaWAN node (keys/region/pins come from platformio.ini build flags)
static GAIT::LoRaWAN<RADIOLIB_LORA_MODULE> loRaWAN(
  RADIOLIB_LORA_REGION,
  RADIOLIB_LORAWAN_JOIN_EUI,                 // uint64_t (JOIN EUI)
  RADIOLIB_LORAWAN_DEV_EUI,                  // uint64_t (DEV EUI)
  (uint8_t[16]){ RADIOLIB_LORAWAN_APP_KEY }, // AppKey (MSB order, comma-separated)
#ifdef RADIOLIB_LORAWAN_NWK_KEY
  (uint8_t[16]){ RADIOLIB_LORAWAN_NWK_KEY }, // NwkKey for LoRaWAN 1.1.x
#else
  nullptr,
#endif
  RADIOLIB_LORA_MODULE_BITMAP                // NSS, DIO1, RESET, BUSY
);

// Sensors (pins/serial config come from build flags)
static GAIT::GPS gps(GPS_SERIAL_PORT, GPS_SERIAL_BAUD_RATE, GPS_SERIAL_CONFIG, GPS_SERIAL_RX_PIN, GPS_SERIAL_TX_PIN);
static GAIT::PH4502C ph4502c(PH4502C_PH_PIN, PH4502C_TEMPERATURE_PIN);           // we will ignore temperature here
static GAIT::GravityTDS gravityTDS(TDS_SENSOR_PIN, TDS_SENSOR_VCC, TDS_SENSOR_ADC_RESOLUTION);

// --- helpers ---
static void print_wakeup_reason() {
  auto reason = esp_sleep_get_wakeup_cause();
  if (reason == ESP_SLEEP_WAKEUP_TIMER) {
    Serial.println(F("Wake from sleep"));
  } else {
    Serial.print(F("Wake not caused by deep sleep: "));
    Serial.println(reason);
  }
  Serial.print(F("Boot count: "));
  Serial.println(++bootCount);  // increment before printing
}

void gotoSleep(uint32_t seconds) {
  loRaWAN.goToSleep();
  gps.goToSleep();

  Serial.println(F("[APP] Go to sleep\n"));
  esp_sleep_enable_timer_wakeup(seconds * 1000ULL * 1000ULL);  // uS
  esp_deep_sleep_start();

  // Fallback if sleep fails
  Serial.println(F("\n\n### Sleep failed, delaying 5 minutes then restart ###\n"));
  delay(5UL * 60UL * 1000UL);
  ESP.restart();
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  delay(1200);

  print_wakeup_reason();

  Serial.println(F("Setup"));
  loRaWAN.setup(bootCount);

  loRaWAN.setDownlinkCB([](uint8_t fPort, uint8_t* payload, std::size_t size) {
    Serial.print(F("[APP] Downlink fPort="));
    Serial.print(fPort);
    Serial.print(F(", bytes="));
    for (size_t i = 0; i < size; i++) Serial.printf(" %02X", payload[i]);
    Serial.println();
  });

  Serial.println(F("[APP] Acquire data and construct LoRaWAN uplink"));

  std::string uplinkPayload = RADIOLIB_LORAWAN_PAYLOAD;  // default text from ini
  uint8_t fPort = 221;                                   // default info port

  // We have 3 “virtual sensors”: GPS (1), pH (2), TDS (3)
  #define SENSOR_COUNT 3
  uint8_t currentSensor = (bootCount - 1) % SENSOR_COUNT;    // 0..2

  switch (currentSensor) {
    case 0: { // GPS position
      gps.setup();
      if (gps.isValid()) {
        fPort = 1;
        // lat,lon,alt,hdop (CSV text payload)
        uplinkPayload =
          std::to_string(gps.getLatitude())  + "," +
          std::to_string(gps.getLongitude()) + "," +
          std::to_string(gps.getAltitude())  + "," +
          std::to_string(gps.getHdop());
      }
    } break;

    case 1: { // pH
      ph4502c.setup();
      float ph = ph4502c.getPHLevel();               // internally uses your calibration
      fPort = 2;
      uplinkPayload = std::to_string(ph);
    } break;

    case 2: { // TDS
      gravityTDS.setup();
      // No external temperature -> use a nominal 25°C for compensation
      float tds = gravityTDS.getValue(25);           // returns ppm
      fPort = 3;
      uplinkPayload = std::to_string(tds);
    } break;
  }

  loRaWAN.setUplinkPayload(fPort, uplinkPayload);
}

void loop() {
  loRaWAN.loop();   // join → uplink → sleep (interval set by RADIOLIB_LORA_UPLINK_INTERVAL_SECONDS)
}
