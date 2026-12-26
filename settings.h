#pragma once
// Instellingen die via de website (instellingenmodus) kunnen worden aangepast.
// Opgeslagen in Preferences, namespace "settings" (los van de kalibratie in "bmm_cal").

#include <Arduino.h>

struct Settings {
  uint8_t headingHz = 10;           // NMEA koers (PGN 127250), 1 tot 10 per seconde
  uint16_t sensorIntervalMs = 20;   // herhaling van de sensorcyclus (BMI160/gyro), 10 tot 100 ms
  bool sendAttitude = false;        // pitch en roll versturen (PGN 127257)
  uint8_t attitudeHz = 1;           // frequentie van pitch/roll, 1 tot 10 per seconde
  float tauTilt = 1.0f;             // tijdconstante roll/pitch (s)
  float tauHeading = 1.5f;          // tijdconstante koers (s)
  float headingOffsetDeg = 0.0f;    // wordt bij de koers opgeteld (graden), -180 tot 180
  bool numericOnly = false;         // keuze voor een simpel numeriek scherm ipv roterende schaal
};


// Laadt de opgeslagen instellingen. Ontbreekt een waarde, dan blijft de standaardwaarde uit de struct.
void settingsLoad(Settings &s);

// Slaat de instellingen op.
void settingsSave(const Settings &s);

// Koppeling met de magnetometerkalibratie in main.cpp
struct CalibrationHooks {
  void (*start)();                              // begint met min/max verzamelen
  void (*step)();                               // één meting, wordt elke ~50 ms aangeroepen zolang actief
  void (*stop)();                               // berekent offsets en slaat ze op
  bool (*active)();                             // loopt de kalibratie?
  void (*spans)(float &x, float &y, float &z);  // gemeten bereik (max - min) per as
};

[[noreturn]] void settingsRunServer(Settings &s, const CalibrationHooks &cal);


// Instellingenmodus: start een WiFi-toegangspunt met een kleine website. Na het opslaan herstart de
// ESP32. Deze functie keert nooit terug. Na 10 minuten zonder gebruik herstart hij ook.
