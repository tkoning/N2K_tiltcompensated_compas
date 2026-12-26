// src/main.cpp
// Tilt-gecompenseerd kompas: BMM150 + BMI160, GC9A01 + LVGL, NMEA 2000 heading op 10 hz,  pitch en roll op 1 hz
// NMEA2000.SetMode(tNMEA2000::N2km_SendOnly, 25); // 25 is the default source address
// grafische routine draait op kern 0 van de esp32, heading en nmea draait op kern 1
// dfrobot library gemodificeerd, niet zomaar updaten
//
// koersberekening obv kompas en gyro, offset wordt pas op het allerlaatst gecorrigeerd
// webopslag geeft problemen met beschikbare ram 12 k tekort
// poging dit op te lossen door html in progmem , img_gauge in progmem, img_plane in progmem.
// laatste poging in lv_conf.h is lv_mem_size van 64 naar 32 k gezet > succes.  lv_memsize weer opgehoogd naar 48 K en lv_layer_simple_buf_size naar 4 k ipv 24 k
// tijdens opstarten is de grafische lvgl schil nog niet gestart ivm dit ram probleen
// formatering aangepast naar huge apps
// calibratie routine aangepast, start en stop gaat nu via webpagina    netwerk N2K_kompas_setup    ww   kompas1234  standaard gateway 192.168.4.1
// eigen grafics toegevoegd / nog keuze inbouwen voor grafic of getal
// s3 mini heeft verminderd vermogen ap nodig ivm spanningsdips


#include <Arduino.h>
#include "DFRobot_BMM150.h"  // library aanpassen  -> wire begin weghalen,  delay uit writeregs
#include "DFRobot_BMI160.h"  // library aanpassen  -> wire begin weghalen,  delays uit I2cGetRegs
#include <Preferences.h>
#include <SPI.h>
#include <lvgl.h>  //  aangepast aan geheugengebruik, niet zomaar overschrijven
#include <LovyanGFX.hpp>
#include "LGFX_GC9A01.hpp"  // aanpassen aan gebruikte platform (esp32s3 of esp32 devboard) qua spi pinnen
#include "ui.h"
#include "ui_Screen1.h"
#include "settings.h"  // instellingen setup wifi app

// -------------------------------------------------------------------------
// NMEA 2000 (de CAN-pinnen moeten vóór de library-include gedefinieerd zijn)
// -------------------------------------------------------------------------
// esp32s3 mini
//#define ESP32_CAN_TX_PIN GPIO_NUM_1
//#define ESP32_CAN_RX_PIN GPIO_NUM_2
//#define I2C_SDA 6
//#define I2C_SCL 7
//#define SETTINGS 4

//esp32 dev module
#define ESP32_CAN_TX_PIN GPIO_NUM_2
#define ESP32_CAN_RX_PIN GPIO_NUM_15
#define I2C_SDA 21
#define I2C_SCL 22
#define SETTINGS 4

#include <NMEA2000_esp32_twai.h>

// Voorkomt conflicten met andere N2K-subbestanden
#ifndef _NMEA2000_esp32_H_
#define _NMEA2000_esp32_H_
#endif

#include <N2kMessages.h>


// -------------------------------------------------------------------------
// Constanten
// -------------------------------------------------------------------------
constexpr uint8_t BMM_ADDR = 0x13;
constexpr uint8_t BMI_ADDR = 0x69;
constexpr uint8_t PIN_SETTINGS = SETTINGS;     // Pin 4 op s3 board  Niet dezelfde als de CAN-pinnen, I2C of het display, en niet GPIO 0 (bootpin).
constexpr uint32_t DISPLAY_INTERVAL_MS = 200;  // Beeldscherm op 5 Hz
constexpr uint32_t MAG_INTERVAL_MS = 100;      // BMM150 op 10 Hz

constexpr float ACC_LSB_PER_G = 16384.0f;  // accel bereik ±2 g
constexpr float GYRO_LSB_PER_DPS = 16.4f;  // gyro range 2000
constexpr float GYRO_SCALE = (PI / 180.0f) / GYRO_LSB_PER_DPS;
constexpr uint32_t GYRO_SETTLE_MS = 1000;     // wachttijd na init; zoek de kleinste waarde die werkt, en neem marge
constexpr int GYRO_SAMPLES = 100;             // aantal metingen (ongeveer 1 s)
constexpr float GYRO_STILL_LIMIT_DPS = 4.0f;  // max spreiding per as; later aanscherpen
static bool haveStoredGyroBias = false;

constexpr uint32_t N2K_UNIQUE_NUMBER = 100025;  // uniek nummer van dit apparaat
constexpr uint8_t N2K_SOURCE_ADDR = 22;
constexpr uint8_t N2K_SID = 1;
const unsigned long TransmitMessagesHeadingOnly[] PROGMEM = { 127250L, 0 };
const unsigned long TransmitMessagesFull[] PROGMEM = { 127250L, 127257L, 0 };

constexpr uint16_t SCREEN_W = 240;
constexpr uint16_t SCREEN_H = 240;

constexpr bool DEBUG_SERIAL = false;        // false voor gebruik op de boot: geen seriële uitvoer tijdens het draaien
constexpr uint32_t INFO_INTERVAL_MS = 500;  // seriële statistiek

static volatile float sharedHeading = 0.0f;  // geschreven door loop() (kern 1), gelezen door de LVGL-taak (kern 0)

static uint32_t statMinIntervalUs = UINT32_MAX;  // tijd tussen twee sensortikken
static uint32_t statMaxIntervalUs = 0;
static uint32_t statMaxUpdateUs = 0;



// Tijdconstanten van het complementaire filter, in seconden.
// Groter = rustiger, maar de sensor trekt de schatting trager bij.
//constexpr float TAU_TILT = 1.0f;     // roll/pitch: gyro vs accelerometer staan in settings.cpp
//constexpr float TAU_HEADING = 1.5f;  // koers: gyro vs magnetometer staan in settings.cpp

DFRobot_BMM150_I2C bmm(&Wire, BMM_ADDR);  //sda scl vastleggen in aanroep wire.begin
DFRobot_BMI160 bmi;                       //sda scl vastleggen in aanroep wire.begin
Preferences preferences;                  // opslag kalibratiegegevens
Settings settings;                        // webpagina met settings device
LGFX display;

static lv_disp_draw_buf_t draw_buf;
static lv_color_t buf1[SCREEN_W * 20];
static lv_color_t buf2[SCREEN_W * 20];


NMEA2000_esp32_twai NMEA2000;
// -------------------------------------------------------------------------
// Globale objecten en toestand
// -------------------------------------------------------------------------
float offsetX = 0.0f;
float offsetY = 0.0f;
float offsetZ = 0.0f;

float gyroBiasX = 0;
float gyroBiasY = 0;
float gyroBiasZ = 0;

// Roll en pitch in radialen, koers in graden
float boatPitch = 0.0f;
float boatRoll = 0.0f;
float boatHeading = 0.0f;
float rawHeading = 0.0f;      // magnetometer zonder tilt-compensatie, ter vergelijking
float magTiltHeading = 0.0f;  // magnetometer met tilt-compensatie, zonder gyro, ter vergelijking

// timers
uint32_t lastUs = 0;
uint32_t lastUpdateUs = 0;  // duur van updateCompass(), voor de seriële monitor

// Laatst getoonde waarden op het scherm
static int32_t current_angle = 0;
static int32_t current_heading_deg = -1;

// instellingen
static uint32_t sensorIntervalMs = 20;
static uint32_t nmeaIntervalMs = 100;
static uint32_t attitudeIntervalMs = 1000;
static bool imuAvailable = false;
static bool magAvailable = false;
static bool NMEAOk = false;
// -------------------------------------------------------------------------
// Kalibratie
// -------------------------------------------------------------------------

static void loadCalibration() {  // magnetometer-offsets en laatst opgeslagen gyro-bias
  preferences.begin("bmm_cal", true);
  offsetX = preferences.getFloat("offX", 0.0f);
  offsetY = preferences.getFloat("offY", 0.0f);
  offsetZ = preferences.getFloat("offZ", 0.0f);
  haveStoredGyroBias = preferences.isKey("gbX");
  gyroBiasX = preferences.getFloat("gbX", 0.0f);
  gyroBiasY = preferences.getFloat("gbY", 0.0f);
  gyroBiasZ = preferences.getFloat("gbZ", 0.0f);
  preferences.end();
}

static void saveMagCalibration() {
  preferences.begin("bmm_cal", false);
  preferences.putFloat("offX", offsetX);
  preferences.putFloat("offY", offsetY);
  preferences.putFloat("offZ", offsetZ);
  preferences.end();
}

static void saveGyroBias() {
  preferences.begin("bmm_cal", false);
  preferences.putFloat("gbX", gyroBiasX);
  preferences.putFloat("gbY", gyroBiasY);
  preferences.putFloat("gbZ", gyroBiasZ);
  preferences.end();
}
// -------------------------------------------------------------------------
// Gyro-bias meten. Zet gyroBiasX/Y/Z ALLEEN bij een geslaagde meting; anders blijven ze zoals ze waren.
// De bias staat in ruwe LSB.
// -------------------------------------------------------------------------
static bool measureGyroBias() {
  delay(GYRO_SETTLE_MS);

  long sum[3] = { 0, 0, 0 };
  int16_t lo[3] = { INT16_MAX, INT16_MAX, INT16_MAX };
  int16_t hi[3] = { INT16_MIN, INT16_MIN, INT16_MIN };
  int n = 0;

  for (int i = 0; i < GYRO_SAMPLES; i++) {
    int16_t d[6];
    if (bmi.getAccelGyroData(d) == 0) {
      for (int k = 0; k < 3; k++) {
        sum[k] += d[k];
        if (d[k] < lo[k]) lo[k] = d[k];
        if (d[k] > hi[k]) hi[k] = d[k];
      }
      n++;
    }
    delay(10);
  }
  if (n == 0) return false;

  const float limit = GYRO_STILL_LIMIT_DPS * GYRO_LSB_PER_DPS;
  Serial.printf("Gyro-spreiding [LSB]  X %d  Y %d  Z %d  (limiet %.0f)\n", hi[0] - lo[0], hi[1] - lo[1],
                hi[2] - lo[2], limit);
  for (int k = 0; k < 3; k++) {
    if ((hi[k] - lo[k]) > limit) return false;  // board bewoog
  }

  gyroBiasX = sum[0] / (float)n;
  gyroBiasY = sum[1] / (float)n;
  gyroBiasZ = sum[2] / (float)n;
  return true;
}

static void updateGyroBias() {
  if (measureGyroBias()) {
    saveGyroBias();
    haveStoredGyroBias = true;
    Serial.printf("Gyro-bias [LSB]: X %.1f  Y %.1f  Z %.1f (opgeslagen)\n", gyroBiasX, gyroBiasY, gyroBiasZ);
  } else if (haveStoredGyroBias) {
    Serial.printf("Gyro-meting verworpen, opgeslagen bias gebruikt: X %.1f  Y %.1f  Z %.1f\n", gyroBiasX,
                  gyroBiasY, gyroBiasZ);
  } else {
    Serial.println("Gyro-meting verworpen en nog geen opgeslagen bias: bias staat op 0");
  }
}

// -------------------------------------------------------------------------
// Magnetische kalibratie: hier kom je in terecht als je de calibratie routine in de webpagina start
// -------------------------------------------------------------------------
static bool calActive = false;
static float cMinX = 0, cMaxX = 0, cMinY = 0, cMaxY = 0, cMinZ = 0, cMaxZ = 0;

static void calStart() {
  sBmm150MagData_t m = bmm.getGeomagneticData();
  cMinX = cMaxX = m.x;
  cMinY = cMaxY = m.y;
  cMinZ = cMaxZ = m.z;
  calActive = true;
  Serial.println(">>> Kalibratie gestart. Draai en kantel het kompas volledig rond.");
}

static void calStep() {
  if (!calActive) return;
  sBmm150MagData_t m = bmm.getGeomagneticData();
  cMinX = min(cMinX, (float)m.x);
  cMaxX = max(cMaxX, (float)m.x);
  cMinY = min(cMinY, (float)m.y);
  cMaxY = max(cMaxY, (float)m.y);
  cMinZ = min(cMinZ, (float)m.z);
  cMaxZ = max(cMaxZ, (float)m.z);
}

static void calStop() {
  if (!calActive) return;
  offsetX = (cMaxX + cMinX) / 2.0f;
  offsetY = (cMaxY + cMinY) / 2.0f;
  offsetZ = (cMaxZ + cMinZ) / 2.0f;
  saveMagCalibration();
  calActive = false;
  Serial.println(">>> Kalibratie voltooid en opgeslagen!");
  Serial.printf("Magcal X: %.2f  | Y: %.2f  | Z: %.2f\n", offsetX, offsetY, offsetZ);
  Serial.printf("min X %.1f Y %.1f Z %.1f\n", cMinX, cMinY, cMinZ);
  Serial.printf("max X %.1f Y %.1f Z %.1f\n", cMaxX, cMaxY, cMaxZ);
}

static bool calIsActive() {
  return calActive;
}

static void calSpans(float &x, float &y, float &z) {
  x = cMaxX - cMinX;
  y = cMaxY - cMinY;
  z = cMaxZ - cMinZ;
}

static const CalibrationHooks calHooks = { calStart, calStep, calStop, calIsActive, calSpans };

// -------------------------------------------------------------------------
// Hulpfuncties
// -------------------------------------------------------------------------
static float wrap360(float deg) {
  deg = fmodf(deg, 360.0f);
  if (deg < 0.0f) deg += 360.0f;
  return deg;
}

static float angleDifference(float from, float to) {
  float diff = fmodf((to - from) + 180.0f, 360.0f);
  if (diff < 0.0f) diff += 360.0f;
  return diff - 180.0f;
}

// Tilt-gecompenseerde koers in graden uit magnetometer (mx,my,mz) en roll/pitch in radialen
static float tiltCompensatedHeading(float mx, float my, float mz, float roll, float pitch) {
  float xh = mx * cosf(pitch) + my * sinf(roll) * sinf(pitch) + mz * cosf(roll) * sinf(pitch);
  float yh = my * cosf(roll) - mz * sinf(roll);
  return wrap360(atan2f(-yh, xh) * RAD_TO_DEG);
}

// -------------------------------------------------------------------------
// Roll, pitch en koers: complementair filter met gyro
// -------------------------------------------------------------------------
static void updateCompass() {
  static bool imuInit = true;  // wordt alleen bij de eerste aanroep als true gestart

  int16_t accelGyro[6] = { 0 };
  if (bmi.getAccelGyroData(accelGyro) != 0) return;  // [0..2] gyro, [3..5] accel

  // Tijd sinds de vorige aanroep
  uint32_t nowUs = micros();
  float dt = (lastUs == 0) ? 0.0f : (nowUs - lastUs) * 1e-6f;
  lastUs = nowUs;

  // Accelerometer naar g
  float accX = accelGyro[3] / ACC_LSB_PER_G;  // normaliseren ?? door tekens van x en z aan tepassen aan rotatieassen van de magnetometer
  float accY = accelGyro[4] / ACC_LSB_PER_G;
  float accZ = accelGyro[5] / ACC_LSB_PER_G;

  // Roll en pitch uit alleen de accelerometer (de sensorwaarde voor het filter)
  float rawRoll = atan2f(-accY, accZ);
  float rawPitch = atan2f(-accX, sqrtf(accY * accY + accZ * accZ));

  // Gyro naar rad/s, tekens xen z aangepast aan de rotatieassen
  float gyroX = -(accelGyro[0] - gyroBiasX) * GYRO_SCALE;  // rolsnelheid
  float gyroY = (accelGyro[1] - gyroBiasY) * GYRO_SCALE;   // pitchsnelheid
  float gyroZ = -(accelGyro[2] - gyroBiasZ) * GYRO_SCALE;  // giersnelheid

  // Magnetometer: alleen elke MAG_INTERVAL_MS lezen, tussendoor de laatste waarde gebruiken
  static uint32_t lastMagMs = 0;
  static float mx = 0, my = 0, mz = 0;
  if (lastMagMs == 0 || millis() - lastMagMs >= MAG_INTERVAL_MS) {
    lastMagMs = millis();
    sBmm150MagData_t mag = bmm.getGeomagneticData();
    mx = mag.x - offsetX;
    my = mag.y - offsetY;
    mz = mag.z - offsetZ;
    rawHeading = wrap360(atan2f(-my, mx) * RAD_TO_DEG);
  }

  if (imuInit) {
    // Eerste meting: begin met de sensorwaarden zelf
    boatRoll = rawRoll;
    boatPitch = rawPitch;
    boatHeading = tiltCompensatedHeading(mx, my, mz, boatRoll, boatPitch);
    imuInit = false;
    return;
  }

  // Filtercoëfficiënten uit de tijdconstanten
  const float kTilt = dt / (settings.tauTilt + dt);
  const float kHeading = dt / (settings.tauHeading + dt);

  // 1. Gyro-voorspelling voor roll, pitch en koers
  float sinRoll = sinf(boatRoll);
  float cosRoll = cosf(boatRoll);
  float cosPitch = cosf(boatPitch);
  if (fabsf(cosPitch) < 0.1f) cosPitch = (cosPitch < 0 ? -0.1f : 0.1f);  // voorkomt delen door ~0
  float tanPitch = sinf(boatPitch) / cosPitch;

  float rollRate = gyroX + (gyroY * sinRoll + gyroZ * cosRoll) * tanPitch;
  float pitchRate = gyroY * cosRoll - gyroZ * sinRoll;
  float yawRate = (gyroY * sinRoll + gyroZ * cosRoll) / cosPitch;

  float rollPred = boatRoll + rollRate * dt;
  float pitchPred = boatPitch + pitchRate * dt;
  float headingPred = boatHeading + yawRate * dt * RAD_TO_DEG;

  // 2. Correctie: roll/pitch naar de accelerometer
  boatRoll = rollPred + kTilt * (rawRoll - rollPred);
  boatPitch = pitchPred + kTilt * (rawPitch - pitchPred);

  // 3. Correctie: koers naar de tilt-gecompenseerde magnetometer (met de nieuwe roll/pitch)
  magTiltHeading = tiltCompensatedHeading(mx, my, mz, boatRoll, boatPitch);
  boatHeading = wrap360(headingPred + kHeading * angleDifference(headingPred, magTiltHeading));
}


static void updateCompassMagOnly() {
  // noodmodus de bmm160 start niet op
  static bool magInit = true;
  static uint32_t lastMagMs = 0;

  uint32_t nowMs = millis();
  if (lastMagMs != 0 && (nowMs - lastMagMs < MAG_INTERVAL_MS)) {
    return;  // Wacht tot het volgende 10 Hz meetmoment
  }

  float dtMag = (lastMagMs == 0) ? 0.0f : (nowMs - lastMagMs) * 1e-3f;
  lastMagMs = nowMs;

  sBmm150MagData_t mag = bmm.getGeomagneticData();
  float mx = mag.x - offsetX;
  float my = mag.y - offsetY;
  // mz is niet nodig zonder tilt-compensatie

  rawHeading = wrap360(atan2f(-my, mx) * RAD_TO_DEG);
  boatPitch = 0.0f;
  boatRoll = 0.0f;

  if (magInit || dtMag <= 0.0f) {
    boatHeading = rawHeading;
    magInit = false;
  } else {
    // Iets kortere tijdconstante dan met gyro, zodat bochten niet te veel achterlopen
    float tauMagOnly = max(0.3f, settings.tauHeading * 0.5f);
    float kMagOnly = dtMag / (tauMagOnly + dtMag);

    boatHeading = wrap360(boatHeading + kMagOnly * angleDifference(boatHeading, rawHeading));
  }
}


// -------------------------------------------------------------------------
// Initialisatie
// -------------------------------------------------------------------------

static bool initMagnetometer() {
  Serial.println("BMM150 koppelen...");
  for (int attempt = 0; attempt < 5; attempt++) {
    if (bmm.begin() == 0) {
      Serial.println("BMM150 gevonden");
      bmm.setOperationMode(BMM150_POWERMODE_NORMAL);
      bmm.setRate(BMM150_DATA_RATE_10HZ);  // 10 metingen per seconde
      bmm.setMeasurementXYZ();
      return true;
    }
    Serial.println("BMM150 not found! Retrying...");
    delay(500);
  }
  return false;
}

static bool initImu() {
  Serial.println("BMI160 koppelen...");
  for (int attempt = 0; attempt < 3; attempt++) {
    if (bmi.softReset() == 0) {
      delay(50);
      if (bmi.I2cInit(BMI_ADDR) == 0) {
        Serial.println("BMI160 gevonden");
        return true;
      }
    }
    Serial.println("BMI160 not found! Retrying...");
    delay(1000);
  }
  return false;
}

static void initNmea2000() {
  NMEA2000.SetProductInformation(
    "00000001",         // serienummer model
    100,                // product code
    "TiltCompCompass",  // model ID
    "1.0.0 (2026)",     // software versie
    "1.0.0"             // model versie
  );

  // Functie 140 = kompas/heading sensor, klasse 60 = navigatie-apparatuur
  NMEA2000.SetDeviceInformation(N2K_UNIQUE_NUMBER, 140, 60, 2046);
  NMEA2000.SetMode(tNMEA2000::N2km_NodeOnly, N2K_SOURCE_ADDR);
  if (imuAvailable && settings.sendAttitude) {
    NMEA2000.ExtendTransmitMessages(TransmitMessagesFull);
  } else {
    NMEA2000.ExtendTransmitMessages(TransmitMessagesHeadingOnly);
  }



  NMEA2000.Open();
  Serial.println("NMEA 2000 netwerk geopend!");
}

static void initDisplay() {
  display.init();
  display.setRotation(0);
  display.setSwapBytes(true);
  display.fillScreen(0x000000u);
  lv_init();

  lv_disp_draw_buf_init(&draw_buf, buf1, buf2, SCREEN_W * 20);

  static lv_disp_drv_t disp_drv;
  lv_disp_drv_init(&disp_drv);
  disp_drv.hor_res = SCREEN_W;
  disp_drv.ver_res = SCREEN_H;
  disp_drv.flush_cb = my_disp_flush;
  disp_drv.draw_buf = &draw_buf;
  lv_disp_drv_register(&disp_drv);
  ui_init();
  lv_img_set_antialias(ui_gauge, false);  // versnelling van lvg van 90 naar 60 milliseconden

  if (settings.numericOnly) {
    lv_obj_add_flag(ui_gauge, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_width(ui_label, LV_SIZE_CONTENT);
    lv_obj_center(ui_label);
    lv_obj_set_style_text_font(ui_label, &lv_font_montserrat_42, 0);
  }

  if (!imuAvailable) {
    lv_obj_set_style_text_color(ui_label, lv_color_hex(0xFFD000), LV_PART_MAIN | LV_STATE_DEFAULT);
  } else {
    lv_obj_set_style_text_color(ui_label, lv_color_hex(0xFFFFFF), LV_PART_MAIN | LV_STATE_DEFAULT);
  }
}

static void lvglTask(void *) {
  Serial.printf("LVGL-taak draait op kern %d\n", xPortGetCoreID());
  uint32_t lastDisplayMs = 0;
  for (;;) {
    uint32_t now = millis();
    if (now - lastDisplayMs >= DISPLAY_INTERVAL_MS) {
      lastDisplayMs = now;
      updateDisplay(sharedHeading);
    }
    serviceLvgl();                 // tick en timers; hier gebeurt het tekenen
    vTaskDelay(pdMS_TO_TICKS(5));  // geeft tijd aan andere taken op deze kern
  }
}
// ---------------------------------------------------------------------------------------
// Display: alleen aanroepen vanuit lvglTask()
// ---------------------------------------------------------------------------------------
static void my_disp_flush(lv_disp_drv_t *disp, const lv_area_t *area, lv_color_t *color_p) {
  uint32_t w = area->x2 - area->x1 + 1;
  uint32_t h = area->y2 - area->y1 + 1;
  display.startWrite();
  display.setAddrWindow(area->x1, area->y1, w, h);
  display.pushImage(area->x1, area->y1, w, h, (uint16_t *)&color_p->full);
  display.endWrite();
  lv_disp_flush_ready(disp);
}

static void serviceLvgl() {
  static uint32_t lastTick = 0;
  uint32_t now = millis();
  lv_tick_inc(now - lastTick);
  lastTick = now;
  lv_timer_handler();
}

static void updateDisplay(float heading) {
  // Gauge in stappen van 1 graad (hoek in LVGL is in 0,1 graad)
  if (!settings.numericOnly) {
    int32_t targetAngle = ((int32_t)lroundf(-heading) * 10) % 3600;
    if (targetAngle < 0) targetAngle += 3600;

    if (targetAngle != current_angle) {
      lv_img_set_angle(ui_gauge, targetAngle);
      current_angle = targetAngle;
    }
  }
  // Cijferlabel in stappen van 1 graad
  int32_t headingDeg = ((int32_t)lroundf(heading)) % 360;
  if (headingDeg < 0) headingDeg += 360;

  if (headingDeg != current_heading_deg) {
    current_heading_deg = headingDeg;
    char text[8];
    snprintf(text, sizeof(text), "%03d", (int)headingDeg);
    lv_label_set_text(ui_label, text);
  }
}

// -------------------------------------------------------------------------
// Uitvoer
// -------------------------------------------------------------------------
static void sendHeadingN2k() {
  tN2kMsg msg;
  float headingRad = wrap360(boatHeading + settings.headingOffsetDeg) * PI / 180.0f;  // N2K verwacht radialen
  SetN2kMagneticHeading(msg, N2K_SID, headingRad, N2kDoubleNA, N2kDoubleNA);
  
  if (NMEA2000.SendMsg(msg)) {
    if (!NMEAOk) {
      Serial.println("N2K normaal.");
      NMEAOk = true;
    }
  } else if (NMEAOk) {
    Serial.println("N2K FOUT: TX buffer vol of driver niet startklaar.");
    NMEAOk = false;
  }
}

static void sendAttitudeN2k() {
  tN2kMsg msg;
  // Yaw laten we NA: de koers gaat al via PGN 127250.
  // boatPitch en boatRoll staan al in radialen, zoals N2K verwacht.
  SetN2kAttitude(msg, N2K_SID, N2kDoubleNA, boatPitch, boatRoll);
  NMEA2000.SendMsg(msg);
}

// ---------------------------------------------------------------------------------------
// Seriële uitvoer (vervangt displayInfo()). Alleen voor debug.
// ---------------------------------------------------------------------------------------
static void printInfo() {
  Serial.printf("Pitch %.1f | Roll %.1f | Heading %.1f (magn. met tilt %.1f, ongecorrigeerd %.1f)\n",
                boatPitch * RAD_TO_DEG, boatRoll * RAD_TO_DEG, boatHeading, magTiltHeading, rawHeading);
  Serial.printf("  tik-interval min/max %lu / %lu us | updateCompass max %lu us\n",
                (unsigned long)statMinIntervalUs, (unsigned long)statMaxIntervalUs,
                (unsigned long)statMaxUpdateUs);
  statMinIntervalUs = UINT32_MAX;
  statMaxIntervalUs = 0;
  statMaxUpdateUs = 0;
}
// -------------------------------------------------------------------------
// Setup en loop
// -------------------------------------------------------------------------
void setup() {
  pinMode(PIN_SETTINGS, INPUT_PULLUP);

  Serial.begin(115200);
  delay(10);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  delay(100);
  magAvailable = initMagnetometer();
  imuAvailable = initImu();

  delay(100);
  settingsLoad(settings);

  if (digitalRead(PIN_SETTINGS) == LOW) {
    delay(50);
    if (digitalRead(PIN_SETTINGS) == LOW) {
      Serial.println("Opstarten webpagina instellingen");
      display.init();  // om ranm geheugen te besparen staat er een simpel tekstje op het scherm ipv een lvgl grafic
      display.setRotation(0);
      display.fillScreen(0x000000u);
      display.setTextColor(0xFFFFFFu, 0x000000u);
      display.setTextDatum(middle_center);
      display.setTextSize(3);
      display.drawString("SETUP", SCREEN_W / 2, SCREEN_H / 2 - 40);
      display.setTextSize(2);
      display.drawString("N2K_Kompas_setup", SCREEN_W / 2, SCREEN_H / 2 + 20);
      display.drawString("192.168.4.1", SCREEN_W / 2, SCREEN_H / 2 + 40);

      settingsRunServer(settings, calHooks);  // keert niet terug
    }
  }
  // Geen magnetometer gevonden: foutmelding tonen en herstarten
  if (!magAvailable) {
    Serial.println("FOUT: BMM150 niet gevonden, herstarten...");
    display.init();
    display.setRotation(0);
    display.fillScreen(0x000000u);
    display.setTextColor(0xFFFFFFu, 0x000000u);
    display.setTextDatum(middle_center);
    display.setTextSize(3);
    display.drawString("FOUT", SCREEN_W / 2, SCREEN_H / 2 - 30);
    display.setTextSize(2);
    display.drawString("Geen kompas", SCREEN_W / 2, SCREEN_H / 2 + 10);
    display.drawString("Herstart...", SCREEN_W / 2, SCREEN_H / 2 + 40);
    delay(60000);  // nu automatische herstart  alternatief is while(1)
    ESP.restart();
  }


  initDisplay();
  xTaskCreatePinnedToCore(lvglTask, "lvgl", 12288, nullptr, 1, nullptr, 0);
  Serial.printf("loop() draait op kern %d\n", xPortGetCoreID());

  sensorIntervalMs = settings.sensorIntervalMs;
  nmeaIntervalMs = 1000 / settings.headingHz;
  attitudeIntervalMs = 1000 / settings.attitudeHz;

  loadCalibration();  // magnetometer-offsets en laatst opgeslagen gyro-bias
  if (imuAvailable) {
    delay(100);
    updateGyroBias();
    Serial.println("Normale opstartpocedure");
  } else {
    Serial.println("BMI160 init mislukt -> alleen magnetometer)");
  }

  initNmea2000();
}


void loop() {
  static uint32_t lastSensorRead = 0;
  static uint32_t lastNmea = 0;
  static uint32_t lastInfo = 0;
  static uint32_t lastAttitude = 0;
  static uint32_t lastTickUs = 0;

  NMEA2000.ParseMessages();

  uint32_t now = millis();

  if (now - lastSensorRead >= sensorIntervalMs) {
    lastSensorRead += sensorIntervalMs;
    if (now - lastSensorRead > 2 * sensorIntervalMs) lastSensorRead = now;  // te ver achter: niet inhalen

    uint32_t nowUs = micros();
    if (lastTickUs != 0) {
      uint32_t interval = nowUs - lastTickUs;
      if (interval < statMinIntervalUs) statMinIntervalUs = interval;
      if (interval > statMaxIntervalUs) statMaxIntervalUs = interval;
    }
    lastTickUs = nowUs;

    if (imuAvailable) {
      updateCompass();
    } else {
      updateCompassMagOnly();
    }
    lastUpdateUs = micros() - nowUs;
    if (lastUpdateUs > statMaxUpdateUs) statMaxUpdateUs = lastUpdateUs;

    sharedHeading = wrap360(boatHeading + settings.headingOffsetDeg);  // voor de LVGL-taak op core 0. wordt afgebeeld op het display.
  }

  if (now - lastNmea >= nmeaIntervalMs) {
    lastNmea += nmeaIntervalMs;
    if (now - lastNmea > 2 * nmeaIntervalMs) lastNmea = now;
    sendHeadingN2k();
  }

  if (imuAvailable && settings.sendAttitude && now - lastAttitude >= attitudeIntervalMs) {
    lastAttitude += attitudeIntervalMs;
    if (now - lastAttitude > 2 * attitudeIntervalMs) lastAttitude = now;
    sendAttitudeN2k();
  }

  if (DEBUG_SERIAL && now - lastInfo >= INFO_INTERVAL_MS) {
    lastInfo = now;
    printInfo();
  }
}
