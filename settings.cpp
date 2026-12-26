#include "settings.h"
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>

// ---- Toegangspunt voor de instellingenmodus ----
static constexpr const char *SETUP_SSID = "N2K_Kompas_setup";
static constexpr const char *SETUP_PASSWORD = "kompas1234";        // minimaal 8 tekens; pas dit aan
static constexpr uint32_t SETUP_TIMEOUT_MS = 5UL * 60UL * 1000UL;  // zonder gebruik herstarten na 5 minuten

static Preferences prefs;

// -------------------------------------------------------------------------
// Opslag
// -------------------------------------------------------------------------
static void settingsClamp(Settings &s) {
  s.headingHz = constrain(s.headingHz, 1, 10);
  s.sensorIntervalMs = constrain(s.sensorIntervalMs, 10, 100);
  s.attitudeHz = constrain(s.attitudeHz, 1, 10);
  s.tauTilt = constrain(s.tauTilt, 0.1f, 10.0f);
  s.tauHeading = constrain(s.tauHeading, 0.1f, 10.0f);
  s.headingOffsetDeg = constrain(s.headingOffsetDeg, -180.0f, 180.0f);
}

void settingsLoad(Settings &s) {
  prefs.begin("settings", true);
  s.headingHz = prefs.getUChar("hz", s.headingHz);
  s.sensorIntervalMs = prefs.getUShort("sens", s.sensorIntervalMs);
  s.sendAttitude = prefs.getBool("att", s.sendAttitude);
  s.attitudeHz = prefs.getUChar("athz", s.attitudeHz);
  s.tauTilt = prefs.getFloat("tt", s.tauTilt);
  s.tauHeading = prefs.getFloat("th", s.tauHeading);
  s.headingOffsetDeg = prefs.getFloat("off", s.headingOffsetDeg);
  s.numericOnly = prefs.getBool("num", s.numericOnly);
  prefs.end();
  settingsClamp(s);
}

void settingsSave(const Settings &s) {
  prefs.begin("settings", false);
  prefs.putUChar("hz", s.headingHz);
  prefs.putUShort("sens", s.sensorIntervalMs);
  prefs.putBool("att", s.sendAttitude);
  prefs.putUChar("athz", s.attitudeHz);
  prefs.putFloat("tt", s.tauTilt);
  prefs.putFloat("th", s.tauHeading);
  prefs.putFloat("off", s.headingOffsetDeg);
  prefs.putBool("num", s.numericOnly);
  prefs.end();
}

// -------------------------------------------------------------------------
// Website
// -------------------------------------------------------------------------
static void addField(String &h, const char *label, const char *name, const char *minV, const char *maxV,
                     const char *step, const String &value, const char *note) {
  h += F("<label>");
  h += label;
  h += F("<input type='number' name='");
  h += name;
  h += F("' min='");
  h += minV;
  h += F("' max='");
  h += maxV;
  h += F("' step='");
  h += step;
  h += F("' value='");
  h += value;
  h += F("'>");

  if (note) {
    h += F("<span class='n'>");
    h += note;
    h += F("</span>");
  }
  h += F("</label>");
}


const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset='utf-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Kompas instellingen</title><style>
body{font-family:sans-serif;max-width:28em;margin:1em auto;padding:0 1em}
label{display:block;margin-top:1em}
input[type=number]{width:100%;padding:.4em;box-sizing:border-box}
button{margin-top:1.5em;padding:.7em 1.2em;font-size:1em}
.n{display:block;color:#555;font-size:.85em}
</style></head><body><h2>Kompas instellingen</h2>
)rawliteral";

const char CAL_HTML[] PROGMEM = R"rawliteral(
<h3>Magnetometer kalibreren</h3>
<button type='button' id='cb' onclick='tg()'>Start kalibratie</button>
<p id='cs'></p>
)rawliteral";

const char CAL_SCRIPT[] PROGMEM = R"rawliteral(
<script>
function $(i){return document.getElementById(i);}
function up(j){
  var r='X '+j.x+'  Y '+j.y+'  Z '+j.z;
  $('cb').textContent=j.active?'Stop en sla op':'Start kalibratie';
  if(j.active) $('cs').textContent='Bezig: draai en kantel het kompas volledig rond. Bereik: '+r;
  else if(j.x>0||j.y>0||j.z>0) $('cs').textContent='Opgeslagen. Gemeten bereik: '+r;
  else $('cs').textContent='';
}
function tg(){fetch('/cal',{method:'POST'}).then(function(r){return r.json();}).then(up);}
function poll(){fetch('/cal').then(function(r){return r.json();}).then(up).catch(function(){});}
setInterval(poll,1000);poll();
</script></body></html>
)rawliteral";

static String page(const Settings &s, const char *message) {
  String h;
  h.reserve(3500);
  h += FPSTR(HTML_PAGE);

  if (message) {
    h += F("<p><b>");
    h += message;
    h += F("</b></p>");
  }

  h += FPSTR(CAL_HTML);

  h += F("<form method='POST' action='/save'>");
  addField(h, "NMEA koers-update (Hz)", "hz", "1", "10", "1", String(s.headingHz),
           "PGN 127250, 1 tot 10 per seconde");
  addField(h, "Sensorinterval gyro (ms)", "sens", "10", "100", "1", String(s.sensorIntervalMs),
           "Herhaling van de sensorcyclus, standaard 20");
  h += F("<label><input type='checkbox' name='att'");
  if (s.sendAttitude) h += F(" checked");
  h += F("> Pitch en roll versturen (PGN 127257)</label>");
  addField(h, "Pitch/roll-update (Hz)", "athz", "1", "10", "1", String(s.attitudeHz), nullptr);
  addField(h, "Tijdconstante roll/pitch (s)", "tt", "0.1", "10", "0.1", String(s.tauTilt, 1),
           "Groter = rustiger, maar trager bij te sturen");
  addField(h, "Tijdconstante koers (s)", "th", "0.1", "10", "0.1", String(s.tauHeading, 1), nullptr);
  addField(h, "Koersoffset (graden)", "off", "-180", "180", "0.1", String(s.headingOffsetDeg, 1),
           "Wordt bij de koers opgeteld, bijvoorbeeld voor een scheve montage");
    h += F("<label><input type='checkbox' name='num'");
  if (s.numericOnly) h += F(" checked");
  h += F("> Alleen grote cijfers tonen (zonder kompasroos)</label>");
  h += F("<button type='submit'>Opslaan en herstarten</button></form>");
  h += FPSTR(CAL_SCRIPT);
  return h;
}

static void heapInfo(const char *tag) {
  Serial.printf("[heap] %-14s vrij %u  min %u  grootste blok %u\n", tag, ESP.getFreeHeap(),
                ESP.getMinFreeHeap(), ESP.getMaxAllocHeap());
}

[[noreturn]] void settingsRunServer(Settings &s, const CalibrationHooks &cal) {
  Serial.println(">>> Instellingenmodus");
  //heapInfo("voor WiFi");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(SETUP_SSID, SETUP_PASSWORD);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);  // Verlaag van 19.5 dBm naar 8.5 dBm specifiek s3 mini
  Serial.printf("WiFi: %s  wachtwoord: %s  adres: http://%s\n", SETUP_SSID, SETUP_PASSWORD,
                WiFi.softAPIP().toString().c_str());
  //heapInfo("na softAP");

  static WebServer server(80);
  uint32_t lastActivity = millis();

  server.on("/", HTTP_GET, [&]() {
    lastActivity = millis();
    server.send(200, "text/html", page(s, nullptr));
  });

  server.on("/save", HTTP_POST, [&]() {
    lastActivity = millis();
    s.headingHz = (uint8_t)server.arg("hz").toInt();
    s.sensorIntervalMs = (uint16_t)server.arg("sens").toInt();
    s.sendAttitude = server.hasArg("att");
    s.attitudeHz = (uint8_t)server.arg("athz").toInt();
    s.tauTilt = server.arg("tt").toFloat();
    s.tauHeading = server.arg("th").toFloat();
    s.headingOffsetDeg = server.arg("off").toFloat();
    s.numericOnly = server.hasArg("num");
    settingsClamp(s);
    settingsSave(s);
    server.send(200, "text/html", page(s, "Opgeslagen. Het kompas herstart nu; laat de instellingenpin los."));
    Serial.println(">>> Instellingen opgeslagen, herstart");
    delay(1500);
    ESP.restart();
  });

  server.on("/cal", HTTP_ANY, [&]() {
    if (server.method() == HTTP_POST) {
      if (cal.active()) cal.stop();
      else cal.start();
      lastActivity = millis();
    }
    if (cal.active()) lastActivity = millis();
    float x, y, z;
    cal.spans(x, y, z);
    char buf[96];
    snprintf(buf, sizeof(buf), "{\"active\":%d,\"x\":%.0f,\"y\":%.0f,\"z\":%.0f}",
             cal.active() ? 1 : 0, x, y, z);
    server.send(200, "application/json", buf);
  });

  server.onNotFound([&]() {
    server.send(404, "text/plain", "Niet gevonden");
  });
  server.begin();
  //heapInfo("na server.begin");

  uint32_t lastCal = 0;
  uint32_t lastHeap = 0;
  for (;;) {
    server.handleClient();
    if (cal.active() && millis() - lastCal >= 50) {
      lastCal = millis();
      cal.step();
    }
    if (millis() - lastHeap >= 10000) {  // elke 10 s, alleen tijdens het testen
      lastHeap = millis();
      //heapInfo("in lus");
    }
    if (millis() - lastActivity > SETUP_TIMEOUT_MS) {
      Serial.println(">>> Instellingenmodus: geen activiteit, herstart");
      ESP.restart();
    }
    delay(2);
  }
}