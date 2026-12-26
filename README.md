Tilt-compensated compass: BMM150 magnetometer + BMI160 accelerometer and gyroscope; GC9A01 display + LVGL version 8.3.1

NMEA 2000 heading at 10 Hz, pitch and roll at 1 Hz. Default source address: 25
Graphics routine runs on ESP32 core 0; heading and NMEA processing run on core 1 (due to strict timing requirements for NMEA and gyroscope data)

DFRobot library modified: delays removed, and I2C pin selection added. Do not update to a later version or replace with the standard library version

Heading calculated based on compass and gyroscope data (or compass only if no gyroscope is present). An offset for alignment correction is applied at the very final stage

Web-based storage causes RAM shortages on standard ESP32 or S3 Mini boards (a deficit of 12 KB)
Therefore, in `lv_conf.h`, `lv_mem_size` has been reduced from 64 KB to 48 KB, and `lv_layer_simple_buf_size` set to 4 KB (down from 24 KB)
The LVGL graphical interface is now deferred during startup to address this RAM limitation; standard LVGL initialization might now function correctly

Partition scheme set to "Huge App" to ensure the sketch can be loaded

Settings (parameters/values) can be configured via a web page: Network "N2K_kompas_setup", password "kompas1234", default gateway 192.168.4.1
To start webbpage connect settingspin to 0V at startup
The S3 Mini requires reduced AP (Access Point) transmit power to prevent voltage dips

LGFX_GCA9A01.hpp contains pinnumbers for display

pinnumumbers used

esp32 devboard

i2c      sda 6 scl 7

tx/rx    tx 1 rx 2

settting 4 

display  sclk 13, mosi 12,  dc 10,  cs 9,  rst 11



esp32 s3 mini

i2c      sda 21 scl 22

tx/rx    tx 2 rx 15

settting 4 

display  sclk 18, mosi 23,  dc 17,  cs 5,  rst 16

