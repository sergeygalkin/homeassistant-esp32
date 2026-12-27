Zigbee CO2 sensor for Home Assistant
====================================

CO2, temperature and humidity sensor with a status LED, built on an ESP32-H2
Super Mini and a Sensirion SCD4x. It joins a Zigbee network (tested with
Zigbee2MQTT) and shows the air quality on the on-board RGB LED.

Case STL:

- https://www.thingiverse.com/thing:7282404

## Hardware

- ESP32-H2 Super Mini
- Sensirion SCD40 / SCD41 module (I2C, address `0x62`)
- On-board WS2812 LED and BOOT button

Wiring:

- SCD4x SDA - GPIO 10
- SCD4x SCL - GPIO 11
- SCD4x VCC / GND - 3V3 / GND
- WS2812 - GPIO 8 (on-board)

The sketch also builds for an ESP32-C5 dev board (SDA 2, SCL 3, WS2812 27).
Pins and the Zigbee model name are selected by the target chip.

## Software

Tested with:

- Arduino `esp32` core 3.3.6
- Sensirion I2C SCD4x 1.1.0 (pulls in Sensirion Core)
- Adafruit NeoPixel 1.15.6

```sh
# install on MacOS
brew install arduino-cli
```

```sh
# install on Gentoo
## Enable Guru overlay
emerge --ask app-eselect/eselect-repository dev-vcs/git
eselect repository enable guru
emaint sync --repo guru
## Install
emerge arduino-cli
```

```sh
# Install libs
arduino-cli core install esp32:esp32
arduino-cli lib install "Sensirion I2C SCD4x" "Adafruit NeoPixel"
```

## Build and flash from the console

`flash.sh` wraps `arduino-cli` (from `PATH`, or the one bundled with Arduino
IDE) with the same board options as above:

```sh
./flash.sh build            # compile
./flash.sh flash            # compile and upload (port is auto-detected)
./flash.sh all              # compile, upload, open the serial monitor
./flash.sh monitor          # serial monitor only (115200 baud)
./flash.sh ports            # list serial ports
./flash.sh flash -m zczr    # build as a router
./flash.sh flash -p /dev/cu.usbmodem101
```

Every step prints a progress line. Builds are clean builds by default, which
takes about a minute: arduino-cli 1.6.x can hang at "Detecting libraries
used..." when it rebuilds into an existing build folder. `-i` reuses the
previous build if you want to try the faster path.

`ARDUINO_CLI` selects another `arduino-cli` binary and `FQBN` overrides the
whole board string. See `./flash.sh --help`.

Close the Serial Monitor in Arduino IDE before flashing. If the upload cannot
connect, hold BOOT, tap RESET, release BOOT and try again.

## Pairing and the BOOT button

- A factory-new device searches for a network on its own: enable "Permit join"
  in Zigbee2MQTT and power the sensor.
- Short press: send all values immediately.
- Hold for 3 s: factory reset (the Zigbee network and the LED settings are
  erased) and reboot. The LED lights red when the reset starts. This also
  works while the device is still trying to join.
- If the network the device was paired with is gone, it retries in a loop and
  only checks the button for 10 s after each failed start (steady red LED,
  unless the LED is switched off). Keep the button pressed until the reset
  starts; this can take up to 45 s.

## Router mode

The sensor is USB powered and always on, so it can also work as a Zigbee
router and extend the mesh. The default build is an end device.

Flashing the router firmware is not enough: the board keeps the network data
it stored as an end device, and Zigbee2MQTT keeps the device type from the
first pairing. After changing the role, in either direction:

1. Flash the firmware for the new role: `./flash.sh flash -m zczr` for a
   router, `./flash.sh flash` for an end device (in Arduino IDE:
   Tools -> Zigbee mode).
2. Delete the device in Zigbee2MQTT (use "Force remove" if it does not leave).
3. Enable "Permit join".
4. Hold BOOT for 3 s until the LED lights red. The board erases its Zigbee
   data, restarts and joins as a new device.

The device page in Zigbee2MQTT should now show `Router` (or `EndDevice`) as
the device type. If it still shows the old type, press "Interview" on the
device page.

Sensors, the LED and the alarm work the same in both roles. The partition
scheme stays `Zigbee 4MB with spiffs`.

## LED

- Blue - booting / joining the Zigbee network
- Dim green - joined, waiting for the first measurement
- Green - CO2 below 800 ppm
- Yellow - 800 to 1199 ppm
- Orange - 1200 to 1799 ppm
- Red - 1800 ppm and above
- Blinking red - CO2 alarm: turns on at 1999 ppm, off again below 1800 ppm
- Purple - SCD4x sensor not responding (re-initialized every 30 s)
- Steady red for 10 s - Zigbee failed to start, see above

The LED gets brighter as CO2 rises. It is exposed to Home Assistant as a
dimmable light: the switch turns the LED off completely (status colors
included), the brightness sets the maximum. Both are stored and survive a
reboot. The default is on at about 40 %.

The thresholds are the `*_ppm` constants at the top of the sketch.

## Zigbee 2 MQTT in Home Assistant

![Zigbee 2 MQTT in Home Assistant](zigbee_2_mqtt_co2.png)

Manufacturer `Custom`, model `ESP32H2_SCD4x` (`ESP32C5_SCD4x` on ESP32-C5),
mains powered. Endpoints:

- 10 - temperature and humidity
- 11 - CO2
- 12 - dimmable light (the status LED)
- 13 - binary input (CO2 alarm)

CO2, temperature, humidity and the alarm state are sent every 30 s directly to
the coordinator, so no bindings or reporting configuration are needed. The
alarm is also sent immediately when it changes.

## Sensor notes

- A measurement is taken every 5 s; the first one arrives a few seconds after
  boot.
- Automatic self-calibration is enabled with a 400 ppm target, so the room
  should be aired to outdoor levels regularly, otherwise the readings drift.
- The temperature offset (`SCD4X_TEMP_OFFSET_C` in the sketch) is the sensor
  default of 4 °C. To calibrate it for your case, compare against a reference
  thermometer after about 30 min of runtime:
  `new offset = reported - reference + current offset`. It also affects the
  humidity reading.

## Arduino settings

![Arduino settings](zigbee_co2_arduino_settings.png)

The two settings that matter:

- Partition Scheme: `Zigbee 4MB with spiffs`
- Zigbee Mode: `Zigbee ED (end device)`, or `Zigbee ZCZR (coordinator/router)`
  to run the sensor as a router that extends the mesh (see "Router mode").

## Troubleshooting

- Purple LED - check the SCD4x wiring; the serial log shows the I2C error.
- Values stop updating in Home Assistant - open the serial monitor
  (`./flash.sh monitor`). `Zigbee report queued.` every 30 s means the device
  is sending; `frame(s) not delivered` means the coordinator is not reachable.
- Zigbee2MQTT still shows `EndDevice` after flashing the router firmware -
  the device has to be removed, factory reset and paired again, see
  "Router mode".
- The device does not join a new network - factory reset it with the BOOT
  button (see above) and enable "Permit join".
