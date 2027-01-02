[![CI](https://github.com/matthias-bs/M5_GoPro_RC/actions/workflows/CI.yml/badge.svg)](https://github.com/matthias-bs/M5_GoPro_RC/actions/workflows/CI.yml)
[![GitHub release](https://img.shields.io/github/release/matthias-bs/M5_GoPro_RC?maxAge=3600)](https://github.com/matthias-bs/M5_GoPro_RC/releases)
[![License: Apache 2.0](https://img.shields.io/badge/license-Apache_2.0-green)](https://github.com/matthias-bs/M5_GoPro_RC/blob/main/LICENSE)
![Made with AI](https://img.shields.io/badge/Made_with_AI-red)

# M5Stack GoPro Remote

![Screenshot](M5_GoPro_RC.png)

An Arduino sketch for controlling [GoPro Hero 5](https://gopro.com/en/gb/info/static/yourhero5/black) cameras from an [M5Stack Core Basic](https://docs.m5stack.com/en/core/Basic) or [M5Stack StopWatch](https://docs.m5stack.com/en/core/StopWatch). The M5Stack buttons operate a selected camera; camera MAC addresses and DHCP-assigned IP addresses are discovered automatically.

The project separates reusable Wi-Fi/UDP and camera-status handling into the local `src/GoProRemote` library. The `.ino` contains only M5Stack startup, button handling, camera selection, and display rendering.

## Features

- Core Basic: button A click cycles Video, Photo, Burst, and Timelapse; holding it toggles camera power. Button B starts/stops the shutter, and button C selects a known camera.
- StopWatch: A and B retain their mode/power and shutter functions; a short A+B chord selects a known camera. Long-press A+B on an offline camera to arm forgetting it; short-press A+B again to confirm, or press A/B or wait 10 seconds to cancel.
- Periodic Smart Remote UDP status, battery, and keep-alive requests are sent to connected cameras. User shutter/mode commands target only the selected camera.
- The screen mirrors the GoPro's LCD and shows battery/charging and recording status. On StopWatch, the 466×466 round-screen layout places Mode/Pwr beside A, encloses the selected camera position (for example, `Cam 1/1`) with drawn chevrons to indicate the A+B chord, and places Rec beside B.
- No camera MAC or IP address is entered in the source or by the user. The sketch learns station MAC/IP from Wi-Fi association and DHCP events.
- Learned camera MAC addresses are saved in ESP32 NVS so an offline camera can be targeted for Wake-on-LAN after a remote reboot.
- The AP SSID is `HERO-RC-` plus the ESP32 SoftAP MAC address in hex. The reference Smart Remote AP/gateway IP is `10.71.79.1`; camera MAC/IP addresses remain dynamically discovered.
- The mirrored camera LCD is requested once per second.

## Build and upload

1. In the Arduino IDE, install the Espressif ESP32 Arduino core. For StopWatch, also add the M5Stack board manager URL `https://static-cdn.m5stack.com/resource/arduino/package_m5stack_index.json` and install the M5Stack board package.
2. Install **M5Unified** with Arduino Library Manager.
3. To enable serial screen capture, install [M5SerialPngCapture](https://github.com/matthias-bs/M5SerialPngCapture) and set `M5_GOPRO_RC_ENABLE_SCREEN_CAPTURE` to `1` near the top of `M5_GoPro_RC.ino`. It is disabled by default.
4. Select **M5Stack-Core-ESP32** for Core Basic or **M5StopWatch** for StopWatch, then select the connected port.
5. Open `M5_GoPro_RC.ino`, compile, and upload.

With Arduino CLI:

```sh
arduino-cli core update-index --additional-urls https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json,https://static-cdn.m5stack.com/resource/arduino/package_m5stack_index.json
arduino-cli core install esp32:esp32@4.0.0 --additional-urls https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
arduino-cli core install m5stack:esp32@3.3.10 --additional-urls https://static-cdn.m5stack.com/resource/arduino/package_m5stack_index.json
arduino-cli compile --fqbn esp32:esp32:m5stack_core /path/to/M5_GoPro_RC
arduino-cli compile --fqbn m5stack:esp32:m5stack_stopwatch /path/to/M5_GoPro_RC
arduino-cli upload --fqbn esp32:esp32:m5stack_core -p PORT /path/to/M5_GoPro_RC
arduino-cli upload --fqbn m5stack:esp32:m5stack_stopwatch -p PORT /path/to/M5_GoPro_RC
```

When screen capture is enabled, use the library's `capture_screenshot.py` host tool to request and save an image over the same serial connection. For example:

```sh
python3 tools/capture_screenshot.py --port PORT --output screen.png
```

The host tool is in the `tools/` directory of the M5SerialPngCapture repository. It sends a request byte and receives the framed PNG response.

## Pairing and use

1. Start the remote. The serial monitor prints the generated `HERO-RC-...` SSID.
2. On the GoPro, choose **Smart Remote** (pairing mode 3) and pair with this remote. Here the M5Stack provides the access point and the camera joins it; the camera's DHCP-assigned address is learned automatically.
3. If several remotes are nearby, pair with the intended `HERO-RC-...` SSID. Selection among multiple nearby remotes should be verified on the Hero 5.
4. The remote learns each camera's MAC and DHCP IP when it joins. On Core Basic, C selects a known camera; on StopWatch, a short A+B chord does so. A and B affect only the selected camera on either device.
5. To free a remembered-camera slot, power off that camera (or use Mode/Pwr to request power-off), select it, then long-press C on Core Basic or A+B on StopWatch to arm forgetting it. Press the same control again to confirm; A/B or a 10-second timeout cancels.
6. Keep other Wi-Fi clients off the remote AP; each associated station is treated as a camera.

Do not choose **GoPro App** (pairing mode 1) for this sketch. In that mode the camera provides the AP and the controller joins the camera, which is a different connection direction and API from the Smart Remote UDP protocol implemented here. Remo and Bluetooth-Device pairing modes are not implemented.

The AP uses the reference implementations [GoProRC_ESP32](https://github.com/sepp89117/GoProRC_ESP32) and [GoPro ESP32 TFT Touch-Control](https://github.com/sepp89117/GoPro_ESP32_TFT_Touch-Control)'s `10.71.79.1` address because the ESP32-default SoftAP accepted commands but received no camera status or battery replies in hardware testing. This is an internal protocol compatibility value; it is not a camera address or a setting the user needs to enter.

## Telemetry notes

- The remote requests the camera's small LCD using the Smart Remote `lc` packet once per second and enlarges that image on the M5Stack. The camera LCD includes its remaining photo/video capacity and recording-time information; the sketch intentionally does not duplicate it as text.
- Battery percentage is requested using the Smart Remote `YY` battery command, interleaved with LCD, status, and keep-alive requests using the cadence from the Hero 5-tested ESP32 remote reference.
- Hold **Mode/Pwr** to send the Smart Remote power-off command to a connected camera. The next hold sends Wake-on-LAN magic packets using that camera's previously learned MAC; the remote retries once per second for up to 30 seconds or until a valid camera status response confirms wake. A DHCP lease alone does not count as wake confirmation. This power-off/wake cycle has been verified with a HERO5 in Smart Remote mode. The camera must have connected to the remote at least once so its MAC can be learned.
- Serial output reports camera recording-state changes and battery replies. An unrecognized or missing battery reply is reported once to help diagnose protocol differences.

## Attributions and protocol references

Thanks to the authors and maintainers of these projects for publishing protocol research and working examples. The Smart Remote connection and UDP packet behavior were informed especially by the GoProRC_ESP32 and GoPro ESP32 TFT Touch Control projects; goprowifihack provided GoPro Wi-Fi API background, and gopro-remote-stickC provided an M5Stack remote-control reference.

- [GoProRC_ESP32](https://github.com/sepp89117/GoProRC_ESP32) — Smart Remote access point, UDP command/heartbeat packets, and camera connection model.
- [GoPro ESP32 TFT Touch Control](https://github.com/sepp89117/GoPro_ESP32_TFT_Touch-Control) — Hero 5-tested Smart Remote status and battery request behavior.
- [goprowifihack](https://github.com/KonradIT/goprowifihack) — GoPro App-mode Wi-Fi API reference; its HTTP status endpoint is not used by this Smart Remote sketch.
- [gopro-remote-stickC](https://github.com/jesuslg123/gopro-remote-stickC) — M5Stack/GoPro remote UI and battery-status reference.

## Validation

The reference AP IP, mode/recording status, battery percentage, LCD image, and Mode/Pwr power-off/wake cycle have been verified with a Hero 5 Black. Remaining hardware checks include multiple-camera selection, and selection among nearby remotes.

Compile with the board and library above.
