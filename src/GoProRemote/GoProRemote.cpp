///////////////////////////////////////////////////////////////////////////////////////////////////
// GoProRemote.cpp
//
// Implements Smart Remote Wi-Fi access point, UDP control, camera discovery,
// and camera status/LCD response handling.
//
// https://github.com/matthias-bs/M5_GoPro_RC
//
//
// created: 12/2026
//
//
// Copyright (c) 2026 Matthias Prinke
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
///////////////////////////////////////////////////////////////////////////////////////////////////

 #include "GoProRemote.h"

#include <esp_mac.h>
 #include <lwip/inet.h>
 #include <lwip/sockets.h>

 #include <cerrno>
#include <cstring>

namespace gopro {
namespace {

constexpr uint16_t kRemoteUdpPort = 8383;
constexpr uint16_t kCameraUdpPort = 8484;
constexpr uint16_t kWakeOnLanPort = 9;
constexpr uint8_t kWiFiChannel = 1;
const IPAddress kRemoteIp(10, 71, 79, 1);
const IPAddress kSubnet(255, 255, 255, 0);
constexpr uint32_t kHeartbeatIntervalMs = 1200;
constexpr uint32_t kLcdRefreshIntervalMs = 1000;
constexpr uint32_t kPowerOffIntervalMs = 200;
constexpr uint8_t kPowerOffRepeatCount = 6;
constexpr uint32_t kWakeOnLanRetryIntervalMs = 1000;
constexpr uint8_t kWakeOnLanMaxAttempts = 30;
constexpr size_t kPacketBufferSize = 1024;
constexpr size_t kLcdDataOffset = 15;
constexpr size_t kLcdDataBytes = 600;
constexpr size_t kLcdResponseLength = kLcdDataOffset + kLcdDataBytes;

constexpr uint8_t kStatusCommand[] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x73, 0x74};
constexpr uint8_t kLcdCommand[] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x6C, 0x63, 0x05};
constexpr uint8_t kKeepAliveCommand[] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x4F, 0x4F, 0x01};
constexpr uint8_t kBatteryCommand[] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 'Y', 'Y', 0x00, 0x08, 0x00, 0x00, 0x00};
constexpr uint8_t kShutterStartCommand[] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x53, 0x48, 0x02};
constexpr uint8_t kShutterStopCommand[] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x53, 0x48, 0x00};
constexpr uint8_t kPowerOffCommand[] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x50, 0x57, 0x00};

}  // namespace

/** @brief Returns a display-friendly label for a camera mode. */
const char* modeName(CameraMode mode) {
  switch (mode) {
    case CameraMode::Video:
      return "Video";
    case CameraMode::Photo:
      return "Photo";
    case CameraMode::Burst:
      return "Burst";
    case CameraMode::Timelapse:
      return "Timelapse";
    default:
      return "--";
  }
}

/** @brief Initializes the AP, event queue, and UDP listener. */
bool GoProRemote::begin() {
  wifiEventQueue_ = xQueueCreate(16, sizeof(CameraEvent));
  if (wifiEventQueue_ == nullptr) {
    Serial.println("GoProRemote: failed to allocate event queues");
    return false;
  }

  loadKnownCameraMacs();

  if (!WiFi.mode(WIFI_AP)) {
    Serial.println("GoProRemote: failed to enable access-point mode");
    return false;
  }

  uint8_t softApMac[6] = {};
  if (esp_read_mac(softApMac, ESP_MAC_WIFI_SOFTAP) != ESP_OK) {
    Serial.println("GoProRemote: failed to read the SoftAP MAC address");
    return false;
  }
  snprintf(accessPointName_, sizeof(accessPointName_),
           "HERO-RC-%02X%02X%02X%02X%02X%02X",
           softApMac[0], softApMac[1], softApMac[2],
           softApMac[3], softApMac[4], softApMac[5]);

  WiFi.onEvent([this](WiFiEvent_t event, WiFiEventInfo_t info) {
    onWiFiEvent(event, info);
  });

  if (!WiFi.softAPConfig(kRemoteIp, kRemoteIp, kSubnet)) {
    Serial.println("GoProRemote: failed to configure the Smart Remote AP network");
    return false;
  }

  if (!WiFi.softAP(accessPointName_, nullptr, kWiFiChannel, false, MaxCameras)) {
    Serial.println("GoProRemote: failed to start access point");
    return false;
  }
  accessPointReady_ = true;

  if (udp_.begin(kRemoteUdpPort) != 1) {
    Serial.println("GoProRemote: failed to bind UDP control port");
    WiFi.softAPdisconnect(true);
    accessPointReady_ = false;
    return false;
  }
  udpReady_ = true;

  Serial.printf("GoProRemote: AP %s ready at %s\n", accessPointName_,
                WiFi.softAPIP().toString().c_str());
  lastLcdRequestAt_ = millis() - kLcdRefreshIntervalMs;
  lastHeartbeatAt_ = millis();
  return true;
}

/** @brief Services camera events, UDP replies, and periodic protocol requests. */
void GoProRemote::update() {
  if (!udpReady_) {
    return;
  }
  processWiFiEvents();
  processDatagrams();
  servicePowerOff();
  serviceWakeOnLan();

  if (connectedCameraCount() == 0) {
    return;
  }

  const uint32_t now = millis();
  if (now - lastLcdRequestAt_ >= kLcdRefreshIntervalMs) {
    sendToAllCameras(kLcdCommand, sizeof(kLcdCommand));
    lastLcdRequestAt_ = now;
  }

  for (uint8_t i = 0; i < MaxCameras; ++i) {
    CameraInfo& camera = cameras_[i];
    if (camera.connected && camera.firstStatusRequestAt != 0 &&
        !camera.statusResponseSeen && !camera.statusDiagnosticLogged &&
        now - camera.firstStatusRequestAt >= 8000) {
      Serial.printf("GoProRemote: no status reply received from camera slot %u\n",
                    static_cast<unsigned>(i + 1));
      camera.statusDiagnosticLogged = true;
    }
    if (camera.connected && camera.batteryRequestStarted &&
        !camera.batteryPercentKnown && !camera.batteryNoReplyLogged &&
        now - camera.firstBatteryRequestAt >= 8000) {
      Serial.printf("GoProRemote: no battery reply received from camera slot %u\n",
                    static_cast<unsigned>(i + 1));
      camera.batteryNoReplyLogged = true;
    }
  }

  if (now - lastHeartbeatAt_ < kHeartbeatIntervalMs) {
    return;
  }
  lastHeartbeatAt_ = now;

  switch (heartbeatStep_) {
    case 0:
      sendToAllCameras(kStatusCommand, sizeof(kStatusCommand));
      break;
    default:
      if (sendBatteryOnAlternateHeartbeat_) {
        for (CameraInfo& camera : cameras_) {
          if (camera.connected && !camera.batteryRequestStarted) {
            camera.batteryRequestStarted = true;
            camera.firstBatteryRequestAt = now;
          }
        }
        sendToAllCameras(kBatteryCommand, sizeof(kBatteryCommand));
      } else {
        sendToAllCameras(kKeepAliveCommand, sizeof(kKeepAliveCommand));
      }
      sendBatteryOnAlternateHeartbeat_ = !sendBatteryOnAlternateHeartbeat_;
      break;
  }
  heartbeatStep_ = static_cast<uint8_t>((heartbeatStep_ + 1) % 2);
}

/** @brief Counts the camera slots currently marked as connected. */
uint8_t GoProRemote::connectedCameraCount() const {
  uint8_t count = 0;
  for (const CameraInfo& camera : cameras_) {
    if (camera.connected) {
      ++count;
    }
  }
  return count;
}

/** @brief Counts camera MAC addresses known to this remote. */
uint8_t GoProRemote::knownCameraCount() const {
  uint8_t count = 0;
  for (const CameraInfo& camera : cameras_) {
    if (camera.macKnown) {
      ++count;
    }
  }
  return count;
}

/** @brief Returns a connected camera's state for the requested slot. */
const CameraInfo* GoProRemote::cameraAt(uint8_t slot) const {
  if (slot >= MaxCameras || !cameras_[slot].connected) {
    return nullptr;
  }
  return &cameras_[slot];
}

/** @brief Checks whether the camera MAC for a slot is known, including offline slots. */
bool GoProRemote::cameraKnownAt(uint8_t slot) const {
  return slot < MaxCameras && cameras_[slot].macKnown;
}

/** @brief Finds the next connected camera slot, wrapping around the slot list. */
int8_t GoProRemote::nextConnectedCamera(int8_t currentSlot) const {
  for (uint8_t offset = 0; offset < MaxCameras; ++offset) {
    const uint8_t candidate =
        currentSlot < 0
            ? offset
            : static_cast<uint8_t>((currentSlot + 1 + offset) % MaxCameras);
    if (cameras_[candidate].connected) {
      return static_cast<int8_t>(candidate);
    }
  }
  return -1;
}

/** @brief Finds the next remembered camera slot, wrapping around the slot list. */
int8_t GoProRemote::nextKnownCamera(int8_t currentSlot) const {
  for (uint8_t offset = 0; offset < MaxCameras; ++offset) {
    const uint8_t candidate =
        currentSlot < 0
            ? offset
            : static_cast<uint8_t>((currentSlot + 1 + offset) % MaxCameras);
    if (cameras_[candidate].macKnown) {
      return static_cast<int8_t>(candidate);
    }
  }
  return -1;
}

/** @brief Sends a mode command to a connected camera. */
bool GoProRemote::setMode(int8_t slot, CameraMode mode) {
  if (slot < 0 || slot >= MaxCameras || !cameras_[slot].connected ||
      mode == CameraMode::Unknown) {
    Serial.println("GoProRemote: mode change ignored; no valid selected camera or mode");
    return false;
  }

  const uint8_t command[] = {
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x00, 0x00, 0x00, 0x00, 0x43, 0x4D, static_cast<uint8_t>(mode)};
  if (!sendToCamera(cameras_[slot], command, sizeof(command))) {
    return false;
  }
  cameras_[slot].mode = mode;
  return true;
}

/** @brief Starts or stops capture according to the camera's known recording state. */
bool GoProRemote::toggleShutter(int8_t slot) {
  if (slot < 0 || slot >= MaxCameras || !cameras_[slot].connected) {
    Serial.println("GoProRemote: shutter ignored; no selected camera is connected");
    return false;
  }

  CameraInfo& camera = cameras_[slot];
  if (camera.recordingKnown && camera.recording) {
    if (!sendToCamera(camera, kShutterStopCommand, sizeof(kShutterStopCommand))) {
      return false;
    }
    camera.recordingKnown = true;
    camera.recording = false;
    return true;
  }

  if (!sendToCamera(camera, kShutterStartCommand, sizeof(kShutterStartCommand))) {
    return false;
  }
  if (camera.mode == CameraMode::Video || camera.mode == CameraMode::Timelapse ||
      camera.mode == CameraMode::Unknown) {
    camera.recordingKnown = true;
    camera.recording = true;
  }
  return true;
}

/** @brief Toggles camera power using Smart Remote power-off or Wake-on-LAN. */
bool GoProRemote::togglePower(int8_t slot) {
  if (slot < 0 || slot >= MaxCameras || !cameras_[slot].macKnown) {
    Serial.println("GoProRemote: power toggle ignored; camera MAC is not known");
    return false;
  }

  if (wakeSlot_ >= 0 && wakeAttemptsRemaining_ > 0) {
    Serial.println("GoProRemote: Wake-on-LAN confirmation is already in progress");
    return false;
  }

  CameraInfo& camera = cameras_[slot];
  if (powerOffSlot_ >= 0 && powerOffRepeatsRemaining_ > 0) {
    Serial.println("GoProRemote: camera power-off sequence is already in progress");
    return false;
  }
  if (camera.powerOffRequested || !camera.connected) {
    return startWakeOnLan(static_cast<uint8_t>(slot));
  }

  powerOffSlot_ = slot;
  powerOffRepeatsRemaining_ = kPowerOffRepeatCount;
  nextPowerOffAt_ = millis();
  servicePowerOff();
  if (powerOffSlot_ != slot) {
    return false;
  }
  camera.powerOffRequested = true;
  persistCameraPowerState(static_cast<uint8_t>(slot), true);
  Serial.printf("GoProRemote: power-off sequence started for camera in slot %d\n",
                slot + 1);
  return true;
}

/** @brief Removes a powered-off camera's remembered identity and saved power state. */
bool GoProRemote::forgetCamera(int8_t slot) {
  if (slot < 0 || slot >= MaxCameras || !cameras_[slot].macKnown) {
    Serial.println("GoProRemote: forget ignored; camera is not remembered");
    return false;
  }
  if (cameras_[slot].connected && !cameras_[slot].powerOffRequested) {
    Serial.println("GoProRemote: request camera power-off before forgetting it");
    return false;
  }
  if (!preferencesReady_) {
    Serial.println("GoProRemote: cannot forget camera; NVS storage is unavailable");
    return false;
  }

  char macKey[8];
  char powerKey[8];
  snprintf(macKey, sizeof(macKey), "cam%u", static_cast<unsigned>(slot));
  snprintf(powerKey, sizeof(powerKey), "off%u", static_cast<unsigned>(slot));

  if ((preferences_.isKey(macKey) && !preferences_.remove(macKey)) ||
      (preferences_.isKey(powerKey) && !preferences_.remove(powerKey))) {
    Serial.printf("GoProRemote: failed to remove saved data for camera slot %u\n",
                  static_cast<unsigned>(slot + 1));
    return false;
  }

  if (powerOffSlot_ == slot) {
    powerOffSlot_ = -1;
    powerOffRepeatsRemaining_ = 0;
  }
  if (wakeSlot_ == slot) {
    wakeSlot_ = -1;
    wakeAttemptsRemaining_ = 0;
  }
  cameras_[slot] = CameraInfo{};
  Serial.printf("GoProRemote: forgot camera in slot %u\n",
                static_cast<unsigned>(slot + 1));
  return true;
}

/** @brief Queues AP association and disconnection events for main-loop processing. */
void GoProRemote::onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  CameraEvent cameraEvent{};
  if (event == ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED) {
    cameraEvent.type = CameraEventType::Assigned;
    memcpy(cameraEvent.mac, info.wifi_ap_staipassigned.mac, sizeof(cameraEvent.mac));
    cameraEvent.ip = info.wifi_ap_staipassigned.ip.addr;
  } else if (event == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) {
    cameraEvent.type = CameraEventType::Disconnected;
    memcpy(cameraEvent.mac, info.wifi_ap_stadisconnected.mac, sizeof(cameraEvent.mac));
  } else {
    return;
  }

  if (xQueueSend(wifiEventQueue_, &cameraEvent, 0) != pdPASS) {
    Serial.println("GoProRemote: dropped Wi-Fi event because the queue is full");
  }
}

/** @brief Drains the Wi-Fi event queue and updates camera slots. */
void GoProRemote::processWiFiEvents() {
  CameraEvent event{};
  while (xQueueReceive(wifiEventQueue_, &event, 0) == pdPASS) {
    processCameraEvent(event);
  }
}

/** @brief Adds, updates, or removes a camera based on an AP event. */
void GoProRemote::processCameraEvent(const CameraEvent& event) {
  const int8_t existingSlot = findCameraByMac(event.mac);
  if (event.type == CameraEventType::Disconnected) {
    if (existingSlot >= 0) {
      Serial.printf("GoProRemote: camera in slot %d disconnected\n", existingSlot + 1);
      uint8_t mac[sizeof(cameras_[existingSlot].mac)];
      memcpy(mac, cameras_[existingSlot].mac, sizeof(mac));
      const bool powerOffRequested = cameras_[existingSlot].powerOffRequested;
      cameras_[existingSlot] = CameraInfo{};
      cameras_[existingSlot].macKnown = true;
      cameras_[existingSlot].powerOffRequested = powerOffRequested;
      memcpy(cameras_[existingSlot].mac, mac, sizeof(mac));
    }
    return;
  }

  int8_t slot = existingSlot;
  if (slot < 0) {
    for (uint8_t i = 0; i < MaxCameras; ++i) {
      if (!cameras_[i].macKnown) {
        slot = static_cast<int8_t>(i);
        break;
      }
    }
  }
  if (slot < 0) {
    Serial.println("GoProRemote: camera connected, but the supported camera slots are full");
    return;
  }

  CameraInfo& camera = cameras_[slot];
  const bool isNewCamera = !camera.connected;
  if (isNewCamera) {
    if (!camera.macKnown) {
      persistCameraMac(static_cast<uint8_t>(slot), event.mac);
    }
    const bool wasPowerOffRequested = camera.powerOffRequested;
    camera = CameraInfo{};
    camera.connected = true;
    camera.macKnown = true;
    camera.powerOffRequested = wasPowerOffRequested;
    camera.powerOnStatusPending = wasPowerOffRequested;
    memcpy(camera.mac, event.mac, sizeof(camera.mac));
  }
  camera.ip = IPAddress(event.ip);

  if (isNewCamera) {
    camera.firstStatusRequestAt = millis();
    Serial.printf("GoProRemote: camera connected in slot %d; DHCP address learned\n", slot + 1);
    sendToCamera(camera, kStatusCommand, sizeof(kStatusCommand));
  }
}

/** @brief Looks up a connected camera by its station MAC address. */
int8_t GoProRemote::findCameraByMac(const uint8_t* mac) const {
  for (uint8_t i = 0; i < MaxCameras; ++i) {
    if (cameras_[i].macKnown &&
        memcmp(cameras_[i].mac, mac, sizeof(cameras_[i].mac)) == 0) {
      return static_cast<int8_t>(i);
    }
  }
  return -1;
}

/** @brief Looks up a connected camera by its current IP address. */
int8_t GoProRemote::findCameraByIp(const IPAddress& ip) const {
  for (uint8_t i = 0; i < MaxCameras; ++i) {
    if (cameras_[i].connected && cameras_[i].ip == ip) {
      return static_cast<int8_t>(i);
    }
  }
  return -1;
}

/** @brief Receives pending UDP packets and dispatches their responses. */
void GoProRemote::processDatagrams() {
  uint8_t packet[kPacketBufferSize];
  int packetSize = udp_.parsePacket();
  while (packetSize > 0) {
    const IPAddress sender = udp_.remoteIP();
    const int bytesRead = udp_.read(packet, sizeof(packet));
    if (bytesRead > 0) {
      processDatagram(packet, static_cast<size_t>(bytesRead), sender);
    }
    packetSize = udp_.parsePacket();
  }
}

/** @brief Routes a UDP response from a known camera to its packet handler. */
void GoProRemote::processDatagram(const uint8_t* packet, size_t length,
                                  const IPAddress& sender) {
  const int8_t slot = findCameraByIp(sender);
  if (slot < 0) {
    return;
  }

  CameraInfo& camera = cameras_[slot];
  if (length < 13) {
    if (!camera.unknownResponseLogged) {
      Serial.printf("GoProRemote: short UDP response from camera slot %u (%u bytes)\n",
                    static_cast<unsigned>(slot + 1), static_cast<unsigned>(length));
      camera.unknownResponseLogged = true;
    }
    return;
  }

  if (packet[11] == 'l' && packet[12] == 'c') {
    processLcdResponse(camera, packet, length);
  } else if (packet[11] == 's' && packet[12] == 't') {
    processStatusResponse(camera, packet, length);
  } else if (packet[11] == 'Y' && packet[12] == 'Y') {
    processBatteryResponse(camera, packet, length);
  } else if (packet[11] == 'O' && packet[12] == 'O') {
    return;
  } else if (packet[11] == 'P' && packet[12] == 'W') {
    return;
  } else if (!camera.unknownResponseLogged) {
    Serial.printf("GoProRemote: unknown UDP response from camera slot %u (%u bytes):",
                  static_cast<unsigned>(slot + 1), static_cast<unsigned>(length));
    const size_t diagnosticLength = length < 24 ? length : 24;
    for (size_t i = 11; i < diagnosticLength; ++i) {
      Serial.printf(" %02X", packet[i]);
    }
    Serial.println();
    camera.unknownResponseLogged = true;
  }
}

/** @brief Stores a changed camera LCD image from a valid response packet. */
void GoProRemote::processLcdResponse(CameraInfo& camera, const uint8_t* packet,
                                     size_t length) {
  if (length < kLcdResponseLength) {
    Serial.printf("GoProRemote: short camera LCD response (%u bytes)\n",
                  static_cast<unsigned>(length));
    return;
  }

  const uint8_t* receivedLcd = packet + kLcdDataOffset;
  if (camera.remoteLcdKnown &&
      memcmp(camera.remoteLcd, receivedLcd, kLcdDataBytes) == 0) {
    return;
  }

  memcpy(camera.remoteLcd, receivedLcd, kLcdDataBytes);
  camera.remoteLcdKnown = true;
  camera.remoteLcdUpdatedAt = millis();
}

/** @brief Updates camera mode and recording state from a status response. */
void GoProRemote::processStatusResponse(CameraInfo& camera, const uint8_t* packet,
                                        size_t length) {
  if (length < 16) {
    Serial.printf("GoProRemote: short camera status response (%u bytes)\n",
                  static_cast<unsigned>(length));
    return;
  }
  if (packet[13] == 0x01) {
    Serial.println("GoProRemote: camera rejected a status request");
    return;
  }

  camera.statusResponseSeen = true;
  camera.statusDiagnosticLogged = false;
  const int8_t cameraSlot = findCameraByMac(camera.mac);
  if (cameraSlot >= 0 && wakeSlot_ == cameraSlot && wakeAttemptsRemaining_ > 0) {
    camera.powerOffRequested = false;
    camera.powerOnStatusPending = false;
    persistCameraPowerState(static_cast<uint8_t>(cameraSlot), false);
    wakeSlot_ = -1;
    wakeAttemptsRemaining_ = 0;
    Serial.printf("GoProRemote: wake confirmed by status response for camera slot %d\n",
                  cameraSlot + 1);
  } else if (cameraSlot >= 0 && camera.powerOffRequested && camera.powerOnStatusPending &&
             powerOffSlot_ != cameraSlot) {
    camera.powerOffRequested = false;
    camera.powerOnStatusPending = false;
    persistCameraPowerState(static_cast<uint8_t>(cameraSlot), false);
  }
  if (packet[14] <= static_cast<uint8_t>(CameraMode::Timelapse)) {
    const CameraMode mode = static_cast<CameraMode>(packet[14]);
    if (camera.mode != mode) {
      Serial.printf("GoProRemote: camera status mode is %s\n", modeName(mode));
      camera.mode = mode;
    }
  }
  if (packet[15] <= 0x01) {
    const bool recording = packet[15] == 0x01;
    if (!camera.recordingKnown || camera.recording != recording) {
      Serial.printf("GoProRemote: camera status is %s\n",
                    recording ? "recording" : "ready");
    }
    updateRecordingState(camera, recording);
  }
}

/** @brief Updates the camera battery percentage from a battery response. */
void GoProRemote::processBatteryResponse(CameraInfo& camera, const uint8_t* packet,
                                         size_t length) {
  if (length < 21 || packet[17] == 0xFC || packet[15] != 0x08 || packet[16] != 0x00) {
    if (!camera.batteryResponseDiagnosticLogged) {
      Serial.printf("GoProRemote: unrecognized battery response (%u bytes):",
                    static_cast<unsigned>(length));
      const size_t diagnosticLength = length < 24 ? length : 24;
      for (size_t i = 11; i < diagnosticLength; ++i) {
        Serial.printf(" %02X", packet[i]);
      }
      Serial.println();
      camera.batteryResponseDiagnosticLogged = true;
    }
    return;
  }

  if (packet[20] <= 100) {
    const bool changed =
        !camera.batteryPercentKnown || camera.batteryPercent != packet[20];
    camera.batteryPercentKnown = true;
    camera.batteryPercent = packet[20];
    camera.batteryResponseDiagnosticLogged = false;
    if (changed) {
      Serial.printf("GoProRemote: camera battery is %u%%\n",
                    static_cast<unsigned>(camera.batteryPercent));
    }
  } else if (!camera.batteryResponseDiagnosticLogged) {
    Serial.printf("GoProRemote: invalid battery percentage value %u\n",
                  static_cast<unsigned>(packet[20]));
    camera.batteryResponseDiagnosticLogged = true;
  }
}

/** @brief Sends a command to one camera and advances the protocol counter. */
bool GoProRemote::sendToCamera(const CameraInfo& camera, const uint8_t* command,
                               size_t length) {
  const bool sent =
      transmitToCamera(camera, command, length, counterHigh_, counterLow_);
  advanceCommandCounter();
  return sent;
}

/** @brief Transmits one packet using the specified protocol counter values. */
bool GoProRemote::transmitToCamera(const CameraInfo& camera, const uint8_t* command,
                                   size_t length, uint8_t counterHigh,
                                   uint8_t counterLow) {
  if (!udpReady_ || !camera.connected || length > 18) {
    Serial.println("GoProRemote: UDP command not sent; transport or camera is unavailable");
    return false;
  }

  uint8_t packet[18] = {};
  memcpy(packet, command, length);
  packet[9] = counterHigh;
  packet[10] = counterLow;

  const bool started = udp_.beginPacket(camera.ip, kCameraUdpPort) == 1;
  if (!started) {
    Serial.printf("GoProRemote: UDP packet initialization failed for camera at %s\n",
                  camera.ip.toString().c_str());
    return false;
  }
  const size_t bytesWritten = udp_.write(packet, length);
  const bool sent = udp_.endPacket() == 1 && bytesWritten == length;
  if (!sent) {
    Serial.printf("GoProRemote: UDP send failed for camera at %s\n",
                  camera.ip.toString().c_str());
  }
  return sent;
}

/** @brief Sends the same periodic command to all connected cameras. */
void GoProRemote::sendToAllCameras(const uint8_t* command, size_t length) {
  bool attempted = false;
  for (const CameraInfo& camera : cameras_) {
    if (camera.connected) {
      attempted = true;
      transmitToCamera(camera, command, length, counterHigh_, counterLow_);
    }
  }
  if (attempted) {
    advanceCommandCounter();
  }
}

/** @brief Advances the two-byte Smart Remote command counter. */
void GoProRemote::advanceCommandCounter() {
  ++counterLow_;
  if (counterLow_ == 0) {
    ++counterHigh_;
  }
}

/** @brief Loads previously discovered camera MAC addresses from ESP32 NVS. */
void GoProRemote::loadKnownCameraMacs() {
  if (!preferences_.begin("gopro-rc", false)) {
    Serial.println("GoProRemote: camera MAC persistence unavailable; wake after reboot may not work");
    return;
  }
  preferencesReady_ = true;

  for (uint8_t slot = 0; slot < MaxCameras; ++slot) {
    char key[8];
    snprintf(key, sizeof(key), "cam%u", static_cast<unsigned>(slot));
    if (!preferences_.isKey(key) ||
        preferences_.getBytesLength(key) != sizeof(cameras_[slot].mac)) {
      continue;
    }

    uint8_t mac[sizeof(cameras_[slot].mac)] = {};
    if (preferences_.getBytes(key, mac, sizeof(mac)) != sizeof(mac)) {
      Serial.printf("GoProRemote: failed to restore camera MAC for slot %u\n",
                    static_cast<unsigned>(slot + 1));
      continue;
    }

    bool nonzero = false;
    for (uint8_t octet : mac) {
      nonzero = nonzero || octet != 0;
    }
    if (nonzero) {
      cameras_[slot].macKnown = true;
      memcpy(cameras_[slot].mac, mac, sizeof(mac));
      char powerKey[8];
      snprintf(powerKey, sizeof(powerKey), "off%u", static_cast<unsigned>(slot));
      if (preferences_.isKey(powerKey)) {
        cameras_[slot].powerOffRequested = preferences_.getBool(powerKey, false);
      }
    }
  }
}

/** @brief Stores a newly discovered camera MAC in ESP32 NVS. */
void GoProRemote::persistCameraMac(uint8_t slot, const uint8_t* mac) {
  if (!preferencesReady_) {
    Serial.println("GoProRemote: camera MAC not persisted; power-on after reboot may not work");
    return;
  }

  char key[8];
  snprintf(key, sizeof(key), "cam%u", static_cast<unsigned>(slot));
  if (preferences_.putBytes(key, mac, sizeof(cameras_[slot].mac)) !=
      sizeof(cameras_[slot].mac)) {
    Serial.printf("GoProRemote: failed to persist camera MAC for slot %u\n",
                  static_cast<unsigned>(slot + 1));
  }
}

/** @brief Persists whether a camera was requested to power off. */
void GoProRemote::persistCameraPowerState(uint8_t slot, bool powerOffRequested) {
  if (!preferencesReady_ || slot >= MaxCameras) {
    if (!preferencesReady_) {
      Serial.println("GoProRemote: camera power state not persisted");
    }
    return;
  }

  char key[8];
  snprintf(key, sizeof(key), "off%u", static_cast<unsigned>(slot));
  if (!preferences_.putBool(key, powerOffRequested)) {
    Serial.printf("GoProRemote: failed to persist power state for camera slot %u\n",
                  static_cast<unsigned>(slot + 1));
  }
}

/** @brief Sends a wake packet and starts retrying until the camera reconnects. */
bool GoProRemote::startWakeOnLan(uint8_t slot) {
  if (slot >= MaxCameras || !cameras_[slot].macKnown) {
    Serial.println("GoProRemote: wake ignored; camera MAC is not known");
    return false;
  }
  if (wakeSlot_ >= 0 && wakeAttemptsRemaining_ > 0) {
    Serial.println("GoProRemote: Wake-on-LAN retries are already in progress");
    return false;
  }
  if (powerOffSlot_ == static_cast<int8_t>(slot) &&
      powerOffRepeatsRemaining_ > 0) {
    Serial.println("GoProRemote: wait for the power-off sequence before waking the camera");
    return false;
  }

  CameraInfo& camera = cameras_[slot];
  camera.statusResponseSeen = false;
  wakeSlot_ = static_cast<int8_t>(slot);
  wakeAttemptsRemaining_ = kWakeOnLanMaxAttempts;

  bool sent = false;
  if (camera.connected) {
    sent = sendToCamera(camera, kStatusCommand, sizeof(kStatusCommand));
  } else {
    sent = sendWakeOnLan(camera);
  }
  if (!sent) {
    wakeSlot_ = -1;
    wakeAttemptsRemaining_ = 0;
    return false;
  }

  nextWakeAttemptAt_ = millis() + kWakeOnLanRetryIntervalMs;
  Serial.printf("GoProRemote: waiting for camera status to confirm wake in slot %u\n",
                static_cast<unsigned>(slot + 1));
  return true;
}

/** @brief Sends a Wake-on-LAN magic packet to a remembered camera MAC. */
bool GoProRemote::sendWakeOnLan(const CameraInfo& camera, bool logSuccess) {
  if (!udpReady_ || !camera.macKnown) {
    Serial.println("GoProRemote: wake ignored; UDP or remembered camera MAC is unavailable");
    return false;
  }

  uint8_t packet[6 + 16 * 6];
  memset(packet, 0xFF, 6);
  for (uint8_t repeat = 0; repeat < 16; ++repeat) {
    memcpy(packet + 6 + repeat * sizeof(camera.mac), camera.mac,
           sizeof(camera.mac));
  }

  const int socketFd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (socketFd < 0) {
    Serial.printf("GoProRemote: failed to create Wake-on-LAN socket (errno %d)\n", errno);
    return false;
  }

  const int broadcastEnabled = 1;
  if (setsockopt(socketFd, SOL_SOCKET, SO_BROADCAST, &broadcastEnabled,
                 sizeof(broadcastEnabled)) < 0) {
    Serial.printf("GoProRemote: failed to enable UDP broadcast (errno %d)\n", errno);
    close(socketFd);
    return false;
  }

  sockaddr_in localAddress{};
  localAddress.sin_family = AF_INET;
  localAddress.sin_port = 0;
  localAddress.sin_addr.s_addr = inet_addr("10.71.79.1");
  if (bind(socketFd, reinterpret_cast<sockaddr*>(&localAddress),
           sizeof(localAddress)) < 0) {
    Serial.printf("GoProRemote: failed to bind Wake-on-LAN socket (errno %d)\n", errno);
    close(socketFd);
    return false;
  }

  sockaddr_in destination{};
  destination.sin_family = AF_INET;
  destination.sin_port = htons(kWakeOnLanPort);
  destination.sin_addr.s_addr = inet_addr("10.71.79.255");
  const int sent = sendto(socketFd, packet, sizeof(packet), 0,
                          reinterpret_cast<sockaddr*>(&destination),
                          sizeof(destination));
  const int sendError = errno;
  close(socketFd);
  if (sent != sizeof(packet)) {
    Serial.printf("GoProRemote: Wake-on-LAN send failed (sent %d/%u, errno %d)\n",
                  sent, static_cast<unsigned>(sizeof(packet)), sendError);
    return false;
  }

  if (logSuccess) {
    Serial.println("GoProRemote: Wake-on-LAN packet sent to remembered camera");
  }
  return true;
}

/** @brief Sends one scheduled power-off packet without blocking the main loop. */
void GoProRemote::servicePowerOff() {
  if (powerOffSlot_ < 0 || powerOffRepeatsRemaining_ == 0 ||
      static_cast<int32_t>(millis() - nextPowerOffAt_) < 0) {
    return;
  }

  CameraInfo& camera = cameras_[powerOffSlot_];
  if (!camera.connected) {
    powerOffSlot_ = -1;
    powerOffRepeatsRemaining_ = 0;
    return;
  }

  if (!sendToCamera(camera, kPowerOffCommand, sizeof(kPowerOffCommand))) {
    powerOffSlot_ = -1;
    powerOffRepeatsRemaining_ = 0;
    return;
  }

  --powerOffRepeatsRemaining_;
  if (powerOffRepeatsRemaining_ == 0) {
    powerOffSlot_ = -1;
  } else {
    nextPowerOffAt_ = millis() + kPowerOffIntervalMs;
  }
}

/** @brief Retries Wake-on-LAN until the selected camera reconnects or the retry limit expires. */
void GoProRemote::serviceWakeOnLan() {
  if (wakeSlot_ < 0 || wakeAttemptsRemaining_ == 0) {
    return;
  }

  CameraInfo& camera = cameras_[wakeSlot_];
  if (camera.connected && camera.statusResponseSeen) {
    camera.powerOffRequested = false;
    persistCameraPowerState(static_cast<uint8_t>(wakeSlot_), false);
    Serial.printf("GoProRemote: wake confirmed by status response for camera slot %d\n",
                  wakeSlot_ + 1);
    wakeSlot_ = -1;
    wakeAttemptsRemaining_ = 0;
    return;
  }

  const uint32_t now = millis();
  if (static_cast<int32_t>(now - nextWakeAttemptAt_) < 0) {
    return;
  }

  --wakeAttemptsRemaining_;
  if (wakeAttemptsRemaining_ == 0) {
    Serial.printf("GoProRemote: camera in slot %d did not confirm wake after retries\n",
                  wakeSlot_ + 1);
    wakeSlot_ = -1;
    return;
  }
  bool sent = false;
  if (camera.connected) {
    camera.statusResponseSeen = false;
    sent = sendToCamera(camera, kStatusCommand, sizeof(kStatusCommand));
    if (!sent) {
      Serial.println("GoProRemote: status request retry failed while confirming wake");
    }
  } else {
    sent = sendWakeOnLan(camera, false);
    if (!sent) {
      Serial.println("GoProRemote: Wake-on-LAN retry failed");
    }
  }
  nextWakeAttemptAt_ = now + kWakeOnLanRetryIntervalMs;
}

/** @brief Stores the camera's latest known recording state. */
void GoProRemote::updateRecordingState(CameraInfo& camera, bool recording) {
  camera.recordingKnown = true;
  camera.recording = recording;
}

}  // namespace gopro
