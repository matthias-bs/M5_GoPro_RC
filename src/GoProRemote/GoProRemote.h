///////////////////////////////////////////////////////////////////////////////////////////////////
// GoProRemote.h
//
// Public interface and camera state types for the GoPro Smart Remote protocol
// component.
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

#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

namespace gopro {

/**
 * @brief Capture mode reported by or sent to a GoPro camera.
 */
enum class CameraMode : uint8_t {
  Video = 0,      ///< Standard video capture.
  Photo = 1,      ///< Single-photo capture.
  Burst = 2,      ///< Burst or other multi-shot capture.
  Timelapse = 3,  ///< Timelapse capture.
  Unknown = 0xFF  ///< Mode has not yet been reported by the camera.
};

/**
 * @brief Connection and telemetry state for one discovered GoPro camera.
 *
 * A camera's MAC address and DHCP-assigned IP address are populated when it
 * joins the remote's access point. The `Known` flags distinguish unavailable
 * telemetry from valid values such as zero.
 */
struct CameraInfo {
  bool connected = false;  ///< True while this camera occupies a connected slot.
  bool macKnown = false;   ///< True after this camera's MAC has been learned or restored.
  bool powerOffRequested = false;  ///< True after this remote has requested camera power-off.
  bool powerOnStatusPending = false;  ///< Awaiting status after reconnecting a powered-off camera.
  uint8_t mac[6] = {};     ///< Camera's station MAC address.
  IPAddress ip;            ///< Camera's DHCP-assigned IPv4 address.

  CameraMode mode = CameraMode::Unknown;  ///< Last mode reported or commanded.
  bool recordingKnown = false;            ///< True after a recording status is received.
  bool recording = false;                ///< True while the camera reports recording.
  uint32_t firstStatusRequestAt = 0;      ///< Millis timestamp of the initial status request.
  bool statusResponseSeen = false;        ///< True after receiving a valid status response.
  bool statusDiagnosticLogged = false;    ///< Prevents repeated missing-status diagnostics.
  bool unknownResponseLogged = false;     ///< Prevents repeated unknown-packet diagnostics.

  bool batteryPercentKnown = false;  ///< True after receiving a valid battery percentage.
  uint8_t batteryPercent = 0;        ///< Camera battery level, from 0 to 100 percent.

  bool remoteLcdKnown = false;        ///< True after receiving a complete LCD image.
  uint8_t remoteLcd[600] = {};        ///< Packed 60 by 75 pixel camera LCD image.
  uint32_t remoteLcdUpdatedAt = 0;    ///< Millis timestamp of the last changed LCD image.

  bool batteryRequestStarted = false;  ///< True after the first battery request was sent.
  uint32_t firstBatteryRequestAt = 0;  ///< Millis timestamp of the first battery request.
  bool batteryNoReplyLogged = false;   ///< Prevents repeated missing-battery diagnostics.
  bool batteryResponseDiagnosticLogged = false;  ///< Prevents repeated invalid-reply logs.
};

/**
 * @brief Manages the Smart Remote access point and GoPro UDP protocol.
 *
 * Call begin() once to start the AP and UDP listener, then call update()
 * regularly from the application's main loop to process camera events,
 * responses, and periodic requests.
 */
class GoProRemote {
 public:
  static constexpr uint8_t MaxCameras = 8;  ///< Maximum supported connected cameras.

  /** @brief Constructs an uninitialized remote manager. */
  GoProRemote() = default;

  /** @brief Copying is disabled because the manager owns Wi-Fi resources and queues. */
  GoProRemote(const GoProRemote&) = delete;

  /** @brief Copy assignment is disabled because the manager owns Wi-Fi resources and queues. */
  GoProRemote& operator=(const GoProRemote&) = delete;

  /**
   * @brief Starts the Wi-Fi access point and binds the Smart Remote UDP port.
   * @return True if the AP and UDP listener are ready; false if initialization fails.
   */
  bool begin();

  /**
   * @brief Processes queued Wi-Fi events and camera replies, and sends due requests.
   *
   * Invoke frequently to keep button handling responsive in the application.
   */
  void update();

  /** @brief Gets whether the Wi-Fi access point started successfully. */
  bool accessPointReady() const { return accessPointReady_; }

  /**
   * @brief Gets the generated access point SSID.
   * @return Null-terminated SSID string.
   */
  const char* accessPointName() const { return accessPointName_; }

  /** @brief Counts cameras currently connected to the access point. */
  uint8_t connectedCameraCount() const;

  /** @brief Counts camera MAC addresses learned or restored from storage. */
  uint8_t knownCameraCount() const;

  /**
   * @brief Gets the camera at a slot if that slot is connected.
   * @param slot Zero-based camera slot.
   * @return Pointer to the camera state, or nullptr if the slot is invalid or disconnected.
   */
  const CameraInfo* cameraAt(uint8_t slot) const;

  /**
   * @brief Reports whether a slot identifies a camera, even if it is offline.
   * @param slot Zero-based camera slot.
   * @return True if the camera MAC is known.
   */
  bool cameraKnownAt(uint8_t slot) const;

  /**
   * @brief Finds the next connected camera slot, wrapping at the last slot.
   * @param currentSlot Current zero-based slot, or -1 to select the first camera.
   * @return Next connected slot, or -1 if no camera is connected.
   */
  int8_t nextConnectedCamera(int8_t currentSlot) const;

  /**
   * @brief Finds the next known camera slot, including offline cameras.
   * @param currentSlot Current zero-based slot, or -1 to select the first camera.
   * @return Next known slot, or -1 if no camera MAC is known.
   */
  int8_t nextKnownCamera(int8_t currentSlot) const;

  /**
   * @brief Sends a capture-mode command to one connected camera.
   * @param slot Zero-based camera slot.
   * @param mode Mode to select.
   * @return True if the command was sent; false if the camera or transport is unavailable.
   */
  bool setMode(int8_t slot, CameraMode mode);

  /**
   * @brief Starts or stops the selected camera's shutter based on its known state.
   * @param slot Zero-based camera slot.
   * @return True if a command was sent; false if the camera or transport is unavailable.
   */
  bool toggleShutter(int8_t slot);

  /**
   * @brief Powers off a connected camera or sends a wake packet if it is offline.
   * @param slot Zero-based camera slot with a learned MAC address.
   * @return True if the power-off sequence was queued or wake packet sent.
   */
  bool togglePower(int8_t slot);

  /**
   * @brief Forgets an offline camera and removes its saved MAC/power state.
   * @param slot Zero-based camera slot.
   * @return True if the camera was forgotten; false if unknown, connected, or storage failed.
   */
  bool forgetCamera(int8_t slot);

 private:
  /** @brief Type of Wi-Fi association event queued for processing in update(). */
  enum class CameraEventType : uint8_t {
    Assigned,     ///< Camera received a DHCP address.
    Disconnected  ///< Camera left the access point.
  };

  /** @brief Wi-Fi event data copied from the asynchronous event callback. */
  struct CameraEvent {
    CameraEventType type;  ///< Event kind.
    uint8_t mac[6];         ///< Station MAC address.
    uint32_t ip;            ///< Assigned IPv4 address in network byte order.
  };

  /**
   * @brief Copies a relevant AP Wi-Fi event into the main-loop event queue.
   * @param event Wi-Fi event identifier.
   * @param info Event payload supplied by the Arduino Wi-Fi layer.
   */
  void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info);

  /** @brief Drains and handles pending Wi-Fi events. */
  void processWiFiEvents();

  /**
   * @brief Adds, updates, or removes camera state for a queued association event.
   * @param event Queued camera event.
   */
  void processCameraEvent(const CameraEvent& event);

  /** @brief Reads all currently queued UDP packets and dispatches camera replies. */
  void processDatagrams();

  /**
   * @brief Dispatches one UDP packet from a known camera.
   * @param packet Packet bytes.
   * @param length Number of bytes in the packet.
   * @param sender Source IP address.
   */
  void processDatagram(const uint8_t* packet, size_t length, const IPAddress& sender);

  /**
   * @brief Stores a complete LCD image received from a camera.
   * @param camera Camera state to update.
   * @param packet Response packet.
   * @param length Response packet size.
   */
  void processLcdResponse(CameraInfo& camera, const uint8_t* packet, size_t length);

  /**
   * @brief Updates the camera mode and recording state from a status response.
   * @param camera Camera state to update.
   * @param packet Response packet.
   * @param length Response packet size.
   */
  void processStatusResponse(CameraInfo& camera, const uint8_t* packet, size_t length);

  /**
   * @brief Updates the camera battery percentage from a battery response.
   * @param camera Camera state to update.
   * @param packet Response packet.
   * @param length Response packet size.
   */
  void processBatteryResponse(CameraInfo& camera, const uint8_t* packet, size_t length);

  /**
   * @brief Finds a connected camera by its station MAC address.
   * @param mac Six-byte station MAC address.
   * @return Zero-based camera slot, or -1 if not found.
   */
  int8_t findCameraByMac(const uint8_t* mac) const;

  /**
   * @brief Finds a connected camera by its assigned IP address.
   * @param ip Camera IP address.
   * @return Zero-based camera slot, or -1 if not found.
   */
  int8_t findCameraByIp(const IPAddress& ip) const;

  /**
   * @brief Sends a command using the supplied protocol counter values.
   * @param camera Destination camera.
   * @param command Command bytes.
   * @param length Command size.
   * @param counterHigh High byte of the protocol command counter.
   * @param counterLow Low byte of the protocol command counter.
   * @return True if the UDP packet was sent successfully.
   */
  bool transmitToCamera(const CameraInfo& camera, const uint8_t* command,
                        size_t length, uint8_t counterHigh, uint8_t counterLow);

  /**
   * @brief Sends a command to one camera and advances the protocol counter.
   * @param camera Destination camera.
   * @param command Command bytes.
   * @param length Command size.
   * @return True if the UDP packet was sent successfully.
   */
  bool sendToCamera(const CameraInfo& camera, const uint8_t* command, size_t length);

  /**
   * @brief Sends a periodic request to every connected camera.
   * @param command Command bytes.
   * @param length Command size.
   */
  void sendToAllCameras(const uint8_t* command, size_t length);

  /** @brief Advances the two-byte Smart Remote command counter. */
  void advanceCommandCounter();

  /**
   * @brief Stores a camera's recording state.
   * @param camera Camera state to update.
   * @param recording True if recording is active.
   */
  void updateRecordingState(CameraInfo& camera, bool recording);

  /** @brief Restores previously discovered camera MAC addresses from NVS. */
  void loadKnownCameraMacs();

  /**
   * @brief Persists a discovered camera MAC in its assigned slot.
   * @param slot Zero-based camera slot.
   * @param mac Six-byte station MAC address.
   */
  void persistCameraMac(uint8_t slot, const uint8_t* mac);

  /**
   * @brief Persists a camera's requested power state in NVS.
   * @param slot Zero-based camera slot.
   * @param powerOffRequested True if the remote requested camera power-off.
   */
  void persistCameraPowerState(uint8_t slot, bool powerOffRequested);

  /**
   * @brief Sends a Wake-on-LAN magic packet to a remembered camera.
   * @param camera Camera state containing the learned MAC address.
   * @return True if the broadcast packet was sent successfully.
   */
  bool sendWakeOnLan(const CameraInfo& camera, bool logSuccess = true);

  /** @brief Starts a wake request and schedules retries if the camera is offline. */
  bool startWakeOnLan(uint8_t slot);

  /** @brief Sends the next scheduled camera power-off packet without blocking. */
  void servicePowerOff();

  /** @brief Retries a wake packet until the camera reconnects or retries expire. */
  void serviceWakeOnLan();

  CameraInfo cameras_[MaxCameras] = {};  ///< Camera state indexed by assigned slot.
  WiFiUDP udp_;                           ///< UDP transport bound to the remote port.
  QueueHandle_t wifiEventQueue_ = nullptr;  ///< Queue for asynchronous AP events.
  Preferences preferences_;               ///< Persistent store for discovered camera MACs.
  bool preferencesReady_ = false;         ///< Whether the camera-MAC store is available.

  char accessPointName_[33] = {};  ///< Generated access point SSID.
  bool accessPointReady_ = false;  ///< Whether AP startup succeeded.
  bool udpReady_ = false;          ///< Whether the UDP listener is bound.

  uint8_t counterHigh_ = 0;  ///< High byte of the next Smart Remote command counter.
  uint8_t counterLow_ = 0;   ///< Low byte of the next Smart Remote command counter.
  uint8_t heartbeatStep_ = 0;  ///< Position in the periodic status/keep-alive sequence.
  bool sendBatteryOnAlternateHeartbeat_ = false;  ///< Alternates battery and keep-alive requests.
  uint32_t lastLcdRequestAt_ = 0;  ///< Millis timestamp of the last LCD request.
  uint32_t lastHeartbeatAt_ = 0;   ///< Millis timestamp of the last heartbeat request.
  int8_t powerOffSlot_ = -1;       ///< Camera slot receiving repeated power-off commands.
  uint8_t powerOffRepeatsRemaining_ = 0;  ///< Number of power-off packets still scheduled.
  uint32_t nextPowerOffAt_ = 0;    ///< Earliest millis timestamp for the next power-off packet.
  int8_t wakeSlot_ = -1;           ///< Offline camera currently being woken.
  uint8_t wakeAttemptsRemaining_ = 0;  ///< Remaining retry packets for the current wake.
  uint32_t nextWakeAttemptAt_ = 0;  ///< Millis timestamp for the next wake retry.
};

/**
 * @brief Gets a display-friendly name for a camera mode.
 * @param mode Camera mode.
 * @return Static, null-terminated mode name.
 */
const char* modeName(CameraMode mode);

}  // namespace gopro
