///////////////////////////////////////////////////////////////////////////////////////////////////
// M5_GoPro_RC.ino
//
// M5Stack Core Basic user interface for controlling GoPro Hero 5 cameras.
// Button handling, camera selection, and display rendering live here.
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

#ifndef M5_GOPRO_RC_ENABLE_SCREEN_CAPTURE
#define M5_GOPRO_RC_ENABLE_SCREEN_CAPTURE 0
#endif

#include <M5Unified.h>
#if M5_GOPRO_RC_ENABLE_SCREEN_CAPTURE
#include <M5SerialPngCapture.h>
#endif

#include "src/GoProRemote/GoProRemote.h"

namespace {

#if M5_GOPRO_RC_ENABLE_SCREEN_CAPTURE
M5SerialPngCapture screenshotCapture(Serial);
#endif

/// GoPro transport, camera discovery, and Smart Remote protocol manager.
gopro::GoProRemote remote;

/// Zero-based slot of the selected known camera, including an offline camera, or -1.
int8_t selectedCameraSlot = -1;

/// Camera slot represented by the LCD image currently drawn, or -2 to force redraw.
int8_t renderedLcdSlot = -2;

/// Timestamp associated with the LCD image currently drawn.
uint32_t renderedLcdAt = UINT32_MAX;

/// Millis timestamp of the last M5 battery-level sample.
uint32_t lastBatteryReadAt = 0;

/// Battery level currently shown, or -2 before the first display update.
int32_t renderedBatteryLevel = -2;

/// Charging state currently represented on the display.
bool renderedBatteryCharging = false;

/// Camera slot represented by the recording indicator, or -2 before initialization.
int8_t renderedRecordingSlot = -2;

/// Recording activity currently represented by the red-dot indicator.
bool renderedRecordingActive = false;

/// True when the screen needs a full redraw.
bool displayDirty = true;

/// True while waiting for the user to confirm forgetting an offline camera.
bool forgetConfirmationPending = false;

/// Slot of the camera selected when the forget confirmation was armed.
int8_t forgetConfirmationSlot = -1;

/// Millis timestamp when the forget confirmation was armed.
uint32_t forgetConfirmationStartedAt = 0;

/// Time allowed to confirm a forget operation before it is cancelled.
constexpr uint32_t kForgetConfirmationTimeoutMs = 10000;

/**
 * @brief Gets the selected camera's one-based position among known cameras.
 * @return Position in the known-camera list, or zero if no camera is selected.
 */
uint8_t selectedCameraPosition() {
  if (selectedCameraSlot < 0) {
    return 0;
  }

  uint8_t position = 0;
  for (uint8_t slot = 0; slot < gopro::GoProRemote::MaxCameras; ++slot) {
    if (remote.cameraKnownAt(slot)) {
      ++position;
      if (slot == selectedCameraSlot) {
        return position;
      }
    }
  }
  return 0;
}

/** @brief Draws button labels and the selected camera's position among known cameras. */
void drawButtonLabels() {
  M5.Display.fillRect(0, 213, M5.Display.width(), 25, TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);

  if (forgetConfirmationPending) {
    M5.Display.setCursor(29, 217);
    M5.Display.print("Cancel");
    M5.Display.setCursor(124, 217);
    M5.Display.print("Cancel");
    M5.Display.setCursor(225, 217);
    M5.Display.print("Forget?");
    return;
  }

  M5.Display.setCursor(17, 217);
  M5.Display.print("Mode/Pwr");
  M5.Display.setCursor(142, 217);
  M5.Display.print("Rec");
  char cameraLabel[12];
  const uint8_t current = selectedCameraPosition();
  const uint8_t total = remote.knownCameraCount();
  if (current > 0) {
    snprintf(cameraLabel, sizeof(cameraLabel), "Cam %u/%u",
             static_cast<unsigned>(current), static_cast<unsigned>(total));
  } else {
    snprintf(cameraLabel, sizeof(cameraLabel), "Cam -/-");
  }
  M5.Display.setCursor(225, 217);
  M5.Display.print(cameraLabel);
}

/**
 * @brief Samples and draws the M5 Core battery level and charging state.
 * @param force If true, bypasses the sampling interval and redraws unconditionally.
 */
void drawM5BatteryStatus(bool force = false) {
  const uint32_t now = millis();
  if (!force && now - lastBatteryReadAt < 10000) {
    return;
  }
  lastBatteryReadAt = now;

  int32_t level = M5.Power.getBatteryLevel();
  if (level < 0 || level > 100) {
    level = -1;
  }
  const bool charging = M5.Power.isCharging();
  if (!force && level == renderedBatteryLevel &&
      charging == renderedBatteryCharging) {
    return;
  }

  constexpr int16_t areaX = 0;
  constexpr int16_t areaY = 0;
  constexpr int16_t areaWidth = 66;
  M5.Display.fillRect(areaX, areaY, areaWidth, 66, TFT_BLACK);
  renderedRecordingSlot = -2;

  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(4, 2);
  if (level >= 0) {
    M5.Display.printf("%ld%%", static_cast<long>(level));
  } else {
    M5.Display.print("--%");
  }

  constexpr int16_t iconX = 4;
  constexpr int16_t iconY = 24;
  constexpr int16_t iconWidth = 48;
  constexpr int16_t iconHeight = 20;
  M5.Display.drawRect(iconX, iconY, iconWidth, iconHeight, TFT_WHITE);
  M5.Display.fillRect(iconX + iconWidth, iconY + 6, 5, 8, TFT_WHITE);
  if (level >= 0) {
    const int16_t fillWidth = (42 * level) / 100;
    if (fillWidth > 0) {
      M5.Display.fillRect(iconX + 3, iconY + 3, fillWidth, 14, TFT_GREEN);
    }
  }

  if (charging) {
    M5.Display.setTextSize(2);
    const int32_t labelWidth = M5.Display.textWidth("CHG");
    M5.Display.setCursor(iconX + (iconWidth - labelWidth) / 2, 47);
    M5.Display.print("CHG");
  }

  renderedBatteryLevel = level;
  renderedBatteryCharging = charging;
  renderedRecordingSlot = -2;
}

/**
 * @brief Draws a large red dot while the selected GoPro reports active recording.
 * @param force If true, redraws the indicator even if its displayed state is unchanged.
 */
void drawRecordingIndicator(bool force = false) {
  const gopro::CameraInfo* camera =
      selectedCameraSlot >= 0 ? remote.cameraAt(selectedCameraSlot) : nullptr;
  const bool active = camera != nullptr && camera->recordingKnown && camera->recording;
  if (!force && renderedRecordingSlot == selectedCameraSlot &&
      renderedRecordingActive == active) {
    return;
  }

  constexpr int16_t dotX = 291;
  constexpr int16_t dotY = 27;
  constexpr int16_t dotRadius = 20;
  M5.Display.fillCircle(dotX, dotY, dotRadius, TFT_BLACK);
  if (active) {
    M5.Display.fillCircle(dotX, dotY, dotRadius, TFT_RED);
  }

  renderedRecordingSlot = selectedCameraSlot;
  renderedRecordingActive = active;
}

/**
 * @brief Draws the selected camera's LCD image when its contents have changed.
 * @param camera Camera whose LCD image should be shown, or nullptr if none is selected.
 */
void drawRemoteLcd(const gopro::CameraInfo* camera) {
  const int8_t slot = camera == nullptr ? -1 : selectedCameraSlot;
  const uint32_t updatedAt =
      camera != nullptr && camera->remoteLcdKnown ? camera->remoteLcdUpdatedAt : 0;
  if (slot == renderedLcdSlot && updatedAt == renderedLcdAt) {
    return;
  }

  constexpr int16_t originX = 78;
  constexpr int16_t originY = 4;
  constexpr int16_t imageWidth = 164;
  constexpr int16_t imageHeight = 205;
  M5.Display.fillRect(originX, originY, imageWidth, imageHeight, TFT_BLACK);
  if (camera != nullptr && camera->remoteLcdKnown) {
    for (uint8_t y = 0; y < 75; ++y) {
      const uint8_t inputRow = static_cast<uint8_t>(74 - y);
      const int16_t top = originY + (y * imageHeight) / 75;
      const int16_t bottom = originY + ((y + 1) * imageHeight) / 75;
      for (uint8_t x = 0; x < 60; ++x) {
        const uint8_t packed = camera->remoteLcd[inputRow * 8 + x / 8];
        if ((packed & (0x80 >> (x % 8))) != 0) {
          const int16_t left = originX + (x * imageWidth) / 60;
          const int16_t right = originX + ((x + 1) * imageWidth) / 60;
          M5.Display.fillRect(left, top, right - left, bottom - top, TFT_YELLOW);
        }
      }
    }
  }

  renderedLcdSlot = slot;
  renderedLcdAt = updatedAt;
}

/** @brief Clears and redraws the main display after selection or UI state changes. */
void drawScreen() {
  renderedLcdSlot = -2;
  renderedLcdAt = UINT32_MAX;
  M5.Display.fillRect(0, 0, M5.Display.width(), 213, TFT_BLACK);
  const gopro::CameraInfo* camera =
      selectedCameraSlot >= 0 ? remote.cameraAt(selectedCameraSlot) : nullptr;
  drawRemoteLcd(camera);
  drawButtonLabels();
  drawM5BatteryStatus(true);
  drawRecordingIndicator(true);
  displayDirty = false;
}

/** @brief Advances selection to the next known camera, including offline cameras. */
void selectNextCamera() {
  const int8_t next = remote.nextKnownCamera(selectedCameraSlot);
  if (next >= 0) {
    selectedCameraSlot = next;
    displayDirty = true;
  }
}

/** @brief Cancels an armed forget operation and restores the normal button labels. */
void cancelForgetSequence(const char* reason) {
  forgetConfirmationPending = false;
  forgetConfirmationSlot = -1;
  displayDirty = true;
  Serial.printf("GoProRemote: forget cancelled (%s)\n", reason);
}

/** @brief Arms forgetting the selected powered-off camera and displays confirmation labels. */
void armForgetSequence() {
  if (selectedCameraSlot < 0 ||
      !remote.cameraKnownAt(static_cast<uint8_t>(selectedCameraSlot))) {
    Serial.println("GoProRemote: no remembered camera selected to forget");
    return;
  }
  const gopro::CameraInfo* camera =
      remote.cameraAt(static_cast<uint8_t>(selectedCameraSlot));
  if (camera != nullptr && !camera->powerOffRequested) {
    Serial.println("GoProRemote: request power-off before forgetting the selected camera");
    return;
  }

  forgetConfirmationPending = true;
  forgetConfirmationSlot = selectedCameraSlot;
  forgetConfirmationStartedAt = millis();
  displayDirty = true;
  Serial.println("GoProRemote: press C to forget; press A or B to cancel (10 seconds)");
}

/** @brief Confirms the armed forget operation and selects another remembered camera. */
void confirmForgetSequence() {
  const int8_t slot = forgetConfirmationSlot;
  forgetConfirmationPending = false;
  forgetConfirmationSlot = -1;

  if (slot < 0 || !remote.forgetCamera(slot)) {
    Serial.println("GoProRemote: forget operation failed");
    displayDirty = true;
    return;
  }

  if (selectedCameraSlot == slot) {
    selectedCameraSlot = -1;
    selectNextCamera();
  }
  displayDirty = true;
}

/** @brief Handles mode, shutter, and camera-selection button clicks. */
void handleButtons() {
  if (forgetConfirmationPending) {
    if (M5.BtnA.wasClicked() || M5.BtnA.wasHold() ||
        M5.BtnB.wasClicked() || M5.BtnB.wasHold()) {
      cancelForgetSequence("A/B pressed");
      return;
    }
    if (M5.BtnC.wasClicked()) {
      confirmForgetSequence();
    }
    return;
  }

  if (M5.BtnC.wasHold()) {
    armForgetSequence();
    return;
  }

  if (M5.BtnA.wasHold()) {
    remote.togglePower(selectedCameraSlot);
  } else if (M5.BtnA.wasClicked()) {
    const gopro::CameraInfo* camera =
        selectedCameraSlot >= 0 ? remote.cameraAt(selectedCameraSlot) : nullptr;
    if (camera != nullptr) {
      const uint8_t current =
          camera->mode == gopro::CameraMode::Unknown
              ? static_cast<uint8_t>(gopro::CameraMode::Timelapse)
              : static_cast<uint8_t>(camera->mode);
      const auto nextMode =
          static_cast<gopro::CameraMode>((current + 1) % 4);
      remote.setMode(selectedCameraSlot, nextMode);
    }
  }

  if (M5.BtnB.wasClicked()) {
    remote.toggleShutter(selectedCameraSlot);
  }

  if (M5.BtnC.wasClicked()) {
    selectNextCamera();
  }
}

}  // namespace

/** @brief Initializes the M5Stack UI and starts the GoPro remote service. */
void setup() {
  Serial.begin(115200);
  M5.begin();
  if (M5.Display.width() < M5.Display.height()) {
    M5.Display.setRotation(M5.Display.getRotation() ^ 1);
  }
  M5.Display.fillScreen(TFT_BLACK);

  if (!remote.begin()) {
    Serial.println("Remote startup failed; check the display and serial log");
  }
  Serial.printf("Pair the GoPro with access point %s\n", remote.accessPointName());
  drawScreen();
}

/** @brief Polls buttons and services networking and display updates. */
void loop() {
  M5.update();
#if M5_GOPRO_RC_ENABLE_SCREEN_CAPTURE
  screenshotCapture.handleScreenshotRequest(M5.Display);
#endif
  const uint8_t previousCameraCount = remote.knownCameraCount();
  const uint8_t previousCameraPosition = selectedCameraPosition();
  remote.update();
  if (remote.knownCameraCount() != previousCameraCount ||
      selectedCameraPosition() != previousCameraPosition) {
    displayDirty = true;
  }

  if (forgetConfirmationPending &&
      millis() - forgetConfirmationStartedAt >= kForgetConfirmationTimeoutMs) {
    cancelForgetSequence("confirmation timed out");
  }

  if (selectedCameraSlot >= 0 &&
      !remote.cameraKnownAt(static_cast<uint8_t>(selectedCameraSlot))) {
    selectedCameraSlot = -1;
    selectNextCamera();
    displayDirty = true;
  }
  if (selectedCameraSlot < 0 && remote.knownCameraCount() > 0) {
    selectNextCamera();
  }

  handleButtons();

  if (displayDirty) {
    drawScreen();
  } else {
    const gopro::CameraInfo* camera =
        selectedCameraSlot >= 0 ? remote.cameraAt(selectedCameraSlot) : nullptr;
    drawRemoteLcd(camera);
  }
  drawM5BatteryStatus();
  drawRecordingIndicator();
  delay(1);
}
