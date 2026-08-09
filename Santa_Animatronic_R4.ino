#include <Arduino.h>
#include <WiFiS3.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <EEPROM.h>
#include <malloc.h>
#include "Arduino_LED_Matrix.h"
#include "bsp_api.h"

// UNO R4 Hardware Watchdog
#include <WDT.h>

// Define ServoEasing settings prior to library header inclusion
#define ENABLE_EASE_QUADRATIC
#include <ServoEasing.hpp>

// ============================================================================
// SYSTEM CONSTANTS & HARDWARE PINOUTS
// ============================================================================
#define FIRMWARE_VERSION "3.0.0-R4-PROD"
#define BUILD_DATE __DATE__ " " __TIME__

constexpr uint8_t PIN_SERVO_WAVE = 9;
constexpr uint8_t PIN_SERVO_ROPE = 10;
constexpr uint8_t PIN_SERVO_HEAD = 11;

constexpr uint8_t PIN_CURRENT_WAVE = A0;
constexpr uint8_t PIN_CURRENT_ROPE = A1;
constexpr uint8_t PIN_CURRENT_HEAD = A2;

constexpr uint8_t PIN_DFPLAYER_BUSY = 4;
#define DFPLAYER_SERIAL Serial1

constexpr uint32_t EEPROM_MAGIC = 0x53414E54; // "SANT"
constexpr uint16_t EEPROM_PRIMARY_ADDR = 0;
constexpr uint16_t EEPROM_BACKUP_ADDR = 512;

const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";

enum Axis { AXIS_WAVE = 0, AXIS_ROPE = 1, AXIS_HEAD = 2 };
enum class SystemState { STARTUP = 0, RUNNING = 1, IDLE = 2, RECOVERY = 3, OTA_UPDATE = 4, EMERGENCY_STOP = 5 };
enum class OperationMode { CHRISTMAS_SHOW = 0, DEMO = 1, SILENT = 2, MAINTENANCE = 3, RANDOM_PERSONALITY = 4 };

// ============================================================================
// CRC32 CALCULATOR ENGINE
// ============================================================================
uint32_t calculateCRC32(const uint8_t *data, size_t length) {
  uint32_t crc = 0xFFFFFFFF;
  while (length--) {
    crc ^= *data++;
    for (uint8_t i = 0; i < 8; i++) {
      if (crc & 1) crc = (crc >> 1) ^ 0xEDB88320;
      else crc >>= 1;
    }
  }
  return ~crc;
}

// ============================================================================
// DIAGNOSTICS & SYSTEM METRICS
// ============================================================================
struct EventLog {
  uint16_t waveStalls = 0;
  uint16_t ropeStalls = 0;
  uint16_t headStalls = 0;
  uint16_t otaUpdates = 0;
  uint16_t eepromWrites = 0;
  uint16_t wifiReconnects = 0;
  uint16_t audioErrors = 0;
  uint16_t queueOverflows = 0;
  char lastResetCause[32] = "Power On";
  uint32_t lastResetTimestamp = 0;
};

struct SystemMetrics {
  uint32_t loopCount = 0;
  uint32_t lastLoopStatCheck = 0;
  uint32_t currentFps = 0;
  float maxAmps[3] = {0.0f, 0.0f, 0.0f};
  float avgAmps[3] = {0.0f, 0.0f, 0.0f};
  uint32_t currentSampleCount = 0;
};

SystemMetrics gMetrics;

uint32_t getFreeRAM() {
  struct mallinfo mi = mallinfo();
  return mi.fordblks;
}

// ============================================================================
// CONFIGURATION STRUCTURES
// ============================================================================
struct ServoAxisConfig {
  int minUs = 544;
  int maxUs = 2400;
  int centerOffsetUs = 0;

  float homeAngle = 90.0f;
  float maxActiveAngle = 160.0f;
  float minActiveAngle = 20.0f;

  int getAdjustedMicroseconds(float rawAngle) const {
    float constrainedAngle = constrain(rawAngle, minActiveAngle, maxActiveAngle);
    int baseUs = map((long)constrainedAngle, 0, 180, minUs, maxUs);
    return constrain(baseUs + centerOffsetUs, minUs, maxUs);
  }
};

struct CurrentMonitorConfig {
  float filterCoef = 0.15f;              // EMA alpha filter
  float sensitivityVoltsPerAmp = 0.100f; // 100mV/A for ACS712 20A
  float stallThresholdAmps = 2.2f;        // Per-servo stall trip threshold in Amps
  float recoveryReverseAngle = 20.0f;     // Recovery angle backing off obstacle
  uint32_t pauseDurationMs = 1500;       // Recovery delay before resuming motion
  float zeroOffsetVolts = 2.500f;        // Mid-supply VCC/2 offset
};

struct EEPROMData {
  uint32_t magic = EEPROM_MAGIC;
  
  ServoAxisConfig waveCal;
  ServoAxisConfig ropeCal;
  ServoAxisConfig headCal;
  CurrentMonitorConfig currentCfg;
  
  bool continuousShow = true;
  uint8_t volume = 25;
  uint8_t language = 0;
  uint8_t mode = 0; // OperationMode cast to byte
  EventLog log;

  uint32_t crc32 = 0;
};

// ============================================================================
// PRIORITY MOTION QUEUE WITH TIMESTAMPING
// ============================================================================
#define QUEUE_SIZE 24

struct MotionCommand {
  uint8_t priority = 0;
  float waveAngle = 90.0f;
  float ropeAngle = 90.0f;
  float headAngle = 90.0f;
  uint16_t durationMs = 1000;
  uint16_t holdTimeMs = 200;
  uint8_t callbackId = 0;
  uint32_t enqueuedAt = 0;
};

class PriorityMotionQueue {
private:
  MotionCommand queue[QUEUE_SIZE];
  uint8_t count = 0;

  bool isDuplicate(const MotionCommand& cmd) const {
    if (count == 0) return false;
    const MotionCommand& tail = queue[count - 1];
    return (abs(tail.waveAngle - cmd.waveAngle) < 1.0f &&
            abs(tail.ropeAngle - cmd.ropeAngle) < 1.0f &&
            abs(tail.headAngle - cmd.headAngle) < 1.0f &&
            tail.priority == cmd.priority);
  }

public:
  bool enqueue(MotionCommand cmd) {
    if (count >= QUEUE_SIZE) {
      gMetrics.currentSampleCount++;
      return false;
    }
    if (isDuplicate(cmd)) return false;

    cmd.enqueuedAt = millis();

    int i = count - 1;
    while (i >= 0 && queue[i].priority < cmd.priority) {
      queue[i + 1] = queue[i];
      i--;
    }
    queue[i + 1] = cmd;
    count++;
    return true;
  }

  bool dequeue(MotionCommand &cmd) {
    if (count == 0) return false;
    cmd = queue[0];
    for (int i = 0; i < count - 1; i++) {
      queue[i] = queue[i + 1];
    }
    count--;
    return true;
  }

  void clear() { count = 0; }
  uint8_t size() const { return count; }
  
  const MotionCommand* getQueueArray() const { return queue; }
};

// ============================================================================
// AUDIO ENGINE (NON-BLOCKING WITH FADE & BUSY TIMEOUT DIAGNOSTICS)
// ============================================================================
enum AudioTrack {
  TRACK_STARTUP = 1,
  TRACK_HO_HO_HO = 2,
  TRACK_MERRY_CHRISTMAS = 3,
  TRACK_WELCOME = 4,
  TRACK_GOODBYE = 5
};

class AudioEngine {
private:
  uint8_t currentVolume = 25;
  uint8_t targetVolume = 25;
  uint32_t lastFadeStepMs = 0;
  bool isMuted = false;
  uint32_t trackStartMs = 0;
  bool isTrackActive = false;

  void sendCommand(uint8_t cmd, uint16_t param) {
    uint8_t frame[10] = {
      0x7E, 0xFF, 0x06, cmd, 0x00,
      (uint8_t)(param >> 8), (uint8_t)(param & 0xFF),
      0x00, 0x00, 0xEF
    };
    uint16_t checksum = 0;
    for (int i = 1; i < 7; i++) checksum += frame[i];
    checksum = -checksum;
    frame[7] = (uint8_t)(checksum >> 8);
    frame[8] = (uint8_t)(checksum & 0xFF);

    DFPLAYER_SERIAL.write(frame, 10);
  }

public:
  void begin(uint8_t initialVolume) {
    pinMode(PIN_DFPLAYER_BUSY, INPUT_PULLUP);
    DFPLAYER_SERIAL.begin(9600);
    delay(100);
    setVolume(initialVolume);
  }

  void setVolume(uint8_t vol) {
    targetVolume = constrain(vol, (uint8_t)0, (uint8_t)30);
    if (!isMuted) {
      currentVolume = targetVolume;
      sendCommand(0x06, currentVolume);
    }
  }

  void setMute(bool mute) {
    isMuted = mute;
    if (isMuted) {
      sendCommand(0x06, 0);
    } else {
      sendCommand(0x06, currentVolume);
    }
  }

  uint8_t getVolume() const { return targetVolume; }
  bool getMute() const { return isMuted; }

  void playTrack(AudioTrack track) {
    if (isMuted) return;
    sendCommand(0x03, (uint16_t)track);
    trackStartMs = millis();
    isTrackActive = true;
  }

  void stop() {
    sendCommand(0x16, 0);
    isTrackActive = false;
  }

  bool isPlaying() const {
    return (digitalRead(PIN_DFPLAYER_BUSY) == LOW);
  }

  void update(EventLog& log) {
    uint32_t now = millis();

    if (isTrackActive && isPlaying() && (now - trackStartMs > 30000)) {
      log.audioErrors++;
      isTrackActive = false;
      stop();
    }

    if (!isPlaying()) {
      isTrackActive = false;
    }

    if (currentVolume != targetVolume && !isMuted && (now - lastFadeStepMs >= 50)) {
      lastFadeStepMs = now;
      if (currentVolume < targetVolume) currentVolume++;
      else currentVolume--;
      sendCommand(0x06, currentVolume);
    }
  }
};

// ============================================================================
// LED MATRIX CONTROLLER (STATE MACHINE ANIMATION ENGINE)
// ============================================================================
enum class LEDPattern { 
  BOOT, HAPPY, BLINK, TALKING, SLEEPING, CHRISTMAS, STALL, OTA, 
  WIFI_CONNECTING, RECOVERY, EMERGENCY_STOP, IDLE, SHUTDOWN, SHOW_RUNNING 
};

class LEDMatrixController {
private:
  ArduinoLEDMatrix matrix;
  LEDPattern currentPattern = LEDPattern::BOOT;
  uint32_t lastAnimationTick = 0;
  uint8_t animFrame = 0;

  const uint32_t frameBoot[3]      = { 0x00018018, 0x00018018, 0x00018018 };
  const uint32_t frameHappy[3]     = { 0x00024024, 0x00000000, 0x02418000 };
  const uint32_t frameBlink[3]     = { 0x00000000, 0x0007e000, 0x00000000 };
  const uint32_t frameTalking1[3]  = { 0x00024024, 0x00018000, 0x02418000 };
  const uint32_t frameTalking2[3]  = { 0x00024024, 0x0003c000, 0x02424000 };
  const uint32_t frameSleeping[3]  = { 0x0001c00e, 0x00008000, 0x01c00000 };
  const uint32_t frameChristmas[3] = { 0x0001803c, 0x0007e0ff, 0x00018000 };
  const uint32_t frameStall[3]     = { 0x00018018, 0x00018018, 0x00000180 };
  const uint32_t frameWiFi1[3]     = { 0x00000000, 0x00018000, 0x00000000 };
  const uint32_t frameWiFi2[3]     = { 0x0003c000, 0x00018000, 0x00000000 };
  const uint32_t frameWiFi3[3]     = { 0x0007e000, 0x0003c000, 0x00018000 };
  const uint32_t frameOTA1[3]      = { 0x00018018, 0x00018000, 0x00018000 };
  const uint32_t frameOTA2[3]      = { 0x00018018, 0x0003c000, 0x00018000 };
  const uint32_t frameOTA3[3]      = { 0x00018018, 0x0007e000, 0x00018000 };
  const uint32_t frameRecov1[3]    = { 0x02108421, 0x08421084, 0x21084210 };
  const uint32_t frameRecov2[3]    = { 0x04210842, 0x10842108, 0x42108421 };
  const uint32_t frameEStop[3]     = { 0x08104208, 0x10420810, 0x42081042 };

  enum class BlinkState { IDLE, BLINKING };
  BlinkState blinkState = BlinkState::IDLE;
  uint32_t lastBlinkTimer = 0;

public:
  void begin() {
    matrix.begin();
    setPattern(LEDPattern::BOOT);
  }

  void setPattern(LEDPattern pattern) {
    if (currentPattern == pattern && pattern != LEDPattern::WIFI_CONNECTING && 
        pattern != LEDPattern::RECOVERY && pattern != LEDPattern::OTA && pattern != LEDPattern::EMERGENCY_STOP) return;
    currentPattern = pattern;
    animFrame = 0;
    blinkState = BlinkState::IDLE;
    
    switch (pattern) {
      case LEDPattern::BOOT: matrix.loadFrame(frameBoot); break;
      case LEDPattern::HAPPY: matrix.loadFrame(frameHappy); break;
      case LEDPattern::BLINK: matrix.loadFrame(frameBlink); break;
      case LEDPattern::SLEEPING: matrix.loadFrame(frameSleeping); break;
      case LEDPattern::CHRISTMAS: matrix.loadFrame(frameChristmas); break;
      case LEDPattern::STALL: matrix.loadFrame(frameStall); break;
      case LEDPattern::WIFI_CONNECTING: matrix.loadFrame(frameWiFi1); break;
      case LEDPattern::OTA: matrix.loadFrame(frameOTA1); break;
      case LEDPattern::RECOVERY: matrix.loadFrame(frameRecov1); break;
      case LEDPattern::EMERGENCY_STOP: matrix.loadFrame(frameEStop); break;
      default: matrix.loadFrame(frameHappy); break;
    }
  }

  LEDPattern getCurrentPattern() const { return currentPattern; }

  void update() {
    uint32_t now = millis();

    if (currentPattern == LEDPattern::HAPPY) {
      if (blinkState == BlinkState::IDLE) {
        if (now - lastBlinkTimer >= 4000) {
          blinkState = BlinkState::BLINKING;
          lastBlinkTimer = now;
          matrix.loadFrame(frameBlink);
        }
      } else if (blinkState == BlinkState::BLINKING) {
        if (now - lastBlinkTimer >= 200) {
          blinkState = BlinkState::IDLE;
          lastBlinkTimer = now;
          matrix.loadFrame(frameHappy);
        }
      }
    } 
    else if (currentPattern == LEDPattern::WIFI_CONNECTING && now - lastAnimationTick > 250) {
      lastAnimationTick = now;
      animFrame = (animFrame + 1) % 3;
      if (animFrame == 0) matrix.loadFrame(frameWiFi1);
      else if (animFrame == 1) matrix.loadFrame(frameWiFi2);
      else matrix.loadFrame(frameWiFi3);
    } 
    else if (currentPattern == LEDPattern::OTA && now - lastAnimationTick > 200) {
      lastAnimationTick = now;
      animFrame = (animFrame + 1) % 3;
      if (animFrame == 0) matrix.loadFrame(frameOTA1);
      else if (animFrame == 1) matrix.loadFrame(frameOTA2);
      else matrix.loadFrame(frameOTA3);
    } 
    else if (currentPattern == LEDPattern::RECOVERY && now - lastAnimationTick > 150) {
      lastAnimationTick = now;
      animFrame = !animFrame;
      matrix.loadFrame(animFrame ? frameRecov1 : frameRecov2);
    } 
    else if (currentPattern == LEDPattern::TALKING && now - lastAnimationTick > 150) {
      lastAnimationTick = now;
      animFrame = !animFrame;
      matrix.loadFrame(animFrame ? frameTalking1 : frameTalking2);
    }
    else if (currentPattern == LEDPattern::EMERGENCY_STOP && now - lastAnimationTick > 100) {
      lastAnimationTick = now;
      animFrame = !animFrame;
      matrix.loadFrame(animFrame ? frameEStop : frameStall);
    }
  }
};

// ============================================================================
// MOTION ENGINE
// ============================================================================
enum class MotionState { IDLE, MOVING, HOLDING };

struct AxisState {
  float targetAngle = 90.0f;
  float currentAngle = 90.0f;
  bool isStalled = false;
  uint32_t recoveryStartMs = 0;
};

class MotionEngine {
private:
  ServoEasing servoWave;
  ServoEasing servoRope;
  ServoEasing servoHead;

  MotionState state = MotionState::IDLE;
  MotionCommand currentCmd;
  uint32_t holdStartMs = 0;
  uint8_t lastCompletedCallbackId = 0;

  AxisState axisStates[3];

public:
  PriorityMotionQueue queue;
  ServoAxisConfig waveCal;
  ServoAxisConfig ropeCal;
  ServoAxisConfig headCal;

  void begin(const ServoAxisConfig& w, const ServoAxisConfig& r, const ServoAxisConfig& h) {
    waveCal = w;
    ropeCal = r;
    headCal = h;

    servoWave.attach(PIN_SERVO_WAVE, waveCal.getAdjustedMicroseconds(waveCal.homeAngle));
    servoRope.attach(PIN_SERVO_ROPE, ropeCal.getAdjustedMicroseconds(ropeCal.homeAngle));
    servoHead.attach(PIN_SERVO_HEAD, headCal.getAdjustedMicroseconds(headCal.homeAngle));

    servoWave.setEasingType(EASE_QUADRATIC_IN_OUT);
    servoRope.setEasingType(EASE_QUADRATIC_IN_OUT);
    servoHead.setEasingType(EASE_QUADRATIC_IN_OUT);
  }

  bool isIdle() const { return state == MotionState::IDLE && queue.size() == 0; }
  uint8_t getLastCallbackId() const { return lastCompletedCallbackId; }

  float getAxisAngle(Axis axis) {
    if (axis == AXIS_WAVE) return servoWave.getCurrentAngle();
    if (axis == AXIS_ROPE) return servoRope.getCurrentAngle();
    return servoHead.getCurrentAngle();
  }

  bool isAxisStalled(Axis axis) const {
    return axisStates[axis].isStalled;
  }

  void stopAll() {
    queue.clear();
    servoWave.stop();
    servoRope.stop();
    servoHead.stop();
    state = MotionState::IDLE;
  }

  void moveAxisDirect(Axis axis, float angle) {
    if (axis == AXIS_WAVE) servoWave.write(waveCal.getAdjustedMicroseconds(angle));
    else if (axis == AXIS_ROPE) servoRope.write(ropeCal.getAdjustedMicroseconds(angle));
    else if (axis == AXIS_HEAD) servoHead.write(headCal.getAdjustedMicroseconds(angle));
  }

  void triggerAxisJamRecovery(Axis axis, float reverseShift) {
    if (axisStates[axis].isStalled) return;

    axisStates[axis].isStalled = true;
    axisStates[axis].recoveryStartMs = millis();

    float currAngle = getAxisAngle(axis);
    float safeAngle = constrain(currAngle - reverseShift, 0.0f, 180.0f);

    if (axis == AXIS_WAVE) {
      servoWave.startEaseToD(waveCal.getAdjustedMicroseconds(safeAngle), 300);
    } else if (axis == AXIS_ROPE) {
      servoRope.startEaseToD(ropeCal.getAdjustedMicroseconds(safeAngle), 300);
    } else if (axis == AXIS_HEAD) {
      servoHead.startEaseToD(headCal.getAdjustedMicroseconds(safeAngle), 300);
    }
  }

  void resetAxisStallLatch(Axis axis) {
    axisStates[axis].isStalled = false;
  }

  void update(uint32_t recoveryPauseMs) {
    // FIX 1: Use global updateAllServos() function provided by ServoEasing library
    updateAllServos();

    uint32_t now = millis();

    axisStates[AXIS_WAVE].currentAngle = servoWave.getCurrentAngle();
    axisStates[AXIS_ROPE].currentAngle = servoRope.getCurrentAngle();
    axisStates[AXIS_HEAD].currentAngle = servoHead.getCurrentAngle();

    for (int i = 0; i < 3; i++) {
      if (axisStates[i].isStalled && (now - axisStates[i].recoveryStartMs >= recoveryPauseMs)) {
        axisStates[i].isStalled = false;
        
        if (i == AXIS_WAVE) {
          servoWave.startEaseToD(waveCal.getAdjustedMicroseconds(axisStates[AXIS_WAVE].targetAngle), 800);
        } else if (i == AXIS_ROPE) {
          servoRope.startEaseToD(ropeCal.getAdjustedMicroseconds(axisStates[AXIS_ROPE].targetAngle), 800);
        } else if (i == AXIS_HEAD) {
          servoHead.startEaseToD(headCal.getAdjustedMicroseconds(axisStates[AXIS_HEAD].targetAngle), 800);
        }
      }
    }

    if (state == MotionState::IDLE) {
      if (queue.dequeue(currentCmd)) {
        axisStates[AXIS_WAVE].targetAngle = currentCmd.waveAngle;
        axisStates[AXIS_ROPE].targetAngle = currentCmd.ropeAngle;
        axisStates[AXIS_HEAD].targetAngle = currentCmd.headAngle;

        servoWave.startEaseToD(waveCal.getAdjustedMicroseconds(currentCmd.waveAngle), currentCmd.durationMs);
        servoRope.startEaseToD(ropeCal.getAdjustedMicroseconds(currentCmd.ropeAngle), currentCmd.durationMs);
        servoHead.startEaseToD(headCal.getAdjustedMicroseconds(currentCmd.headAngle), currentCmd.durationMs);

        state = MotionState::MOVING;
      }
    } else if (state == MotionState::MOVING) {
      if (!servoWave.isMoving() && !servoRope.isMoving() && !servoHead.isMoving()) {
        state = MotionState::HOLDING;
        holdStartMs = now;
      }
    } else if (state == MotionState::HOLDING) {
      if (now - holdStartMs >= currentCmd.holdTimeMs) {
        lastCompletedCallbackId = currentCmd.callbackId;
        state = MotionState::IDLE;
      }
    }
  }
};

// ============================================================================
// CURRENT MONITOR & LATCHING STALL DETECTOR
// ============================================================================
class CurrentMonitor {
private:
  float filteredCurrents[3] = {0.0f, 0.0f, 0.0f};

public:
  CurrentMonitorConfig cfg;

  void begin(const CurrentMonitorConfig& config) {
    cfg = config;
    analogReadResolution(12);
    pinMode(PIN_CURRENT_WAVE, INPUT);
    pinMode(PIN_CURRENT_ROPE, INPUT);
    pinMode(PIN_CURRENT_HEAD, INPUT);
  }

  float getCurrentAmps(Axis axis) const {
    return filteredCurrents[axis];
  }

  void update(MotionEngine& motionEngine, EventLog& log, void (*onStallCb)()) {
    uint8_t pins[3] = {PIN_CURRENT_WAVE, PIN_CURRENT_ROPE, PIN_CURRENT_HEAD};

    for (int i = 0; i < 3; i++) {
      int rawAdc = analogRead(pins[i]);
      float volts = (rawAdc * 5.0f) / 4095.0f;
      float rawAmps = abs(volts - cfg.zeroOffsetVolts) / cfg.sensitivityVoltsPerAmp;

      filteredCurrents[i] = (cfg.filterCoef * rawAmps) + ((1.0f - cfg.filterCoef) * filteredCurrents[i]);

      if (filteredCurrents[i] > gMetrics.maxAmps[i]) gMetrics.maxAmps[i] = filteredCurrents[i];
      gMetrics.avgAmps[i] = (gMetrics.avgAmps[i] * 0.99f) + (filteredCurrents[i] * 0.01f);

      if (filteredCurrents[i] >= cfg.stallThresholdAmps) {
        if (!motionEngine.isAxisStalled((Axis)i)) {
          motionEngine.triggerAxisJamRecovery((Axis)i, cfg.recoveryReverseAngle);
          
          if (i == AXIS_WAVE) log.waveStalls++;
          else if (i == AXIS_ROPE) log.ropeStalls++;
          else if (i == AXIS_HEAD) log.headStalls++;
          
          if (onStallCb) onStallCb();
        }
      }
    }
  }
};

// ============================================================================
// SHOW MANAGER STATE MACHINE
// ============================================================================
enum class ShowState { IDLE, START, WELCOME, WAVE_HO_HO, MERRY_CHRISTMAS, ROPE_PULL, HEAD_LEFT, HEAD_CENTER, HEAD_RIGHT, RETURN_HOME, RANDOM_IDLE, WAIT };

class ShowManager {
private:
  ShowState state = ShowState::IDLE;
  uint32_t stateTimer = 0;

public:
  bool enabled = true;
  OperationMode currentMode = OperationMode::CHRISTMAS_SHOW;

  void startShow() {
    state = ShowState::START;
    stateTimer = millis();
  }

  void stopShow() {
    state = ShowState::IDLE;
  }

  void update(MotionEngine& motion, AudioEngine& audio, LEDMatrixController& led) {
    if (!enabled || currentMode == OperationMode::MAINTENANCE) {
      state = ShowState::IDLE;
      return;
    }

    uint32_t now = millis();

    switch (state) {
      case ShowState::IDLE:
        if (enabled) startShow();
        break;

      case ShowState::START:
        if (currentMode != OperationMode::SILENT) {
          audio.playTrack(TRACK_WELCOME);
        }
        led.setPattern(LEDPattern::TALKING);
        motion.queue.enqueue({1, 90.0f, 90.0f, 110.0f, 1200, 300, 1});
        state = ShowState::WELCOME;
        stateTimer = now;
        break;

      case ShowState::WELCOME:
        if ((!audio.isPlaying() || currentMode == OperationMode::SILENT) && motion.isIdle()) {
          if (currentMode != OperationMode::SILENT) audio.playTrack(TRACK_HO_HO_HO);
          led.setPattern(LEDPattern::CHRISTMAS);
          motion.queue.enqueue({1, 150.0f, 90.0f, 90.0f, 800, 200, 2});
          motion.queue.enqueue({1, 30.0f, 90.0f, 90.0f, 800, 200, 3});
          motion.queue.enqueue({1, 150.0f, 90.0f, 90.0f, 800, 200, 4});
          state = ShowState::WAVE_HO_HO;
        }
        break;

      case ShowState::WAVE_HO_HO:
        if ((!audio.isPlaying() || currentMode == OperationMode::SILENT) && motion.isIdle()) {
          if (currentMode != OperationMode::SILENT) audio.playTrack(TRACK_MERRY_CHRISTMAS);
          led.setPattern(LEDPattern::TALKING);
          motion.queue.enqueue({1, 90.0f, 90.0f, 90.0f, 1000, 200, 5});
          state = ShowState::MERRY_CHRISTMAS;
        }
        break;

      case ShowState::MERRY_CHRISTMAS:
        if ((!audio.isPlaying() || currentMode == OperationMode::SILENT) && motion.isIdle()) {
          motion.queue.enqueue({1, 90.0f, 160.0f, 90.0f, 1200, 300, 6});
          state = ShowState::ROPE_PULL;
        }
        break;

      case ShowState::ROPE_PULL:
        if (motion.isIdle()) {
          motion.queue.enqueue({1, 90.0f, 90.0f, 30.0f, 800, 200, 7});
          state = ShowState::HEAD_LEFT;
        }
        break;

      case ShowState::HEAD_LEFT:
        if (motion.isIdle()) {
          motion.queue.enqueue({1, 90.0f, 90.0f, 90.0f, 800, 200, 8});
          state = ShowState::HEAD_CENTER;
        }
        break;

      case ShowState::HEAD_CENTER:
        if (motion.isIdle()) {
          motion.queue.enqueue({1, 90.0f, 90.0f, 150.0f, 800, 200, 9});
          state = ShowState::HEAD_RIGHT;
        }
        break;

      case ShowState::HEAD_RIGHT:
        if (motion.isIdle()) {
          motion.queue.enqueue({1, 90.0f, 90.0f, 90.0f, 1000, 300, 10});
          state = ShowState::RETURN_HOME;
        }
        break;

      case ShowState::RETURN_HOME:
        if (motion.isIdle()) {
          if (currentMode == OperationMode::RANDOM_PERSONALITY) {
            float rndWave = random(40, 140);
            float rndHead = random(40, 140);
            motion.queue.enqueue({1, rndWave, 90.0f, rndHead, 1000, 200, 11});
            state = ShowState::RANDOM_IDLE;
          } else {
            stateTimer = now;
            state = ShowState::WAIT;
          }
        }
        break;

      case ShowState::RANDOM_IDLE:
        if (motion.isIdle()) {
          stateTimer = now;
          state = ShowState::WAIT;
        }
        break;

      case ShowState::WAIT:
        if (now - stateTimer >= 5000) {
          state = ShowState::START;
        }
        break;
    }
  }
};

// ============================================================================
// NON-BLOCKING NTP STATE MACHINE
// ============================================================================
class NonBlockingNTP {
private:
  WiFiUDP udp;
  uint32_t lastSyncAttempt = 0;
  uint32_t requestTimestamp = 0;
  bool waitingResponse = false;
  byte packetBuffer[48];

public:
  void begin() { udp.begin(2390); }

  void update() {
    uint32_t now = millis();
    if (!waitingResponse && (now - lastSyncAttempt >= 3600000 || lastSyncAttempt == 0)) {
      if (WiFi.status() == WL_CONNECTED) {
        memset(packetBuffer, 0, 48);
        packetBuffer[0] = 0b11100011;
        udp.beginPacket("pool.ntp.org", 123);
        udp.write(packetBuffer, 48);
        udp.endPacket();
        requestTimestamp = now;
        waitingResponse = true;
      }
    } else if (waitingResponse) {
      if (udp.parsePacket()) {
        udp.read(packetBuffer, 48);
        waitingResponse = false;
        lastSyncAttempt = now;
      } else if (now - requestTimestamp > 1500) {
        waitingResponse = false;
        lastSyncAttempt = now - 3300000;
      }
    }
  }
};

// ============================================================================
// GLOBAL SYSTEM INSTANCES & FORWARD DECLARATIONS
// ============================================================================
EEPROMData eepromData;
AudioEngine audioEngine;
LEDMatrixController ledMatrix;
NonBlockingNTP ntp;
MotionEngine motionEngine;
CurrentMonitor currentMonitor;
ShowManager showManager;
WiFiServer webServer(80);

SystemState systemState = SystemState::STARTUP;

uint16_t pendingEEPROMEvents = 0;
uint32_t lastEEPROMSaveMs = 0;

void saveEEPROMWithCRC();
void loadEEPROMWithBackup();
void setupOTA();

// ============================================================================
// NON-BLOCKING WIFI MANAGER
// ============================================================================
enum class WiFiState { DISCONNECTED, CONNECTING, CONNECTED, RECONNECT_DELAY };

class WiFiManager {
private:
  WiFiState state = WiFiState::DISCONNECTED;
  uint32_t stateTimer = 0;
  bool servicesInitialized = false;

public:
  void update(LEDMatrixController& led, NonBlockingNTP& ntpRef, EventLog& log) {
    uint32_t now = millis();

    switch (state) {
      case WiFiState::DISCONNECTED:
        WiFi.begin(WIFI_SSID, WIFI_PASS);
        stateTimer = now;
        state = WiFiState::CONNECTING;
        led.setPattern(LEDPattern::WIFI_CONNECTING);
        break;

      case WiFiState::CONNECTING:
        if (WiFi.status() == WL_CONNECTED) {
          state = WiFiState::CONNECTED;
          
          if (!servicesInitialized) {
            webServer.begin();
            setupOTA();
            ntpRef.begin();
            servicesInitialized = true;
          }
          
          led.setPattern(LEDPattern::HAPPY);
        } else if (now - stateTimer >= 10000) {
          WiFi.disconnect();
          stateTimer = now;
          state = WiFiState::RECONNECT_DELAY;
          led.setPattern(LEDPattern::HAPPY);
        }
        break;

      case WiFiState::CONNECTED:
        if (WiFi.status() != WL_CONNECTED) {
          stateTimer = now;
          state = WiFiState::RECONNECT_DELAY;
          log.wifiReconnects++;
          led.setPattern(LEDPattern::WIFI_CONNECTING);
        }
        break;

      case WiFiState::RECONNECT_DELAY:
        if (now - stateTimer >= 30000) {
          state = WiFiState::DISCONNECTED;
        }
        break;
    }
  }

  bool isConnected() const { return state == WiFiState::CONNECTED; }
};

WiFiManager wifiManager;

// ============================================================================
// RENESAS RA4M1 WATCHDOG & RESET DIAGNOSTICS
// ============================================================================
void initWatchdogAndDetectResetReason() {
  uint16_t rstsr0 = R_SYSTEM->RSTSR0;

  if (rstsr0 & 0x0001) {
    strncpy(eepromData.log.lastResetCause, "Power On", 31);
  } else if (rstsr0 & 0x0002) {
    strncpy(eepromData.log.lastResetCause, "Brown Out", 31);
  } else if (rstsr0 & 0x0800) {
    strncpy(eepromData.log.lastResetCause, "Watchdog Reset", 31);
  } else if (rstsr0 & 0x0010) {
    strncpy(eepromData.log.lastResetCause, "Software Reset", 31);
  } else {
    strncpy(eepromData.log.lastResetCause, "Unknown", 31);
  }

  eepromData.log.lastResetTimestamp = millis();
  R_SYSTEM->RSTSR0 = 0x0000;

  WDT.begin(2000);
}

void refreshWatchdog() {
  WDT.refresh();
}

// ============================================================================
// EEPROM DUAL-COPY ENGINE WITH CRC32
// ============================================================================
void saveEEPROMWithCRC() {
  eepromData.log.eepromWrites++;
  eepromData.crc32 = calculateCRC32((uint8_t*)&eepromData, sizeof(EEPROMData) - sizeof(uint32_t));
  
  EEPROM.put(EEPROM_PRIMARY_ADDR, eepromData);
  EEPROM.put(EEPROM_BACKUP_ADDR, eepromData);
}

void loadEEPROMWithBackup() {
  EEPROMData primaryData, backupData;
  EEPROM.get(EEPROM_PRIMARY_ADDR, primaryData);
  EEPROM.get(EEPROM_BACKUP_ADDR, backupData);

  uint32_t primaryCrc = calculateCRC32((uint8_t*)&primaryData, sizeof(EEPROMData) - sizeof(uint32_t));
  uint32_t backupCrc = calculateCRC32((uint8_t*)&backupData, sizeof(EEPROMData) - sizeof(uint32_t));

  if (primaryData.magic == EEPROM_MAGIC && primaryCrc == primaryData.crc32) {
    eepromData = primaryData;
  } else if (backupData.magic == EEPROM_MAGIC && backupCrc == backupData.crc32) {
    eepromData = backupData;
    saveEEPROMWithCRC();
  } else {
    eepromData = EEPROMData();
    saveEEPROMWithCRC();
  }
}

void onEventTriggered() {
  pendingEEPROMEvents++;
}

void updateEEPROMAutoSave() {
  uint32_t now = millis();
  if ((pendingEEPROMEvents >= 50) || (now - lastEEPROMSaveMs >= 600000)) {
    saveEEPROMWithCRC();
    pendingEEPROMEvents = 0;
    lastEEPROMSaveMs = now;
  }
}

// ============================================================================
// OTA INITIALIZATION
// ============================================================================
void setupOTA() {
  // FIX 2: Correct API configuration for standard Renesas UNO R4 WiFiOTAClass
  ArduinoOTA.onStart([]() {
    systemState = SystemState::OTA_UPDATE;
    ledMatrix.setPattern(LEDPattern::OTA);
  });

  ArduinoOTA.onError([](int code, const char* msg) {
    ledMatrix.setPattern(LEDPattern::STALL);
  });

  ArduinoOTA.begin(WiFi.localIP(), "Santa-Robotics-R4", "admin", InternalStorage);
}

// ============================================================================
// EXTENDED REST API & MULTI-PAGE WEB DASHBOARD
// ============================================================================
String parseJsonString(const String& body, const String& key) {
  int idx = body.indexOf("\"" + key + "\"");
  if (idx == -1) return "";
  int start = body.indexOf(':', idx) + 1;
  while (start < body.length() && (body[start] == ' ' || body[start] == '"')) start++;
  int end = start;
  while (end < body.length() && body[end] != ',' && body[end] != '}' && body[end] != '"') end++;
  return body.substring(start, end);
}

float parseJsonFloat(const String& body, const String& key, float defaultVal) {
  String val = parseJsonString(body, key);
  return (val.length() > 0) ? val.toFloat() : defaultVal;
}

int parseJsonInt(const String& body, const String& key, int defaultVal) {
  String val = parseJsonString(body, key);
  return (val.length() > 0) ? val.toInt() : defaultVal;
}

void handleWebDashboard() {
  if (!wifiManager.isConnected()) return;

  WiFiClient client = webServer.available();
  if (!client) return;

  String reqLine = client.readStringUntil('\r');
  String body = "";
  
  if (reqLine.indexOf("POST") != -1) {
    while (client.available()) {
      body += (char)client.read();
    }
  }

  client.flush();

  if (reqLine.indexOf("GET /api/status") != -1) {
    client.println("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n");
    client.print("{\"waveAngle\":"); client.print(motionEngine.getAxisAngle(AXIS_WAVE));
    client.print(",\"ropeAngle\":"); client.print(motionEngine.getAxisAngle(AXIS_ROPE));
    client.print(",\"headAngle\":"); client.print(motionEngine.getAxisAngle(AXIS_HEAD));
    client.print(",\"waveAmps\":"); client.print(currentMonitor.getCurrentAmps(AXIS_WAVE));
    client.print(",\"ropeAmps\":"); client.print(currentMonitor.getCurrentAmps(AXIS_ROPE));
    client.print(",\"headAmps\":"); client.print(currentMonitor.getCurrentAmps(AXIS_HEAD));
    client.print(",\"freeRam\":"); client.print(getFreeRAM());
    client.print(",\"showRunning\":"); client.print(showManager.enabled ? "true" : "false");
    client.print(",\"resetCause\":\""); client.print(eepromData.log.lastResetCause); client.print("\"");
    client.print(",\"fps\":"); client.print(gMetrics.currentFps);
    client.print(",\"rssi\":"); client.print(WiFi.RSSI());
    client.print(",\"ip\":\""); client.print(WiFi.localIP().toString()); client.print("\"");
    client.print(",\"queueSize\":"); client.print(motionEngine.queue.size());
    client.println("}");
  }
  else if (reqLine.indexOf("POST /api/servo/move") != -1) {
    int axis = parseJsonInt(body, "axis", 0);
    float angle = parseJsonFloat(body, "angle", 90.0f);
    motionEngine.moveAxisDirect((Axis)axis, angle);
    client.println("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n\r\nOK");
  }
  else if (reqLine.indexOf("POST /api/control") != -1) {
    String cmd = parseJsonString(body, "cmd");
    if (cmd == "estop") {
      systemState = SystemState::EMERGENCY_STOP;
      showManager.enabled = false;
      showManager.stopShow();
      motionEngine.stopAll();
      audioEngine.stop();
      ledMatrix.setPattern(LEDPattern::EMERGENCY_STOP);
    } else if (cmd == "resume" || cmd == "start") {
      systemState = SystemState::RUNNING;
      showManager.enabled = true;
      showManager.startShow();
      ledMatrix.setPattern(LEDPattern::HAPPY);
    } else if (cmd == "stop") {
      showManager.enabled = false;
      showManager.stopShow();
      motionEngine.stopAll();
      audioEngine.stop();
      ledMatrix.setPattern(LEDPattern::SLEEPING);
    } else if (cmd == "saveEEPROM") {
      saveEEPROMWithCRC();
      pendingEEPROMEvents = 0;
    } else if (cmd == "loadEEPROM") {
      loadEEPROMWithBackup();
      motionEngine.waveCal = eepromData.waveCal;
      motionEngine.ropeCal = eepromData.ropeCal;
      motionEngine.headCal = eepromData.headCal;
      currentMonitor.cfg = eepromData.currentCfg;
      audioEngine.setVolume(eepromData.volume);
      showManager.enabled = eepromData.continuousShow;
    } else if (cmd == "factoryReset") {
      eepromData = EEPROMData();
      saveEEPROMWithCRC();
      NVIC_SystemReset();
    } else if (cmd == "reboot") {
      NVIC_SystemReset();
    }
    client.println("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n\r\nOK");
  }
  else {
    client.println("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\n\r\n");
    client.println("<!DOCTYPE html><html><head><title>Santa R4 Control Center</title><meta name='viewport' content='width=device-width, initial-scale=1'>");
    client.println("<style>body{font-family:sans-serif;background:#121212;color:#fff;margin:0;padding:15px;}");
    client.println(".card{background:#1e1e1e;padding:15px;margin-bottom:15px;border-radius:8px;}");
    client.println("button{background:#007bff;color:#fff;border:none;padding:8px 12px;margin:4px;border-radius:4px;cursor:pointer;}");
    client.println("button.danger{background:#dc3545;} button.success{background:#28a745;}</style></head><body>");
    client.println("<h1>Santa R4 Industrial Control Panel</h1>");
    client.println("<div class='card'><h2>Telemetry & Status</h2><p id='st'>Loading...</p></div>");
    client.println("<div class='card'><h2>Emergency & Show Controls</h2>");
    client.println("<button class='danger' onclick=\"sendCmd('estop')\">EMERGENCY STOP</button>");
    client.println("<button class='success' onclick=\"sendCmd('resume')\">Resume System</button>");
    client.println("<button onclick=\"sendCmd('start')\">Start Show</button>");
    client.println("<button onclick=\"sendCmd('stop')\">Stop Show</button></div>");
    client.println("<div class='card'><h2>Manual Control</h2>");
    client.println("<button onclick=\"moveAxis(0, 150)\">Wave Left</button><button onclick=\"moveAxis(0, 90)\">Wave Center</button><button onclick=\"moveAxis(0, 30)\">Wave Right</button><br>");
    client.println("<button onclick=\"moveAxis(2, 30)\">Head Left</button><button onclick=\"moveAxis(2, 90)\">Head Center</button><button onclick=\"moveAxis(2, 150)\">Head Right</button></div>");
    client.println("<div class='card'><h2>System & Memory</h2>");
    client.println("<button onclick=\"sendCmd('saveEEPROM')\">Save EEPROM</button>");
    client.println("<button onclick=\"sendCmd('loadEEPROM')\">Load EEPROM</button>");
    client.println("<button class='danger' onclick=\"sendCmd('factoryReset')\">Factory Reset</button>");
    client.println("<button class='danger' onclick=\"sendCmd('reboot')\">Reboot Device</button></div>");
    client.println("<script>function sendCmd(c){fetch('/api/control',{method:'POST',body:JSON.stringify({cmd:c})});}");
    client.println("function moveAxis(a,g){fetch('/api/servo/move',{method:'POST',body:JSON.stringify({axis:a,angle:g})});}");
    client.println("setInterval(()=>{fetch('/api/status').then(r=>r.json()).then(d=>{document.getElementById('st').innerText=JSON.stringify(d,null,2);})},1000);</script>");
    client.println("</body></html>");
  }
  client.stop();
}

// ============================================================================
// MAIN SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);

  initWatchdogAndDetectResetReason();
  loadEEPROMWithBackup();

  ledMatrix.begin();
  ledMatrix.setPattern(LEDPattern::BOOT);

  motionEngine.begin(eepromData.waveCal, eepromData.ropeCal, eepromData.headCal);
  audioEngine.begin(eepromData.volume);
  currentMonitor.begin(eepromData.currentCfg);

  audioEngine.playTrack(TRACK_STARTUP);
  systemState = SystemState::RUNNING;
  
  delay(2000);
  showManager.startShow();
}

void loop() {
  refreshWatchdog();

  gMetrics.loopCount++;
  uint32_t now = millis();
  if (now - gMetrics.lastLoopStatCheck >= 1000) {
    gMetrics.currentFps = gMetrics.loopCount;
    gMetrics.loopCount = 0;
    gMetrics.lastLoopStatCheck = now;
  }

  if (systemState != SystemState::EMERGENCY_STOP) {
    motionEngine.update(eepromData.currentCfg.pauseDurationMs);
    currentMonitor.update(motionEngine, eepromData.log, onEventTriggered);
    showManager.update(motionEngine, audioEngine, ledMatrix);
  }
  
  audioEngine.update(eepromData.log);

  wifiManager.update(ledMatrix, ntp, eepromData.log);
  ledMatrix.update();

  if (wifiManager.isConnected()) {
    ntp.update();
    handleWebDashboard();
    ArduinoOTA.handle();
  }

  updateEEPROMAutoSave();
}