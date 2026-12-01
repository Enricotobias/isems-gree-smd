#include "tasks.h"
#include "rtos_common.h"
#include "data.h"
#include "config.h"
#include "sensor.h"
#include "ota.h"
#include "ir_health.h"
#include <WiFi.h>
#include <stdio.h>
#include "esp_task_wdt.h"
#include "runtime_health.h"

extern volatile bool wifiOK;
extern volatile bool mqttOK;
extern bool rtcOK;

// Interval constants
static const unsigned long PUBLISH_INTERVAL_MS   = 60000UL;   // 1 minute telemetry
static const unsigned long RETRY_INTERVAL_MS     = 180000UL;  // 3 minute WiFi/MQTT retry
static const unsigned long RTC_CHECK_INTERVAL_MS = 60000UL;   // 1 minute RTC health
static const uint32_t       PRE_PUBLISH_SENSOR_REFRESH_MS = 2000UL;
static const TickType_t    MQTT_LOOP_DELAY       = pdMS_TO_TICKS(50);
static const int32_t       WIFI_ROAM_RSSI_THRESHOLD_DBM = -76;
static const int32_t       WIFI_ROAM_MIN_MARGIN_DB       = 6;
static const unsigned long WIFI_ROAM_COOLDOWN_MS         = 30000UL;
static const unsigned long WIFI_ROAM_CONNECT_TIMEOUT_MS  = 12000UL;

static bool parseWiFiBssid(const String& text, uint8_t out[6]) {
  unsigned int bytes[6] = {};
  if (sscanf(text.c_str(), "%x:%x:%x:%x:%x:%x",
             &bytes[0], &bytes[1], &bytes[2],
             &bytes[3], &bytes[4], &bytes[5]) != 6) return false;
  for (int i = 0; i < 6; ++i) {
    if (bytes[i] > 0xFFU) return false;
    out[i] = (uint8_t)bytes[i];
  }
  return true;
}

static bool beginWiFiRoaming(const WifiRoamingCandidate& candidate) {
  uint8_t bssid[6] = {};
  if (!parseWiFiBssid(candidate.bssid, bssid)) return false;
  dataResetConnection();
  WiFi.disconnect(false);
  delay(100);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.begin(cfg.koneksi.wifi_ssid.c_str(), cfg.koneksi.wifi_pass.c_str(),
             candidate.channel, bssid);
  return true;
}

static void publishFreshSuhu(bool& lastReadUnitState) {
  sensorRefreshMainboardFrameHeader(PRE_PUBLISH_SENSOR_REFRESH_MS);
  BPFrame f = sensorGetLastFrame();
  bool isHealthy = sensorIsHealthy();
  dataPublishSuhu(f, isHealthy);
  lastReadUnitState = isHealthy;
}

static void markPeriodicTelemetry(unsigned long& lastPublishMs, unsigned long now) {
  if (lastPublishMs == 0 || now - lastPublishMs >= (PUBLISH_INTERVAL_MS * 2UL)) {
    lastPublishMs = now;
  } else {
    lastPublishMs += PUBLISH_INTERVAL_MS;
  }
}

static void publishImmediateSuhu(bool& lastReadUnitState, unsigned long& lastPublishMs) {
  publishFreshSuhu(lastReadUnitState);
  lastPublishMs = millis();
}

static void publishPeriodicSuhuIfDue(bool& lastReadUnitState, unsigned long& lastPublishMs) {
  unsigned long now = millis();
  if (lastPublishMs != 0 && now - lastPublishMs < PUBLISH_INTERVAL_MS) return;

  markPeriodicTelemetry(lastPublishMs, now);
  esp_task_wdt_reset();
  publishFreshSuhu(lastReadUnitState);
}

void TaskNetwork_MQTT(void* param) {
  if (!runtimeRegisterCurrentTask(RUNTIME_NET, "NetTask")) vTaskDelete(NULL);

  // State tracking
  bool mqttInitPublished = false;
  bool mqttInfoPublished = false;
  bool lastReadUnitState = false;
  int  wifiRetryCount    = 0;
  unsigned long lastPublishMs      = 0;
  unsigned long lastWifiRetryMs    = 0;
  unsigned long lastMqttRetryMs    = 0;
  unsigned long lastRtcCheckMs     = 0;
  unsigned long lastStackReport    = 0;
  unsigned long lastRoamingScanMs  = 0;
  unsigned long roamingConnectMs   = 0;
  bool roamingScanPending          = false;
  bool roamingConnectPending       = false;

  // dataInit() SELALU dipanggil tanpa kondisi WiFi.
  // syncTime() di dalamnya sudah punya guard sendiri.
  // Ini memastikan mqtt.setCallback() dan setCACert() selalu terpasang,
  // bahkan jika WiFi belum ready saat task pertama kali start.
  dataInit();

  for (;;) {
    runtimeHeartbeat(RUNTIME_NET);
    esp_task_wdt_reset();
    unsigned long now = millis();

    if (dataConsumeImmediateWiFiRetryRequest()) {
      lastWifiRetryMs = now - RETRY_INTERVAL_MS;
    }

    // ════════════════════════════════════════════
    // 1. WiFi Connection Management
    // ════════════════════════════════════════════
    if (!wifiOK) {
      if (roamingConnectPending) {
        if (WiFi.status() == WL_CONNECTED) {
          roamingConnectPending = false;
          wifiOK = true;
          wifiRetryCount = 0;
          WiFi.setSleep(false);
          Serial.println("[WiFi] Roaming connected to stronger configured AP");
          cfgSyncTime(3000);
          esp_task_wdt_reset();
          dataResetConnection();
          lastMqttRetryMs = 0;
        } else if (now - roamingConnectMs >= WIFI_ROAM_CONNECT_TIMEOUT_MS) {
          roamingConnectPending = false;
          WiFi.disconnect(false);
          lastWifiRetryMs = now - RETRY_INTERVAL_MS;
          Serial.println("[WiFi] Roaming failed; returning to normal configured-SSID retry");
        }
      } else if (WiFi.status() == WL_CONNECTED) {
        wifiOK = true;
        wifiRetryCount = 0;
        WiFi.setSleep(false);
        Serial.printf("[WiFi] Reconnected, IP: %s\n", WiFi.localIP().toString().c_str());
        cfgSyncTime(3000);
        esp_task_wdt_reset();
        dataResetConnection();
        lastMqttRetryMs = 0;
      } else if (now - lastWifiRetryMs >= RETRY_INTERVAL_MS) {
        if (!dataIsConnected()) publishPeriodicSuhuIfDue(lastReadUnitState, lastPublishMs);
        lastWifiRetryMs = now;
        esp_task_wdt_reset();
        if (tryConnectWiFi()) {
          wifiOK = true;
          wifiRetryCount = 0;
          WiFi.setSleep(false);
          cfgSyncTime(3000);
          esp_task_wdt_reset();
          dataResetConnection();
          lastMqttRetryMs = 0;
        } else {
          wifiRetryCount++;
          if (wifiRetryCount >= 3) {
            if (dataIsWiFiCredentialTrialActive()) {
              if (dataIsWiFiCredentialTrialExpired()) {
                dataOnWiFiCredentialTrialFailedAfterRetries();
                wifiRetryCount = 0;
              }
            } else {
              dataNotifyOffline();
              wifiRetryCount = 0;
            }
          }
        }
      }
    } else {
      if (WiFi.status() != WL_CONNECTED) {
        wifiOK = false;
        mqttOK = false;
        lastDisconnectReason = REASON_WIFI_LOST;
        lastDisconnectTime = millis();
        lastWifiRetryMs = 0;
      } else if (!roamingScanPending &&
                 WiFi.RSSI() <= WIFI_ROAM_RSSI_THRESHOLD_DBM &&
                 (lastRoamingScanMs == 0 || now - lastRoamingScanMs >= WIFI_ROAM_COOLDOWN_MS)) {
        if (dataRequestWiFiRoamingScan()) {
          roamingScanPending = true;
          lastRoamingScanMs = now;
          Serial.printf("[WiFi] RSSI=%d dBm; scanning configured SSID for roaming candidate\n", WiFi.RSSI());
        }
      }
    }

    // ════════════════════════════════════════════
    // 2. MQTT + Core Network Loop
    // ════════════════════════════════════════════
    if (wifiOK) {
      dataLoop();
      dataCheckPendingSave();
      esp_task_wdt_reset();

      if (roamingScanPending) {
        WifiRoamingCandidate candidate;
        const int roamResult = dataPollWiFiRoamingCandidate(candidate);
        if (roamResult == 0) {
          roamingScanPending = false;
          Serial.println("[WiFi] Roaming scan found no other configured AP");
        } else if (roamResult > 0) {
          roamingScanPending = false;
          const int32_t currentRssi = WiFi.RSSI();
          if (candidate.rssi >= currentRssi + WIFI_ROAM_MIN_MARGIN_DB) {
            if (beginWiFiRoaming(candidate)) {
              wifiOK = false;
              mqttOK = false;
              roamingConnectPending = true;
              roamingConnectMs = millis();
              Serial.printf("[WiFi] Roaming from %d dBm to %d dBm (%s)\n",
                            currentRssi, candidate.rssi, candidate.bssid.c_str());
            } else {
              Serial.printf("[WiFi] Invalid roaming BSSID: %s\n", candidate.bssid.c_str());
            }
          } else {
            Serial.printf("[WiFi] Candidate %d dBm is not at least %d dB stronger than current %d dBm\n",
                          candidate.rssi, WIFI_ROAM_MIN_MARGIN_DB, currentRssi);
          }
        }
      }

      if (dataIsConnected()) {
        dataOnNetworkConnected();
        if (!mqttOK) {
          mqttOK = true;
          mqttInfoPublished = false;
          lastPublishMs = millis();
          Serial.println("[MQTT] Connected");
        }

        // Initial publish burst on first connect
        if (!mqttInitPublished && dataIsPublishReady()) {
          mqttInitPublished = true;
          esp_task_wdt_reset();
          mqttInfoPublished = dataPublishInfo();
          publishImmediateSuhu(lastReadUnitState, lastPublishMs);
        }

        if (!mqttInfoPublished && dataIsPublishReady()) {
          mqttInfoPublished = dataPublishInfo();
        }

        // Immediate publish on read_unit state change
        bool isHealthy = sensorIsHealthy();
        if (isHealthy != lastReadUnitState) {
          publishImmediateSuhu(lastReadUnitState, lastPublishMs);
        }

        // Periodic telemetry publish
        publishPeriodicSuhuIfDue(lastReadUnitState, lastPublishMs);

      } else {
        if (mqttOK) {
          mqttOK = false;
          if (!isManualDisconnect) {
            lastDisconnectReason = REASON_MQTT_LOST;
            lastDisconnectTime = millis();
          }
        }
      }
    } else {
      if (mqttOK) mqttOK = false;
    }

    // Offline telemetry sampling tetap jalan saat MQTT tidak connected.
    // dataPublishSuhu() akan menyimpan ke LittleFS jika MQTT putus atau publish gagal.
    if (!dataIsConnected()) publishPeriodicSuhuIfDue(lastReadUnitState, lastPublishMs);

    // ════════════════════════════════════════════
    // 3. IR Health, Memory, Network, LED
    // ════════════════════════════════════════════
    irHealthCheckResponse();
    checkMemoryHealth();
    checkNetworkHealth();
    updateLEDStatus();

    // ════════════════════════════════════════════
    // 4. Periodic Housekeeping (low frequency)
    // ════════════════════════════════════════════
    // RTC health check (every 60s)
    if (now - lastRtcCheckMs >= RTC_CHECK_INTERVAL_MS) {
      lastRtcCheckMs = now;
      rtcOK = cfgCheckRTC();
    }

    if (now - lastStackReport >= 300000UL) {
      lastStackReport = now;
      reportStackHighWaterMarks();
    }

    otaPendingAckService();
    otaValidationService();
    vTaskDelay(MQTT_LOOP_DELAY);
  }
}
