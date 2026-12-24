/*
 * ESP-Hosted bring-up on the Waveshare ESP32-P4-WIFI6: the ESP32-P4 uses the on-board
 * ESP32-C6-MINI-1 as Wi-Fi co-processor over SDIO (same pins as the Guition JC8012P4A1C_I_W_Y).
 *
 * 1. Connect to the C6 and read its firmware version.
 * 2. If it differs from the image in the "slave_fw" partition, push that image to the
 *    C6 over SDIO (ESP-Hosted co-processor OTA) and restart.
 * 3. Wi-Fi scan every 15 s.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_hosted.h"
#include "esp_hosted_ota.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "ota_partition.h"

static const char *TAG = "hosted";

static void update_c6_if_needed(void)
{
    esp_hosted_coprocessor_fwver_t ver = {0};
    if (esp_hosted_get_coprocessor_fwversion(&ver) == ESP_OK) {
        ESP_LOGI(TAG, "C6 runs ESP-Hosted %" PRIu32 ".%" PRIu32 ".%" PRIu32 ", host is %d.%d.%d", ver.major1,
                 ver.minor1, ver.patch1, ESP_HOSTED_VERSION_MAJOR_1, ESP_HOSTED_VERSION_MINOR_1,
                 ESP_HOSTED_VERSION_PATCH_1);
    } else {
        ESP_LOGW(TAG, "Could not read the C6 firmware version");
    }

    int ret = ota_partition_perform("slave_fw");
    if (ret == ESP_HOSTED_SLAVE_OTA_NOT_REQUIRED) {
        ESP_LOGI(TAG, "C6 firmware is up to date");
        return;
    }
    if (ret != ESP_HOSTED_SLAVE_OTA_COMPLETED) {
        ESP_LOGE(TAG, "C6 update failed (%d) - keeping the current C6 firmware", ret);
        return;
    }

    /* Firmware >= 2.6.0 needs an explicit activate; older firmware switches on its own. */
    if (ver.major1 > 2 || (ver.major1 == 2 && ver.minor1 > 5)) {
        esp_err_t err = esp_hosted_slave_ota_activate();
        ESP_LOGI(TAG, "Activate new C6 firmware: %s", esp_err_to_name(err));
    }
    ESP_LOGW(TAG, "C6 updated - restarting to resync");
    vTaskDelay(pdMS_TO_TICKS(2000));
    esp_restart();
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    ESP_ERROR_CHECK(esp_hosted_init());
    ESP_ERROR_CHECK(esp_hosted_connect_to_slave());
    update_c6_if_needed();

    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    uint8_t mac[6];
    if (esp_wifi_get_mac(WIFI_IF_STA, mac) == ESP_OK) {
        ESP_LOGI(TAG, "Wi-Fi STA MAC %02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }

    while (1) {
        ESP_LOGI(TAG, "Scanning...");
        if (esp_wifi_scan_start(NULL, true) == ESP_OK) {
            /* Over ESP-Hosted get_ap_records() does not shrink n, so ask for the count first. */
            uint16_t n = 0;
            esp_wifi_scan_get_ap_num(&n);
            wifi_ap_record_t aps[20];
            n = n > 20 ? 20 : n;
            esp_wifi_scan_get_ap_records(&n, aps);
            ESP_LOGI(TAG, "%u access points:", n);
            for (int i = 0; i < n; i++) {
                ESP_LOGI(TAG, "  %-32s ch %2u  %4d dBm", (const char *)aps[i].ssid, aps[i].primary, aps[i].rssi);
            }
        } else {
            ESP_LOGW(TAG, "Scan failed");
        }
        vTaskDelay(pdMS_TO_TICKS(15000));
    }
}
