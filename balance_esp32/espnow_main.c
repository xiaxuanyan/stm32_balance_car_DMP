#include "espnow_main.h"

#include <string.h>

#include "balance_link.h"
#include "espnow_targets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <stdbool.h>

#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "sdkconfig.h"
#include "st7789.h"

#define TARGET_TIMEOUT_MS 500

static const char *const TAG = "balance_espnow";
static const uint8_t GAMEPAD_MAC[ESP_NOW_ETH_ALEN] = {
    0x8c, 0x45, 0x98, 0x8a, 0x6f, 0xd8,
};

typedef struct {
    espnow_targets_t targets;
    TickType_t received_at;
} target_event_t;

static QueueHandle_t target_queue;
static TickType_t last_target_received;
static bool targets_visible;

static void on_receive(const esp_now_recv_info_t *info, const uint8_t *data, int length)
{
    if (!info || !info->src_addr || !data || length != (int)sizeof(espnow_targets_t) ||
        memcmp(info->src_addr, GAMEPAD_MAC, sizeof(GAMEPAD_MAC)) != 0) {
        return;
    }

    target_event_t event;
    memcpy(&event.targets, data, sizeof(event.targets));
    if (event.targets.magic != ESPNOW_TARGETS_MAGIC) {
        return;
    }

    event.received_at = xTaskGetTickCount();
    // Keep the latest target and leave UART writes to the main task.
    (void)xQueueOverwrite(target_queue, &event);
}

esp_err_t BalanceEspNow_Init(void)
{
    if (target_queue) {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_RETURN_ON_ERROR(nvs_flash_init(), TAG, "NVS init failed");
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "Network init failed");
    esp_err_t ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }
    const bool owns_event_loop = ret == ESP_OK;

    target_queue = xQueueCreate(1, sizeof(target_event_t));
    if (!target_queue) {
        ret = ESP_ERR_NO_MEM;
        goto cleanup_event_loop;
    }

    wifi_init_config_t wifi_config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_GOTO_ON_ERROR(esp_wifi_init(&wifi_config), cleanup_queue, TAG, "Wi-Fi init failed");
    ESP_GOTO_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), cleanup_wifi, TAG,
                      "Wi-Fi storage setup failed");
    ESP_GOTO_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), cleanup_wifi, TAG, "Wi-Fi mode setup failed");
    ESP_GOTO_ON_ERROR(esp_wifi_start(), cleanup_wifi, TAG, "Wi-Fi start failed");
    ESP_GOTO_ON_ERROR(esp_wifi_set_ps(WIFI_PS_NONE), stop_wifi, TAG, "Wi-Fi power setup failed");
    ESP_GOTO_ON_ERROR(esp_wifi_set_channel(CONFIG_DEMO_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE),
                      stop_wifi, TAG, "Wi-Fi channel setup failed");

    ESP_GOTO_ON_ERROR(esp_now_init(), stop_wifi, TAG, "ESP-NOW init failed");
    uint8_t own_mac[ESP_NOW_ETH_ALEN];
    ESP_GOTO_ON_ERROR(esp_wifi_get_mac(WIFI_IF_STA, own_mac), cleanup_espnow, TAG,
                      "Wi-Fi MAC read failed");
    ESP_GOTO_ON_ERROR(esp_now_register_recv_cb(on_receive), cleanup_espnow, TAG,
                      "Receive callback setup failed");

    ESP_LOGI(TAG, "My MAC: " MACSTR " | gamepad: " MACSTR " | channel=%d",
             MAC2STR(own_mac), MAC2STR(GAMEPAD_MAC), CONFIG_DEMO_ESPNOW_CHANNEL);
    return ESP_OK;

cleanup_espnow:
    (void)esp_now_deinit();
stop_wifi:
    (void)esp_wifi_stop();
cleanup_wifi:
    (void)esp_wifi_deinit();
cleanup_queue:
    vQueueDelete(target_queue);
    target_queue = NULL;
cleanup_event_loop:
    if (owns_event_loop) {
        (void)esp_event_loop_delete_default();
    }
    return ret;
}

void BalanceEspNow_Poll(void)
{
    if (!target_queue) {
        return;
    }

    target_event_t event;
    const bool received = xQueueReceive(target_queue, &event, 0) == pdTRUE;
    const TickType_t now = xTaskGetTickCount();
    const TickType_t timeout = pdMS_TO_TICKS(TARGET_TIMEOUT_MS);
    if (!received || now - event.received_at >= timeout) {
        if (targets_visible && now - last_target_received >= timeout) {
            ST7789_SetRemoteTargets(0.0f, 0.0f, false);
            targets_visible = false;
        }
        return;
    }

    const float speed = event.targets.speed_x100 / 100.0f;
    const float turn = event.targets.turn_x100 / 100.0f;
    last_target_received = event.received_at;
    targets_visible = true;
    ST7789_SetRemoteTargets(speed, turn, true);
    if (BalanceLink_SendTargets(speed, turn)) {
        ESP_LOGI(TAG, "RX -> STM32 | speed=%.2f turn=%.2f", speed, turn);
    } else {
        ESP_LOGW(TAG, "Failed to forward targets to STM32");
    }
}
