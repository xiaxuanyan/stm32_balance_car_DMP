#include "gamepad_espnow.h"

#include <stdbool.h>
#include <string.h>

#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

static const char *const TAG = "gamepad_espnow";
static const uint8_t BALANCE_MAC[ESP_NOW_ETH_ALEN] = {
    0x1c, 0x29, 0x04, 0x36, 0x6b, 0xf4,
};

static QueueHandle_t send_result_queue;
/* Only the gamepad task accesses these two variables. */
static bool send_pending;
static gamepad_espnow_tx_stats_t tx_stats;

static void on_send(const esp_now_send_info_t *info, esp_now_send_status_t status)
{
    (void)info;
    (void)xQueueOverwrite(send_result_queue, &status);
}

static void collect_send_result(void)
{
    esp_now_send_status_t status;
    if (send_pending && xQueueReceive(send_result_queue, &status, 0) == pdTRUE) {
        send_pending = false;
        if (status == ESP_NOW_SEND_SUCCESS) {
            ++tx_stats.mac_ok;
        } else {
            ++tx_stats.mac_fail;
        }
    }
}

esp_err_t gamepad_espnow_init(void)
{
    ESP_RETURN_ON_ERROR(nvs_flash_init(), TAG, "NVS init failed");
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "Network init failed");
    esp_err_t ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }
    const bool owns_event_loop = ret == ESP_OK;

    wifi_init_config_t wifi_config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_GOTO_ON_ERROR(esp_wifi_init(&wifi_config), cleanup_event_loop, TAG, "Wi-Fi init failed");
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
    if (memcmp(own_mac, BALANCE_MAC, sizeof(own_mac)) == 0) {
        ESP_LOGE(TAG, "Balance MAC matches this board's Wi-Fi MAC");
        ret = ESP_ERR_INVALID_ARG;
        goto cleanup_espnow;
    }

    esp_now_peer_info_t peer = {
        .channel = CONFIG_DEMO_ESPNOW_CHANNEL,
        .ifidx = WIFI_IF_STA,
        .encrypt = false,
    };
    memcpy(peer.peer_addr, BALANCE_MAC, sizeof(peer.peer_addr));
    ESP_GOTO_ON_ERROR(esp_now_add_peer(&peer), cleanup_espnow, TAG, "Balance peer setup failed");
    send_result_queue = xQueueCreate(1, sizeof(esp_now_send_status_t));
    if (!send_result_queue) {
        ret = ESP_ERR_NO_MEM;
        goto cleanup_espnow;
    }
    ESP_GOTO_ON_ERROR(esp_now_register_send_cb(on_send), cleanup_send_queue, TAG,
                      "Send callback setup failed");

    ESP_LOGI(TAG, "My MAC: " MACSTR " | balance: " MACSTR " | channel=%d",
             MAC2STR(own_mac), MAC2STR(BALANCE_MAC), CONFIG_DEMO_ESPNOW_CHANNEL);
    return ESP_OK;

cleanup_send_queue:
    vQueueDelete(send_result_queue);
    send_result_queue = NULL;
cleanup_espnow:
    (void)esp_now_deinit();
stop_wifi:
    (void)esp_wifi_stop();
cleanup_wifi:
    (void)esp_wifi_deinit();
cleanup_event_loop:
    if (owns_event_loop) {
        (void)esp_event_loop_delete_default();
    }
    return ret;
}

esp_err_t gamepad_espnow_send(const espnow_targets_t *targets)
{
    collect_send_result();
    if (send_pending) {
        return ESP_ERR_NOT_FINISHED;
    }

    const esp_err_t err = esp_now_send(BALANCE_MAC, (const uint8_t *)targets, sizeof(*targets));
    send_pending = err == ESP_OK;
    return err;
}

gamepad_espnow_tx_stats_t gamepad_espnow_take_tx_stats(void)
{
    collect_send_result();
    const gamepad_espnow_tx_stats_t snapshot = tx_stats;
    tx_stats = (gamepad_espnow_tx_stats_t){0};
    return snapshot;
}
