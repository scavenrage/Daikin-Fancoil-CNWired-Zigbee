/*
 * main.c - fancoil_cnwired: fan coil Daikin FWT (connettore CN_WIR) <-> Zigbee/ZHA su ESP32-H2
 *
 * cn_wired.c gestisce il bus (RMT, protocollo, comandi con ripetizione fino alla conferma),
 * zigbee.c la rete. Qui: avvio (NVS, reset non pulito, modalita' BLE), LED di stato
 * e una riga di log periodica.
 */

#include <inttypes.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "ble_update.h"
#include "cn_wired.h"
#include "config.h"
#include "led.h"
#include "maint.h"
#include "zigbee.h"

static const char *TAG = "fancoil";

static void log_status(void)
{
    cnw_stats_t s;
    cnw_get_stats(&s);
    ESP_LOGI(TAG, "CN_WIR %s | RX stato %" PRIu32 " report %" PRIu32 " altri %" PRIu32
             " crc %" PRIu32 " | TX cmd %" PRIu32 " eco %" PRIu32
             " | comandi ok %" PRIu32 " falliti %" PRIu32 " annullati IR %" PRIu32
             " | Zigbee %s report %" PRIu32,
             cnw_link_ok() ? "OK" : "MUTO", s.rx_status, s.rx_report, s.rx_other, s.rx_bad_crc,
             s.tx_cmd, s.tx_echo, s.cmd_ok, s.cmd_failed, s.cmd_ir_cancel,
             zigbee_is_ready() ? "OK" : "non connesso", zigbee_reports_sent());
}

static void status_task(void *pv)
{
    int64_t last_log = 0;
    for (;;) {
        /* LED: un problema sul CN_WIR ha priorita'; a bus sano "operativo" solo
         * se anche la rete Zigbee e' su (zigbee.c lo aggiorna anche sui cambi). */
        if (!cnw_link_ok()) {
            led_set_state(LED_ERROR);
        } else {
            led_set_state(zigbee_is_ready() ? LED_OPERATIONAL : LED_ZIGBEE_SEARCHING);
        }

        int64_t now = esp_timer_get_time() / 1000;
        if (now - last_log >= STATUS_LOG_PERIOD_MS) {
            log_status();
            last_log = now;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void app_main(void)
{
    /* Linea TX rilasciata il prima possibile: GPIO basso = MOSFET spento = linea
     * libera sul pull-up dell'unita'. Il 100k gate->GND la tiene spenta anche
     * durante il reset; il canale RMT poi riparte da livello 0. */
    gpio_set_level(CNW_TX_GPIO, 0);
    gpio_set_direction(CNW_TX_GPIO, GPIO_MODE_OUTPUT);

    /* NVS prima del controllo sul reset: serve a leggere il segno di riavvio voluto. */
    ESP_ERROR_CHECK(nvs_flash_init());

    {
        /* Reset non pulito (brownout/panic/wdt): il radio 802.15.4 puo' restare
         * in stato degradato. Deep sleep 3s = power cycle equivalente. */
        esp_reset_reason_t rr = esp_reset_reason();
        bool commanded = maint_take_commanded_restart();   /* letto e azzerato sempre */
        if (rr != ESP_RST_POWERON && rr != ESP_RST_DEEPSLEEP && rr != ESP_RST_EXT) {
            if (commanded) {
                ESP_LOGI(TAG, "Riavvio comandato (reason=%d) - avvio normale, niente deep sleep", (int)rr);
            } else {
                ESP_LOGW(TAG, "Reset non pulito (reason=%d) - deep sleep 3s per reset radio", (int)rr);
                esp_sleep_enable_timer_wakeup(3ULL * 1000 * 1000);
                esp_deep_sleep_start();
            }
        }
    }

    /* Modalita' aggiornamento BLE: niente Zigbee, niente CN_WIR. Non ritorna. */
    if (ble_update_pending()) {
        ble_update_run();
    }

    led_init();
    led_set_state(LED_BOOT);
    ESP_LOGI(TAG, "fancoil_cnwired - fan coil Daikin FWT via CN_WIR");

    if (cnw_init(CNW_RX_GPIO, CNW_TX_GPIO) != ESP_OK) {
        led_set_state(LED_ERROR);
        return;
    }

    zigbee_start();

    xTaskCreate(status_task, "status", 3072, NULL, 3, NULL);
}
