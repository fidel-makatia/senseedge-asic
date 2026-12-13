// SPDX-License-Identifier: Apache-2.0
// SenseEdge ESP32-C3 bridge
//
// Forwards the Caravel management UART (19200 8N1) to
//   * a TCP socket on the ESP32's own Wi-Fi access point (both board revisions), and
//   * the ESP32-C3 USB-Serial/JTAG port (v1.1 boards; v1.0 has no USB data lines),
// and the other way round. An HTTP server on the access point reports status and
// accepts firmware updates (POST /update), which is the only practical way to
// reflash the ESP32 on a v1.0 board once it is assembled.
//
// Board revisions (menuconfig "SenseEdge bridge", or sdkconfig.defaults.v1_0/.v1_1):
//   v1.0  Caravel ser_tx (pad 6) -> ESP32 pin 31 (GPIO21), ser_rx (pad 5) <- pin 30 (GPIO20)
//   v1.1  Caravel ser_tx (pad 6) -> ESP32 pin 30 (GPIO20), ser_rx (pad 5) <- pin 31 (GPIO21)
//
// Caravel powers up with pad 5 configured as an output (user_defines.v:
// USER_CONFIG_GPIO_5_INIT = GPIO_MODE_MGMT_STD_OUTPUT) until its firmware reconfigures
// it as ser_rx. Our TX pin is wired to pad 5, so it stays high-impedance until Caravel
// has demonstrably run its pad configuration (first byte received), or until the
// optional fallback delay, or until GET /arm.

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"

#define BRIDGE_VERSION "1.0"

#if CONFIG_SE_BOARD_V1_0
#define BOARD_NAME "v1.0 (SenseEdge)"
#define CARAVEL_TX_TO_ESP_GPIO 21 /* ESP32 RX: Caravel ser_tx, pad 6 */
#define ESP_TO_CARAVEL_RX_GPIO 20 /* ESP32 TX: Caravel ser_rx, pad 5 */
#else
#define BOARD_NAME "v1.1 (SenseEdge2)"
#define CARAVEL_TX_TO_ESP_GPIO 20
#define ESP_TO_CARAVEL_RX_GPIO 21
#endif

#define SE_UART UART_NUM_1
#define UART_BUF 2048
#define LAST_LINE_MAX 160

static SemaphoreHandle_t s_lock;           /* guards s_client and s_last_line */
static int s_client = -1;                  /* connected TCP client, -1 if none */
static volatile bool s_tx_armed = false;
static volatile uint32_t s_rx_bytes, s_tx_bytes, s_dropped_tx;
static char s_last_line[LAST_LINE_MAX];
static char s_line_acc[LAST_LINE_MAX];
static size_t s_line_len;

/* ------------------------------------------------------------------ UART */

static void pin_high_z(int gpio)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
}

static void uart_setup(void)
{
    /* Both pins were UART0 pins under the boot ROM; take them back as plain inputs first. */
    pin_high_z(ESP_TO_CARAVEL_RX_GPIO);
    pin_high_z(CARAVEL_TX_TO_ESP_GPIO);

    const uart_config_t cfg = {
        .baud_rate = CONFIG_SE_CARAVEL_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(SE_UART, UART_BUF, UART_BUF, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(SE_UART, &cfg));
    /* RX only for now; TX is attached by arm_tx(). */
    ESP_ERROR_CHECK(uart_set_pin(SE_UART, UART_PIN_NO_CHANGE, CARAVEL_TX_TO_ESP_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

static void arm_tx(void)
{
    if (s_tx_armed)
        return;
    ESP_ERROR_CHECK(uart_set_pin(SE_UART, ESP_TO_CARAVEL_RX_GPIO, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    s_tx_armed = true;
}

static void to_caravel(const uint8_t *buf, int len)
{
    if (len <= 0)
        return;
    if (!s_tx_armed) {
        s_dropped_tx += len;
        return;
    }
    uart_write_bytes(SE_UART, buf, len);
    s_tx_bytes += len;
}

static void track_line(const uint8_t *buf, int len)
{
    for (int i = 0; i < len; i++) {
        char c = (char)buf[i];
        if (c == '\n' || c == '\r') {
            if (s_line_len) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                memcpy(s_last_line, s_line_acc, s_line_len);
                s_last_line[s_line_len] = 0;
                xSemaphoreGive(s_lock);
                s_line_len = 0;
            }
        } else if (s_line_len < LAST_LINE_MAX - 1) {
            s_line_acc[s_line_len++] = c;
        }
    }
}

static void uart_rx_task(void *arg)
{
    static uint8_t buf[256];
    while (1) {
        int n = uart_read_bytes(SE_UART, buf, sizeof buf, pdMS_TO_TICKS(20));
        if (n <= 0)
            continue;
        s_rx_bytes += n;
        arm_tx(); /* Caravel is transmitting: its pads are configured */
        track_line(buf, n);
        usb_serial_jtag_write_bytes(buf, n, 0); /* never blocks; dropped if no USB host */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        int c = s_client;
        xSemaphoreGive(s_lock);
        if (c >= 0)
            send(c, buf, n, MSG_DONTWAIT);
    }
}

static void arm_delay_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(CONFIG_SE_TX_ARM_DELAY_MS));
    arm_tx();
    vTaskDelete(NULL);
}

/* ------------------------------------------------------------------ USB-Serial/JTAG */

static void usb_rx_task(void *arg)
{
    static uint8_t buf[128];
    while (1) {
        int n = usb_serial_jtag_read_bytes(buf, sizeof buf, pdMS_TO_TICKS(50));
        to_caravel(buf, n);
    }
}

/* ------------------------------------------------------------------ TCP bridge */

static void tcp_task(void *arg)
{
    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(CONFIG_SE_TCP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    int ls = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    if (ls < 0 || bind(ls, (struct sockaddr *)&addr, sizeof addr) != 0 || listen(ls, 1) != 0) {
        vTaskDelete(NULL);
        return;
    }
    static uint8_t buf[256];
    while (1) {
        int c = accept(ls, NULL, NULL);
        if (c < 0)
            continue;
        setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        static const char hello[] = "SenseEdge bridge " BRIDGE_VERSION ", board " BOARD_NAME "\r\n";
        send(c, hello, sizeof hello - 1, 0);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_client = c;
        xSemaphoreGive(s_lock);
        int n;
        while ((n = recv(c, buf, sizeof buf, 0)) > 0)
            to_caravel(buf, n);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_client = -1;
        xSemaphoreGive(s_lock);
        close(c);
    }
}

/* ------------------------------------------------------------------ HTTP: status, arm, OTA */

static esp_err_t status_get(httpd_req_t *req)
{
    char line[LAST_LINE_MAX];
    xSemaphoreTake(s_lock, portMAX_DELAY);
    strcpy(line, s_last_line);
    xSemaphoreGive(s_lock);
    const esp_partition_t *run = esp_ota_get_running_partition();
    char body[512];
    snprintf(body, sizeof body,
             "SenseEdge bridge %s\nboard: %s\ncaravel uart: %d baud, ESP32 RX GPIO%d, TX GPIO%d\n"
             "tx armed: %s\nbytes from caravel: %lu\nbytes to caravel: %lu (dropped before arm: %lu)\n"
             "uptime: %lld s\nrunning partition: %s\nlast line: %s\n",
             BRIDGE_VERSION, BOARD_NAME, CONFIG_SE_CARAVEL_BAUD, CARAVEL_TX_TO_ESP_GPIO,
             ESP_TO_CARAVEL_RX_GPIO, s_tx_armed ? "yes" : "no (waiting for Caravel)",
             (unsigned long)s_rx_bytes, (unsigned long)s_tx_bytes, (unsigned long)s_dropped_tx,
             esp_timer_get_time() / 1000000, run ? run->label : "?", line);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, body);
}

static esp_err_t arm_get(httpd_req_t *req)
{
    arm_tx();
    return httpd_resp_sendstr(req, "tx armed\n");
}

static void restart_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
}

static esp_err_t update_post(httpd_req_t *req)
{
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    esp_ota_handle_t h;
    if (!part || esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota begin failed");
    static char buf[2048];
    int remaining = req->content_len;
    while (remaining > 0) {
        int n = httpd_req_recv(req, buf, remaining < (int)sizeof buf ? remaining : (int)sizeof buf);
        if (n == HTTPD_SOCK_ERR_TIMEOUT)
            continue;
        if (n <= 0 || esp_ota_write(h, buf, n) != ESP_OK) {
            esp_ota_abort(h);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota write failed");
        }
        remaining -= n;
    }
    if (esp_ota_end(h) != ESP_OK || esp_ota_set_boot_partition(part) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "image rejected");
    httpd_resp_sendstr(req, "update written, rebooting\n");
    xTaskCreate(restart_task, "restart", 2048, NULL, 5, NULL);
    return ESP_OK;
}

static void http_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.recv_wait_timeout = 30;
    httpd_handle_t srv = NULL;
    ESP_ERROR_CHECK(httpd_start(&srv, &cfg));
    const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = status_get},
        {.uri = "/arm", .method = HTTP_GET, .handler = arm_get},
        {.uri = "/update", .method = HTTP_POST, .handler = update_post},
    };
    for (size_t i = 0; i < sizeof uris / sizeof uris[0]; i++)
        ESP_ERROR_CHECK(httpd_register_uri_handler(srv, &uris[i]));
}

/* ------------------------------------------------------------------ Wi-Fi access point */

static void wifi_ap_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));

    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP));
    wifi_config_t wc = {0};
    int len = snprintf((char *)wc.ap.ssid, sizeof wc.ap.ssid, "%s-%02X%02X",
                       CONFIG_SE_AP_SSID_PREFIX, mac[4], mac[5]);
    wc.ap.ssid_len = (uint8_t)len;
    strlcpy((char *)wc.ap.password, CONFIG_SE_AP_PASSWORD, sizeof wc.ap.password);
    wc.ap.channel = CONFIG_SE_AP_CHANNEL;
    wc.ap.max_connection = 2;
    wc.ap.authmode = strlen(CONFIG_SE_AP_PASSWORD) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
}

/* ------------------------------------------------------------------ main */

void app_main(void)
{
    /* First: the TX line toward Caravel pad 5 must not be driven (see header). */
    pin_high_z(ESP_TO_CARAVEL_RX_GPIO);

    s_lock = xSemaphoreCreateMutex();
    uart_setup();

    usb_serial_jtag_driver_config_t ucfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&ucfg));

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    wifi_ap_start();
    http_start();

    xTaskCreate(uart_rx_task, "uart_rx", 4096, NULL, 10, NULL);
    xTaskCreate(usb_rx_task, "usb_rx", 3072, NULL, 9, NULL);
    xTaskCreate(tcp_task, "tcp", 4096, NULL, 8, NULL);
    if (CONFIG_SE_TX_ARM_DELAY_MS > 0)
        xTaskCreate(arm_delay_task, "arm", 2048, NULL, 5, NULL);
}
