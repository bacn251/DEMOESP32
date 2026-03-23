/*  WiFi: NVS → STA (10s timeout) → SoftAP fallback + Web config
 *
 *  Boot flow:
 *    1. Init NVS
 *    2. Load ssid/pass từ NVS
 *       ├─ OK  → connect STA (timeout 10 s)
 *       │        ├─ OK   → chạy bình thường
 *       │        └─ FAIL → bật SoftAP
 *       └─ FAIL → bật SoftAP
 *    3. SoftAP + HTTP server: form nhập SSID/pass → lưu NVS → reboot
 */

#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_mac.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "lwip/err.h"
#include "lwip/sys.h"
#include "esp_http_server.h"
#include "esp_netif.h"

/* ---------- Cấu hình SoftAP dự phòng ---------- */
#define AP_SSID      "ESP32-Config"
#define AP_PASS      ""          /* để trống = open */
#define AP_CHANNEL   1
#define AP_MAX_CONN  4

/* ---------- Timeout kết nối STA (ms) ----------- */
#define STA_CONNECT_TIMEOUT_MS  10000

/* ---------- NVS namespace / key ---------------- */
#define NVS_NAMESPACE  "wifi_cfg"
#define NVS_KEY_SSID   "ssid"
#define NVS_KEY_PASS   "pass"

static const char *TAG = "wifi_boot";

/* ---------- Event group để chờ kết quả STA ----- */
static EventGroupHandle_t s_wifi_eg;
#define WIFI_CONNECTED_BIT  BIT0
#define WIFI_FAIL_BIT       BIT1

/* ================================================
 *  NVS helpers
 * ============================================= */
static esp_err_t nvs_load_wifi(char *ssid, size_t ssid_sz,
                                char *pass, size_t pass_sz)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) return err;

    err = nvs_get_str(h, NVS_KEY_SSID, ssid, &ssid_sz);
    if (err == ESP_OK)
        err = nvs_get_str(h, NVS_KEY_PASS, pass, &pass_sz);

    nvs_close(h);
    return err;
}

static esp_err_t nvs_save_wifi(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    err = nvs_set_str(h, NVS_KEY_SSID, ssid);
    if (err == ESP_OK) err = nvs_set_str(h, NVS_KEY_PASS, pass);
    if (err == ESP_OK) err = nvs_commit(h);

    nvs_close(h);
    return err;
}

/* ================================================
 *  Event handler chung
 * ============================================= */
static void wifi_event_handler(void *arg, esp_event_base_t base,
                               int32_t id, void *data)
{
    if (base == WIFI_EVENT)
    {
        switch (id)
        {
        case WIFI_EVENT_STA_START:
            esp_wifi_connect();
            break;
        case WIFI_EVENT_STA_DISCONNECTED:
            ESP_LOGW(TAG, "STA disconnected → FAIL");
            xEventGroupSetBits(s_wifi_eg, WIFI_FAIL_BIT);
            break;
        case WIFI_EVENT_AP_STACONNECTED:
        {
            wifi_event_ap_staconnected_t *e = data;
            ESP_LOGI(TAG, "AP: client join " MACSTR, MAC2STR(e->mac));
            break;
        }
        case WIFI_EVENT_AP_STADISCONNECTED:
        {
            wifi_event_ap_stadisconnected_t *e = data;
            ESP_LOGI(TAG, "AP: client leave " MACSTR, MAC2STR(e->mac));
            break;
        }
        default: break;
        }
    }
    else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "STA got IP: " IPSTR, IP2STR(&e->ip_info.ip));
        xEventGroupSetBits(s_wifi_eg, WIFI_CONNECTED_BIT);
    }
}

/* ================================================
 *  Kết nối STA, trả về true nếu thành công
 * ============================================= */
static bool wifi_connect_sta(const char *ssid, const char *pass)
{
    s_wifi_eg = xEventGroupCreate();

    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL, NULL));

    wifi_config_t wcfg = {0};
    strncpy((char *)wcfg.sta.ssid,     ssid, sizeof(wcfg.sta.ssid) - 1);
    strncpy((char *)wcfg.sta.password, pass, sizeof(wcfg.sta.password) - 1);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wcfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Đang kết nối STA SSID=\"%s\" (timeout %d s)…",
             ssid, STA_CONNECT_TIMEOUT_MS / 1000);

    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_eg,
        WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
        pdFALSE, pdFALSE,
        pdMS_TO_TICKS(STA_CONNECT_TIMEOUT_MS));

    return (bits & WIFI_CONNECTED_BIT) != 0;
}

/* ================================================
 *  SoftAP
 * ============================================= */
static void start_softap(void)
{
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, NULL));

    wifi_config_t ap_cfg = {
        .ap = {
            .ssid         = AP_SSID,
            .ssid_len     = strlen(AP_SSID),
            .channel      = AP_CHANNEL,
            .password     = AP_PASS,
            .max_connection = AP_MAX_CONN,
            .authmode     = (strlen(AP_PASS) == 0) ? WIFI_AUTH_OPEN
                                                    : WIFI_AUTH_WPA2_PSK,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "SoftAP started: SSID=\"%s\"  IP=192.168.4.1", AP_SSID);
}

/* ================================================
 *  HTTP handlers
 * ============================================= */

/* Trang chủ: form nhập SSID/pass */
static esp_err_t http_get_root(httpd_req_t *req)
{
    const char *html =
        "<!DOCTYPE html><html><head>"
        "<meta charset='utf-8'><title>ESP32 WiFi Config</title>"
        "<style>"
        "body{font-family:sans-serif;max-width:400px;margin:40px auto;padding:0 16px}"
        "h2{color:#1a73e8}input{width:100%;padding:8px;margin:6px 0;box-sizing:border-box}"
        "button{background:#1a73e8;color:#fff;border:none;padding:10px 20px;"
        "border-radius:4px;cursor:pointer;width:100%;font-size:1em}"
        "</style></head><body>"
        "<h2>&#128246; ESP32 WiFi Setup</h2>"
        "<form action='/save' method='POST'>"
        "<label>SSID (t&ecirc;n WiFi):</label>"
        "<input name='ssid' placeholder='MyNetwork' required>"
        "<label>Password:</label>"
        "<input name='pass' type='password' placeholder='matkhau'>"
        "<br><br>"
        "<button type='submit'>L&#432;u &amp; Kh&#7903;i &eth;&#7897;ng l&#7841;i</button>"
        "</form>"
        "</body></html>";

    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, html, strlen(html));
    return ESP_OK;
}

/* POST /save: nhận ssid&pass → NVS → reboot */
static esp_err_t http_post_save(httpd_req_t *req)
{
    char buf[256] = {0};
    size_t to_read = (req->content_len < sizeof(buf) - 1)
                         ? req->content_len : sizeof(buf) - 1;
    int  recv_len = httpd_req_recv(req, buf, to_read);
    if (recv_len <= 0)
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad body");
        return ESP_FAIL;
    }
    buf[recv_len] = '\0';
    ESP_LOGI(TAG, "POST body: %s", buf);

    /* Parse ssid=...&pass=... */
    char ssid[64] = {0}, pass[64] = {0};

    char *p = strstr(buf, "ssid=");
    if (p)
    {
        p += 5;
        char *end = strchr(p, '&');
        size_t len = end ? (size_t)(end - p) : strlen(p);
        if (len >= sizeof(ssid)) len = sizeof(ssid) - 1;
        memcpy(ssid, p, len);
    }

    p = strstr(buf, "pass=");
    if (p)
    {
        p += 5;
        char *end = strchr(p, '&');
        size_t len = end ? (size_t)(end - p) : strlen(p);
        if (len >= sizeof(pass)) len = sizeof(pass) - 1;
        memcpy(pass, p, len);
    }

    ESP_LOGI(TAG, "Lưu NVS ssid=\"%s\"", ssid);
    esp_err_t err = nvs_save_wifi(ssid, pass);

    const char *resp = (err == ESP_OK)
        ? "<!DOCTYPE html><html><body><h2>&#10003; ?ã l&#432;u!</h2>"
          "<p>ESP32 s? kh&#7903;i &#273;&#7897;ng l&#7841;i và k?t n?i WiFi...</p>"
          "</body></html>"
        : "<!DOCTYPE html><html><body><h2>&#10007; L&#7895;i l&#432;u NVS!</h2></body></html>";

    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, resp, strlen(resp));

    if (err == ESP_OK)
    {
        vTaskDelay(pdMS_TO_TICKS(1500));
        esp_restart();
    }
    return ESP_OK;
}

/* ================================================
 *  Khởi động HTTP server (dùng khi SoftAP)
 * ============================================= */
static void start_webserver(void)
{
    httpd_handle_t  server = NULL;
    httpd_config_t  config = HTTPD_DEFAULT_CONFIG();

    if (httpd_start(&server, &config) != ESP_OK)
    {
        ESP_LOGE(TAG, "Không thể khởi động HTTP server!");
        return;
    }

    static const httpd_uri_t uri_root = {
        .uri     = "/",
        .method  = HTTP_GET,
        .handler = http_get_root,
    };
    static const httpd_uri_t uri_save = {
        .uri     = "/save",
        .method  = HTTP_POST,
        .handler = http_post_save,
    };

    httpd_register_uri_handler(server, &uri_root);
    httpd_register_uri_handler(server, &uri_save);

    ESP_LOGI(TAG, "HTTP server sẵn sàng tại http://192.168.4.1");
}

/* ================================================
 *  app_main
 * ============================================= */
void app_main(void)
{
    /* 1. Init NVS */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGW(TAG, "NVS erase and re-init");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Netif + event loop */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* 2. Load ssid/pass từ NVS */
    char ssid[64] = {0}, pass[64] = {0};
    bool need_ap = true;

    ret = nvs_load_wifi(ssid, sizeof(ssid), pass, sizeof(pass));
    if (ret == ESP_OK && strlen(ssid) > 0)
    {
        ESP_LOGI(TAG, "NVS OK – thử kết nối STA: \"%s\"", ssid);

        /* 3a. Thử connect STA (timeout 10 s) */
        if (wifi_connect_sta(ssid, pass))
        {
            ESP_LOGI(TAG, "✓ STA connected – chạy bình thường");
            need_ap = false;
            /* TODO: thêm logic ứng dụng chính ở đây */
        }
        else
        {
            ESP_LOGW(TAG, "✗ STA failed – chuyển sang SoftAP");
            /* Dừng WiFi STA trước khi chuyển AP */
            esp_wifi_stop();
            esp_wifi_deinit();
        }
    }
    else
    {
        ESP_LOGW(TAG, "NVS không có SSID – bật SoftAP ngay");
    }

    /* 3b. Bật SoftAP + web server nếu cần */
    if (need_ap)
    {
        start_softap();
        start_webserver();
        ESP_LOGI(TAG, "Kết nối WiFi \"" AP_SSID "\" rồi vào http://192.168.4.1 để cấu hình");
    }
}
