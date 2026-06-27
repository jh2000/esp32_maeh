#include <cstdlib> // For std::calloc
#include <iostream>
#include <type_traits>
#include <fstream>
#include <string>
#include <vector>
#include <regex>
#include <iomanip>
#include <cmath>
#include <stdio.h>
#include <inttypes.h>
#include <errno.h>
#include <driver/uart.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <driver/i2c_master.h>
#include <driver/temperature_sensor.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>
#include <esp_app_format.h>
#include <esp_camera.h>
#include <esp_check.h>
#include <esp_event.h>
#include <esp_flash_partitions.h>
// #include <esp_heap_trace.h>
#include <esp_heap_caps.h>
#include <esp_http_client.h>
#include <esp_http_server.h>
#include <esp_netif.h>
#include <esp_netif_sntp.h>
#include <esp_mac.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_sleep.h>
#include <esp_sntp.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_tls.h>
#include <soc/rtc_cntl_reg.h>
#include <soc/rtc.h>
#include <sys/param.h>
#include <iot_eth.h>
#include <iot_eth_netif_glue.h>
#include <neopixel.h>
#include "nvs_flash.h"
#include <onewire_bus.h>
#include <cJSON.h>
#include <ds18b20.h>
#include <esp_wifi.h>
#include <nmea_parser.h>
// #include "usb/usb_host.h"
// #include "usb/uvc_host.h"
// #include "app_uvc.h"
// #include "app_https.h"
/*
GPIO0   ESP_BOOT "Taster 1"
GPIO1   BAT_ADC via R86 "NC" --> Onewire DS18B20
GPIO2   AIS_RESET
GPIO3   AIS_TX
GPIO4   TFCard CMD Pin --> ADSB_TX
GPIO5   TFCard CLK Pin --> ADSB_RTS
GPIO6   TFCard D0 Pin  --> ADSB_RESET
GPIO7   Kamera Y2
GPIO8   Kamera Y3
GPIO9   Kamera Y4
GPIO10  Kamera Y5
GPIO11  Kamera Y6
GPIO12  Kamera Y7
GPIO13  Kamera Y8
GPIO14  Kamera Y9
GPIO15  I2C Bus, Kamera SIO_DAT und MAX17048G SDA
GPIO16  I2C Bus, Kamera SIO_CLK und MAX17048G SCL
GPIO17  UART RX, an GSM TX (GPS/NMEA)
GPIO18  UART TX, an GSM RX (GPS/NMEA)
GPIO19  USB Neg. an GSM CDC
GPIO20  USB Pos. an GSM CDC
GPIO21  BAT_SET Parallelschalter (Modem ein/aus)
GPIO22  ?
GPIO23  ?
GPIO24  ?
GPIO25  ?
GPIO26  NC / PSRAM
GPIO27  NC / PSRAM
GPIO28  NC / PSRAM
GPIO29  NC / PSRAM
GPIO30  NC / PSRAM
GPIO31  NC / PSRAM
GPIO32  NC / PSRAM
GPIO33  NC / PSRAM
GPIO34  NC / PSRAM
GPIO35  NC / PSRAM
GPIO36  NC / PSRAM
GPIO37  NC / PSRAM
GPIO38  WS2812B (RGB-Led)
GPIO39  Kamera XCLK
GPIO40  UART an GSM RI
GPIO41  Kamera HRef
GPIO42  Kamera VSync
GPIO43  UART0 TX // Konsolenoutput
GPIO44  UART0 RX (vom UART nicht gelesen) --> Kamera Power
GPIO45  UART an GSM DTR
GPIO46  Kamera PCLK
*/

#define PART_BOUNDARY "123456789000000000000987654321"
static const char *_STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *_STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *_STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

#define MAX_RESOLUTION 10

#define EXAMPLE_USB_HOST_PRIORITY (15)
#define EXAMPLE_RECORDING_LENGTH_S (5) // This example will enable the stream, run it for EXAMPLE_RECORDING_LENGTH_S and then stop it

#define TASK_CORE_RUN 1

#define BUFFSIZE 1024
#define HASH_LEN 32 /* SHA-256 digest length */
#define ONEWIRE_MAX_DS18B20 4
#ifndef CONFIG_SYSCONFIG_DS18B20
#define CONFIG_SYSCONFIG_DS18B20 0
#endif
#ifndef CONFIG_SYSCONFIG_CAM
#define CONFIG_SYSCONFIG_CAM 0
#endif
#ifndef CONFIG_SYSCONFIG_GPS
#define CONFIG_SYSCONFIG_GPS 0
#endif
#ifndef CONFIG_SYSCONFIG_RGB
#define CONFIG_SYSCONFIG_RGB 0
#endif
#define EVENT_GOT_IP_BIT (BIT0)

#define WIFI_AUTHMODE WIFI_AUTH_WPA2_PSK

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT BIT1

#define TIME_ZONE (+1)   // Berlin Time
#define YEAR_BASE (2000) // date in GPS starts from 2000

#define PIXEL_COUNT 1

uart_port_t NMEA_UART = UART_NUM_1;
uart_port_t GPS_UART_A = UART_NUM_1;
uart_port_t GPS_UART_B = UART_NUM_2;

QueueHandle_t gps_uart_a_queue;
QueueHandle_t gps_uart_b_queue;
/*
// Private function prototypes
static bool frame_callback(const uvc_host_frame_t *frame, void *user_ctx);
static void stream_callback(const uvc_host_stream_event_data_t *event, void *user_ctx);

// Private variables
static QueueHandle_t rx_frames_queue;
static bool dev_connected = false;
*/
static const int WIFI_RETRY_ATTEMPT = 3;
static int wifi_retry_count = 0;
static esp_netif_t *netif = NULL;

static esp_event_handler_instance_t ip_event_handler;
static esp_event_handler_instance_t wifi_event_handler;
static EventGroupHandle_t s_wifi_event_group = NULL;
int rssi = -127;
esp_app_desc_t running_app_info;
char hash_print[HASH_LEN * 2 + 1];
int ds18b20_device_num = 0;
float temperature[ONEWIRE_MAX_DS18B20] = {-99.0};
ds18b20_device_handle_t ds18b20s[ONEWIRE_MAX_DS18B20];
onewire_device_address_t ds18b20_address[ONEWIRE_MAX_DS18B20];

temperature_sensor_handle_t temp_handle = NULL;
temperature_sensor_config_t temp_sensor_config = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
double esp_temp = -99.00;

struct
{
    uint32_t main = 4096;
    uint32_t ds18b20 = 8192;
    uint32_t config = 16384;
    uint32_t ota = 16384;
    uint32_t gps = 16384;
    uint32_t cam = 16384;
    uint32_t rgb = 16384;
} TaskStack;

TaskHandle_t Task_main;
TaskHandle_t Task_ds18b20;
TaskHandle_t Task_config;
TaskHandle_t Task_OTA;
TaskHandle_t Task_gps;
TaskHandle_t Task_rgb;
TaskHandle_t Task_cam;
bool init_boot = 0;
bool cam_reinit = false;
int ota_running = 0;
int free_mem = 0;
static const char *TAG = "ESP32_MÄH";
int log_msgs = 0;
int failcounter = 0;

/*enum loglevel_t
{
    LOG_NONE = 0,
    LOG_ERROR = 1,
    LOG_WARN = 2,
    LOG_INFO = 3,
    LOG_DEBUG = 4
};*/

typedef struct
{
    loglevel_t loglevel;
    const char *logip;
    in_port_t logport;
    bool firmware;
    bool firmware_force;
    int config_update;
    bool ds18b20;
    int ds18b20_interval;
    bool gps;
    bool cam;
    int caminterval;
    int cam_jpegquality;
    framesize_t cam_framesize;
    bool cam_lens;
    bool rgb;
} sys_config_t;

sys_config_t sys_config = {
    .loglevel = (loglevel_t)CONFIG_SYSCONFIG_LOGLEVEL,
    .logip = CONFIG_SYSCONFIG_LOGIP,
    .logport = CONFIG_SYSCONFIG_LOGPORT,
    .firmware = false,
    .firmware_force = false,
    .config_update = CONFIG_SYSCONFIG_UPDATEINT,
    .ds18b20 = CONFIG_SYSCONFIG_DS18B20,
    .ds18b20_interval = CONFIG_SYSCONFIG_DS18B20_INT,
    .gps = CONFIG_SYSCONFIG_GPS,
    .cam = CONFIG_SYSCONFIG_CAM,
    .caminterval = CONFIG_SYSCONFIG_CAM_INT,
    .cam_jpegquality = CONFIG_SYSCONFIG_CAM_QUAL,
    .cam_framesize = FRAMESIZE_UXGA,
    .cam_lens = false,
    .rgb = CONFIG_SYSCONFIG_RGB};
#define MAX_HTTP_OUTPUT_BUFFER 1024
esp_err_t _http_sync_event_handler(esp_http_client_event_t *evt);

time_t now;
struct tm timeinfo;
int log_sock = 0;
char strftime_buf[64];
struct sockaddr_in log_dest_addr;

esp_http_client_config_t _server_config = {
    .url = CONFIG_UPLOAD_SERVER_URL,
    .method = HTTP_METHOD_POST,
    .timeout_ms = 5000,
    .buffer_size = 1024,
    .buffer_size_tx = 1024,
    .is_async = false,
    .use_global_ca_store = true,
    .skip_cert_common_name_check = true,
};
esp_http_client_handle_t _server_client = NULL;
gps_t *gps = NULL;

float voltage = 0, percent = 99.9, crate = 0;

uint8_t fw_sha_256[HASH_LEN] = {0};

/*an ota data write buffer ready to write to the flash*/
static char ota_write_data[BUFFSIZE + 1] = {0};

esp_err_t wifi_init(void);

esp_err_t wifi_connect(char *wifi_ssid, char *wifi_password);

esp_err_t wifi_disconnect(void);

esp_err_t wifi_deinit(void);

iot_eth_handle_t eth_handle = NULL;

uint8_t wheel = 0;

tNeopixelContext neopixel;

static void task_main(void *pvParameters);
static void task_ds18b20(void *pvParameters);
static void task_config(void *pvParameters);
static void task_ota(void *pvParameter);
static void task_gps(void *pvParameter);
static void task_rgb(void *pvParameter);
static void task_cam(void *pvParameter);
uint32_t UDP_LOG(const char *tag, loglevel_t loglevel, char *msg, ...);
double toDouble(float floatValue, int precision);
int free_mem2 = 0;

#define Y2_GPIO_NUM 11
#define Y3_GPIO_NUM 9
#define Y4_GPIO_NUM 8
#define Y5_GPIO_NUM 10
#define Y6_GPIO_NUM 12
#define Y7_GPIO_NUM 18
#define Y8_GPIO_NUM 17
#define Y9_GPIO_NUM 16
#define XCLK_GPIO_NUM 15
#define HREF_GPIO_NUM 7
#define VSYNC_GPIO_NUM 6
#define PCLK_GPIO_NUM 13
#define SCCB_SDA_NUM 4
#define SCCB_SCL_NUM 5

static camera_config_t camera_config = {
    .pin_pwdn = -1,            // NC Camera PDDN is not used, the PMU controls its power.
    .pin_reset = -1,           // NC
    .pin_xclk = XCLK_GPIO_NUM, // GPIO39
    .pin_sccb_sda = SCCB_SDA_NUM,
    .pin_sccb_scl = SCCB_SCL_NUM,

    .pin_d7 = Y9_GPIO_NUM,       // GPIO14
    .pin_d6 = Y8_GPIO_NUM,       // GPIO13
    .pin_d5 = Y7_GPIO_NUM,       // GPIO12
    .pin_d4 = Y6_GPIO_NUM,       // GPIO11
    .pin_d3 = Y5_GPIO_NUM,       // GPIO10
    .pin_d2 = Y4_GPIO_NUM,       // GPIO9
    .pin_d1 = Y3_GPIO_NUM,       // GPIO8
    .pin_d0 = Y2_GPIO_NUM,       // GPIO7
    .pin_vsync = VSYNC_GPIO_NUM, // GPIO42
    .pin_href = HREF_GPIO_NUM,   // GPIO41
    .pin_pclk = PCLK_GPIO_NUM,   // GPIO46

    .xclk_freq_hz = 20000000, // 20000000
    .ledc_timer = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,

    .pixel_format = PIXFORMAT_JPEG,             // YUV422,GRAYSCALE,RGB565,JPEG
    .frame_size = sys_config.cam_framesize,     // FRAMESIZE_UXGA,     // 1600x1200,    // QQVGA-UXGA, For ESP32, do not use sizes above QVGA when not JPEG. The performance of the ESP32-S series has improved a lot, but JPEG mode always gives better frame rates.
    .jpeg_quality = sys_config.cam_jpegquality, // 0-63, for OV series camera sensors, lower number means higher quality
    .fb_count = 2,                              // When jpeg mode is used, if fb_count more than one, the driver will work in continuous mode.
    .grab_mode = CAMERA_GRAB_LATEST,            // CAMERA_GRAB_LATEST. Sets when buffers should be filled
    .sccb_i2c_port = I2C_NUM_0};

/**
 * @brief Configuration of the UVC stream
 *
 * Update the vs_format to match your camera's capabilities.
 * The example will try to open the camera with the specified resolution and FPS.
 */
/*static const uvc_host_stream_config_t stream_config = {
    .event_cb = stream_callback,
    .frame_cb = frame_callback,
    .user_ctx = &rx_frames_queue,
    .usb = {
        .vid = UVC_HOST_ANY_VID, // Set to 0 to match any VID
        .pid = UVC_HOST_ANY_PID, // Set to 0 to match any PID
        .uvc_stream_index = 0,    Index of UVC function you want to use. Set to 0 to use first available UVC function.
                                    Setting this to >= 1 will only work if the camera has multiple UVC functions (eg. multiple image sensors in one USB device) */
/*    },
    .vs_format = {
// Note: For Full-Speed targets, only limited set of formats might be supported by the camera.
// Check the camera's Configuration descriptor for supported formats and resolutions.
#if CONFIG_SPIRAM
        .h_res = 640,
        .v_res = 480,
#else
        .h_res = 320,
        .v_res = 240,
#endif
        .fps = 30,
        .format = UVC_VS_FORMAT_MJPEG,
    },
    .advanced = {
//        .frame_size = 0,       // == 0: Use dwMaxVideoFrameSize from format negotiation result (might be too large)
//                                 >= 0: Use user provide frame size -> can save RAM, but occasionally a frame can overflow */
/*#if CONFIG_SPIRAM
        .number_of_frame_buffers = 3,         // Use triple buffering scheme if SPIRAM is available
        .frame_size = 0,                      // == 0: Use dwMaxVideoFrameSize from format negotiation result (might be too large)
        .frame_heap_caps = MALLOC_CAP_SPIRAM, // Use SPIRAM for frame buffers
        .number_of_urbs = 3,                  // 3x 10kB URBs is usually enough, even for higher resolutions
        .urb_size = 10 * 1024,                // Larger values result in less frequent interrupts at the cost of memory consumption
#else
        .number_of_frame_buffers = 2, // Use double buffering scheme if SPIRAM is not available
        .frame_size = 0,              // == 0: Use dwMaxVideoFrameSize from format negotiation result (might be too large)
        .number_of_urbs = 2,          // 2x 2kB URBs for memory constrained applications
        .urb_size = 2 * 1024,         // Larger values result in less frequent interrupts at the cost of memory consumption
#endif
    },
};
*/
esp_err_t jpg_stream_httpd_handler(httpd_req_t *req)
{
    camera_fb_t *fb = NULL;
    esp_err_t res = ESP_OK;
    size_t _jpg_buf_len;
    uint8_t *_jpg_buf;
    char *part_buf[64];
    static int64_t last_frame = 0;
    if (!last_frame)
    {
        last_frame = esp_timer_get_time();
    }

    res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
    if (res != ESP_OK)
    {
        return res;
    }

    while (true)
    {
        fb = esp_camera_fb_get();
        if (!fb)
        {
            ESP_LOGE(TAG, "Camera capture failed");
            res = ESP_FAIL;
            break;
        }
        if (fb->format != PIXFORMAT_JPEG)
        {
            bool jpeg_converted = frame2jpg(fb, 80, &_jpg_buf, &_jpg_buf_len);
            if (!jpeg_converted)
            {
                ESP_LOGE(TAG, "JPEG compression failed");
                esp_camera_fb_return(fb);
                res = ESP_FAIL;
            }
        }
        else
        {
            _jpg_buf_len = fb->len;
            _jpg_buf = fb->buf;
        }

        if (res == ESP_OK)
        {
            res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
        }
        if (res == ESP_OK)
        {
            size_t hlen = snprintf((char *)part_buf, 64, _STREAM_PART, _jpg_buf_len);

            res = httpd_resp_send_chunk(req, (const char *)part_buf, hlen);
        }
        if (res == ESP_OK)
        {
            res = httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len);
        }
        if (fb->format != PIXFORMAT_JPEG)
        {
            free(_jpg_buf);
        }
        esp_camera_fb_return(fb);
        if (res != ESP_OK)
        {
            break;
        }
        int64_t fr_end = esp_timer_get_time();
        int64_t frame_time = fr_end - last_frame;
        last_frame = fr_end;
        frame_time /= 1000;
        ESP_LOGI(TAG, "MJPG: %uKB %ums (%.1ffps)",
                 (uint32_t)(_jpg_buf_len / 1024),
                 (uint32_t)frame_time, 1000.0 / (uint32_t)frame_time);
    }

    last_frame = 0;
    return res;
}

httpd_uri_t uri_get = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = jpg_stream_httpd_handler,
    .user_ctx = NULL};
httpd_handle_t setup_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t stream_httpd = NULL;

    if (httpd_start(&stream_httpd, &config) == ESP_OK)
    {
        httpd_register_uri_handler(stream_httpd, &uri_get);
    }

    return stream_httpd;
}

/*
static bool frame_callback(const uvc_host_frame_t *frame, void *user_ctx)
{
    assert(frame);
    assert(user_ctx);
    QueueHandle_t frame_q = *((QueueHandle_t *)user_ctx);

    // Send the received frame to queue for further processing
    ESP_LOGD(TAG, "Frame callback! data len: %d", frame->data_len);
    BaseType_t result = xQueueSendToBack(frame_q, &frame, 0);
    if (pdPASS != result)
    {
        ESP_LOGW(TAG, "Queue full, losing frame"); // This should never happen
        return true;                               // We will not process this frame, return it immediately
    }
    return false; // We only passed the frame to Queue, so we must return false and call uvc_host_frame_return() later
}

static void stream_callback(const uvc_host_stream_event_data_t *event, void *user_ctx)
{
    switch (event->type)
    {
    case UVC_HOST_TRANSFER_ERROR:
        ESP_LOGE(TAG, "USB error has occurred, err_no = %i", event->transfer_error.error);
        break;
    case UVC_HOST_DEVICE_DISCONNECTED:
        ESP_LOGI(TAG, "Device suddenly disconnected");
        dev_connected = false;
        ESP_ERROR_CHECK(uvc_host_stream_close(event->device_disconnected.stream_hdl));
        break;
    case UVC_HOST_FRAME_BUFFER_OVERFLOW:
        // The Frame was discarded because it exceeded the available frame buffer size.
        // To resolve this, increase the `frame_size` parameter in `uvc_host_stream_config_t.advanced` to allocate a larger buffer.
        ESP_LOGW(TAG, "Frame buffer overflow");
        break;
    case UVC_HOST_FRAME_BUFFER_UNDERFLOW:
        // The Frame was discarded because no available buffer was free for storage.
        // To resolve this, either optimize your processing speed or increase the `number_of_frame_buffers` parameter in
        // `uvc_host_stream_config_t.advanced` to allocate additional buffers.
        ESP_LOGW(TAG, "Frame buffer underflow");
        break;
    default:
        ESP_LOGW(TAG, "Unsupported UVC event: %d (possibly suspend/resume)", event->type);
        break;
    }
}

static void usb_lib_task(void *arg)
{
    while (1)
    {
        // Start handling system events
        uint32_t event_flags;
        usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS)
        {
            usb_host_device_free_all();
        }
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_ALL_FREE)
        {
            ESP_LOGI(TAG, "USB: All devices freed");
            // Continue handling USB events to allow device reconnection
        }
    }
}

static void frame_handling_task(void *arg)
{
    const uvc_host_stream_config_t *stream_config = (const uvc_host_stream_config_t *)arg;
    QueueHandle_t frame_q = *((QueueHandle_t *)(stream_config->user_ctx));

    // This is the main program loop, it tries to open the UVC device and start streaming
    while (true)
    {
        uvc_host_stream_hdl_t uvc_stream = NULL;

        ESP_LOGI(TAG, "Opening UVC device 0x%04X:0x%04X %dx%d@%2.1fFPS...",
                 stream_config->usb.vid, stream_config->usb.pid, stream_config->vs_format.h_res, stream_config->vs_format.v_res, stream_config->vs_format.fps);
        esp_err_t err = uvc_host_stream_open(stream_config, pdMS_TO_TICKS(5000), &uvc_stream);
        if (ESP_OK != err)
        {
            ESP_LOGI(TAG, "Failed to open device");
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }
        dev_connected = true;
        ESP_LOGI(TAG, "UVC Device OPENED!");
        vTaskDelay(pdMS_TO_TICKS(100));
        unsigned count = 0;

        // This is the main processing loop. It enables the stream for EXAMPLE_RECORDING_LENGTH_S seconds and then closes it
        while (true)
        {
            ESP_LOGI(TAG, "Stream start. Iteration %u", count);
            count++;
            uvc_host_stream_start(uvc_stream);
            TickType_t timeout_ticks = pdMS_TO_TICKS(EXAMPLE_RECORDING_LENGTH_S * 1000);
            TimeOut_t stream_timeout;
            vTaskSetTimeOutState(&stream_timeout);

            do
            {
                uvc_host_frame_t *frame;
                if (xQueueReceive(frame_q, &frame, pdMS_TO_TICKS(5000)) == pdPASS)
                {
                    ESP_LOGI(TAG, "New frame! Len: %d", frame->data_len);

                    // Process the frame data here
                    // For example, you can:
                    // - Save the frame to a file
                    // - Send the frame over the network
                    // - Decode the frame (typically MJPEG encoded)
                    // - Display the frame on a screen
                    // - etc.

                    uvc_host_frame_return(uvc_stream, frame);
                }
                else
                {
                    ESP_LOGW(TAG, "Stream: Frame not received on time");
                    break;
                }
            } while (xTaskCheckForTimeOut(&stream_timeout, &timeout_ticks) == pdFALSE);

            if (dev_connected)
            {
                // Stop and wait 2 seconds
                ESP_LOGI(TAG, "Stream stop");
                uvc_host_stream_stop(uvc_stream);
                vTaskDelay(pdMS_TO_TICKS(2000));
            }
            else
            {
                ESP_LOGI(TAG, "device disconnected, breaking");
                break;
            }
        }
    }
}
*/
static void ip_event_cb(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    ESP_LOGI(TAG, "Handling IP event, event code 0x%" PRIx32, event_id);
    switch (event_id)
    {
    case (IP_EVENT_STA_GOT_IP):
    {
        ip_event_got_ip_t *event_ip = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event_ip->ip_info.ip));
        wifi_retry_count = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        break;
    }
    case (IP_EVENT_STA_LOST_IP):
        ESP_LOGI(TAG, "Lost IP");
        break;
    case (IP_EVENT_GOT_IP6):
    {
        ip_event_got_ip6_t *event_ip6 = (ip_event_got_ip6_t *)event_data;
        ESP_LOGI(TAG, "Got IPv6: " IPV6STR, IPV62STR(event_ip6->ip6_info.ip));
        wifi_retry_count = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        break;
    }
    default:
        ESP_LOGI(TAG, "IP event not handled");
        break;
    }
}

static void wifi_event_cb(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    ESP_LOGI(TAG, "Handling Wi-Fi event, event code 0x%" PRIx32, event_id);

    switch (event_id)
    {
    case (WIFI_EVENT_WIFI_READY):
        ESP_LOGI(TAG, "Wi-Fi ready");
        break;
    case (WIFI_EVENT_SCAN_DONE):
        ESP_LOGI(TAG, "Wi-Fi scan done");
        break;
    case (WIFI_EVENT_STA_START):
        ESP_LOGI(TAG, "Wi-Fi started, connecting to AP...");
        esp_wifi_connect();
        break;
    case (WIFI_EVENT_STA_STOP):
        ESP_LOGI(TAG, "Wi-Fi stopped");
        break;
    case (WIFI_EVENT_STA_CONNECTED):
        ESP_LOGI(TAG, "Wi-Fi connected");
        break;
    case (WIFI_EVENT_STA_DISCONNECTED):
        ESP_LOGI(TAG, "Wi-Fi disconnected");
        if (wifi_retry_count < WIFI_RETRY_ATTEMPT)
        {
            ESP_LOGI(TAG, "Retrying to connect to Wi-Fi network...");
            esp_wifi_connect();
            wifi_retry_count++;
        }
        else
        {
            ESP_LOGI(TAG, "Failed to connect to Wi-Fi network");
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }
        break;
    case (WIFI_EVENT_STA_AUTHMODE_CHANGE):
        ESP_LOGI(TAG, "Wi-Fi authmode changed");
        break;
    default:
        ESP_LOGI(TAG, "Wi-Fi event not handled");
        break;
    }
}

esp_err_t wifi_init(void)
{
    // Initialize Non-Volatile Storage (NVS)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    s_wifi_event_group = xEventGroupCreate();

    ret = esp_netif_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize TCP/IP network stack");
        return ret;
    }

    ret = esp_event_loop_create_default();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create default event loop");
        return ret;
    }

    ret = esp_wifi_set_default_wifi_sta_handlers();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set default handlers");
        return ret;
    }

    netif = esp_netif_create_default_wifi_sta();
    if (netif == NULL)
    {
        ESP_LOGE(TAG, "Failed to create default WiFi STA interface");
        return ESP_FAIL;
    }

    // Wi-Fi stack configuration parameters
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &wifi_event_cb,
                                                        NULL,
                                                        &wifi_event_handler));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &ip_event_cb,
                                                        NULL,
                                                        &ip_event_handler));
    return ret;
}

esp_err_t wifi_connect(char *wifi_ssid, char *wifi_password)
{
    wifi_config_t wifi_config = {
        .sta = {
            // this sets the weakest authmode accepted in fast scan mode (default)
            wifi_config.sta.threshold.authmode = WIFI_AUTHMODE,
        },
    };

    strncpy((char *)wifi_config.sta.ssid, wifi_ssid, sizeof(wifi_config.sta.ssid));
    strncpy((char *)wifi_config.sta.password, wifi_password, sizeof(wifi_config.sta.password));

    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));          // default is WIFI_PS_MIN_MODEM
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM)); // default is WIFI_STORAGE_FLASH

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));

    ESP_LOGI(TAG, "Connecting to Wi-Fi network: %s", wifi_config.sta.ssid);
    ESP_ERROR_CHECK(esp_wifi_start());

    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE, pdFALSE, portMAX_DELAY);

    if (bits & WIFI_CONNECTED_BIT)
    {
        ESP_LOGI(TAG, "Connected to Wi-Fi network: %s", wifi_config.sta.ssid);
        return ESP_OK;
    }
    else if (bits & WIFI_FAIL_BIT)
    {
        ESP_LOGE(TAG, "Failed to connect to Wi-Fi network: %s", wifi_config.sta.ssid);
        return ESP_FAIL;
    }

    ESP_LOGE(TAG, "Unexpected Wi-Fi error");
    return ESP_FAIL;
}

esp_err_t wifi_disconnect(void)
{
    if (s_wifi_event_group)
    {
        vEventGroupDelete(s_wifi_event_group);
    }

    return esp_wifi_disconnect();
}

esp_err_t wifi_deinit(void)
{
    esp_err_t ret = esp_wifi_stop();
    if (ret == ESP_ERR_WIFI_NOT_INIT)
    {
        ESP_LOGE(TAG, "Wi-Fi stack not initialized");
        return ret;
    }

    ESP_ERROR_CHECK(esp_wifi_deinit());
    ESP_ERROR_CHECK(esp_wifi_clear_default_wifi_driver_and_handlers(netif));
    esp_netif_destroy(netif);

    ESP_ERROR_CHECK(esp_event_handler_instance_unregister(IP_EVENT, ESP_EVENT_ANY_ID, ip_event_handler));
    ESP_ERROR_CHECK(esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler));

    return ESP_OK;
}

void heap_stat(char *marker_name)
{
    //   int free_mem_old;
    //   free_mem_old = free_mem2;
    //   free_mem2 = esp_get_free_internal_heap_size();
    //   ESP_LOGI(TAG, "%s Free mem: %i diff: %i", marker_name, free_mem_old, free_mem2 - free_mem_old);
}

void ota_confirm()
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t ota_state;
    if (esp_ota_get_state_partition(running, &ota_state) == ESP_OK)
    {
        if (ota_state == ESP_OTA_IMG_PENDING_VERIFY)
        {
            esp_ota_mark_app_valid_cancel_rollback();
            UDP_LOG(TAG, LOG_INFO, "Firmware update successfull... keeping flash.");
        }
    }
}
void vTaskGetRunTimeStats2(char *pcWriteBuffer)
{
    TaskStatus_t *pxTaskStatusArray;
    UBaseType_t uxArraySize, x;
    configRUN_TIME_COUNTER_TYPE ulTotalTime, ulStatsAsPercentage;

    /*
     * PLEASE NOTE:
     *
     * This function is provided for convenience only, and is used by many
     * of the demo applications.  Do not consider it to be part of the
     * scheduler.
     *
     * vTaskGetRunTimeStats() calls uxTaskGetSystemState(), then formats part
     * of the uxTaskGetSystemState() output into a human readable table that
     * displays the amount of time each task has spent in the Running state
     * in both absolute and percentage terms.
     *
     * vTaskGetRunTimeStats() has a dependency on the sprintf() C library
     * function that might bloat the code size, use a lot of stack, and
     * provide different results on different platforms.  An alternative,
     * tiny, third party, and limited functionality implementation of
     * sprintf() is provided in many of the FreeRTOS/Demo sub-directories in
     * a file called printf-stdarg.c (note printf-stdarg.c does not provide
     * a full snprintf() implementation!).
     *
     * It is recommended that production systems call uxTaskGetSystemState()
     * directly to get access to raw stats data, rather than indirectly
     * through a call to vTaskGetRunTimeStats().
     */

    /* Make sure the write buffer does not contain a string. */
    *pcWriteBuffer = (char)0x00;

    /* Take a snapshot of the number of tasks in case it changes while this
     * function is executing. */
    uxArraySize = uxTaskGetNumberOfTasks();

    /* Allocate an array index for each task.  NOTE!  If
     * configSUPPORT_DYNAMIC_ALLOCATION is set to 0 then pvPortMalloc() will
     * equate to NULL. */
    pxTaskStatusArray = (TaskStatus_t *)pvPortMalloc(uxArraySize * sizeof(TaskStatus_t)); /*lint !e9079 All values returned by pvPortMalloc() have at least the alignment required by the MCU's stack and this allocation allocates a struct that has the alignment requirements of a pointer. */

    if (pxTaskStatusArray != NULL)
    {
        /* Generate the (binary) data. */
        uxArraySize = uxTaskGetSystemState(pxTaskStatusArray, uxArraySize, &ulTotalTime);

        /* For percentage calculations. */
        ulTotalTime /= 100UL;

        /* Avoid divide by zero errors. */
        if (ulTotalTime > 0UL)
        {
            /* Create a human readable table from the binary data. */
            for (x = 0; x < uxArraySize; x++)
            {
                /* What percentage of the total run time has the task used?
                 * This will always be rounded down to the nearest integer.
                 * ulTotalRunTime has already been divided by 100. */
                ulStatsAsPercentage = pxTaskStatusArray[x].ulRunTimeCounter / ulTotalTime;

                /* Write the task name to the string, padding with
                 * spaces so it can be printed in tabular form more
                 * easily. */
                //     pcWriteBuffer = pxTaskStatusArray[ x ].pcTaskName;
                UBaseType_t high = uxTaskGetStackHighWaterMark(pxTaskStatusArray[x].xHandle);

                if (ulStatsAsPercentage > 0UL)
                {
                    /* sizeof( int ) == sizeof( long ) so a smaller
                     * printf() library can be used. */
                    sprintf(pcWriteBuffer, "%s\t%u\t\t%u%%\t\t%i\r\n", pxTaskStatusArray[x].pcTaskName, (unsigned int)pxTaskStatusArray[x].ulRunTimeCounter, (unsigned int)ulStatsAsPercentage, high); /*lint !e586 sprintf() allowed as this is compiled with many compilers and this is a utility function only - not part of the core kernel implementation. */
                }
                else
                {
                    /* If the percentage is zero here then the task has
                     * consumed less than 1% of the total run time. */
                    /* sizeof( int ) == sizeof( long ) so a smaller
                     * printf() library can be used. */
                    sprintf(pcWriteBuffer, "%s\t%u\t\t<1%%\t\t%i\r\n", pxTaskStatusArray[x].pcTaskName, (unsigned int)pxTaskStatusArray[x].ulRunTimeCounter, high); /*lint !e586 sprintf() allowed as this is compiled with many compilers and this is a utility function only - not part of the core kernel implementation. */
                }

                pcWriteBuffer += strlen(pcWriteBuffer); /*lint !e9016 Pointer arithmetic ok on char pointers especially as in this case where it best denotes the intent of the code. */
            }
        }

        /* Free the array again.  NOTE!  If configSUPPORT_DYNAMIC_ALLOCATION
         * is 0 then vPortFree() will be #defined to nothing. */
        vPortFree(pxTaskStatusArray);
    }
}

esp_err_t _http_sync_event_handler(esp_http_client_event_t *evt)
{
    static char *output_buffer; // Buffer to store response of http request from event handler
    static int output_len;      // Stores number of bytes read
    esp_err_t err;
    switch (evt->event_id)
    {
    case HTTP_EVENT_ERROR:
        ESP_LOGD(TAG, "HTTP_EVENT_ERROR");
        break;
    case HTTP_EVENT_ON_CONNECTED:
        ESP_LOGD(TAG, "HTTP_EVENT_ON_CONNECTED");
        break;
    case HTTP_EVENT_HEADER_SENT:
        ESP_LOGD(TAG, "HTTP_EVENT_HEADER_SENT");
        break;
    case HTTP_EVENT_ON_HEADER:
        ESP_LOGD(TAG, "HTTP_EVENT_ON_HEADER, key=%s, value=%s", evt->header_key, evt->header_value);
        break;
    case HTTP_EVENT_ON_DATA:
        //    ESP_LOGI(TAG, "HTTP_EVENT_ON_DATA, len=%d data=%s", evt->data_len,evt->data);
        // Clean the buffer in case of a new request
        if (output_len == 0 && evt->user_data)
        {
            // we are just starting to copy the output data into the use
            memset(evt->user_data, 0, MAX_HTTP_OUTPUT_BUFFER);
        }
        /*
         *  Check for chunked encoding is added as the URL for chunked encoding used in this example returns binary data.
         *  However, event handler can also be used in case chunked encoding is used.
         */
        if (!esp_http_client_is_chunked_response(evt->client))
        {
            // If user_data buffer is configured, copy the response into the buffer
            int copy_len = 0;
            if (evt->user_data)
            {
                // The last byte in evt->user_data is kept for the NULL character in case of out-of-bound access.
                copy_len = MIN(evt->data_len, (MAX_HTTP_OUTPUT_BUFFER - output_len));
                if (copy_len)
                {
                    memcpy(evt->user_data + output_len, evt->data, copy_len);
                    ESP_LOGI(TAG, "HTTP_EVENT_ON_DATA, userbuff len=%d data=%s", copy_len, evt->user_data);
                }
            }
            else
            {
                int content_len = esp_http_client_get_content_length(evt->client);
                if (output_buffer == NULL)
                {
                    // We initialize output_buffer with 0 because it is used by strlen() and similar functions therefore should be null terminated.
                    output_buffer = (char *)calloc(content_len + 1, sizeof(char));
                    output_len = 0;
                    if (output_buffer == NULL)
                    {
                        ESP_LOGE(TAG, "Failed to allocate memory for output buffer");
                        return ESP_FAIL;
                    }
                }
                copy_len = MIN(evt->data_len, (content_len - output_len));
                if (copy_len)
                {
                    memcpy(output_buffer + output_len, evt->data, copy_len);
                }
            }
            output_len += copy_len;
        }

        break;
    case HTTP_EVENT_ON_FINISH:
        ESP_LOGD(TAG, "HTTP_EVENT_ON_FINISH");
        if (output_buffer != NULL)
        {
            free(output_buffer);
            output_buffer = NULL;
        }
        output_len = 0;
        break;
    case HTTP_EVENT_DISCONNECTED:
    {
        ESP_LOGD(TAG, "HTTP_EVENT_DISCONNECTED");
        int mbedtls_err = 0;
        err = esp_tls_get_and_clear_last_error((esp_tls_error_handle_t)evt->data, &mbedtls_err, NULL);
        if (err != 0)
        {
            ESP_LOGE(TAG, "Last esp error code: 0x%x", err);
            ESP_LOGE(TAG, "Last mbedtls failure: 0x%x", mbedtls_err);
        }
        if (output_buffer != NULL)
        {
            free(output_buffer);
            output_buffer = NULL;
        }
        output_len = 0;
        break;
    }
    case HTTP_EVENT_REDIRECT:
    {
        ESP_LOGD(TAG, "HTTP_EVENT_REDIRECT");
        esp_http_client_set_header(evt->client, "From", "user@example.com");
        esp_http_client_set_header(evt->client, "Accept", "text/html");
        esp_http_client_set_redirection(evt->client);
        break;
    }
    default:
        break;
    }
    return ESP_OK;
}

esp_err_t _http_traccar_event_handle(esp_http_client_event_t *evt)
{
    switch (evt->event_id)
    {
    case HTTP_EVENT_ERROR:
        ESP_LOGI(TAG, "HTTP_EVENT_ERROR");
        break;
    case HTTP_EVENT_ON_CONNECTED:
        ESP_LOGI(TAG, "HTTP_EVENT_ON_CONNECTED");
        break;
    case HTTP_EVENT_HEADER_SENT:
        ESP_LOGI(TAG, "HTTP_EVENT_HEADER_SENT");
        break;
    case HTTP_EVENT_ON_HEADER:
        ESP_LOGI(TAG, "HTTP_EVENT_ON_HEADER");
        printf("%.*s", evt->data_len, (char *)evt->data);
        break;
    case HTTP_EVENT_ON_DATA:
        ESP_LOGI(TAG, "HTTP_EVENT_ON_DATA, len=%d", evt->data_len);
        if (!esp_http_client_is_chunked_response(evt->client))
        {
            printf("%.*s", evt->data_len, (char *)evt->data);
        }

        break;
    case HTTP_EVENT_ON_FINISH:
        ESP_LOGI(TAG, "HTTP_EVENT_ON_FINISH");
        break;
    case HTTP_EVENT_DISCONNECTED:
        ESP_LOGI(TAG, "HTTP_EVENT_DISCONNECTED");
        break;
    case HTTP_EVENT_REDIRECT:
    {
        ESP_LOGD(TAG, "HTTP_EVENT_REDIRECT");
        esp_http_client_set_header(evt->client, "From", "user@example.com");
        esp_http_client_set_header(evt->client, "Accept", "text/html");
        esp_http_client_set_redirection(evt->client);
        break;
    }
    }
    return ESP_OK;
}

uint32_t UDP_LOG(const char *tag, loglevel_t loglevel, char *msg, ...)
{
    int err = 0;
    if (loglevel <= sys_config.loglevel)
    {
        if (log_sock < 0)
        {
            ESP_LOGE(tag, "Log Socket not initialized!");
        }
        else
        {
            va_list param;
            char udp_msg[900];
            char udp_msg_out[1024];
            va_start(param, msg);
            vsnprintf(udp_msg, sizeof(udp_msg), msg, param);
            va_end(param);

            char level_symbol[] = "NEWID"; // Null, Error, Warning, Info, Debug
            snprintf(udp_msg_out, sizeof(udp_msg_out), "%05i (%s) (%c)%s: %s\n\r", log_msgs, strftime_buf, level_symbol[loglevel], tag, udp_msg);
            log_msgs++;
            err = sendto(log_sock, udp_msg_out, strlen(udp_msg_out), 0, (struct sockaddr *)&log_dest_addr, sizeof(log_dest_addr));
            if (err < 0)
            {
                ESP_LOGE(tag, "Error occurred during sending: errno %d", errno);
            }
        }
    }
    return err;
};

void server_sendJpeg(const char *TASK_TAG, camera_fb_t *fb)
{
    uint8_t *jpeg = fb->buf;
    size_t jpegSize = fb->len;
    char jpegSizeStr[7] = "";

    snprintf(jpegSizeStr, sizeof(jpegSizeStr), "%u", jpegSize);
    UDP_LOG(TASK_TAG, LOG_DEBUG, "Image Upload begin, size %i", fb->len);
    UDP_LOG(TASK_TAG, LOG_DEBUG, "Image height: %i", fb->height);
    UDP_LOG(TASK_TAG, LOG_DEBUG, "Image width: %i", fb->width);

    _server_client = esp_http_client_init(&_server_config);
    esp_err_t err = esp_http_client_open(_server_client, -1);
    if (err != ESP_OK)
    {
        UDP_LOG(TASK_TAG, LOG_ERROR, "Failed to open HTTP connection: %s FC: %i IHS: %i MFH: %i", esp_err_to_name(err), failcounter, esp_get_free_internal_heap_size(), esp_get_minimum_free_heap_size());

        failcounter++;
        return;
    }
    uint32_t offset = 0;
    static unsigned int chunksize;

    int written_length = 0;
    int total_length = 0;
    char length_string[11] = "";
    chunksize = 1024;
    char string[chunksize + 1] = {};

    while (offset < jpegSize)
    {
        if (jpegSize - offset < 100)
            chunksize = jpegSize - offset;
        //    UDP_LOG(TAG, LOG_INFO, "Chunk: %u of %u in hex: %X", offset, jpegSize, chunksize);
        bzero(length_string, sizeof(length_string));
        bzero(string, sizeof(string));
        memcpy(string, (const char *)jpeg + offset, chunksize);

        snprintf(length_string, sizeof(length_string), "%X", chunksize);
        written_length = esp_http_client_write(_server_client, length_string, strlen(length_string));
        if (written_length == -1)
        {
            UDP_LOG(TASK_TAG, LOG_ERROR, "Upload Status: %u", esp_http_client_get_status_code(_server_client));
            esp_http_client_close(_server_client);
            return;
        }
        else
        {
            total_length += written_length;
        }

        written_length = esp_http_client_write(_server_client, "\r\n", 2);
        if (written_length == -1)
        {
            UDP_LOG(TASK_TAG, LOG_ERROR, "Upload Status: %u", esp_http_client_get_status_code(_server_client));
            esp_http_client_close(_server_client);
            return;
        }
        total_length += written_length;
        written_length = esp_http_client_write(_server_client, string, chunksize);

        if (written_length == -1 || esp_http_client_get_status_code(_server_client) > 203)
        {
            UDP_LOG(TASK_TAG, LOG_ERROR, "Upload Status: %u", esp_http_client_get_status_code(_server_client));
            esp_http_client_close(_server_client);
            return;
        }
        else
        {

            total_length += written_length;
            written_length = esp_http_client_write(_server_client, "\r\n", 2);
            if (written_length == -1)
            {
                UDP_LOG(TASK_TAG, LOG_ERROR, "Upload Status: %u", esp_http_client_get_status_code(_server_client));
                esp_http_client_close(_server_client);
                return;
            }
            total_length += written_length;
        }
        offset += chunksize;
    }
    written_length = esp_http_client_write(_server_client, "0\r\n\r\n", 5);
    total_length += written_length;

    UDP_LOG(TASK_TAG, LOG_DEBUG, "Upload Status: %u", esp_http_client_get_status_code(_server_client));
    esp_http_client_cleanup(_server_client);
    UDP_LOG(TASK_TAG, LOG_DEBUG, "Image Upload end");
}

void cam_enable()
{ /*
    //  if (gpio_get_level((gpio_num_t)CONFIG_CAM_POWER_PIN) == 0) // Strom der Kamera einschalten
    //  {
    gpio_config_t io_conf;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = (1ULL << CONFIG_CAM_POWER_PIN);
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);
    gpio_set_level((gpio_num_t)CONFIG_CAM_POWER_PIN, 1);
  */
    UDP_LOG(TAG, LOG_DEBUG, "Cam power on");
    //  }
}

void cam_disable()
{
    /*   gpio_config_t io_conf;
       io_conf.intr_type = GPIO_INTR_DISABLE;
       io_conf.mode = GPIO_MODE_OUTPUT;
       io_conf.pin_bit_mask = (1ULL << CONFIG_CAM_POWER_PIN);
       io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
       io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
       gpio_config(&io_conf);
       gpio_set_level((gpio_num_t)CONFIG_CAM_POWER_PIN, 0);
    */
    UDP_LOG(TAG, LOG_DEBUG, "Cam power off");
}
esp_err_t camera_capture(const char *TASK_TAG)
{
    cam_enable();
    vTaskDelay(pdMS_TO_TICKS(1000));
    camera_config.jpeg_quality = sys_config.cam_jpegquality;
    camera_config.frame_size = sys_config.cam_framesize;
    if (esp_camera_sensor_get() == NULL)
    {
        if (ESP_OK == esp_camera_init(&camera_config))
        {
            sensor_t *s = esp_camera_sensor_get();
            if (s != NULL)
            {
                s->set_lenc(s, sys_config.cam_lens);
            }
            else
            {
                UDP_LOG(TASK_TAG, LOG_ERROR, "Camera lens error");
            }
            vTaskDelay(pdMS_TO_TICKS(100));

            /*        camera_fb_t *fb = esp_camera_fb_get(); // Ein Dummybild machen für Helligkeitsabgleich
                    if (fb == NULL)
                    {
                        UDP_LOG(TASK_TAG, LOG_DEBUG, "Dummy Img error");
                        esp_camera_deinit();
                        cam_disable();
                        return ESP_OK;
                    }
                    esp_camera_fb_return(fb); // printf("CTotal PSRAM: %d bytes\n", psram_size);

                    vTaskDelay(pdMS_TO_TICKS(500));
            */
            camera_fb_t *fb = esp_camera_fb_get();
            if (!fb)
            {
                UDP_LOG(TASK_TAG, LOG_ERROR, "Camera Capture Failed");
                esp_camera_deinit();
                cam_disable();
                return ESP_OK;
            }
            server_sendJpeg(TASK_TAG, fb);

            esp_camera_fb_return(fb);

            //     esp_camera_return_all();
            //       esp_camera_deinit();
        }
        else
        {
            UDP_LOG(TASK_TAG, LOG_ERROR, "Camera init Failed");
            // return ESP_FAIL;
        }
    }
    else
    {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb)
        {
            UDP_LOG(TASK_TAG, LOG_ERROR, "Camera Capture Failed");
            esp_camera_deinit();
            cam_disable();
            return ESP_OK;
        }
        server_sendJpeg(TASK_TAG, fb);

        esp_camera_fb_return(fb);
    }
    cam_disable();
    return ESP_OK;
}

void get_temp()
{
    if (temp_handle != NULL)
    {
        temperature_sensor_enable(temp_handle);
        float esp_temp_lcl;
        temperature_sensor_get_celsius(temp_handle, &esp_temp_lcl);
        esp_temp = toDouble(esp_temp_lcl, 2);
        temperature_sensor_disable(temp_handle);
    }
}
double toDouble(float floatValue, int precision)
{
    // Convert the float to a double
    double convertedDouble = static_cast<double>(floatValue);

    // Format the double to two decimal places using stringstream
    std::stringstream ss;
    ss << std::fixed << std::setprecision(precision) << convertedDouble;

    // Convert the formatted string back to a double
    double result = std::stod(ss.str());

    return result;
}

bool startsWith(char *str, const char *prefix)
{
    std::string s = str;
    if (s.starts_with(prefix))
        return true;
    else
        return false;
}

char *JSON_Types(int type)
{
    if (type == cJSON_Invalid)
        return ("cJSON_Invalid");
    if (type == cJSON_False)
        return ("cJSON_False");
    if (type == cJSON_True)
        return ("cJSON_True");
    if (type == cJSON_NULL)
        return ("cJSON_NULL");
    if (type == cJSON_Number)
        return ("cJSON_Number");
    if (type == cJSON_String)
        return ("cJSON_String");
    if (type == cJSON_Array)
        return ("cJSON_Array");
    if (type == cJSON_Object)
        return ("cJSON_Object");
    if (type == cJSON_Raw)
        return ("cJSON_Raw");
    return NULL;
}

void JSON_Parse(const cJSON *const root)
{
    static cJSON *current_element = NULL;
    static char *string = NULL;
    cJSON_ArrayForEach(current_element, root)
    {
        if (current_element->string)
        {

            string = current_element->string;
            // ESP_LOGI(TAG, "[%s]", string);
            // UDP_LOG(TAG,LOG_DEBUG,"[%s]", string);
            if (strcmp(string, "firmware") == 0)
            {
                ota_confirm();
            }

            if (strcmp(string, "firmware") == 0 && cJSON_IsTrue(current_element))
            {
                if (Task_OTA == NULL || eTaskGetState(Task_OTA) == eDeleted)
                {
                    UDP_LOG(TAG, LOG_INFO, "(re)starting OTA Task: %i", xTaskCreatePinnedToCore(task_ota, "ota_task", TaskStack.ota, NULL, 5, &Task_OTA, TASK_CORE_RUN));
                }
                else
                {
                    UDP_LOG(TAG, LOG_INFO, "OTA Task already running %i", eTaskGetState(Task_OTA));
                }
            }
            else if (strcmp(string, "init_boot") == 0 && cJSON_IsTrue(current_element))
            {
                init_boot = true;
            }
            else if (strcmp(string, "force_firmware") == 0)
            {
                sys_config.firmware_force = cJSON_IsTrue(current_element);
            }
            else if (strcmp(string, "restore") == 0 && cJSON_IsTrue(current_element))
            {
                esp_ota_mark_app_invalid_rollback_and_reboot();
            }
            else if (strcmp(string, "reboot") == 0 && cJSON_IsTrue(current_element))
            {
                esp_restart();
            }
            else if (strcmp(string, "ds_sim") == 0 && cJSON_IsTrue(current_element))
            {

                esp_deep_sleep(120000000);
            }
            else if (strcmp(string, "stats") == 0 && cJSON_IsTrue(current_element))
            {
                // char buff[2048];
                //  vTaskGetRunTimeStats2(buff);
                UDP_LOG(TAG, LOG_DEBUG, "Memusage:\nMainTask: %i\nDS18B20: %i\nConf: %i\nOTA: %i",
                        TaskStack.main - uxTaskGetStackHighWaterMark(Task_main),
                        TaskStack.ds18b20 - uxTaskGetStackHighWaterMark(Task_ds18b20),
                        TaskStack.config - uxTaskGetStackHighWaterMark(Task_config),
                        TaskStack.ota - uxTaskGetStackHighWaterMark(Task_OTA));
            }
            else if (strcmp(string, "cam") == 0)
            {
                sys_config.cam = cJSON_IsTrue(current_element);
                if (cJSON_IsTrue(current_element)) // && percent >= sys_config.cam_batlevel)
                {
                    //  cam_enable();
                    if (Task_cam == NULL)
                    {
                        ESP_LOGI(TAG, "Erstelle CAM Task");
                        xTaskCreatePinnedToCore(task_cam, "task_cam", TaskStack.cam, NULL, 5, &Task_cam, TASK_CORE_RUN);
                    }
                    else
                    {
                        if (eTaskGetState(Task_cam) == eSuspended)
                        {
                            ESP_LOGI(TAG, "Resume CAM Task");
                            vTaskResume(Task_cam);
                        }
                    }
                }
            }
            else if (strcmp(string, "cam_interval") == 0)
            {
                if (current_element->valueint == 0 || (current_element->valueint >= 5000 && current_element->valueint <= 600000))
                { // Entweder 0 oder zwischen 5sek und 10 Min
                    if (current_element->valueint == 0 && eTaskGetState(Task_cam) == eSuspended)
                    {
                        sys_config.caminterval = current_element->valueint;
                        vTaskResume(Task_cam);
                    }
                    sys_config.caminterval = current_element->valueint;
                }
            }
            else if (strcmp(string, "cam_quality") == 0)
            {
                if (current_element->valueint >= 0 && current_element->valueint <= 63)
                { // Zwischen 0 und 63
                    if (sys_config.cam_jpegquality != current_element->valueint)
                    {
                        sys_config.cam_jpegquality = current_element->valueint;
                        cam_reinit = true;
                    }
                }
            }
            else if (strcmp(string, "cam_framesize") == 0)
            {
                if (current_element->valueint >= 0 && current_element->valueint <= 63)
                { // Zwischen 0 und 63
                    if (sys_config.cam_framesize != current_element->valueint)
                    {
                        sys_config.cam_framesize = (framesize_t)current_element->valueint;
                        cam_reinit = true;
                    }
                }
            }
            else if (strcmp(string, "cam_lens") == 0)
            {
                sys_config.cam_lens = cJSON_IsTrue(current_element);
                cam_reinit = true;
                //    if (s != NULL) s->set_reg(s, 0x109, 0x10, cJSON_IsTrue(current_element) ? 0x10 : 0x00);
            }
            else if (strcmp(string, "rgb") == 0)
            {
                sys_config.rgb = cJSON_IsTrue(current_element);
                if (cJSON_IsTrue(current_element))
                {
                    if (Task_rgb == NULL)
                    {
                        ESP_LOGI(TAG, "Erstelle RGB LED Task");
                        xTaskCreatePinnedToCore(task_rgb, "task_rgb", 2048, NULL, 5, &Task_rgb, TASK_CORE_RUN);
                    }
                    else
                    {
                        if (eTaskGetState(Task_rgb) == eSuspended)
                        {
                            vTaskResume(Task_rgb);
                        }
                    }
                }
            }
            else if (strcmp(string, "ds18b20") == 0)
            {
                sys_config.ds18b20 = cJSON_IsTrue(current_element);
                if (cJSON_IsTrue(current_element))
                {
                    if (Task_ds18b20 == NULL)
                    {
                        ESP_LOGI(TAG, "Erstelle DS18B20 Task");
                        xTaskCreatePinnedToCore(task_ds18b20, "task_ds18b20", TaskStack.ds18b20, NULL, 5, &Task_ds18b20, TASK_CORE_RUN);
                    }
                    else
                    {
                        if (eTaskGetState(Task_ds18b20) == eSuspended)
                        {
                            vTaskResume(Task_ds18b20);
                        }
                    }
                }
            }
            else if (strcmp(string, "gps") == 0)
            {
                sys_config.gps = cJSON_IsTrue(current_element);
                if (cJSON_IsTrue(current_element))
                {
                    if (Task_gps == NULL)
                    {
                        ESP_LOGI(TAG, "Erstelle GPS Task");
                        xTaskCreatePinnedToCore(task_gps, "task_gps", TaskStack.gps, NULL, 5, &Task_gps, TASK_CORE_RUN);
                        //     xTaskCreatePinnedToCore(task_gps_b, "task_gps_B", TaskStack.gps, NULL, 5, &Task_gps_b, TASK_CORE_RUN);
                    }
                    else
                    {
                        if (eTaskGetState(Task_gps) == eSuspended)
                        {
                            vTaskResume(Task_gps);
                        }
                    }
                    /*  if (Task_gps_a == NULL || Task_gps_b == NULL)
                      {
                          ESP_LOGI(TAG, "Erstelle GPS Task");
                          xTaskCreatePinnedToCore(task_gps_a, "task_gps_A", TaskStack.gps, NULL, 5, &Task_gps_a, TASK_CORE_RUN);
                     //     xTaskCreatePinnedToCore(task_gps_b, "task_gps_B", TaskStack.gps, NULL, 5, &Task_gps_b, TASK_CORE_RUN);
                      }
                      else
                      {
                          if (eTaskGetState(Task_gps_a) == eSuspended)
                          {
                              vTaskResume(Task_gps_a);
                          }

                          if (eTaskGetState(Task_gps_b) == eSuspended)
                          {
                              vTaskResume(Task_gps_b);
                          }
                      } */
                }
            }
            else if (strcmp(string, "loglevel") == 0)
            {
                if (current_element->valueint >= LOG_NONE && current_element->valueint <= LOG_DEBUG)
                {
                    //             if (static_cast<std::underlying_type<loglevel_t>::type>(current_element->valueint) >= 0 &&
                    //              static_cast<std::underlying_type<loglevel_t>::type>(current_element->valueint) <= static_cast<std::underlying_type<loglevel_t>::type>(loglevel_t::LOG_DEBUG)) {
                    sys_config.loglevel = (loglevel_t)current_element->valueint;
                }
            }
            else if (strcmp(string, "logport") == 0)
            {
                sys_config.logport = current_element->valueint;
            }
            else if (strcmp(string, "config_refresh") == 0)
            {
                if (current_element->valueint >= 5000 && current_element->valueint <= 600000)
                { // Zwischen 5 sek und 10 Min
                    sys_config.config_update = current_element->valueint;
                }
            }

            //  if (string != NULL) free(string);
        }
        /*      if (cJSON_IsInvalid(current_element))
              {
                  ESP_LOGI(TAG, "Invalid");
              }
              else if (cJSON_IsFalse(current_element))
              {
                  ESP_LOGI(TAG, "False");
              }
              else if (cJSON_IsTrue(current_element))
              {
                  ESP_LOGI(TAG, "True");
              }
              else if (cJSON_IsNull(current_element))
              {
                  ESP_LOGI(TAG, "Null");
              }
              else if (cJSON_IsNumber(current_element))
              {
                  int valueint = current_element->valueint;
                  double valuedouble = current_element->valuedouble;
                  ESP_LOGI(TAG, "int=%d double=%f", valueint, valuedouble);
              }
              else if (cJSON_IsString(current_element))
              {
                  const char *valuestring = current_element->valuestring;
                  ESP_LOGI(TAG, "%s", valuestring);
              }
              else if (cJSON_IsArray(current_element))
              {
                  // UDP_LOG(TAG, LOG_INFO, "Array");
                  JSON_Parse(current_element);
              }
              else if (cJSON_IsObject(current_element))
              {
                  // UDP_LOG(TAG, LOG_INFO, "Object");
                  JSON_Parse(current_element);
              }
              else if (cJSON_IsRaw(current_element))
              {
                  ESP_LOGI(TAG, "Raw(Not support)");
              }
                  */
    }
}

void update_config(const char *TASK_TAG)
{

    char sync_response_buffer[MAX_HTTP_OUTPUT_BUFFER + 1] = {0};
    static esp_http_client_config_t http_sync_config = {
        // - 4 ?
        .url = CONFIG_SYNC_SERVER_URL,
        .method = HTTP_METHOD_POST,
        //        .cert_pem = (const unsigned char *) server_root_cert_pem_start,
        //        .cert_len = server_root_cert_pem_end - server_root_cert_pem_start,
        .event_handler = _http_sync_event_handler,
        .user_data = sync_response_buffer,
        .use_global_ca_store = true,
        .skip_cert_common_name_check = true,
        .keep_alive_enable = false,
    };
    //          if (init_boot == 1)
    //      {
    //  heap_trace_start(HEAP_TRACE_ALL);
    //      }
    //  int free_mem = esp_get_free_internal_heap_size();
    //  ESP_LOGI(TAG, "Begin Free mem: %i", free_mem);
    //  char output_buffer[MAX_HTTP_OUTPUT_BUFFER + 1] = {0}; // Buffer to store response of http request
    // ESP_LOGI(TAG, "Mid   Free mem: %i diff: %i", esp_get_free_internal_heap_size(), free_mem - esp_get_free_internal_heap_size());

    //  UDP_LOG(TAG, LOG_INFO, "HTTP native request =>");
    //    ESP_LOGI(TAG, "Mid   Free mem: %i diff: %i", esp_get_free_internal_heap_size(), free_mem - esp_get_free_internal_heap_size());
    static cJSON *post_data;
    post_data = cJSON_CreateObject(); // -44
    //    ESP_LOGI(TAG, "MidA  Free mem: %i diff: %i", esp_get_free_internal_heap_size(), free_mem - esp_get_free_internal_heap_size());
    heap_stat("Mid3 ");
    cJSON_AddItemToObject(post_data, "version", cJSON_CreateString(running_app_info.version));
    cJSON_AddItemToObject(post_data, "sha256", cJSON_CreateString(hash_print));

    if (init_boot == false)
    {
        cJSON_AddItemToObject(post_data, "init_boot", cJSON_CreateNumber(true));
    }
    static esp_reset_reason_t reset_reason;
    reset_reason = esp_reset_reason();
    if (reset_reason != ESP_RST_SW)
    {
        cJSON_AddItemToObject(post_data, "reset_reason", cJSON_CreateNumber(reset_reason));
    }
    /*uint8_t mac_in[6] = {0};
    esp_read_mac(mac_in,ESP_MAC_ETH);
    char mac[18] = {0};
    sprintf(mac,"%X:%X:%X:%X:%X:%X",mac_in[0],mac_in[1],mac_in[2],mac_in[3],mac_in[4],mac_in[5]);*/
    cJSON_AddItemToObject(post_data, "time", cJSON_CreateString(strftime_buf));
    cJSON_AddItemToObject(post_data, "uptime", cJSON_CreateNumber(esp_timer_get_time() / 1000000));
    get_temp();
    cJSON_AddItemToObject(post_data, "esp_temp", cJSON_CreateNumber(esp_temp));
    //    cJSON_AddItemToObject(post_data, "esp_heap_free", cJSON_CreateNumber(esp_get_free_heap_size()));
    cJSON_AddItemToObject(post_data, "esp_heap_int", cJSON_CreateNumber(esp_get_free_internal_heap_size()));
    //    cJSON_AddItemToObject(post_data, "esp_heap_min", cJSON_CreateNumber(esp_get_minimum_free_heap_size()));

    if (gps != NULL)
    {
        cJSON_AddItemToObject(post_data, "gps_lat", cJSON_CreateNumber(toDouble(gps->latitude, 8)));
        cJSON_AddItemToObject(post_data, "gps_lon", cJSON_CreateNumber(toDouble(gps->longitude, 8)));
        cJSON_AddItemToObject(post_data, "gps_sats", cJSON_CreateNumber(gps->sats_in_use));
        cJSON_AddItemToObject(post_data, "gps_alt", cJSON_CreateNumber(toDouble(gps->altitude, 2)));
        cJSON_AddItemToObject(post_data, "gps_speed", cJSON_CreateNumber(toDouble(gps->speed, 2)));
        cJSON_AddItemToObject(post_data, "gps_fix", cJSON_CreateNumber(gps->fix));
        cJSON_AddItemToObject(post_data, "gps_fix_mode", cJSON_CreateNumber(gps->fix_mode));
        cJSON_AddItemToObject(post_data, "gps_dop_p", cJSON_CreateNumber(toDouble(gps->dop_p, 2)));
    }
    cJSON_AddItemToObject(post_data, "wifi_rssi", cJSON_CreateNumber(rssi));

    if (ds18b20_device_num > 0 && sys_config.ds18b20 == 1)
    {
        for (int i = 0; i < ds18b20_device_num; i++)
        {
            char ds18b20_tmp[25] = "";
            sprintf(ds18b20_tmp, "DS18B20_%016llX", ds18b20_address[i]);
            cJSON_AddItemToObject(post_data, ds18b20_tmp, cJSON_CreateNumber(temperature[i]));
        }
    }
    //   ESP_LOGI(TAG, "Mid1  Free mem: %i diff: %i", esp_get_free_internal_heap_size(), free_mem - esp_get_free_internal_heap_size());
    heap_stat("Mid4 ");
    //    ESP_LOGI(TAG, "Mid1  Free mem: %i diff: %i", esp_get_free_internal_heap_size(), free_mem - esp_get_free_internal_heap_size());
    static char *post_data_out;
    post_data_out = cJSON_PrintUnformatted(post_data); // Dyn. -240
    heap_stat("Mid5 ");
    //  ESP_LOGI(TAG, "Mid1  Free mem: %i diff: %i", esp_get_free_internal_heap_size(), free_mem - esp_get_free_internal_heap_size());
    // static char *post_data_out = "{nix}";
    // post_data_out = cJSON_Print(post_data);
    //  ESP_LOGI(TAG, "Mid1  Free mem: %i diff: %i", esp_get_free_internal_heap_size(), free_mem - esp_get_free_internal_heap_size());

    cJSON_Delete(post_data); // Dyn + 788 aus Mid3 + Mid4
    heap_stat("Mid6 ");
    if (post_data_out == NULL)
        UDP_LOG(TASK_TAG, LOG_ERROR, "ERROR formatted");

    UDP_LOG(TASK_TAG, LOG_DEBUG, "POST-DATA: %s", post_data_out);

    esp_http_client_handle_t sync_client = NULL;

    sync_client = esp_http_client_init(&http_sync_config); // - 2284

    heap_stat("Mid7 ");
    esp_http_client_set_method(sync_client, HTTP_METHOD_POST);
    esp_http_client_set_header(sync_client, "Content-Type", "application/json");
    heap_stat("Mid7b");
    esp_http_client_set_post_field(sync_client, post_data_out, strlen(post_data_out));
    heap_stat("Mid7c");

    int err = esp_http_client_perform(sync_client);
    heap_stat("Mid7d");
    if (err != ESP_OK)
    {
        UDP_LOG(TASK_TAG, LOG_ERROR, "Failed to open HTTP connection: %s FC: %i, IHS: %i MFH: %i", esp_err_to_name(err), failcounter, esp_get_free_internal_heap_size(), esp_get_minimum_free_heap_size());
        failcounter++;
        if (failcounter > 10)
        {
            UDP_LOG(TASK_TAG, LOG_ERROR, "Network defect, restarting FC: %i", failcounter);
            vTaskDelay(pdMS_TO_TICKS(1000));
            esp_restart();
        }
        else if (failcounter > 3)
        {
            esp_http_client_cleanup(sync_client);
            return;
        }
    }
    else
    {

        int64_t content_length = esp_http_client_get_content_length(sync_client);
        //   if (content_length < 0)
        //   {
        //       UDP_LOG(TASK_TAG, LOG_ERROR, "HTTP client content length failed");
        //   }
        //   else
        //   {
        if (strlen(sync_response_buffer) > 0)
        {
            int http_status = esp_http_client_get_status_code(sync_client);
            if (http_status == 200)
            {
                failcounter = 0;
                UDP_LOG(TASK_TAG, LOG_DEBUG, "Buffer: %s", sync_response_buffer);
                UDP_LOG(TASK_TAG, LOG_DEBUG, "HTTP GET Retval = %d, Status = %d, content_length = %" PRId64, strlen(sync_response_buffer),
                        http_status,
                        content_length);
                // ESP_LOG_BUFFER_HEX(TAG, output_buffer, data_read);
                heap_stat("Mid8 ");
                static cJSON *root;
                root = cJSON_Parse(sync_response_buffer); // -44
                heap_stat("Mid9 ");
                JSON_Parse(root);

                cJSON_Delete(root); // +44 us Mid9
                heap_stat("Mid11");
            }
            else
            {
                UDP_LOG(TASK_TAG, LOG_ERROR, "HTTP Status Error: %i", http_status);
            }
        }
        else
        {
            UDP_LOG(TASK_TAG, LOG_ERROR, "Failed to read response or empty response");
        }
        //   }
    }
    cJSON_free(post_data_out); // + 240 aus Mid5
    heap_stat("Mid13");
    esp_http_client_close(sync_client); // 3600
    heap_stat("Mid14");
    esp_http_client_cleanup(sync_client); // 2404
    heap_stat("Mid15");
    if (sync_client != NULL)
    {
        sync_client = NULL;
    }
    vTaskDelay(pdMS_TO_TICKS(500));
}

static void task_fatal_error(void)
{
    ota_running = false;

    UDP_LOG(TAG, LOG_ERROR, "Exiting task due to fatal error...");
    (void)vTaskDelete(NULL);
}

static void task_ota(void *pvParameter)
{
    static const char *TASK_TAG = "TASK_OTA";
    esp_err_t err;
    /* update handle : set by esp_ota_begin(), must be freed via esp_ota_end() */
    esp_ota_handle_t update_handle = 0;
    const esp_partition_t *update_partition = NULL;

    UDP_LOG(TASK_TAG, LOG_INFO, "Starting OTA task");
    ota_running = true;
    const esp_partition_t *configured = esp_ota_get_boot_partition();
    const esp_partition_t *running = esp_ota_get_running_partition();

    // if (Task_rgb != NULL)
    //     vTaskSuspend(Task_rgb);

    //    if (Task_config != NULL) vTaskSuspend(Task_config);

    if (configured != running)
    {
        UDP_LOG(TASK_TAG, LOG_WARN, "Configured OTA boot partition at offset 0x%08" PRIx32 ", but running from offset 0x%08" PRIx32,
                configured->address, running->address);
        UDP_LOG(TASK_TAG, LOG_WARN, "(This can happen if either the OTA boot data or preferred boot image become corrupted somehow.)");
    }
    UDP_LOG(TASK_TAG, LOG_INFO, "Running partition type %d subtype %d (offset 0x%08" PRIx32 ")",
            running->type, running->subtype, running->address);

    esp_http_client_config_t fw_config = {
        .url = CONFIG_FIRMWARE_UPG_URL,
        // .cert_pem = (char *)server_cert_pem_start,
        .timeout_ms = CONFIG_OTA_RECV_TIMEOUT,
        .use_global_ca_store = true,
        .skip_cert_common_name_check = true,
        .keep_alive_enable = false,
    };

    esp_http_client_handle_t ota_client = esp_http_client_init(&fw_config);
    if (ota_client == NULL)
    {
        UDP_LOG(TASK_TAG, LOG_ERROR, "Failed to initialise HTTP connection");
        task_fatal_error();
    }
    err = esp_http_client_open(ota_client, 0);
    if (err != ESP_OK)
    {
        UDP_LOG(TASK_TAG, LOG_ERROR, "Failed to open HTTP connection: %s", esp_err_to_name(err));
        esp_http_client_cleanup(ota_client);
        task_fatal_error();
    }
    esp_http_client_fetch_headers(ota_client);
    int http_status = esp_http_client_get_status_code(ota_client);
    UDP_LOG(TASK_TAG, LOG_INFO, "HTTP Status: %u", http_status);
    if (http_status != 200)
    {
        task_fatal_error();
    }

    update_partition = esp_ota_get_next_update_partition(NULL);
    assert(update_partition != NULL);
    UDP_LOG(TASK_TAG, LOG_INFO, "Writing to partition subtype %d at offset 0x%" PRIx32,
            update_partition->subtype, update_partition->address);

    int binary_file_length = 0;
    /*deal with all receive packet*/
    bool image_header_was_checked = false;
    while (1)
    {
        int data_read = esp_http_client_read(ota_client, ota_write_data, BUFFSIZE);
        if (data_read < 0)
        {
            UDP_LOG(TASK_TAG, LOG_ERROR, "Error: data read error");
            esp_http_client_cleanup(ota_client);
            task_fatal_error();
        }
        else if (data_read > 0)
        {
            if (image_header_was_checked == false)
            {
                //    esp_app_desc_t new_app_info;
                if (data_read > sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t) + sizeof(esp_app_desc_t))
                {
                    image_header_was_checked = true;

                    err = esp_ota_begin(update_partition, OTA_WITH_SEQUENTIAL_WRITES, &update_handle);
                    if (err != ESP_OK)
                    {
                        UDP_LOG(TASK_TAG, LOG_ERROR, "esp_ota_begin failed (%s)", esp_err_to_name(err));
                        esp_http_client_cleanup(ota_client);
                        esp_ota_abort(update_handle);
                        task_fatal_error();
                    }
                    UDP_LOG(TASK_TAG, LOG_INFO, "esp_ota_begin succeeded");
                }
                else
                {
                    UDP_LOG(TASK_TAG, LOG_ERROR, "received package is not fit len");
                    esp_http_client_cleanup(ota_client);
                    esp_ota_abort(update_handle);
                    task_fatal_error();
                }
            }
            err = esp_ota_write(update_handle, (const void *)ota_write_data, data_read);
            if (err != ESP_OK)
            {
                esp_http_client_cleanup(ota_client);
                esp_ota_abort(update_handle);
                task_fatal_error();
            }
            binary_file_length += data_read;
        }
        else if (data_read == 0)
        {
            /*
             * As esp_http_client_read never returns negative error code, we rely on
             * `errno` to check for underlying transport connectivity closure if any
             */
            if (errno == ECONNRESET || errno == ENOTCONN)
            {
                UDP_LOG(TASK_TAG, LOG_ERROR, "Connection closed, errno = %d", errno);
                break;
            }
            if (esp_http_client_is_complete_data_received(ota_client) == true)
            {
                UDP_LOG(TASK_TAG, LOG_INFO, "Connection closed");
                break;
            }
            if (ota_client == NULL)
            {
                UDP_LOG(TASK_TAG, LOG_ERROR, "Connection aborted");
                task_fatal_error();
            }
        }
    }
    UDP_LOG(TASK_TAG, LOG_INFO, "Total Write binary data length: %d", binary_file_length);
    if (esp_http_client_is_complete_data_received(ota_client) != true)
    {
        UDP_LOG(TASK_TAG, LOG_ERROR, "Error in receiving complete file");
        esp_http_client_cleanup(ota_client);
        esp_ota_abort(update_handle);
        task_fatal_error();
    }

    err = esp_ota_end(update_handle);
    if (err != ESP_OK)
    {
        if (err == ESP_ERR_OTA_VALIDATE_FAILED)
        {
            UDP_LOG(TASK_TAG, LOG_ERROR, "Image validation failed, image is corrupted");
        }
        else
        {
            UDP_LOG(TASK_TAG, LOG_ERROR, "esp_ota_end failed (%s)!", esp_err_to_name(err));
        }
        esp_http_client_cleanup(ota_client);
        task_fatal_error();
    }

    err = esp_ota_set_boot_partition(update_partition);
    if (err != ESP_OK)
    {
        UDP_LOG(TASK_TAG, LOG_ERROR, "esp_ota_set_boot_partition failed (%s)!", esp_err_to_name(err));
        esp_http_client_cleanup(ota_client);
        task_fatal_error();
    }
    ota_running = 2;
    UDP_LOG(TASK_TAG, LOG_INFO, "Prepare to restart system!");
    vTaskDelay(pdMS_TO_TICKS(1000));
    wifi_disconnect();
    wifi_deinit();
    esp_restart();
}

void task_cam(void *pvParameter)
{
    static const char *TASK_TAG = "TASK_CAM";
    while (true)
    {
        vTaskDelay(pdMS_TO_TICKS(sys_config.caminterval)); // Erst warten, dann starten.
        if (sys_config.cam == 0)
        {
            //    cam_disable();
            vTaskSuspend(NULL);
        }
        if (sys_config.cam == true)
        {
            // if (gpio_get_level((gpio_num_t)CONFIG_CAM_POWER_PIN) == 0) // Strom der Kamera einschalten
            //{
            //     cam_enable();
            // }
            if (cam_reinit == true)
            {
                esp_camera_deinit();
                cam_reinit = false;
            }
            if (sys_config.caminterval == 0 || camera_capture(TASK_TAG) == ESP_FAIL)
            {
                //                vTaskDelete(NULL);
                //    cam_disable();
                vTaskSuspend(NULL);
            }
            //    cam_disable();
            /*      else
                  {                                        // Akkustand zu gering
                      if (esp_camera_sensor_get() != NULL) // Prüfe ob Kamera bereits deinitialisiert wurde.
                      {
                          esp_camera_deinit();
                      }
                      if (gpio_get_level((gpio_num_t)CONFIG_CAM_POWER_PIN) == 1) // Strom der Kamera abschalten
                      {
                          cam_disable();
                      }
                  }*/
        }
    }
}

inline uint32_t Wheel(uint8_t WheelPos, int ota_run)
{
    WheelPos = 255 - WheelPos;
    if (ota_run == 1)
    { // Rot Grün während FW runtergeladen wird
        if ((WheelPos > 0 && WheelPos <= 63) || (WheelPos > 127 && WheelPos <= 192))
            return NP_RGB(0, 255, 0);
        else
            return NP_RGB(255, 0, 0);
    }
    else if (ota_run == 2)
    { // Blau bis zum reboot.
        return NP_RGB(0, 0, 255);
    }
    else
    {
        if (WheelPos < 85)
        {
            return NP_RGB((255 - WheelPos * 3) / 2, 0, (WheelPos * 3) / 2);
        }
        if (WheelPos < 170)
        {
            WheelPos -= 85;
            return NP_RGB(0, (WheelPos * 3) / 2, (255 - WheelPos * 3) / 2);
        }
        WheelPos -= 170;
        return NP_RGB((WheelPos * 3) / 2, (255 - WheelPos * 3) / 2, 0);
    }
}
void task_rgb(void *pvParameter)
{
    while (true)
    {
        tNeopixel subpixel;
        if (sys_config.rgb == true)
        {
            wheel++;
            subpixel.index = 0;
            subpixel.rgb = Wheel(wheel, ota_running);
            tNeopixel pixel[] = {subpixel};
            neopixel_SetPixel(neopixel, pixel, 1);
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        else
        {

            subpixel.index = 0;
            subpixel.rgb = 0;
            tNeopixel pixel[] = {subpixel};
            neopixel_SetPixel(neopixel, pixel, 1);
            vTaskSuspend(NULL);
        }
    }
}

// #define NUM_RECORDS 1000
// static heap_trace_record_t trace_record[NUM_RECORDS];
void task_config(void *pvParameter)
{
    static const char *TASK_TAG = "TASK_CONFIG";
    //  ESP_LOGI(TASK_TAG, "Trace init...");
    //  heap_trace_init_standalone(trace_record, NUM_RECORDS);

    ESP_LOGI(TASK_TAG, "Task started");
    while (true)
    {
        vTaskDelay(pdMS_TO_TICKS(sys_config.config_update));
        free_mem = esp_get_free_internal_heap_size();
        free_mem2 = free_mem;
        ESP_LOGI(TASK_TAG, "Begin Free mem: %i", free_mem);
        update_config(TASK_TAG);
        //  if (init_boot == 1)
        //  {
        //      heap_trace_dump();
        //  }
        ESP_LOGI(TASK_TAG, "End   Free mem: %i diff: %i", esp_get_free_internal_heap_size(), free_mem - esp_get_free_internal_heap_size());
    }
}

void task_ds18b20(void *pvParameters)
{
    static const char *TASK_TAG = "TASK_DS18B20";

    // initialize the xLastWakeTime variable with the current time.
    // TickType_t last_wake_time = xTaskGetTickCount();
    onewire_bus_handle_t bus = NULL;
    onewire_bus_config_t bus_config = {
        .bus_gpio_num = CONFIG_ONEWIRE_GPIO_NUM,
        .flags = {
            .en_pull_up = true, // enable the internal pull-up resistor in case the external device didn't have one
        }};
    onewire_bus_rmt_config_t rmt_config = {
        .max_rx_bytes = 10, // 1byte ROM command + 8byte ROM number + 1byte device command
    };

    ESP_ERROR_CHECK(onewire_new_bus_rmt(&bus_config, &rmt_config, &bus));

    onewire_device_iter_handle_t iter = NULL;
    onewire_device_t next_onewire_device;
    esp_err_t search_result = ESP_OK;

    // create 1-wire device iterator, which is used for device search
    ESP_ERROR_CHECK(onewire_new_device_iter(bus, &iter));
    UDP_LOG(TASK_TAG, LOG_INFO, "Device iterator created, start searching...");
    do
    {
        search_result = onewire_device_iter_get_next(iter, &next_onewire_device);
        if (search_result == ESP_OK)
        { // found a new device, let's check if we can upgrade it to a DS18B20
            ds18b20_config_t ds_cfg = {};
            onewire_device_address_t address;
            // check if the device is a DS18B20, if so, return the ds18b20 handle
            if (ds18b20_new_device_from_enumeration(&next_onewire_device, &ds_cfg, &ds18b20s[ds18b20_device_num]) == ESP_OK)
            {
                ds18b20_get_device_address(ds18b20s[ds18b20_device_num], &address);
                ds18b20_address[ds18b20_device_num] = address;
                UDP_LOG(TASK_TAG, LOG_INFO, "Found a DS18B20[%d], address: %016llX", ds18b20_device_num, address);
                ds18b20_device_num++;
            }
            else
            {
                UDP_LOG(TASK_TAG, LOG_WARN, "Found an unknown device, address: %016llX", next_onewire_device.address);
            }
        }
    } while (search_result != ESP_ERR_NOT_FOUND);
    ESP_ERROR_CHECK(onewire_del_device_iter(iter));
    UDP_LOG(TASK_TAG, LOG_INFO, "Searching done, %d DS18B20 device(s) found", ds18b20_device_num);

    while (true)
    {
        if (sys_config.ds18b20 == 0)
            vTaskSuspend(NULL);
        vTaskDelay(pdMS_TO_TICKS(sys_config.ds18b20_interval));

        // trigger temperature conversion for all sensors on the bus
        if (ds18b20_trigger_temperature_conversion_for_all(bus) == 0)
        {
            for (int i = 0; i < ds18b20_device_num; i++)
            {
                if (ds18b20_get_temperature(ds18b20s[i], &temperature[i]) == 0)
                {
                    // ds18b20_get_device_address(ds18b20s[i], &address);
                    UDP_LOG(TASK_TAG, LOG_DEBUG, "temperature read from DS18B20[%016llX]: %.2fC", ds18b20_address[i], temperature[i]);
                }
            }
        }
        else
            break;
    }

    UDP_LOG(TASK_TAG, LOG_WARN, "Task ending");

    vTaskDelete(NULL);
}

static void gps_event_handler(void *event_handler_arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    //    ESP_LOGI("GPS_EVENT", "GPS EVENT");
    // gps_t *gps_int = NULL;
    switch (event_id)
    {
    case GPS_UPDATE:
        //      ESP_LOGI("GPS_EVENT", "GPS update");
        /*   gps_int = (gps_t *)event_data;
           ESP_LOGI(TAG, "%d/%d/%d %d:%d:%d => \r\n"
                         "\t\t\t\t\t\tlatitude   = %.05f°N\r\n"
                         "\t\t\t\t\t\tlongitude = %.05f°E\r\n"
                         "\t\t\t\t\t\taltitude   = %.02fm\r\n"
                         "\t\t\t\t\t\tspeed      = %fm/s",
                    gps_int->date.year + YEAR_BASE, gps_int->date.month, gps_int->date.day,
                    gps_int->tim.hour + TIME_ZONE, gps_int->tim.minute, gps_int->tim.second,
                    gps_int->latitude, gps_int->longitude, gps_int->altitude, gps_int->speed); */
        if (gps == NULL)
            gps = static_cast<gps_t *>(std::calloc(1, sizeof(gps_t)));
        if (gps != NULL)
        {
            free(gps);
            gps = static_cast<gps_t *>(std::calloc(1, sizeof(gps_t)));
        }
        memcpy(gps, event_data, sizeof(gps_t));
        break;
    case GPS_UNKNOWN:
        /* print unknown statements */
        //        UDP_LOG("GPS_EVENT", LOG_WARN, "Unknown statement:%s", (char *)event_data);
        UDP_LOG(TAG, LOG_WARN, "Unknown statement:%s", (char *)event_data);
        // ESP_LOGW(TAG, "Unknown statement:%s", (char *)event_data);
        break;
    default:
        break;
    }
}

void task_main(void *pvParameter)
{
    uint32_t uptime = 0;
    while (true)
    {
        uptime++;
        time(&now);
        localtime_r(&now, &timeinfo);
        strftime(strftime_buf, sizeof(strftime_buf), "%c", &timeinfo);
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (esp_wifi_sta_get_rssi(&rssi) != ESP_OK)
            rssi = -127;
        if (uptime > 3600 * 24)
        {
            UDP_LOG(TAG, LOG_ERROR, "24h reboot");
            vTaskDelay(pdMS_TO_TICKS(5000));
            esp_restart();
        }
    }
}

void task_gps(void *)
{

    esp_http_client_config_t config = {
        .url = CONFIG_TRACCAR_URL,
        .event_handler = _http_traccar_event_handle,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    static const char *TASK_TAG = "TASK_GPS";
    char http_buf[1024] = {0};
    nmea_parser_config_t nmea_config = NMEA_PARSER_CONFIG_DEFAULT();

    /* nmea_parser_config_t nmea_config = {
         .uart = {
             .uart_port = NMEA_UART,
             .rx_pin = CONFIG_NMEA_PARSER_UART_RXD,
             .baud_rate = 115200,
             .data_bits = UART_DATA_8_BITS,
             .parity = UART_PARITY_DISABLE,
             .stop_bits = UART_STOP_BITS_1,
             .event_queue_size = 40}}; */
    /* init NMEA parser library */
    UDP_LOG(TASK_TAG, LOG_INFO, "NMEA init...");
    uart_flush(NMEA_UART);
    nmea_parser_handle_t nmea_hdl = nmea_parser_init(&nmea_config);
    uart_flush(NMEA_UART);
    /* register event handler for NMEA parser library */
    vTaskDelay(pdMS_TO_TICKS(5000));
    nmea_parser_add_handler(nmea_hdl, gps_event_handler, NULL);
    vTaskDelay(pdMS_TO_TICKS(5000));
    UDP_LOG(TASK_TAG, LOG_INFO, "NMEA init done");
    while (true)
    {
        if (gps != NULL)
        {
            if (sys_config.gps == true)
            {
                UDP_LOG(TASK_TAG, LOG_INFO, "%d/%d/%d %d:%d:%d => \r\n"
                                            "\t\t\t\t\t\tlatitude   = %.05f°N\r\n"
                                            "\t\t\t\t\t\tlongitude = %.05f°E\r\n"
                                            "\t\t\t\t\t\taltitude   = %.02fm\r\n"
                                            "\t\t\t\t\t\tspeed      = %fm/s\r\n"
                                            "\t\t\t\t\t\tvalid      = %i\r\n"
                                            "\t\t\t\t\t\tfix        = %i\r\n"
                                            "\t\t\t\t\t\tsats   = %i\r\n"
                                            "\t\t\t\t\t\tfix_mode = %i",
                        gps->date.year + YEAR_BASE, gps->date.month, gps->date.day,
                        gps->tim.hour + TIME_ZONE, gps->tim.minute, gps->tim.second,
                        gps->latitude, gps->longitude, gps->altitude, gps->speed,
                        gps->valid, gps->fix, gps->sats_in_use, gps->fix_mode);
                vTaskDelay(pdMS_TO_TICKS(2000));
                if (gps->valid == 1)
                {
                    sprintf(http_buf, "%sid=ESP32_MAEH&lat=%f&lon=%f&speed=%f&valid=%i&fix=%i&sats=%i&accuracy=%f&course=%f&altitude=%f&rssi=%i", config.url, gps->latitude, gps->longitude, gps->speed, gps->valid, gps->fix, gps->sats_in_use, gps->dop_p, gps->cog, gps->altitude, rssi);
                    UDP_LOG(TASK_TAG, LOG_INFO, "Buffer: %s", http_buf);
                    esp_http_client_set_url(client, http_buf);
                    int err = esp_http_client_perform(client);
                    if (err != ESP_OK)
                    {
                        UDP_LOG(TASK_TAG, LOG_INFO, "Error: %i", err);
                    }
                    else
                    {

                        UDP_LOG(TASK_TAG, LOG_INFO, "Status = %d, content_length = %d",
                                esp_http_client_get_status_code(client),
                                esp_http_client_get_content_length(client));
                    }
                }
            }
        }
        else
        {
            UDP_LOG(TASK_TAG, LOG_INFO, "GPS NOT READY");
        }

        vTaskDelay(pdMS_TO_TICKS(10000));
        if (sys_config.gps == 0)
        {
            vTaskSuspend(NULL);
        }
    }
}
static void print_sha256(const uint8_t *image_hash, const char *label)
{
    char hash_print[HASH_LEN * 2 + 1];
    hash_print[HASH_LEN * 2] = 0;
    for (int i = 0; i < HASH_LEN; ++i)
    {
        sprintf(&hash_print[i * 2], "%02x", image_hash[i]);
    }
    ESP_LOGI(TAG, "%s: %s", label, hash_print);
}

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "Reset reason: %i", esp_reset_reason());
    if (esp_reset_reason() == ESP_RST_DEEPSLEEP)
    {
        // gpio_hold_dis((gpio_num_t)CONFIG_AIS_RESET_PIN);

        gpio_deep_sleep_hold_dis();
    }
    setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);
    tzset();

    gpio_deep_sleep_hold_dis();

    ESP_ERROR_CHECK(esp_netif_init());

    neopixel = neopixel_Init(PIXEL_COUNT, CONFIG_LED_RGB_NUM);

    if (NULL == neopixel)
    {
        UDP_LOG(TAG, LOG_ERROR, "[%s] Neopixel Initialization failed\n", __func__);
    }

    log_dest_addr.sin_addr.s_addr = inet_addr(sys_config.logip);
    log_dest_addr.sin_family = AF_INET;
    log_dest_addr.sin_port = htons(sys_config.logport);

    log_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);

    if (log_sock < 0)
    {
        ESP_LOGE(TAG, "Error creating socket: %d", errno);
    }

    ESP_ERROR_CHECK(wifi_init());

    esp_err_t ret = wifi_connect(CONFIG_WIFI_SSID, CONFIG_WIFI_PASSWORD);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to connect to Wi-Fi network");
    }

    wifi_ap_record_t ap_info;
    ret = esp_wifi_sta_get_ap_info(&ap_info);
    if (ret == ESP_ERR_WIFI_CONN)
    {
        ESP_LOGE(TAG, "Wi-Fi station interface not initialized");
    }
    else if (ret == ESP_ERR_WIFI_NOT_CONNECT)
    {
        ESP_LOGE(TAG, "Wi-Fi station is not connected");
    }
    else
    {
        ESP_LOGI(TAG, "--- Access Point Information ---");
        ESP_LOG_BUFFER_HEX("MAC Address", ap_info.bssid, sizeof(ap_info.bssid));
        ESP_LOG_BUFFER_CHAR("SSID", ap_info.ssid, sizeof(ap_info.ssid));
        ESP_LOGI(TAG, "Primary Channel: %d", ap_info.primary);
        ESP_LOGI(TAG, "RSSI: %d", ap_info.rssi);
    }

    //    s_event_group = xEventGroupCreate();
    // ESP_RETURN_VOID_ON_FALSE(s_event_group != NULL, TAG, "Failed to create event group");
    //   esp_event_handler_register(IOT_ETH_EVENT, ESP_EVENT_ANY_ID, iot_event_handle, NULL);
    //   esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, iot_event_handle, NULL);

#ifndef CONFIG_ESP_HTTP_CLIENT_ENABLE_HTTPS
    if (startsWith(CONFIG_FIRMWARE_UPG_URL, "https") || startsWith(CONFIG_SYNC_SERVER_URL, "https") || startsWith(CONFIG_UPLOAD_SERVER_URL, "https"))
    {
        ESP_LOGE(TAG, "https for CONFIG_*-URL, but HTTPS disabled! Won't work!!!");
        //  vTaskDelay(pdMS_TO_TICKS(30000));
    }
#endif
#ifndef CONFIG_ESP_HTTPS_OTA_ALLOW_HTTP
    if (startsWith(CONFIG_FIRMWARE_UPG_URL, "http:"))
    {
        ESP_LOGE(TAG, "https for CONFIG_FIRMWARE_UPG_URL required, but HTTP provided! Firmware update won't work!!! Change URL or enable CONFIG_ESP_HTTPS_OTA_ALLOW_HTTP=y");
        //    vTaskDelay(pdMS_TO_TICKS(30000));
    }
#endif

    //  vTaskDelay(pdMS_TO_TICKS(100));

    // xEventGroupWaitBits(s_event_group, EVENT_GOT_IP_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
    //  vTaskDelay(pdMS_TO_TICKS(1000));

    uint8_t sha_256[HASH_LEN] = {0};
    esp_partition_t partition;

    // get sha256 digest for the partition table
    partition.address = ESP_PARTITION_TABLE_OFFSET;
    partition.size = ESP_PARTITION_TABLE_MAX_LEN;
    partition.type = ESP_PARTITION_TYPE_DATA;
    esp_partition_get_sha256(&partition, sha_256);
    print_sha256(sha_256, "SHA-256 for the partition table: ");

    // get sha256 digest for bootloader
    partition.address = ESP_BOOTLOADER_OFFSET;
    partition.size = ESP_PARTITION_TABLE_OFFSET;
    partition.type = ESP_PARTITION_TYPE_APP;
    esp_partition_get_sha256(&partition, sha_256);
    print_sha256(sha_256, "SHA-256 for bootloader: ");

    // get sha256 digest for running partition
    esp_partition_get_sha256(esp_ota_get_running_partition(), fw_sha_256);
    print_sha256(fw_sha_256, "SHA-256 for current firmware: ");

    esp_ota_get_partition_description(esp_ota_get_running_partition(), &running_app_info);
    hash_print[HASH_LEN * 2] = 0;
    for (int i = 0; i < HASH_LEN; ++i)
    {
        sprintf(&hash_print[i * 2], "%02x", fw_sha_256[i]);
    }

    ESP_LOGI(TAG, "SNTP init...");
    esp_sntp_config_t sntp_config = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    esp_netif_sntp_init(&sntp_config);

    ESP_LOGI(TAG, "Task Main: %i", xTaskCreate(task_main, "task_main", TaskStack.main, NULL, 1, &Task_main));
    ESP_LOGI(TAG, "Starting tasks...");
    ESP_LOGI(TAG, "Task Config: %i", xTaskCreatePinnedToCore(task_config, "task_config", TaskStack.config, NULL, 6, &Task_config, TASK_CORE_RUN));
    ESP_LOGI(TAG, "Task RGB: %i", xTaskCreatePinnedToCore(task_rgb, "task_rgb", TaskStack.rgb, NULL, 1, &Task_rgb, TASK_CORE_RUN));

    //   ESP_LOGI(TAG, "Task GPS: %i", xTaskCreatePinnedToCore(task_gps, "task_gps", TaskStack.gps, NULL, 6, &Task_gps, TASK_CORE_RUN));

    //    xTaskCreatePinnedToCore(task_ais, "task_ais", 16384, NULL, 5, &Task_ais,TASK_CORE_RUN);
    //    xTaskCreatePinnedToCore(task_adsb, "task_adsb", 16384, NULL, 5, &Task_adsb,TASK_CORE_RUN);
    //    xTaskCreatePinnedToCore(task_gps, "task_gps", 16384, NULL, 5, &Task_gps,TASK_CORE_RUN);
    //    xTaskCreatePinnedToCore(task_cam, "task_cam", 16384, NULL, 2, &Task_cam,TASK_CORE_RUN);
    UDP_LOG(TAG, LOG_INFO, "Bereit...");
    setup_server();
    switch (esp_reset_reason())
    {
    case (ESP_RST_UNKNOWN):
        UDP_LOG(TAG, LOG_INFO, "Reset reason can not be determined");
        break;
    case (ESP_RST_POWERON):
        UDP_LOG(TAG, LOG_INFO, "Reset due to power-on event");
        break;
    case (ESP_RST_EXT):
        UDP_LOG(TAG, LOG_INFO, "Reset by external pin (not applicable for ESP32)");
        break;
    case (ESP_RST_SW):
        UDP_LOG(TAG, LOG_INFO, "Software reset via esp_restart");
        break;
    case (ESP_RST_PANIC):
        UDP_LOG(TAG, LOG_INFO, "Software reset due to exception/panic");
        break;
    case (ESP_RST_INT_WDT):
        UDP_LOG(TAG, LOG_INFO, "Reset (software or hardware) due to interrupt watchdog");
        break;
    case (ESP_RST_TASK_WDT):
        UDP_LOG(TAG, LOG_INFO, "Reset due to task watchdog");
        break;
    case (ESP_RST_WDT):
        UDP_LOG(TAG, LOG_INFO, "Reset due to other watchdogs");
        break;
    case (ESP_RST_DEEPSLEEP):
        UDP_LOG(TAG, LOG_INFO, "Reset after exiting deep sleep mode");
        break;
    case (ESP_RST_BROWNOUT):
        UDP_LOG(TAG, LOG_INFO, "Brownout reset (software or hardware)");
        break;
    case (ESP_RST_SDIO):
        UDP_LOG(TAG, LOG_INFO, "Reset over SDIO");
        break;
    case (ESP_RST_USB):
        UDP_LOG(TAG, LOG_INFO, "Reset by USB peripheral");
        break;
    case (ESP_RST_JTAG):
        UDP_LOG(TAG, LOG_INFO, "Reset by JTAG");
        break;
    case (ESP_RST_EFUSE):
        UDP_LOG(TAG, LOG_INFO, "Reset due to efuse error");
        break;
    case (ESP_RST_PWR_GLITCH):
        UDP_LOG(TAG, LOG_INFO, "Reset due to power glitch detected");
        break;
    case (ESP_RST_CPU_LOCKUP):
        UDP_LOG(TAG, LOG_INFO, "Reset due to CPU lock up (double exception)");
        break;
    }
    //  app_uvc_init();
    //  app_https_init();
    /*
        rx_frames_queue = xQueueCreate(3, sizeof(uvc_host_frame_t *));
        assert(rx_frames_queue);

        // Install USB Host driver. Should only be called once in entire application
        ESP_LOGI(TAG, "Installing USB Host");
        const usb_host_config_t host_config = {
            .skip_phy_setup = false,
            .intr_flags = ESP_INTR_FLAG_LOWMED,
        };
        ESP_ERROR_CHECK(usb_host_install(&host_config));

        // Create a task that will handle USB library events
        BaseType_t task_created = xTaskCreatePinnedToCore(usb_lib_task, "usb_lib", 4096, NULL, EXAMPLE_USB_HOST_PRIORITY, NULL, tskNO_AFFINITY);
        assert(task_created == pdTRUE);

        ESP_LOGI(TAG, "Installing UVC driver");
        const uvc_host_driver_config_t uvc_driver_config = {
            .driver_task_stack_size = 4 * 1024,
            .driver_task_priority = EXAMPLE_USB_HOST_PRIORITY + 1,
            .xCoreID = tskNO_AFFINITY,
            .create_background_task = true,
        };
        ESP_ERROR_CHECK(uvc_host_install(&uvc_driver_config));
    xTaskCreatePinnedToCore(frame_handling_task, "frame_hdl", 4096, (void *)&stream_config, EXAMPLE_USB_HOST_PRIORITY - 2, NULL, tskNO_AFFINITY);
    */
    return;
    /*
        while (1)
        {
            EventBits_t bits = xEventGroupWaitBits(s_event_group, EVENT_GOT_IP_BIT, pdTRUE, pdFALSE, portMAX_DELAY);
            if (bits & EVENT_GOT_IP_BIT)
            {
                vTaskDelay(pdMS_TO_TICKS(1000)); // Wait a bit for DNS to be ready
                                                 //  test_query_public_ip();          // Query public IP via HTTP
                ESP_LOGI(TAG, "Bereit...");
                // Print modem information
                UDP_LOG(TAG, LOG_INFO, "Bereit...");
                return;
            }
        }
            */
}