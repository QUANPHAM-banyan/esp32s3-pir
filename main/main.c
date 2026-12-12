#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <time.h>
#include <sys/param.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"

#include "esp_system.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_sntp.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_camera.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"

#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "esp_rom_sys.h"

static const char *TAG = "home_cam";

// =========================================================================
// ĐỊNH NGHĨA CHÂN GPIO (HARDWARE PIN MAP - THEO SƠ ĐỒ THỰC TẾ)
// =========================================================================
// 1. Chân điều khiển Relay Output & Còi (Outputs)
#define PIN_DOOR        21  // GPIO 21: RELAY2 (cửa)
#define PIN_FAN         20  // GPIO 20: RELAY3 (quạt)
#define PIN_LAMP        47  // GPIO 47: RELAY1 (đèn)
#define PIN_BUZZER      48  // GPIO 48: Còi + LED tích hợp ESP32-S3-CAM

// 2. Chân cảm biến đầu vào (Inputs)
#define PIN_DOOR_SERVO  14  // GPIO 14: tín hiệu servo SG90
#define PIN_GAS         2   // GPIO 2:  Cảm biến khí gas (Digital - ngõ ra DO)
#define PIN_LIGHT       1   // GPIO 1:  Cảm biến ánh sáng (ngõ ra digital)
#define PIN_DHT         19  // GPIO 19: Cảm biến nhiệt độ & độ ẩm DHT

// 3. Chân giao tiếp SPI với Module RFID RC522
#define PIN_RFID_MISO   39  // GPIO 39: MISO
#define PIN_RFID_MOSI   40  // GPIO 40: MOSI
#define PIN_RFID_SCLK   41  // GPIO 41: SCK
#define PIN_RFID_CS     42  // GPIO 42: SDA (CS - Chip Select)
#define PIN_RFID_RST    38  // GPIO 38: RST-rfid (Reset cứng)

// =========================================================================
// BIẾN TOÀN CỤC & ĐỒNG BỘ TRẠNG THÁI
// =========================================================================
#define WIFI_CONNECTED_BIT BIT0
static EventGroupHandle_t s_wifi_event_group = NULL;

static spi_device_handle_t rfid_spi_handle = NULL;

#define DEFAULT_SERVER_URL "https://esp32.banyan.io.vn"
static char g_server_url[128] = DEFAULT_SERVER_URL;

// Trạng thái các cảm biến
static volatile bool g_pir_detected = false;
static volatile bool g_gas_detected = false;
static volatile bool g_light_detected = false;
static volatile float g_temperature = 28.5f;
static volatile float g_humidity = 65.0f;

// Trạng thái thiết bị ngoại vi & điều khiển
static volatile bool g_fan_on = false;
static volatile bool g_fan_manual = false;
static volatile bool g_door_unlocked = false;
static volatile int64_t g_door_unlock_until = 0;
static volatile int64_t g_servo_stop_at = 0;
static volatile bool g_lamp_on = false;
static volatile bool g_buzzer_on = false;
static volatile bool g_buzzer_manual_override = false;
static volatile bool g_rfid_enroll_mode = false;
static volatile int g_rfid_scan_seq = 0;
static volatile bool g_rfid_scan_sent = false;

static QueueHandle_t s_rfid_event_queue = NULL;
static TaskHandle_t s_rfid_probe_task_handle = NULL;
static esp_timer_handle_t s_rfid_probe_timer = NULL;

typedef struct {
    char *buf;
    int len;
    int max_len;
} http_resp_buf_t;

// =========================================================================
// KHAI BÁO NGUYÊN MẪU HÀM (PROTOTYPES)
// =========================================================================
static void init_pins(void);
static void init_rfid(void);
static void init_camera(void);
static void init_wifi(void);
static void load_server_config(void);

static void control_task(void *pvParameters);
static void rfid_probe_task(void *pvParameters);
static void rfid_task(void *pvParameters);
static void relay_discovery_task(void *pvParameters);
static void server_sync_task(void *pvParameters);
static void servo_command_task(void *pvParameters);
static void servo_boot_task(void *pvParameters);
static void camera_stream_task(void *pvParameters);

static void apply_relay_outputs(void);
static void servo_set_duty(uint32_t duty);
static void read_sensors(void);
static inline void set_pin_state(gpio_num_t pin, uint32_t level);

static void rc522_write_reg(uint8_t reg, uint8_t val);
static uint8_t rc522_read_reg(uint8_t reg);
static bool rc522_transceive(const uint8_t *send_data, int send_len, uint8_t *recv_data, int *recv_len);
static bool rc522_read_uid(uint8_t *uid_out);
static bool is_rfid_uid_authorized(const uint8_t *uid);
static void register_rfid_uid_to_server(const uint8_t *uid);
static void save_server_url_to_nvs(const char *url);

static esp_err_t http_event_handler(esp_http_client_event_t *evt);
static esp_err_t rfid_http_event_handler(esp_http_client_event_t *evt);
static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data);

static esp_err_t http_event_handler(esp_http_client_event_t *evt);
static esp_err_t rfid_http_event_handler(esp_http_client_event_t *evt);
static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data);

// =========================================================================
// 1. KHỞI TẠO CHÂN GPIO (FUN_42012b4c -> init_pins)
// =========================================================================
static inline void set_pin_state(gpio_num_t pin, uint32_t level)
{
    gpio_set_level(pin, level);
}

static void apply_relay_outputs(void)
{
    set_pin_state(PIN_DOOR, g_door_unlocked ? 1 : 0);
    set_pin_state(PIN_FAN, g_fan_on ? 1 : 0);
    set_pin_state(PIN_LAMP, g_lamp_on ? 1 : 0);
    set_pin_state(PIN_BUZZER, g_buzzer_on ? 1 : 0);
}

static void servo_set_duty(uint32_t duty)
{
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1));
}

static void servo_boot_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Startup servo sweep: CCW then return");
    servo_set_duty(696); // CCW pulse, approximately 1.7 ms
    vTaskDelay(pdMS_TO_TICKS(260));
    servo_set_duty(614); // neutral/stop
    vTaskDelay(pdMS_TO_TICKS(300));
    servo_set_duty(532); // reverse pulse, approximately 1.3 ms
    vTaskDelay(pdMS_TO_TICKS(260));
    servo_set_duty(614); // neutral/stop at the starting position
    vTaskDelete(NULL);
}

static void init_pins(void)
{
    // Reset các chân output về trạng thái sạch (ngắt mọi chức năng RTC/ADC phụ)
    gpio_reset_pin(PIN_DOOR);
    gpio_reset_pin(PIN_FAN);
    gpio_reset_pin(PIN_LAMP);
    gpio_reset_pin(PIN_BUZZER);

    // Cấu hình các chân Output (Relay & Buzzer) chế độ Push-Pull thuần túy
    gpio_config_t outputs = {
        .pin_bit_mask = (1ULL << PIN_DOOR) | (1ULL << PIN_FAN) | (1ULL << PIN_LAMP) | (1ULL << PIN_BUZZER),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&outputs));

    // Nâng khả năng phát dòng lên mức tối đa (GPIO_DRIVE_CAP_3 ~40mA) để không bị sụt áp
    gpio_set_drive_capability(PIN_DOOR, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability(PIN_FAN, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability(PIN_LAMP, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability(PIN_BUZZER, GPIO_DRIVE_CAP_3);

    // GPIO14 điều khiển servo; chỉ cấu hình Gas là đầu vào kéo xuống.
    gpio_config_t inputs_pd = {
        .pin_bit_mask = (1ULL << PIN_GAS),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&inputs_pd));

    // Cấu hình các chân Input mức kéo lên (cảm biến sáng/tối, DHT)
    gpio_config_t inputs_pu = {
        .pin_bit_mask = (1ULL << PIN_LIGHT) | (1ULL << PIN_DHT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&inputs_pu));

    ledc_timer_config_t servo_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_13_BIT,
        .timer_num = LEDC_TIMER_1, .freq_hz = 50, .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&servo_timer));
    ledc_channel_config_t servo_channel = {
        .gpio_num = PIN_DOOR_SERVO, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_1, .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_1, .duty = 0, .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&servo_channel));

    // Đặt mức logic ban đầu: tắt toàn bộ thiết bị (mức 0V)
    set_pin_state(PIN_BUZZER, 0); // GPIO 48
    set_pin_state(PIN_DOOR, 0);   // GPIO 21 (RELAY2)
    set_pin_state(PIN_FAN, 0);    // GPIO 20 (RELAY3)
    set_pin_state(PIN_LAMP, 0);   // GPIO 47 (RELAY1)

    ESP_LOGI(TAG, "GPIO initialized successfully (Max drive strength 40mA enabled)");
}

// =========================================================================
// ĐỌC CẢM BIẾN (FUN_42012a64 -> read_sensors)
// =========================================================================
static bool read_dht_sensor(float *temp, float *hum)
{
    uint8_t data[5] = {0};
    gpio_set_direction(PIN_DHT, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_DHT, 0);
    vTaskDelay(pdMS_TO_TICKS(20)); // Kéo LOW ít nhất 18ms
    gpio_set_level(PIN_DHT, 1);
    esp_rom_delay_us(30);
    gpio_set_direction(PIN_DHT, GPIO_MODE_INPUT);

    int timeout = 100;
    while (gpio_get_level(PIN_DHT) == 1) {
        if (--timeout == 0) return false;
        esp_rom_delay_us(1);
    }
    timeout = 100;
    while (gpio_get_level(PIN_DHT) == 0) {
        if (--timeout == 0) return false;
        esp_rom_delay_us(1);
    }
    timeout = 100;
    while (gpio_get_level(PIN_DHT) == 1) {
        if (--timeout == 0) return false;
        esp_rom_delay_us(1);
    }

    for (int i = 0; i < 40; i++) {
        timeout = 100;
        while (gpio_get_level(PIN_DHT) == 0) {
            if (--timeout == 0) return false;
            esp_rom_delay_us(1);
        }
        int count = 0;
        while (gpio_get_level(PIN_DHT) == 1) {
            count++;
            if (count > 100) break;
            esp_rom_delay_us(1);
        }
        data[i / 8] <<= 1;
        if (count > 35) {
            data[i / 8] |= 1;
        }
    }

    if ((uint8_t)(data[0] + data[1] + data[2] + data[3]) != data[4]) {
        return false;
    }

    float h = (float)data[0] + (float)data[1] * 0.1f;
    float t = (float)data[2] + (float)data[3] * 0.1f;
    if (h > 0.0f && h <= 100.0f) {
        *hum = h;
        *temp = t;
        return true;
    }
    return false;
}

static void read_sensors(void)
{
    // MQ-2 sensor: ngõ ra D0 mức HIGH khi phát hiện khí gas
    g_gas_detected = (gpio_get_level(PIN_GAS) == 1);

    // Mặc định LOW là tối, HIGH là sáng (đổi mức nếu module của bạn đảo logic).
    g_light_detected = (gpio_get_level(PIN_LIGHT) == 1);

    // Đọc cảm biến nhiệt độ & độ ẩm (giãn chu kỳ 2 giây để tránh nghẽn CPU)
    static int64_t s_last_dht_read_us = 0;
    int64_t now_us = esp_timer_get_time();
    if (s_last_dht_read_us == 0 || (now_us - s_last_dht_read_us) >= 2000000LL) {
        s_last_dht_read_us = now_us;
        float t = g_temperature, h = g_humidity;
        if (read_dht_sensor(&t, &h)) {
            g_temperature = t;
            g_humidity = h;
        }
    }
}

// =========================================================================
// 2. KHỞI TẠO & GIAO TIẾP RFID MFRC522 (FUN_42012bc0 -> init_rfid)
// =========================================================================
static void rc522_write_reg(uint8_t reg, uint8_t val)
{
    if (rfid_spi_handle == NULL) return;
    uint8_t tx_buf[2] = { (uint8_t)((reg << 1) & 0x7E), val };
    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx_buf,
    };
    spi_device_transmit(rfid_spi_handle, &t);
}

static uint8_t rc522_read_reg(uint8_t reg)
{
    if (rfid_spi_handle == NULL) return 0;
    uint8_t tx_buf[2] = { (uint8_t)(((reg << 1) & 0x7E) | 0x80), 0x00 };
    uint8_t rx_buf[2] = { 0 };
    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx_buf,
        .rx_buffer = rx_buf,
    };
    spi_device_transmit(rfid_spi_handle, &t);
    return rx_buf[1];
}

static uint8_t s_rc522_last_err = 0;
static bool s_rc522_last_timeout = false;

static bool rc522_transceive(const uint8_t *send_data, int send_len, uint8_t *recv_data, int *recv_len)
{
    if (rfid_spi_handle == NULL || send_data == NULL || recv_data == NULL || recv_len == NULL) {
        return false;
    }

    s_rc522_last_err = 0;
    s_rc522_last_timeout = false;

    rc522_write_reg(0x01, 0x00); // CommandReg = Idle
    rc522_write_reg(0x04, 0x7F); // Xóa cờ ngắt ComIrqReg
    rc522_write_reg(0x0A, 0x80); // FlushBuffer FIFO

    for (int i = 0; i < send_len; i++) {
        rc522_write_reg(0x09, send_data[i]); // FIFODataReg
    }

    rc522_write_reg(0x01, 0x0C); // CommandReg = Transceive

    uint8_t bit_framing = rc522_read_reg(0x0D);
    rc522_write_reg(0x0D, bit_framing | 0x80); // StartSend

    // Chờ nhanh 1ms cho thẻ phản hồi, sau đó nhường CPU (vTaskDelay) thay vì busy-wait 25ms
    int wait_loops = 34; // ~1ms nhanh (10 * 100us) + ~24ms nhường CPU (24 * 1ms)
    while (wait_loops > 0) {
        uint8_t irq_val = rc522_read_reg(0x04);
        if (irq_val & 0x30) { // RxIRq hoặc IdleIRq
            break;
        }
        if (irq_val & 0x01) { // TimerIRq: MFRC522 internal timeout
            s_rc522_last_timeout = true;
            rc522_write_reg(0x0D, bit_framing & (~0x80));
            return false;
        }
        if (wait_loops > 24) {
            esp_rom_delay_us(100);
        } else {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        wait_loops--;
    }

    rc522_write_reg(0x0D, bit_framing & (~0x80));

    if (wait_loops == 0) {
        s_rc522_last_timeout = true;
        return false;
    }

    uint8_t error_reg = rc522_read_reg(0x06);
    if (error_reg & 0x1B) {
        s_rc522_last_err = error_reg;
        return false;
    }

    uint8_t bytes_in_fifo = rc522_read_reg(0x0A) & 0x7F;
    int max_to_read = (*recv_len < bytes_in_fifo) ? *recv_len : bytes_in_fifo;

    for (int i = 0; i < max_to_read; i++) {
        recv_data[i] = rc522_read_reg(0x09);
    }
    *recv_len = max_to_read;

    return (max_to_read > 0);
}

static bool rc522_read_uid(uint8_t *uid_out)
{
    static int64_t s_last_diag_us = 0;
    uint8_t cmd_reqa = 0x26; // PICC_CMD_REQA
    uint8_t atqa[2] = {0};
    int rx_len = 2;

    rc522_write_reg(0x0D, 0x07); // BitFramingReg: truyền 7 bit cho lệnh REQA
    if (!rc522_transceive(&cmd_reqa, 1, atqa, &rx_len) || rx_len != 2) {
        if (!s_rc522_last_timeout || s_rc522_last_err != 0) {
            int64_t now = esp_timer_get_time();
            if (now - s_last_diag_us >= 2000000) {
                s_last_diag_us = now;
                ESP_LOGW(TAG, "RC522 REQA failed (timeout=%d, err=0x%02x, rx_len=%d)",
                         s_rc522_last_timeout, s_rc522_last_err, rx_len);
            }
        }
        return false;
    }

    uint8_t cmd_anticoll[2] = {0x93, 0x20}; // PICC_CMD_SEL_CL1
    uint8_t raw_uid[5] = {0};
    rx_len = 5;

    rc522_write_reg(0x0D, 0x00); // BitFramingReg: truyền đủ 8 bit
    if (!rc522_transceive(cmd_anticoll, 2, raw_uid, &rx_len) || rx_len != 5) {
        ESP_LOGW(TAG, "RC522 REQA OK (ATQA=%02x %02x) but ANTICOLL failed (timeout=%d, err=0x%02x, rx_len=%d)",
                 atqa[0], atqa[1], s_rc522_last_timeout, s_rc522_last_err, rx_len);
        return false;
    }

    // Kiểm tra checksum XOR của 4 byte UID
    if ((raw_uid[0] ^ raw_uid[1] ^ raw_uid[2] ^ raw_uid[3]) != raw_uid[4]) {
        ESP_LOGW(TAG, "RC522 UID checksum mismatch (ATQA=%02x %02x)", atqa[0], atqa[1]);
        return false;
    }

    memcpy(uid_out, raw_uid, 4);
    return true;
}

static void init_rfid(void)
{
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_RFID_MOSI, // GPIO 40
        .miso_io_num = PIN_RFID_MISO, // GPIO 39
        .sclk_io_num = PIN_RFID_SCLK, // GPIO 41
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 64,
    };

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 1000000,    // 1 MHz
        .mode = 0,
        .spics_io_num = PIN_RFID_CS,  // GPIO 42
        .queue_size = 1,
    };

    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &devcfg, &rfid_spi_handle));

    // Reset module RC522 qua chân RST = GPIO 38
    gpio_reset_pin(PIN_RFID_RST);
    gpio_set_direction(PIN_RFID_RST, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_RFID_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_RFID_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(50));

    // Cấu hình các thanh ghi MFRC522
    rc522_write_reg(0x01, 0x0F); // SoftReset
    vTaskDelay(pdMS_TO_TICKS(50));
    rc522_write_reg(0x2A, 0x8D); // TModeReg
    rc522_write_reg(0x2B, 0x3E); // TPrescalerReg
    rc522_write_reg(0x2D, 0x1E); // TReloadRegL
    rc522_write_reg(0x2C, 0x00); // TReloadRegH
    rc522_write_reg(0x15, 0x40); // TxASKReg
    rc522_write_reg(0x11, 0x3D); // ModeReg
    rc522_write_reg(0x26, 0x70); // RFCfgReg: max RxGain (48 dB) for clone/weak antennas

    // Bật ăng-ten
    uint8_t tx_ctrl = rc522_read_reg(0x14);
    rc522_write_reg(0x14, tx_ctrl | 0x03);

    uint8_t tx_after = rc522_read_reg(0x14);
    uint8_t rx_cfg = rc522_read_reg(0x26);
    uint8_t ver = rc522_read_reg(0x37);
    if (ver == 0x91 || ver == 0x92 || ver == 0xb2) {
        ESP_LOGI(TAG, "RC522 detected, Version: 0x%02x%s (TxCtrl=0x%02x, RFCfg=0x%02x)",
                 ver, (ver == 0xb2) ? " [clone]" : "", tx_after, rx_cfg);
    } else {
        ESP_LOGW(TAG, "RC522 not detected, Version: 0x%02x (TxCtrl=0x%02x, RFCfg=0x%02x)",
                 ver, tx_after, rx_cfg);
    }
    ESP_LOGI(TAG, "RFID SPI ready (RST=%d, CS=%d)", PIN_RFID_RST, PIN_RFID_CS);
}

// =========================================================================
// 3. KHỞI TẠO CAMERA OV2640 (FUN_42012d1c -> init_camera)
// =========================================================================
static void init_camera(void)
{
    bool has_psram = (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) > 0);
    ESP_LOGI(TAG, "Initializing camera (PSRAM detected: %s)...", has_psram ? "YES" : "NO");

    camera_config_t config = {
        .pin_pwdn = -1,
        .pin_reset = -1,
        .pin_xclk = 15,
        .pin_sccb_sda = 4,
        .pin_sccb_scl = 5,
        .pin_d7 = 16,
        .pin_d6 = 17,
        .pin_d5 = 18,
        .pin_d4 = 12,
        .pin_d3 = 10,
        .pin_d2 = 8,
        .pin_d1 = 9,
        .pin_d0 = 11,
        .pin_vsync = 6,
        .pin_href = 7,
        .pin_pclk = 13,
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_QVGA,
        .jpeg_quality = 15,
        .fb_count = has_psram ? 2 : 1,
        .fb_location = has_psram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM,
        .grab_mode = has_psram ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY,
    };

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK && config.fb_location == CAMERA_FB_IN_PSRAM) {
        ESP_LOGW(TAG, "PSRAM fb allocation failed (0x%x), retrying in internal DRAM with fb_count=1...", err);
        config.fb_location = CAMERA_FB_IN_DRAM;
        config.fb_count = 1;
        config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
        err = esp_camera_init(&config);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed with error 0x%x (%s)", err, esp_err_to_name(err));
        return;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s != NULL) {
        s->set_vflip(s, 0);
        ESP_LOGI(TAG, "OV2640 camera ready (PID: 0x%x)", s->id.PID);
    } else {
        ESP_LOGI(TAG, "OV2640 camera ready");
    }
}

// =========================================================================
// 4. KHỞI TẠO WI-FI & SỰ KIỆN MẠNG (FUN_42012dc8 -> init_wifi)
// =========================================================================
static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "Wi-Fi disconnected, reconnecting...");
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Wi-Fi connected! IP: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void init_wifi(void)
{
    s_wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = "Pham Minh Giang",
            .password = "phamminhgiang",
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_LOGI(TAG, "Wi-Fi initialization started for SSID: %s", wifi_config.sta.ssid);
}

// =========================================================================
// 5. CẤU HÌNH SERVER URL VÀ NVS (FUN_42012fe4 -> load_server_config)
// =========================================================================
static void sanitize_server_url(char *url)
{
    size_t len = strlen(url);
    while (len > 0 && (url[len - 1] == '/' || url[len - 1] == ' ' || url[len - 1] == '\r' || url[len - 1] == '\n')) {
        url[len - 1] = '\0';
        len--;
    }
}

static void save_server_url_to_nvs(const char *url)
{
    char clean_url[128];
    strncpy(clean_url, url, sizeof(clean_url) - 1);
    clean_url[sizeof(clean_url) - 1] = '\0';
    sanitize_server_url(clean_url);

    nvs_handle_t nvs_handle;
    if (nvs_open("netcfg", NVS_READWRITE, &nvs_handle) == ESP_OK) {
        nvs_set_str(nvs_handle, "server_url", clean_url);
        nvs_commit(nvs_handle);
        nvs_close(nvs_handle);
    }
}

static void load_server_config(void)
{
    // Luôn ưu tiên DEFAULT_SERVER_URL được cấu hình trong mã nguồn
    strncpy(g_server_url, DEFAULT_SERVER_URL, sizeof(g_server_url) - 1);
    g_server_url[sizeof(g_server_url) - 1] = '\0';
    sanitize_server_url(g_server_url);
    save_server_url_to_nvs(g_server_url);

    ESP_LOGI(TAG, "Configured Server URL: %s", g_server_url);
}

// =========================================================================
// TASK 1: control_task (FUN_42012aa0) - Giám sát an toàn & tự động hóa
// =========================================================================
static void control_task(void *pvParameters)
{
    while (true) {
        read_sensors();

        // 1. Tự động khóa cửa sau thời gian mở (20 giây)
        if (g_door_unlock_until > 0 && esp_timer_get_time() >= g_door_unlock_until) {
            g_door_unlocked = false;
            g_door_unlock_until = 0;
            apply_relay_outputs();
            ESP_LOGI(TAG, "Door locked automatically after timeout");
        }

        if (g_servo_stop_at > 0 && esp_timer_get_time() >= g_servo_stop_at) {
            g_servo_stop_at = 0;
            servo_set_duty(614); // khoảng 1.5 ms: neutral/stop, cần hiệu chỉnh nếu còn trôi
        }

        // 2 & 3. Tự động + Thủ công cho Quạt và Còi
        // - Quạt: bật khi có lệnh thủ công HOẶC khí gas mức HIGH HOẶC nhiệt độ > 40.0°C
        // - Còi: bật khi có lệnh thủ công HOẶC khí gas mức HIGH
        bool auto_fan = g_gas_detected || (g_temperature > 40.0f);
        g_fan_on = g_fan_manual || auto_fan;
        g_buzzer_on = g_buzzer_manual_override || g_gas_detected;

        apply_relay_outputs();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// =========================================================================
// QUẢN LÝ THẺ RFID & GIAO TIẾP VỚI SERVER
// =========================================================================
static esp_err_t rfid_http_event_handler(esp_http_client_event_t *evt)
{
    if (evt->event_id == HTTP_EVENT_ON_DATA) {
        if (!esp_http_client_is_chunked_response(evt->client) && evt->user_data) {
            char *buf = (char *)evt->user_data;
            int current_len = strlen(buf);
            int copy_len = evt->data_len;
            if (current_len + copy_len < 163) {
                memcpy(buf + current_len, evt->data, copy_len);
                buf[current_len + copy_len] = '\0';
            }
        }
    }
    return ESP_OK;
}

static bool is_rfid_uid_authorized(const uint8_t *uid)
{
    char url[192];
    char post_data[128];
    char resp_buf[164] = {0};
    bool authorized = false;

    snprintf(url, sizeof(url), "%s/api/device/rfid/check", g_server_url);
    snprintf(post_data, sizeof(post_data),
             "{\"device_id\":\"%s\",\"uid\":\"%02X %02X %02X %02X\"}",
             "esp32s3cam", uid[0], uid[1], uid[2], uid[3]);

    esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 4000,
        .event_handler = rfid_http_event_handler,
        .user_data = resp_buf,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client != NULL) {
        esp_http_client_set_header(client, "Content-Type", "application/json");
        esp_http_client_set_post_field(client, post_data, strlen(post_data));
        esp_err_t err = esp_http_client_perform(client);
        int status = esp_http_client_get_status_code(client);

        if (err == ESP_OK && status == 200 && strstr(resp_buf, "\"authorized\":true") != NULL) {
            authorized = true;
        }
        esp_http_client_cleanup(client);
        ESP_LOGI(TAG, "RFID access: %s (HTTP %d)", authorized ? "AUTHORIZED" : "DENIED", status);
    }

    return authorized;
}

static void register_rfid_uid_to_server(const uint8_t *uid)
{
    char url[192];
    char post_data[128];

    snprintf(url, sizeof(url), "%s/api/device/rfid/enroll", g_server_url);
    snprintf(post_data, sizeof(post_data),
             "{\"device_id\":\"%s\",\"uid\":\"%02X %02X %02X %02X\"}",
             "esp32s3cam", uid[0], uid[1], uid[2], uid[3]);

    esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 4000,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client != NULL) {
        esp_http_client_set_header(client, "Content-Type", "application/json");
        esp_http_client_set_post_field(client, post_data, strlen(post_data));
        esp_http_client_perform(client);
        esp_http_client_cleanup(client);
    }
}

static void rfid_probe_timer_cb(void *arg)
{
    if (s_rfid_probe_task_handle != NULL) {
        xTaskNotifyGive(s_rfid_probe_task_handle);
    }
}

// Task phát hiện sự kiện quét thẻ từ phần cứng (edge-triggered) và đẩy vào hàng đợi
static void rfid_probe_task(void *pvParameters)
{
    uint8_t last_uid[4] = {0};
    uint8_t current_uid[4] = {0};
    int empty_scans = 0;

    while (true) {
        // Ngủ cho đến khi nhận tín hiệu đánh thức từ Hardware Timer (hoặc IRQ)
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (rc522_read_uid(current_uid)) {
            empty_scans = 0;
            // Chỉ phát sự kiện khi có thẻ mới đặt vào (cạnh lên)
            if (memcmp(current_uid, last_uid, 4) != 0) {
                memcpy(last_uid, current_uid, 4);
                if (s_rfid_event_queue != NULL) {
                    xQueueSend(s_rfid_event_queue, current_uid, 0);
                }
            }
        } else {
            empty_scans++;
            if (empty_scans >= 2) {
                memset(last_uid, 0, 4);
                empty_scans = 0;
            }
        }
    }
}

// =========================================================================
// TASK 2: rfid_task - Xử lý sự kiện quét thẻ (chỉ chạy khi có sự kiện từ Queue)
// =========================================================================
static void rfid_task(void *pvParameters)
{
    uint8_t current_uid[4] = {0};

    while (true) {
        // Chặn hoàn toàn (0% CPU) cho đến khi có sự kiện thẻ từ Queue
        if (xQueueReceive(s_rfid_event_queue, current_uid, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        ESP_LOGI(TAG, "RFID event UID: %02X %02X %02X %02X (mode=%s)",
                 current_uid[0], current_uid[1], current_uid[2], current_uid[3],
                 g_rfid_enroll_mode ? "REGISTER" : "DEFAULT");

        if (g_rfid_enroll_mode) {
            // Chế độ đăng ký: chỉ gửi duy nhất 1 bản tin HEX, khóa nhận diện cho tới khi Web phản hồi
            if (!g_rfid_scan_sent) {
                g_rfid_scan_sent = true;
                register_rfid_uid_to_server(current_uid);
                ESP_LOGI(TAG, "RFID UID sent once for registration check");
            } else {
                ESP_LOGI(TAG, "RFID register locked - waiting user action on Web");
            }
        } else {
            // Chế độ mặc định: gửi HEX lên server đối chiếu JSON
            if (is_rfid_uid_authorized(current_uid)) {
                g_door_unlocked = true;
                g_door_unlock_until = esp_timer_get_time() + 20000000; // Mở 20 giây
                apply_relay_outputs();
                ESP_LOGI(TAG, "Door unlocked for 20s via RFID");
            } else {
                ESP_LOGI(TAG, "RFID denied - door remains locked");
            }
        }
    }
}

// =========================================================================
// TASK 3: relay_discovery_task (LAB_42012618) - Lắng nghe UDP tìm Server nội bộ
// =========================================================================
static void relay_discovery_task(void *pvParameters)
{
    xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGW(TAG, "Relay discovery socket create failed");
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in bind_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(3333),
        .sin_addr.s_addr = htonl(INADDR_ANY)
    };

    if (bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        ESP_LOGW(TAG, "Relay discovery socket bind failed");
        close(sock);
        vTaskDelete(NULL);
        return;
    }

    struct timeval tv = { .tv_sec = 2, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    char rx_buf[160];
    char discovered_url[128];

    while (true) {
        int len = recvfrom(sock, rx_buf, sizeof(rx_buf) - 1, 0, NULL, NULL);
        if (len > 0) {
            rx_buf[len] = '\0';
            memset(discovered_url, 0, sizeof(discovered_url));
            if (sscanf(rx_buf, "SMART_HOME_RELAY %127s", discovered_url) == 1) {
                if ((strncmp(discovered_url, "http://", 7) == 0 ||
                     strncmp(discovered_url, "https://", 8) == 0) &&
                    strcmp(discovered_url, g_server_url) != 0) {
                    strncpy(g_server_url, discovered_url, sizeof(g_server_url) - 1);
                    g_server_url[sizeof(g_server_url) - 1] = '\0';
                    save_server_url_to_nvs(g_server_url);
                    ESP_LOGI(TAG, "Relay server discovered: %s", g_server_url);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// =========================================================================
// TASK 4: server_sync_task (LAB_420121bc) - Đồng bộ dữ liệu & nhận lệnh Server
// =========================================================================
static esp_err_t http_event_handler(esp_http_client_event_t *evt)
{
    if (evt->event_id == HTTP_EVENT_ON_DATA) {
        if (!esp_http_client_is_chunked_response(evt->client) && evt->user_data) {
            http_resp_buf_t *resp = (http_resp_buf_t *)evt->user_data;
            int copy_len = evt->data_len;
            if (resp->buf != NULL && resp->len + copy_len < resp->max_len) {
                memcpy(resp->buf + resp->len, evt->data, copy_len);
                resp->len += copy_len;
                resp->buf[resp->len] = '\0';
            }
        }
    }
    return ESP_OK;
}

static void server_sync_task(void *pvParameters)
{
    char post_data[512];
    char url[192];
    char resp_buf[260];
    char status_resp[260];
    http_resp_buf_t status_ctx = { .buf = status_resp, .len = 0, .max_len = sizeof(status_resp) };
    http_resp_buf_t cmd_ctx = { .buf = resp_buf, .len = 0, .max_len = sizeof(resp_buf) };
    esp_http_client_handle_t client = NULL;

    while (true) {
        xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

        if (client == NULL) {
            snprintf(url, sizeof(url), "%s/api/device/status", g_server_url);
            esp_http_client_config_t cfg = {
                .url = url,
                .method = HTTP_METHOD_POST,
                .timeout_ms = 8000,
                .event_handler = http_event_handler,
                .user_data = &status_ctx,
                .crt_bundle_attach = esp_crt_bundle_attach,
                .keep_alive_enable = true,
            };
            client = esp_http_client_init(&cfg);
        }

        if (client != NULL) {
            // 1. Gửi POST JSON trạng thái cảm biến lên <g_server_url>/api/device/status
            int json_len = snprintf(post_data, sizeof(post_data),
                "{\"device_id\":\"%s\",\"pir\":%s,\"gas\":%s,\"light\":%s,\"door\":%s,\"fan\":%s,\"lamp\":%s,\"temp\":%.1f,\"hum\":%.1f,\"uptime\":%lld}",
                "esp32s3cam",
                g_pir_detected ? "true" : "false",
                g_gas_detected ? "true" : "false",
                g_light_detected ? "true" : "false",
                g_door_unlocked ? "true" : "false",
                g_fan_on       ? "true" : "false",
                g_lamp_on      ? "true" : "false",
                g_temperature, g_humidity, (long long)(esp_timer_get_time() / 1000));

            snprintf(url, sizeof(url), "%s/api/device/status", g_server_url);
            memset(status_resp, 0, sizeof(status_resp));
            status_ctx.len = 0;

            esp_http_client_set_url(client, url);
            esp_http_client_set_method(client, HTTP_METHOD_POST);
            esp_http_client_set_user_data(client, &status_ctx);
            esp_http_client_set_header(client, "Content-Type", "application/json");
            esp_http_client_set_post_field(client, post_data, json_len);

            esp_err_t err = esp_http_client_perform(client);
            int status = esp_http_client_get_status_code(client);
            if (err == ESP_OK) {
                if (status == 200) {
                    ESP_LOGI(TAG, "Server status sent: HTTP 200");
                } else {
                    ESP_LOGW(TAG, "Server status sent: HTTP %d, resp: %s", status, status_resp);
                }
            } else {
                ESP_LOGW(TAG, "Server status failed: %s", esp_err_to_name(err));
                esp_http_client_cleanup(client);
                client = NULL;
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }

            // 2. Gửi GET lấy lệnh điều khiển (dùng lại kết nối TLS Keep-Alive)
            snprintf(url, sizeof(url), "%s/api/device/command?device_id=%s", g_server_url, "esp32s3cam");
            memset(resp_buf, 0, sizeof(resp_buf));
            cmd_ctx.len = 0;

            esp_http_client_set_url(client, url);
            esp_http_client_set_method(client, HTTP_METHOD_GET);
            esp_http_client_set_user_data(client, &cmd_ctx);
            esp_http_client_set_post_field(client, NULL, 0);

            if (esp_http_client_perform(client) == ESP_OK && (cmd_ctx.len > 0 || strlen(resp_buf) > 0)) {
                int val = 0;
                char *p;
                if ((p = strstr(resp_buf, "\"lamp\":")) && sscanf(p, "\"lamp\":%d", &val) == 1) {
                    bool new_lamp = (val != 0);
                    if (new_lamp != g_lamp_on) {
                        g_lamp_on = new_lamp;
                        ESP_LOGI(TAG, "Lamp command: %s (Relay 1 - GPIO 47 / LE1)", g_lamp_on ? "ON" : "OFF");
                    }
                }
                if ((p = strstr(resp_buf, "\"door\":")) && sscanf(p, "\"door\":%d", &val) == 1) {
                    if (val == 1) {
                        g_door_unlocked = true;
                        g_door_unlock_until = esp_timer_get_time() + 20000000ULL; // Tự động khóa sau đúng 20 giây
                        apply_relay_outputs();
                        ESP_LOGI(TAG, "Door command: UNLOCKED for 20s (Relay 2 - GPIO 21 / LE2)");
                    } else if (val == 0 && g_door_unlocked) {
                        g_door_unlocked = false;
                        g_door_unlock_until = 0;
                        apply_relay_outputs();
                        ESP_LOGI(TAG, "Door command: LOCKED (Relay 2 - GPIO 21 / LE2)");
                    }
                }
                if ((p = strstr(resp_buf, "\"servo\":")) && sscanf(p, "\"servo\":%d", &val) == 1 && val == 1) {
                    servo_set_duty(696); // khoảng 1.7 ms: hướng ngược chiều kim đồng hồ
                    g_servo_stop_at = esp_timer_get_time() + 260000LL;
                }
                if ((p = strstr(resp_buf, "\"fan\":")) && sscanf(p, "\"fan\":%d", &val) == 1) {
                    bool new_fan_manual = (val != 0);
                    if (new_fan_manual != g_fan_manual) {
                        g_fan_manual = new_fan_manual;
                        ESP_LOGI(TAG, "Fan manual command: %s (Relay 3 - GPIO 20 / LE3)", g_fan_manual ? "ON" : "OFF");
                    }
                }
                if ((p = strstr(resp_buf, "\"buzzer\":")) && sscanf(p, "\"buzzer\":%d", &val) == 1) {
                    bool new_buzzer_manual = (val != 0);
                    if (new_buzzer_manual != g_buzzer_manual_override) {
                        g_buzzer_manual_override = new_buzzer_manual;
                        ESP_LOGI(TAG, "Buzzer manual command: %s (GPIO 48 / Onboard LED)", g_buzzer_manual_override ? "ON" : "OFF");
                    }
                }
                g_fan_on = g_fan_manual || g_gas_detected || (g_temperature > 40.0f);
                g_buzzer_on = g_buzzer_manual_override || g_gas_detected;
                if ((p = strstr(resp_buf, "\"rfid_scan\":")) && sscanf(p, "\"rfid_scan\":%d", &val) == 1) {
                    if (val == 0) {
                        if (g_rfid_enroll_mode) {
                            g_rfid_enroll_mode = false;
                            g_rfid_scan_sent = false;
                            g_rfid_scan_seq = 0;
                            ESP_LOGI(TAG, "RFID mode: DEFAULT");
                        }
                    } else if (val != g_rfid_scan_seq) {
                        g_rfid_scan_seq = val;
                        g_rfid_enroll_mode = true;
                        g_rfid_scan_sent = false;
                        ESP_LOGI(TAG, "RFID mode: REGISTER (seq=%d)", g_rfid_scan_seq);
                    }
                }
                apply_relay_outputs();
            } else {
                esp_http_client_cleanup(client);
                client = NULL;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

static void servo_command_task(void *pvParameters)
{
    char url[192];
    char response[64];
    http_resp_buf_t resp = { .buf = response, .len = 0, .max_len = sizeof(response) };
    esp_http_client_config_t cfg = {
        .url = g_server_url, .method = HTTP_METHOD_GET, .timeout_ms = 3000,
        .event_handler = http_event_handler, .user_data = &resp,
        .crt_bundle_attach = esp_crt_bundle_attach, .keep_alive_enable = true,
    };
    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client == NULL) vTaskDelete(NULL);

    while (true) {
        xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
        snprintf(url, sizeof(url), "%s/api/device/servo-command?device_id=esp32s3cam", g_server_url);
        memset(response, 0, sizeof(response));
        resp.len = 0;
        esp_http_client_set_url(client, url);
        esp_http_client_set_user_data(client, &resp);
        if (esp_http_client_perform(client) == ESP_OK) {
            char *p = strstr(response, "\"servo\":");
            int command = -1;
            if (p && sscanf(p, "\"servo\":%d", &command) == 1) {
                if (command == 1) {
                    servo_set_duty(696); // khoảng 1.7 ms: hướng ngược chiều kim đồng hồ
                    g_servo_stop_at = esp_timer_get_time() + 260000LL;
                    ESP_LOGI(TAG, "Window servo opened manually");
                } else if (command == 0) {
                    servo_set_duty(532); // quay ngược về vị trí ban đầu
                    g_servo_stop_at = esp_timer_get_time() + 260000LL;
                    ESP_LOGI(TAG, "Window servo closed manually");
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

// =========================================================================
// TASK 5: camera_stream_task - Đẩy luồng video thời gian thực lên Cloud
// =========================================================================
static void camera_stream_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Camera real-time stream task started");
    char url[192];
    esp_http_client_handle_t client = NULL;
    bool first_ok = true;

    while (true) {
        xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGW(TAG, "esp_camera_fb_get failed (camera init error?)");
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (client == NULL) {
            snprintf(url, sizeof(url), "%s/api/device/camera/upload", g_server_url);
            esp_http_client_config_t cfg = {
                .url = url,
                .method = HTTP_METHOD_POST,
                .timeout_ms = 8000,
                .crt_bundle_attach = esp_crt_bundle_attach,
                .keep_alive_enable = true,
            };
            client = esp_http_client_init(&cfg);
            if (!client) {
                ESP_LOGE(TAG, "Failed to initialize HTTP client for camera upload");
                esp_camera_fb_return(fb);
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
        }

        esp_http_client_set_header(client, "Content-Type", "image/jpeg");
        esp_http_client_set_header(client, "X-Device-Id", "esp32s3cam");
        esp_http_client_set_post_field(client, (const char *)fb->buf, fb->len);

        esp_err_t err = esp_http_client_perform(client);
        int status = esp_http_client_get_status_code(client);

        if (err != ESP_OK || status != 200) {
            ESP_LOGW(TAG, "Upload fail: %s, HTTP %d, len=%u, free heap: int=%u, spiram=%u",
                     esp_err_to_name(err), status, (unsigned)fb->len,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
            esp_http_client_cleanup(client);
            client = NULL;
            first_ok = true;
            esp_camera_fb_return(fb);
            vTaskDelay(pdMS_TO_TICKS(300));
            continue;
        } else if (first_ok) {
            ESP_LOGI(TAG, "Camera upload OK (%u bytes)", (unsigned)fb->len);
            first_ok = false;
        }

        esp_camera_fb_return(fb);

        // Nhường CPU ngắn giữa các frame để tối ưu độ trễ stream
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void init_time_sync(void)
{
    setenv("TZ", "ICT-7", 1);
    tzset();

    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org");
    esp_sntp_setservername(1, "time.google.com");
    esp_sntp_init();

    ESP_LOGI(TAG, "Syncing system time via SNTP...");
    time_t now = 0;
    struct tm timeinfo = {0};
    for (int retry = 0; retry < 20; retry++) {
        time(&now);
        localtime_r(&now, &timeinfo);
        if (timeinfo.tm_year >= (2024 - 1900)) {
            char strftime_buf[64];
            strftime(strftime_buf, sizeof(strftime_buf), "%Y-%m-%d %H:%M:%S", &timeinfo);
            ESP_LOGI(TAG, "Time synced (UTC+7): %s", strftime_buf);
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    ESP_LOGW(TAG, "SNTP time sync timeout, continuing...");
}

// =========================================================================
// HÀM CHÍNH KHỞI CHẠY HỆ THỐNG (app_main)
// =========================================================================
void app_main(void)
{
    ESP_LOGI(TAG, "Starting ESP32-S3 Smart Home Camera System...");

    // 1. Khởi tạo Flash NVS (Non-Volatile Storage)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 2. Khởi tạo phần cứng và ngoại vi
    init_pins();          // Cấu hình chân GPIO Output & Input
    xTaskCreatePinnedToCore(servo_boot_task, "servo_boot", 2048, NULL, 5, NULL, 1);
    init_rfid();          // Khởi tạo SPI và cấu hình module MFRC522
    init_camera();        // Khởi tạo camera OV2640
    init_wifi();          // Khởi tạo kết nối Wi-Fi Station
    load_server_config(); // Tải URL Server từ NVS

    // Chờ kết nối Wi-Fi tối đa 15 giây, sau đó đồng bộ giờ quốc tế 1 lần
    ESP_LOGI(TAG, "Waiting for Wi-Fi connection...");
    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(15000));
    if (bits & WIFI_CONNECTED_BIT) {
        init_time_sync();
    }

    // 3. Khởi tạo hàng đợi sự kiện RFID & các FreeRTOS Task chạy song song
    s_rfid_event_queue = xQueueCreate(4, 4);

    xTaskCreatePinnedToCore(control_task,         "control",         4096,  NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(rfid_task,            "rfid",            8192,  NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(rfid_probe_task,      "rfid_probe",      2048,  NULL, 4, &s_rfid_probe_task_handle, 1);
    xTaskCreatePinnedToCore(relay_discovery_task, "relay_discovery", 4096,  NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(server_sync_task,     "server_sync",     8192,  NULL, 3, NULL, 0);
    // HTTPS/TLS needs a larger stack than the lightweight GPIO/control tasks.
    xTaskCreatePinnedToCore(servo_command_task,   "servo_command",  10240, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(camera_stream_task,   "camera_stream",   12288, NULL, 5, NULL, 1);

    // Khởi tạo Hardware Timer kích hoạt kiểm tra sự kiện thẻ RFID (200ms/lần)
    const esp_timer_create_args_t rfid_timer_args = {
        .callback = &rfid_probe_timer_cb,
        .name = "rfid_probe_timer"
    };
    ESP_ERROR_CHECK(esp_timer_create(&rfid_timer_args, &s_rfid_probe_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_rfid_probe_timer, 200000)); // 200ms

    ESP_LOGI(TAG, "ESP32-S3 CAM control system initialized successfully!");
}
