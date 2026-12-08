/* INMP441 I2S mic capture (esp32-01) — legacy I2S driver path.
 *
 * The new i2s_std RX driver on the original ESP32 can return all-zero for the
 * INMP441; the legacy driver is the well-trodden path. Same pins:
 *   SCK/BCLK -> GPIO14   WS/LRCLK -> GPIO15   SD/DOUT -> GPIO13
 *   VDD -> 3.3V   GND -> GND   L/R -> GND (left)
 *
 * htsn_mic_listen(ms): record ~ms, wrap in a 16-bit PCM WAV, POST to STT_URL.
 */
#include "htsn_mic.h"
#include "htsn_audio.h"

#include "esp_log.h"
#include "driver/i2s.h"
#include "esp_http_client.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include <string.h>
#include <stdlib.h>

static const char *TAG = "mic";

#define MIC_BCLK_GPIO  12
#define MIC_WS_GPIO    15
#define MIC_SD_GPIO    13
#define MIC_PORT       I2S_NUM_1
#define MIC_RATE       16000
#define MIC_MAX_MS     1500
#define MIC_SPEECH_PEAK 800    /* attenuated (-6 dB) int16 peak; speech >> ambient */
#ifndef STT_URL
#define STT_URL        "http://192.168.0.183:8080/stt"
#endif

static bool s_ready = false;
static QueueHandle_t s_q = NULL;

bool htsn_mic_ready(void) { return s_ready; }

static void put32(uint8_t *p, uint32_t v) { p[0]=v; p[1]=v>>8; p[2]=v>>16; p[3]=v>>24; }
static void put16(uint8_t *p, uint16_t v) { p[0]=v; p[1]=v>>8; }

static void wav_header(uint8_t *h, uint32_t data_len, uint32_t rate)
{
    memcpy(h, "RIFF", 4); put32(h+4, 36 + data_len); memcpy(h+8, "WAVE", 4);
    memcpy(h+12, "fmt ", 4); put32(h+16, 16); put16(h+20, 1); put16(h+22, 1);
    put32(h+24, rate); put32(h+28, rate * 2); put16(h+32, 2); put16(h+34, 16);
    memcpy(h+36, "data", 4); put32(h+40, data_len);
}

static void http_post(const char *url, const uint8_t *data, int len)
{
    esp_http_client_config_t cfg = { .url = url, .timeout_ms = 20000 };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) return;
    esp_http_client_set_method(c, HTTP_METHOD_POST);
    esp_http_client_set_header(c, "Content-Type", "audio/wav");
    if (esp_http_client_open(c, len) == ESP_OK) {
        int sent = 0;
        while (sent < len) {
            int w = esp_http_client_write(c, (const char *)data + sent, len - sent);
            if (w <= 0) break;
            sent += w;
        }
        esp_http_client_fetch_headers(c);
        char rbuf[64];
        int r = esp_http_client_read(c, rbuf, sizeof(rbuf) - 1);
        ESP_LOGI(TAG, "POST sent %d/%d resp %d", sent, len, r);
        esp_http_client_close(c);
    } else {
        ESP_LOGW(TAG, "http open failed %s", url);
    }
    esp_http_client_cleanup(c);
}

static volatile bool g_capturing = false;

static void mic_task(void *arg)
{
    (void)arg;
    int ms;
    for (;;) {
        if (xQueueReceive(s_q, &ms, portMAX_DELAY) != pdTRUE) continue;
        ESP_LOGI(TAG, "capture start %d ms", ms);
        int total = MIC_RATE * ms / 1000;
        if (total <= 0) continue;
        g_capturing = true;
        static uint8_t wav[44 + MIC_RATE * MIC_MAX_MS / 1000 * 2];  /* static: no heap churn */
        wav_header(wav, (uint32_t)total * 2, MIC_RATE);
        int16_t *out = (int16_t *)(wav + 44);
        int got = 0;
        bool was_playing = false;
        int32_t buf[512];
        static int logged_raw = 0;
        while (got < total) {
            size_t rd = 0;
            esp_err_t e = i2s_read(MIC_PORT, buf, sizeof(buf), &rd, pdMS_TO_TICKS(1000));
            if (htsn_audio_busy()) was_playing = true;
            static int dbg = 0;
            if (!dbg) { dbg = 1; ESP_LOGI(TAG, "read rc=%d rd=%u", (int)e, (unsigned)rd); }
            if (e != ESP_OK) { ESP_LOGW(TAG, "i2s_read err %d", (int)e); break; }
            int n = (int)(rd / sizeof(int32_t));
            if (!logged_raw && n >= 6) {
                logged_raw = 1;
                ESP_LOGI(TAG, "raw32: %08x %08x %08x %08x %08x %08x",
                         (unsigned)buf[0], (unsigned)buf[1], (unsigned)buf[2],
                         (unsigned)buf[3], (unsigned)buf[4], (unsigned)buf[5]);
            }
            if (n > total - got) n = total - got;
            for (int i = 0; i < n; i++) {
                out[got + i] = (int16_t)(buf[i] >> 17);   /* 24-bit -> 16-bit at -6 dB (curbs clipping) */
            }
            got += n;
            if (n == 0) break;
        }
        int pk = 0;
        for (int i = 0; i < got; i++) { int v = out[i]; if (v < 0) v = -v; if (v > pk) pk = v; }
        if (got > 0 && pk >= MIC_SPEECH_PEAK && !was_playing && !htsn_audio_busy()) {
            ESP_LOGI(TAG, "SPEECH peak=%d -> POST", pk);
            http_post(STT_URL, wav, 44 + got * 2);
        }
        g_capturing = false;
    }
}

void htsn_mic_init(void)
{
    if (s_ready) return;
    i2s_config_t cfg = {
        .mode = I2S_MODE_MASTER | I2S_MODE_RX,
        .sample_rate = MIC_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
        .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = 4,
        .dma_buf_len = 256,
        .use_apll = false,
        .tx_desc_auto_clear = false,
        .fixed_mclk = 0,
    };
    if (i2s_driver_install(MIC_PORT, &cfg, 0, NULL) != ESP_OK) {
        ESP_LOGW(TAG, "i2s_driver_install failed"); return;
    }
    i2s_pin_config_t pins = {
        .mck_io_num = I2S_PIN_NO_CHANGE,
        .bck_io_num = MIC_BCLK_GPIO,
        .ws_io_num = MIC_WS_GPIO,
        .data_out_num = I2S_PIN_NO_CHANGE,
        .data_in_num = MIC_SD_GPIO,
    };
    if (i2s_set_pin(MIC_PORT, &pins) != ESP_OK) {
        ESP_LOGW(TAG, "i2s_set_pin failed"); return;
    }
    s_q = xQueueCreate(2, sizeof(int));
    xTaskCreate(mic_task, "htsn_mic", 6144, NULL, 6, NULL);
    s_ready = true;
    ESP_LOGI(TAG, "INMP441 (legacy I2S) ready (SCK=12 WS=15 SD=13, %d Hz)", MIC_RATE);
}

void htsn_mic_listen(int ms)
{
    if (!s_ready) return;
    if (ms < 200) ms = 200;
    if (ms > MIC_MAX_MS) ms = MIC_MAX_MS;
    xQueueSend(s_q, &ms, 0);
}

bool htsn_mic_capturing(void) { return g_capturing; }
