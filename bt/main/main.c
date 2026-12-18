// BTL Ear, BabyTalk edition: hold the record key, say a label, let go. The ear turns the speech into text
// itself (BabyTalk's engine, NVIDIA's Citrinet-256 model: CC-BY-4.0) and sends it to a BTL Print Bridge,
// over the air (ESP-NOW, no router needed) and over a wire (TX on GPIO 17).
//
// Wiring (ESP32-S3 N16R8 + INMP441): SCK GPIO 9, WS GPIO 10, SD GPIO 11, L/R and GND to GND. With
// EAR_KEY_POWERS_MIC 1: 3V3 -> record key -> INMP441 VDD, and a jumper from the mic side of the key to GPIO 12,
// so the mic only has power while the key is held (a privacy cut-off in the wiring). Its clock lines are
// stopped and held low while the key is up, so nothing powers it through them either.
//
// Built with EAR_BOARD=waveshare-audio (EAR_BOARD_WS): for the Waveshare ESP32-S3-AUDIO-Board, which has its own
// microphones (two, through an ES7210 chip), three keys (on a TCA9555 expander) and BOOT. Any of them records.
// Nothing to wire. It doesn't doze (its keys can't wake it) and has no wire to the bridge: over the air only.
//
// Messages to the bridge (text lines): "BTLL" listening, "BTLV <words>" what it heard, "BTLE <status>",
// "BTLI <version>". Updates over the air come from the paired bridge (see ear_upd_task).

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_sleep.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"
#include "nvs_flash.h"
#include "stt_engine.h"
#include "sram_pool.h"
#include "version.h"   // BTL_EAR_VERSION, written by the build
#ifndef EAR_BOARD_WS
#define EAR_BOARD_WS 0
#endif
#if EAR_BOARD_WS
#include "driver/i2c_master.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#endif

#define EAR_PTT_GPIO 0        // BOOT
#if EAR_BOARD_WS
#define EAR_KEY_POWERS_MIC 0
#define WS_I2C_SDA 11
#define WS_I2C_SCL 10
#define WS_MCLK 12
#define WS_BCLK 13
#define WS_LRCK 14
#define WS_DIN 15             // ES7210 -> ESP32
#define WS_EXPANDER 0x20      // TCA9555: P1.0 speaker amp enable, P1.1-P1.3 the three keys (pressed = low)
#define WS_MIC_GAIN_DB 36.0f      // at 30 dB normal speech peaked near 4000 of 32767; the chip goes to 37.5
#define EAR_MIC_WARMUP_US 0
#else
#define EAR_KEY_GPIO 12       // record key
// 1: the record key switches the mic's power (pressed = GPIO 12 HIGH, internal pull-down). BOOT alone records
//    silence. 0: the key goes between GPIO 12 and GND (pressed = LOW) and the mic is always powered.
#define EAR_KEY_POWERS_MIC 0   // for now: the simple wiring (key between GPIO 12 and GND)
#define MIC_SCK 9
#define MIC_WS 10
#define MIC_SD 11
#define EAR_TX_GPIO 17
#define EAR_MIC_WARMUP_US 300000   // INMP441 start-up after power-on is about 85-260 ms: drop that audio
#endif
#define EAR_MAX_SECONDS 10
#define EAR_DOZE_MIN 5

// ---------------------------------------------------------------- microphone
static i2s_chan_handle_t g_rx;
static int g_mic_on;
#if EAR_BOARD_WS
static i2c_master_bus_handle_t g_i2c;
static i2c_master_dev_handle_t g_exp;
static esp_codec_dev_handle_t g_mic;
static int g_mic_err;   // the ES7210 didn't start
static int exp_write(uint8_t reg, uint8_t v) { uint8_t b[2] = {reg, v}; return i2c_master_transmit(g_exp, b, 2, 50); }
static void mic_init(void)
{
    i2c_master_bus_config_t bc = {.i2c_port = I2C_NUM_0, .sda_io_num = WS_I2C_SDA, .scl_io_num = WS_I2C_SCL,
                                  .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true};
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &g_i2c));
    i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = WS_EXPANDER, .scl_speed_hz = 100000};
    ESP_ERROR_CHECK(i2c_master_bus_add_device(g_i2c, &dc, &g_exp));
    exp_write(0x03, 0xFE);   // port 1 outputs: P1.0 (speaker amp) low = off; the rest stay inputs
    exp_write(0x07, 0xFE);

    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.dma_desc_num = 8;
    cc.dma_frame_num = 320;
    ESP_ERROR_CHECK(i2s_new_channel(&cc, NULL, &g_rx));
    i2s_std_config_t sc = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(16000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {.mclk = WS_MCLK, .bclk = WS_BCLK, .ws = WS_LRCK, .dout = I2S_GPIO_UNUSED, .din = WS_DIN},
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(g_rx, &sc));

    audio_codec_i2s_cfg_t ic = {.port = I2S_NUM_0, .rx_handle = g_rx, .tx_handle = NULL};
    const audio_codec_data_if_t *data_if = audio_codec_new_i2s_data(&ic);
    audio_codec_i2c_cfg_t cc2 = {.port = I2C_NUM_0, .addr = ES7210_CODEC_DEFAULT_ADDR, .bus_handle = g_i2c};
    const audio_codec_ctrl_if_t *ctrl_if = audio_codec_new_i2c_ctrl(&cc2);
    es7210_codec_cfg_t ec = {.ctrl_if = ctrl_if, .mic_selected = ES7210_SEL_MIC1 | ES7210_SEL_MIC2};
    const audio_codec_if_t *codec_if = ctrl_if ? es7210_codec_new(&ec) : NULL;
    esp_codec_dev_cfg_t dv = {.dev_type = ESP_CODEC_DEV_TYPE_IN, .codec_if = codec_if, .data_if = data_if};
    g_mic = (codec_if && data_if) ? esp_codec_dev_new(&dv) : NULL;
    if (!g_mic) { g_mic_err = 1; printf("BTL ear: the microphone chip (ES7210) didn't answer\n"); }
}
static void mic_power(int on)
{
    if (on == g_mic_on || !g_mic) return;
    if (on) {
        esp_codec_dev_sample_info_t fs = {.sample_rate = 16000, .channel = 2, .bits_per_sample = 16};
        int rc = -1;
        for (int i = 0; i < 5 && rc != ESP_CODEC_DEV_OK; i++) {   // the chip can be slow to start from cold
            rc = esp_codec_dev_open(g_mic, &fs);
            if (rc != ESP_CODEC_DEV_OK) vTaskDelay(pdMS_TO_TICKS(200));
        }
        if (rc != ESP_CODEC_DEV_OK) { g_mic_err = 1; printf("BTL ear: the microphone chip didn't start (%d)\n", rc); return; }
        esp_codec_dev_set_in_gain(g_mic, WS_MIC_GAIN_DB);
    } else {
        esp_codec_dev_close(g_mic);
    }
    g_mic_on = on;
}
// 20 ms of audio as 16-bit mono (the two mics averaged). Returns the number of samples.
static int mic_read(float *out, int max)
{
    static int16_t st[2 * 320];
    if (max > 320) max = 320;
    if (esp_codec_dev_read(g_mic, st, max * 4) != ESP_CODEC_DEV_OK) return 0;
    for (int i = 0; i < max; i++) out[i] = 0.5f * ((float)st[2 * i] + (float)st[2 * i + 1]);
    return max;
}
#else
static const i2s_std_gpio_config_t MIC_PINS = {.mclk = I2S_GPIO_UNUSED, .bclk = MIC_SCK, .ws = MIC_WS,
                                               .dout = I2S_GPIO_UNUSED, .din = MIC_SD};
static void pins_quiet(void)
{
    // SCK and WS held low (no clocks into an unpowered mic), SD a plain input with no pull-up
    gpio_set_level(MIC_SCK, 0);
    gpio_set_level(MIC_WS, 0);
    gpio_config_t o = {.pin_bit_mask = (1ULL << MIC_SCK) | (1ULL << MIC_WS), .mode = GPIO_MODE_OUTPUT,
                       .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&o);
    gpio_set_level(MIC_SCK, 0);
    gpio_set_level(MIC_WS, 0);
    gpio_config_t d = {.pin_bit_mask = 1ULL << MIC_SD, .mode = GPIO_MODE_INPUT,
                       .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&d);
}
static void mic_init(void)
{
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.dma_desc_num = 8;
    cc.dma_frame_num = 320;
    ESP_ERROR_CHECK(i2s_new_channel(&cc, NULL, &g_rx));
    i2s_std_config_t sc = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(16000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = MIC_PINS,
    };
    sc.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;   // INMP441 with L/R tied to GND
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(g_rx, &sc));
    pins_quiet();   // stays stopped until a press
}
static void mic_power(int on)
{
    if (on == g_mic_on) return;
    if (on) {
        i2s_channel_reconfig_std_gpio(g_rx, &MIC_PINS);   // hand SCK, WS and SD back to I2S
        i2s_channel_enable(g_rx);
    } else {
        i2s_channel_disable(g_rx);
        pins_quiet();
    }
    g_mic_on = on;
}
// 20 ms of audio as 16-bit-scale samples. Returns the number of samples.
static int mic_read(float *out, int max)
{
    static int32_t raw[320];
    size_t got = 0;
    if (max > 320) max = 320;
    if (i2s_channel_read(g_rx, raw, max * 4, &got, pdMS_TO_TICKS(50)) != ESP_OK) return 0;
    const int m = got / 4;
    for (int i = 0; i < m; i++) out[i] = (float)(raw[i] >> 8) / 256.0f;   // 24-bit left-justified -> 16-bit
    return m;
}
#endif

// ---------------------------------------------------------------- the link to the bridge
typedef struct { uint8_t len; char d[250]; } ear_msg_t;
static QueueHandle_t g_earq;
static uint8_t g_bridge[6];
static volatile int g_have_bridge, g_acked, g_sent, g_sent_ok;
static const uint8_t EAR_BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

// Updates over the air, passed on by the paired bridge (its voice page has the button). From the bridge:
// "BTLU"+size: get ready (erases the spare app slot), "BTLD"+offset+data: a piece, "BTLF": finished, "BTLQ": which
// version? Replies: "BTLK"+next offset wanted, "BTLO" installed (then it restarts), "BTLX"+0+reason, "BTLI <version>".
// The new program goes into the other app slot; the old one stays until the new one has started its radio once
// (rollback), so a bad update can't leave the ear unusable. Only programs built for this edition are taken.
typedef struct { uint8_t len; uint8_t d[250]; } ear_upd_msg_t;
static QueueHandle_t g_updq;
static volatile int g_updating;
static void ear_upd_reply(const char *tag, uint32_t v, const char *txt)
{
    uint8_t b[80];
    memcpy(b, tag, 4); memcpy(b + 4, &v, 4);
    int n = 8;
    if (txt) { int l = strlen(txt); if (l > 64) l = 64; memcpy(b + 8, txt, l); n += l; }
    esp_now_send(g_bridge, b, n);
}
static void ear_upd_task(void *arg)
{
    (void)arg;
    esp_ota_handle_t h = 0;
    const esp_partition_t *part = NULL;
    uint32_t size = 0, next = 0;
    int64_t last = 0;
    ear_upd_msg_t m;
    for (;;) {
        if (xQueueReceive(g_updq, &m, pdMS_TO_TICKS(1000)) != pdTRUE) {
            if (h && esp_timer_get_time() - last > 60000000) { esp_ota_abort(h); h = 0; g_updating = 0; printf("BTL ear: update stopped (the bridge went quiet)\n"); }
            continue;
        }
        last = esp_timer_get_time();
        const char t = m.d[3];
        if (t == 'Q') {
            char v[72]; int l = snprintf(v, sizeof v, "BTLI %s", BTL_EAR_VERSION);
            esp_now_send(g_bridge, (const uint8_t *)v, l);
        } else if (t == 'U' && m.len >= 8) {
            uint32_t sz; memcpy(&sz, m.d + 4, 4);
            if (h) { esp_ota_abort(h); h = 0; }
            part = esp_ota_get_next_update_partition(NULL);
            if (!part || !sz || sz > part->size) { ear_upd_reply("BTLX", 0, "no room for that update"); g_updating = 0; continue; }
            g_updating = 1;
            printf("BTL ear: receiving an update (%u bytes) into %s\n", (unsigned)sz, part->label);
            esp_err_t e = esp_ota_begin(part, sz, &h);   // erases what it needs first (a few seconds)
            if (e != ESP_OK) { ear_upd_reply("BTLX", 0, esp_err_to_name(e)); h = 0; g_updating = 0; continue; }
            size = sz; next = 0;
            ear_upd_reply("BTLK", 0, NULL);
        } else if (t == 'D' && h && m.len > 8) {
            uint32_t off; memcpy(&off, m.d + 4, 4);
            const int n = m.len - 8;
            if (off == next && next + n <= size) {
                // the first piece holds the program's description: only take programs of this edition
                if (off == 0 && n >= 112) {
                    const esp_app_desc_t *me = esp_app_get_description();
                    if (strncmp((const char *)m.d + 8 + 80, me->project_name, 32)) {
                        esp_ota_abort(h); h = 0; g_updating = 0;
                        ear_upd_reply("BTLX", 0, "that update is for the other ear edition");
                        continue;
                    }
                }
                esp_err_t e = esp_ota_write(h, m.d + 8, n);
                if (e != ESP_OK) { ear_upd_reply("BTLX", 0, esp_err_to_name(e)); esp_ota_abort(h); h = 0; g_updating = 0; continue; }
                next += n;
            }
            ear_upd_reply("BTLK", next, NULL);   // also answers a repeated piece, so the bridge picks up where we are
        } else if (t == 'F' && h) {
            if (next != size) { ear_upd_reply("BTLK", next, NULL); continue; }
            esp_err_t e = esp_ota_end(h);   // checks the whole image (its checksum and SHA-256)
            h = 0;
            if (e == ESP_OK) e = esp_ota_set_boot_partition(part);
            if (e != ESP_OK) { ear_upd_reply("BTLX", 0, e == ESP_ERR_OTA_VALIDATE_FAILED ? "the update file was damaged" : esp_err_to_name(e)); g_updating = 0; continue; }
            ear_upd_reply("BTLO", 0, NULL);
            printf("BTL ear: update installed, restarting\n");
            vTaskDelay(pdMS_TO_TICKS(600));
            esp_restart();
        } else if (t == 'F' || t == 'D') {
            ear_upd_reply("BTLX", 0, "no update in progress (start again)");
        }
    }
}

static void ear_now_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (len >= 4 && !memcmp(data, "BTLA", 4)) { memcpy(g_bridge, info->src_addr, 6); g_acked = 1; return; }
    if (len >= 4 && g_updq && g_have_bridge && !memcmp(info->src_addr, g_bridge, 6) && !memcmp(data, "BTL", 3) &&
        (data[3] == 'U' || data[3] == 'D' || data[3] == 'F' || data[3] == 'Q')) {
        ear_upd_msg_t m;
        m.len = len > 250 ? 250 : len;
        memcpy(m.d, data, m.len);
        xQueueSend(g_updq, &m, 0);
    }
}
static void ear_now_sent(const esp_now_send_info_t *tx, esp_now_send_status_t st)
{
    (void)tx; g_sent_ok = st == ESP_NOW_SEND_SUCCESS; g_sent = 1;
}
static int ear_now_send_wait(const uint8_t *mac, const void *d, int len)
{
    g_sent = 0; g_sent_ok = 0;
    if (esp_now_send(mac, d, len) != ESP_OK) return 0;
    // up to 150 ms for the radio's answer (not vTaskDelay(pdMS_TO_TICKS(5)): at 100 ticks a second that is 0 ticks,
    // so the wait ended at once, every send looked lost, and the ear searched for the bridge after every message)
    const int64_t until = esp_timer_get_time() + 150000;
    while (!g_sent && esp_timer_get_time() < until) vTaskDelay(1);
    return g_sent_ok;
}
static void ear_find_bridge(void)
{
    if (esp_now_is_peer_exist(g_bridge)) esp_now_del_peer(g_bridge);
    g_have_bridge = 0;
    for (int round = 0; round < 3 && !g_have_bridge; round++)
        for (int ch = 1; ch <= 13 && !g_have_bridge; ch++) {
            esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
            g_acked = 0;
            esp_now_send(EAR_BCAST, (const uint8_t *)"BTLH", 4);
            for (int t = 0; t < 12 && !g_acked; t++) vTaskDelay(pdMS_TO_TICKS(10));
            if (g_acked) {
                esp_now_peer_info_t pi = {0};
                memcpy(pi.peer_addr, g_bridge, 6); pi.channel = 0; pi.ifidx = WIFI_IF_STA; pi.encrypt = false;
                esp_now_add_peer(&pi);
                g_have_bridge = 1;
                printf("BTL ear: found the bridge %02X:%02X:%02X:%02X:%02X:%02X on channel %d\n",
                       g_bridge[0], g_bridge[1], g_bridge[2], g_bridge[3], g_bridge[4], g_bridge[5], ch);
            }
        }
}
static void ear_now_task(void *arg)
{
    (void)arg;
    ear_msg_t m;
    for (;;) {
        if (!g_have_bridge) {
            ear_find_bridge();
            if (!g_have_bridge) {   // no bridge answered: try again in a while, keep the newest messages
                printf("BTL ear: no bridge answered over the air (the wire still works)\n");
                for (int i = 0; i < 100 && !g_have_bridge; i++) {
                    if (uxQueueMessagesWaiting(g_earq) > 0 && i > 20) break;
                    vTaskDelay(pdMS_TO_TICKS(100));
                }
                continue;
            }
        }
        if (xQueueReceive(g_earq, &m, pdMS_TO_TICKS(30000)) != pdTRUE) {   // idle: check the bridge is still there
            if (!ear_now_send_wait(g_bridge, "BTLH", 4)) g_have_bridge = 0;
            continue;
        }
        int ok = 0;
        for (int tries = 0; tries < 3 && !ok; tries++) ok = ear_now_send_wait(g_bridge, m.d, m.len);
        if (!ok) {   // the bridge moved channel or restarted: find it again and resend once
            ear_find_bridge();
            if (g_have_bridge) ear_now_send_wait(g_bridge, m.d, m.len);
        }
    }
}
static void radio_start(void)
{
    esp_netif_init();
    esp_event_loop_create_default();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&cfg) != ESP_OK || esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK ||
        esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK || esp_wifi_start() != ESP_OK) {
        printf("BTL ear: the radio didn't start (free internal %u), using the wire only\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        return;
    }
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_max_tx_power(40);   // 10 dBm: plenty across a room, a smaller current burst
    if (esp_now_init() != ESP_OK) { printf("BTL ear: ESP-NOW didn't start, using the wire only\n"); return; }
    esp_now_register_recv_cb(ear_now_recv);
    esp_now_register_send_cb(ear_now_sent);
    esp_now_peer_info_t pi = {0};
    memcpy(pi.peer_addr, EAR_BCAST, 6); pi.channel = 0; pi.ifidx = WIFI_IF_STA; pi.encrypt = false;
    esp_now_add_peer(&pi);
    g_earq = xQueueCreate(6, sizeof(ear_msg_t));
    g_updq = xQueueCreate(8, sizeof(ear_upd_msg_t));
    xTaskCreatePinnedToCore(ear_upd_task, "ear_upd", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(ear_now_task, "ear_now", 4096, NULL, 5, NULL, 1);
}
static void ear_send(const char *kind, const char *text)
{
    static char line[640];
    int n = snprintf(line, sizeof(line), "%s %s", kind, text ? text : "");
    if (n >= (int)sizeof(line) - 1) n = sizeof(line) - 2;
    for (int i = 0; i < n; i++) if (line[i] == '\n' || line[i] == '\r') line[i] = ' ';
    if (g_earq) {
        ear_msg_t m;
        m.len = n > 249 ? 249 : n;
        memcpy(m.d, line, m.len);
        if (xQueueSend(g_earq, &m, 0) != pdTRUE) printf("BTL ear: radio queue full\n");
    }
#if !EAR_BOARD_WS
    line[n++] = '\n';
    uart_write_bytes(UART_NUM_1, line, n);
#endif
}

// ---------------------------------------------------------------- keys and doze
#if EAR_BOARD_WS
static int ear_key(void)   // any of the board's three keys
{
    static int64_t at;
    static int last;
    const int64_t now = esp_timer_get_time();
    if (now - at < 15000) return last;   // read the expander at most every 15 ms
    at = now;
    uint8_t reg = 0x01, v = 0xFF;   // input port 1
    if (i2c_master_transmit_receive(g_exp, &reg, 1, &v, 1, 50) == ESP_OK) last = (v & 0x0E) != 0x0E;
    return last;
}
#elif EAR_KEY_POWERS_MIC
static int ear_key(void) { return gpio_get_level(EAR_KEY_GPIO) == 1; }
#define EAR_KEY_WAKE GPIO_INTR_HIGH_LEVEL
#else
static int ear_key(void) { return gpio_get_level(EAR_KEY_GPIO) == 0; }
#define EAR_KEY_WAKE GPIO_INTR_LOW_LEVEL
#endif
static int ear_ptt(void) { return gpio_get_level(EAR_PTT_GPIO) == 0 || ear_key(); }

// After EAR_DOZE_MIN minutes without a press: radio off and light sleep (a few mA instead of ~100 mA, so a
// battery lasts days). A press wakes it in milliseconds and that same press starts listening; the radio finds
// the bridge again within about 2 seconds, and what was said waits in the queue until then.
static void ear_doze(void)
{
    const int radio = g_earq != NULL;
    printf("BTL ear: dozing to save power; hold the record key to wake and talk\n");
    if (radio) { ear_send("BTLE", "dozing: hold the record key to wake and talk"); vTaskDelay(pdMS_TO_TICKS(400)); esp_wifi_stop(); }
#if !EAR_BOARD_WS
    uart_wait_tx_done(UART_NUM_1, pdMS_TO_TICKS(200));
#endif
    gpio_wakeup_enable(EAR_PTT_GPIO, GPIO_INTR_LOW_LEVEL);
#if !EAR_BOARD_WS
    gpio_wakeup_enable(EAR_KEY_GPIO, EAR_KEY_WAKE);
#endif
    esp_sleep_enable_gpio_wakeup();
    esp_light_sleep_start();
    gpio_wakeup_disable(EAR_PTT_GPIO);
#if !EAR_BOARD_WS
    gpio_wakeup_disable(EAR_KEY_GPIO);
#endif
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
    if (radio) {
        esp_wifi_start();
        esp_wifi_set_ps(WIFI_PS_NONE);
        esp_wifi_set_max_tx_power(40);
        g_have_bridge = 0;   // the radio forgot the channel: find the bridge again on the next message
    }
    printf("BTL ear: awake\n");
}

// ---------------------------------------------------------------- main
void app_main(void)
{
    sram_pool_reserve();   // the speech engine's 84.5 KB working block, before internal RAM fragments
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) { nvs_flash_erase(); nvs_flash_init(); }

    gpio_config_t g = {.pin_bit_mask = 1ULL << EAR_PTT_GPIO, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE,
                       .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&g);   // BOOT: pressed = LOW
#if EAR_BOARD_WS
    mic_init();
    mic_power(1);   // its mics are always powered
#else
    gpio_config_t k = {.pin_bit_mask = 1ULL << EAR_KEY_GPIO, .mode = GPIO_MODE_INPUT,
                       .pull_up_en = EAR_KEY_POWERS_MIC ? GPIO_PULLUP_DISABLE : GPIO_PULLUP_ENABLE,
                       .pull_down_en = EAR_KEY_POWERS_MIC ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&k);
    // keep these as they are during doze (light sleep): the key's pull and the low clock lines hold
    gpio_sleep_sel_dis(EAR_PTT_GPIO);
    gpio_sleep_sel_dis(EAR_KEY_GPIO);
    gpio_sleep_sel_dis(MIC_SCK);
    gpio_sleep_sel_dis(MIC_WS);
    mic_init();
#if !EAR_KEY_POWERS_MIC
    mic_power(1);   // old wiring: the mic is always powered, keep it running
#endif
#endif

#if !EAR_BOARD_WS
    uart_config_t u = {.baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
                       .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT};
    uart_driver_install(UART_NUM_1, 256, 2048, 0, NULL, 0);
    uart_param_config(UART_NUM_1, &u);
    uart_set_pin(UART_NUM_1, EAR_TX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
#endif

    printf("BTL ear (BabyTalk) %s\n", BTL_EAR_VERSION);
    int rc = stt_engine_open();
    if (rc) printf("BTL ear: the speech model didn't open (%d): install it again from the install page\n", rc);
    const int max_n = 16000 * EAR_MAX_SECONDS;
    int16_t *pcm = heap_caps_malloc(max_n * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    static float buf[320];

    radio_start();
    esp_ota_mark_app_valid_cancel_rollback();   // this version starts fine: keep it (after an update, else the old one comes back)
    if (rc || !pcm) ear_send("BTLE", rc ? "the speech model is missing: install the ear again by USB" : "out of memory");
#if EAR_BOARD_WS
    else if (g_mic_err) ear_send("BTLE", "the board's microphone chip didn't start: unplug it for a few seconds and plug it back in");
    else ear_send("BTLE", "ready (BabyTalk speech model, Waveshare audio board): hold any of its keys to talk");
#else
    else ear_send("BTLE", EAR_KEY_POWERS_MIC ? "ready (BabyTalk speech model): hold the record key to talk"
                                             : "ready (BabyTalk speech model): hold the record key or BOOT to talk");
#endif
    ear_send("BTLI", BTL_EAR_VERSION);
    printf("BTL ear: free internal %u, PSRAM %u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
#if EAR_BOARD_WS
    printf("BTL ear: Waveshare audio board edition: hold K1, K2, K3 or BOOT to talk, let go to finish\n");
#else
    printf("BTL ear: plain-wiring edition (INMP441 mic; on a Waveshare audio board install the Waveshare edition instead)\n");
    printf(EAR_KEY_POWERS_MIC ? "BTL ear: hold the record key (GPIO 12) to talk, let go to finish\n"
                              : "BTL ear: hold the record key (GPIO 12) or BOOT to talk, let go to finish\n");
#endif

    int recording = 0, n = 0;
    int64_t last_use = esp_timer_get_time(), mic_on_t = 0, rel_t = 0;
    float dc = 0.f;
    for (;;) {
        const int64_t now = esp_timer_get_time();
        const int key = ear_key(), ptt = ear_ptt();
#if EAR_KEY_POWERS_MIC
        if (key && !g_mic_on) { mic_power(1); mic_on_t = now; dc = 0.f; }   // the key just powered the mic
        else if (!key && g_mic_on) mic_power(0);
#endif
        if (ptt && !recording) {   // pressed: start listening
            recording = 1; n = 0; rel_t = 0; last_use = now;
            ear_send("BTLL", "");
        }
        if (g_mic_on) {   // read 20 ms of audio; keep it only while listening and once the mic has started up
            const int m = mic_read(buf, 320);
            if (m && recording && pcm && now - mic_on_t > EAR_MIC_WARMUP_US) {
                for (int i = 0; i < m && n < max_n; i++) {   // DC removed
                    const float x = buf[i];
                    dc += 0.001f * (x - dc);
                    float y = x - dc;
                    pcm[n++] = (int16_t)(y > 32767.f ? 32767.f : (y < -32768.f ? -32768.f : y));
                }
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (recording && !ptt) {
            // let go. Old wiring: keep 0.25 s more (the end of the last word); with the cut-off the mic is already off
            if (!rel_t) rel_t = now;
            if (!EAR_KEY_POWERS_MIC && now - rel_t < 250000) continue;
            recording = 0; last_use = now;
            float peak = 0, sum = 0;
            for (int i = 0; i < n; i++) { float a = fabsf((float)pcm[i]); if (a > peak) peak = a; sum += a * a; }
            const float rms = n ? sqrtf(sum / n) : 0;
            if (n < 16000 / 4 || rc) {
                printf("BTL ear: too short to hear (%d ms)\n", n / 16);
                ear_send("BTLV", "");
                continue;
            }
            static stt_result_t r;   // 1 KB of text: kept off the stack
            const int64_t t0 = esp_timer_get_time();
            const int err = stt_engine_run(pcm, n, &r);
            const int ms = (int)((esp_timer_get_time() - t0) / 1000);
            char *s = err ? "" : r.text;
            while (*s == ' ') s++;
            for (int L = strlen(s); L > 0 && s[L - 1] == ' '; L--) s[L - 1] = 0;
            printf("BTL ear: heard \"%s\" (%.1f s of audio in %d ms; level peak %d rms %d%s)\n", s, n / 16000.0f, ms,
                   (int)peak, (int)rms, peak > 32000 ? ", too loud: clipping" : rms < 150 ? ", quiet: talk closer" : "");
            ear_send("BTLV", s);
            continue;
        }
        if (!recording) {
            if (g_updating) last_use = now;   // receiving an update: stay awake
            if (!EAR_BOARD_WS && !ptt && now - last_use > (int64_t)EAR_DOZE_MIN * 60 * 1000000) {
#if !EAR_KEY_POWERS_MIC
                mic_power(0);
#endif
                ear_doze();
#if !EAR_KEY_POWERS_MIC
                mic_power(1);
#endif
                last_use = esp_timer_get_time();
            }
        }
    }
}
