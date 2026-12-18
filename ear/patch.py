"""Turns Oido's live-microphone firmware into the BTL "ear board":
- hold the record key (GPIO 12) to talk, let go to finish (no always-on listening). With EAR_KEY_POWERS_MIC 1
  (the default) the key also switches the microphone's power: 3V3 -> key -> INMP441 VDD, and a jumper from
  the mic side of the key to GPIO 12. While the key is up the mic has no power and its clocks are stopped,
  so it cannot hear anything (a hardware privacy cut-off). BOOT alone then records silence.
  With EAR_KEY_POWERS_MIC 0 the key goes between GPIO 12 and GND, and BOOT works as a record key too;
- each result is sent to the bridge over the air (ESP-NOW, board to board: no router or password) and
  also over a wire (TX on GPIO 17 at 115200 baud): "BTLL" (listening), "BTLV <text>" (what it heard),
  "BTLE <status>". Over the air it finds the bridge by calling "BTLH" on each channel until it answers "BTLA".
Run from the root of an Oido checkout (lokutor-ai/oido). Changes are kept small on purpose."""
import sys, pathlib, os, re
root = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".")
mic = root / "esp32/firmware/main/mic.c"
cm = root / "esp32/firmware/main/CMakeLists.txt"
s = mic.read_text()

def rep(a, b):
    global s
    if s.count(a) != 1:
        sys.exit(f"patch: expected one match for: {a[:70]!r} (found {s.count(a)})")
    s = s.replace(a, b)

# Memory: after the weights are placed only ~0.9 MB of PSRAM is left. Upstream asks for an 8 s ring (256 KB)
# plus a 20 s recording buffer (640 KB), which doesn't fit once the heap is split up, so the buffer came back
# NULL and the board crashed in a loop. Hold-to-talk needs far less: a 2 s ring, and the recording buffer
# sized to what is free (at most 10 s), with a clear message instead of a crash if even that fails.
rep('#define RING_SAMPLES (16000 * 8)', '#define RING_SAMPLES (16000 * 2)')
rep('''    const int cap = 16000 * 20;
    int16_t *utt = heap_caps_malloc(sizeof(int16_t) * cap, MALLOC_CAP_SPIRAM);
''', '''    int cap = 16000 * 10;   // 10 s is plenty for a label, and leaves room for the radio
    const size_t big = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    if ((size_t)cap * 2 + 96 * 1024 > big) cap = big > 160 * 1024 ? (int)((big - 96 * 1024) / 2 / 320) * 320 : 0;
    int16_t *utt = cap ? heap_caps_malloc(sizeof(int16_t) * cap, MALLOC_CAP_SPIRAM) : NULL;
    printf("BTL ear board: %.1f s recording buffer (largest free PSRAM block %u)\\n", cap / 16000.0, (unsigned)big);
    if (!utt) {
        ear_init();
        for (;;) { ear_send("BTLE", "out of memory for the recording buffer"); printf("out of memory for the recording buffer\\n"); vTaskDelay(pdMS_TO_TICKS(5000)); }
    }
''')

# Hardware privacy cut-off (EAR_KEY_POWERS_MIC): the capture task must pause, not wait forever in a read,
# while the I2S channel is stopped with the key up.
rep('static i2s_chan_handle_t g_rx;\n', '''static i2s_chan_handle_t g_rx;
static volatile int g_mic_on = 1;     // BTL ear: 0 while the record key is up and the mic's power and clocks are off
static volatile int g_cap_idle = 0;   // the capture task has seen g_mic_on == 0 and is not reading
''')
rep('''    for (;;) {
        size_t got = 0;
        i2s_channel_read(g_rx, raw, sizeof(raw), &got, portMAX_DELAY);
''', '''    for (;;) {
        if (!g_mic_on) { g_cap_idle = 1; vTaskDelay(pdMS_TO_TICKS(5)); continue; }
        g_cap_idle = 0;
        size_t got = 0;
        if (i2s_channel_read(g_rx, raw, sizeof(raw), &got, pdMS_TO_TICKS(50)) != ESP_OK || !got) continue;
''')

rep('#include "driver/i2s_std.h"\n', '#include "driver/i2s_std.h"\n#include "driver/gpio.h"\n#include "driver/uart.h"\n#include "esp_wifi.h"\n#include "esp_now.h"\n#include "esp_event.h"\n#include "esp_netif.h"\n#include "nvs_flash.h"\n#include "freertos/queue.h"\n#include "esp_sleep.h"\n#include "esp_ota_ops.h"\n#include <string.h>\n')

rep('// Utterance mode for the NeMo engine:', r'''// ---- BTL ear board: push-to-talk on the record key, results to the bridge over the air (ESP-NOW) and over UART1
#define EAR_PTT_GPIO 0    // the board's BOOT button
#define EAR_KEY_GPIO 12    // record key
// 1: 3V3 -> record key -> INMP441 VDD, with a jumper from the mic side of the key (VDD) to GPIO 12. The mic only
//    has power while the key is held (pressed = GPIO 12 HIGH, internal pull-down). BOOT alone records silence.
// 0: the key goes between GPIO 12 and GND (pressed = LOW, internal pull-up) and the mic is always powered.
#define EAR_KEY_POWERS_MIC 0   // for now the published build uses the simple wiring (key between GPIO 12 and GND)
#define EAR_MIC_WARMUP_US 300000   // INMP441 start-up after power-on is about 85-260 ms: throw that audio away
#define EAR_TX_GPIO 17
typedef struct { uint8_t len; char d[250]; } ear_msg_t;
static QueueHandle_t g_earq;
static uint8_t g_bridge[6];
static volatile int g_have_bridge, g_acked, g_sent, g_sent_ok;
static const uint8_t EAR_BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

#define BTL_EAR_VERSION "@@BTL_EAR_VERSION@@"

// Updates over the air, passed on by the paired bridge (its voice page has the button). Messages from the bridge:
// "BTLU"+size: get ready (erases the spare app slot), "BTLD"+offset+data: a piece, "BTLF": finished, "BTLQ": which
// version? Replies: "BTLK"+next offset wanted, "BTLO" installed (then it restarts), "BTLX"+0+reason, "BTLI <version>".
// The new firmware goes into the other app slot; the old one stays until the new one has started its radio once
// (rollback), so a bad update can't leave the ear unusable.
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
            if (h && esp_timer_get_time() - last > 60000000) { esp_ota_abort(h); h = 0; g_updating = 0; printf("BTL ear board: update stopped (the bridge went quiet)\n"); }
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
            printf("BTL ear board: receiving an update (%u bytes) into %s\n", (unsigned)sz, part->label);
            esp_err_t e = esp_ota_begin(part, sz, &h);   // erases what it needs first (a few seconds)
            if (e != ESP_OK) { ear_upd_reply("BTLX", 0, esp_err_to_name(e)); h = 0; g_updating = 0; continue; }
            size = sz; next = 0;
            ear_upd_reply("BTLK", 0, NULL);
        } else if (t == 'D' && h && m.len > 8) {
            uint32_t off; memcpy(&off, m.d + 4, 4);
            const int n = m.len - 8;
            if (off == next && next + n <= size) {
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
            printf("BTL ear board: update installed, restarting\n");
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
    // update messages: only from the bridge it found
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
                printf("BTL ear board: found the bridge %02X:%02X:%02X:%02X:%02X:%02X on channel %d\n",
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
                printf("BTL ear board: no bridge answered over the air (the wire still works)\n");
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
static void ear_radio_start(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) { nvs_flash_erase(); nvs_flash_init(); }
    esp_netif_init();
    esp_event_loop_create_default();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&cfg) != ESP_OK || esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK ||
        esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK || esp_wifi_start() != ESP_OK) {
        printf("BTL ear board: the radio didn't start (free internal %u), using the wire only\n",
               (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        return;
    }
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_max_tx_power(40);   // 10 dBm: plenty across a room, a smaller current burst
    if (esp_now_init() != ESP_OK) { printf("BTL ear board: ESP-NOW didn't start, using the wire only\n"); return; }
    esp_now_register_recv_cb(ear_now_recv);
    esp_now_register_send_cb(ear_now_sent);
    esp_now_peer_info_t pi = {0};
    memcpy(pi.peer_addr, EAR_BCAST, 6); pi.channel = 0; pi.ifidx = WIFI_IF_STA; pi.encrypt = false;
    esp_now_add_peer(&pi);
    g_earq = xQueueCreate(6, sizeof(ear_msg_t));
    g_updq = xQueueCreate(8, sizeof(ear_upd_msg_t));
    xTaskCreatePinnedToCore(ear_upd_task, "ear_upd", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(ear_now_task, "ear_now", 4096, NULL, 5, NULL, 1);
    printf("BTL ear board: radio on (free internal %u, PSRAM %u)\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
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
        if (xQueueSend(g_earq, &m, 0) != pdTRUE) printf("BTL ear board: radio queue full\n");
    }
    line[n++] = '\n';
    uart_write_bytes(UART_NUM_1, line, n);
}
// Doze: after EAR_DOZE_MIN minutes without a press, turn the radio off and light-sleep the chip (a few mA
// instead of ~100 mA, so a battery lasts days, not hours). Pressing the record key wakes it in a few milliseconds and
// that same press is the start of talking; the radio finds the bridge again within about 2 seconds,
// and what was said waits in the queue until then.
#define EAR_DOZE_MIN 5
#if EAR_KEY_POWERS_MIC
static int ear_key(void) { return gpio_get_level(EAR_KEY_GPIO) == 1; }
#define EAR_KEY_WAKE GPIO_INTR_HIGH_LEVEL
#else
static int ear_key(void) { return gpio_get_level(EAR_KEY_GPIO) == 0; }
#define EAR_KEY_WAKE GPIO_INTR_LOW_LEVEL
#endif
static int ear_ptt(void) { return gpio_get_level(EAR_PTT_GPIO) == 0 || ear_key(); }

// Mic clocks on or off. With the key up the mic has no power; clocks still running into it would partly power
// it through its input protection diodes (defeating the cut-off and stressing the chip), so the I2S channel is
// stopped and SCK and WS are held low. The capture task pauses while it's off instead of waiting in a read.
static const i2s_std_gpio_config_t EAR_I2S_PINS = {.mclk = I2S_GPIO_UNUSED, .bclk = CONFIG_TASR_I2S_BCLK, .ws = CONFIG_TASR_I2S_WS,
                                                   .dout = I2S_GPIO_UNUSED, .din = CONFIG_TASR_I2S_DIN};
static void ear_mic_power(int on)
{
    if (on == g_mic_on) return;
    if (on) {
        i2s_channel_reconfig_std_gpio(g_rx, &EAR_I2S_PINS);   // hand SCK, WS and SD back to I2S
        i2s_channel_enable(g_rx);
        g_cap_idle = 0;
        g_mic_on = 1;
        return;
    }
    g_mic_on = 0;
    for (int i = 0; i < 40 && !g_cap_idle; i++) vTaskDelay(pdMS_TO_TICKS(5));   // let the capture task leave its read
    i2s_channel_disable(g_rx);
    gpio_set_level(CONFIG_TASR_I2S_BCLK, 0);
    gpio_set_level(CONFIG_TASR_I2S_WS, 0);
    gpio_config_t o = {.pin_bit_mask = (1ULL << CONFIG_TASR_I2S_BCLK) | (1ULL << CONFIG_TASR_I2S_WS), .mode = GPIO_MODE_OUTPUT,
                       .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&o);   // plain GPIO outputs, held low
    gpio_set_level(CONFIG_TASR_I2S_BCLK, 0);
    gpio_set_level(CONFIG_TASR_I2S_WS, 0);
    gpio_config_t d = {.pin_bit_mask = 1ULL << CONFIG_TASR_I2S_DIN, .mode = GPIO_MODE_INPUT,
                       .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&d);   // SD: plain input, no pull-up feeding the unpowered mic
    xStreamBufferReset(g_ring);
}
static void ear_doze(void)
{
    const int radio = g_earq != NULL;
    printf("BTL ear board: dozing to save power; hold the record key (GPIO 12) to wake and talk\n");
    if (radio) { ear_send("BTLE", "dozing: hold the record key (GPIO 12) to wake and talk"); vTaskDelay(pdMS_TO_TICKS(400)); esp_wifi_stop(); }
    uart_wait_tx_done(UART_NUM_1, pdMS_TO_TICKS(200));
    gpio_wakeup_enable(EAR_PTT_GPIO, GPIO_INTR_LOW_LEVEL);
    gpio_wakeup_enable(EAR_KEY_GPIO, EAR_KEY_WAKE);
    esp_sleep_enable_gpio_wakeup();
    esp_light_sleep_start();
    gpio_wakeup_disable(EAR_PTT_GPIO);
    gpio_wakeup_disable(EAR_KEY_GPIO);
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
    if (radio) {
        esp_wifi_start();
        esp_wifi_set_ps(WIFI_PS_NONE);
        esp_wifi_set_max_tx_power(40);
        g_have_bridge = 0;   // the radio forgot the channel: find the bridge again on the next message
    }
    printf("BTL ear board: awake\n");
}
static void ear_init(void)
{
    gpio_config_t g = {.pin_bit_mask = 1ULL << EAR_PTT_GPIO, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE,
                       .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&g);   // BOOT: pressed = LOW
    gpio_config_t k = {.pin_bit_mask = 1ULL << EAR_KEY_GPIO, .mode = GPIO_MODE_INPUT,
                       .pull_up_en = EAR_KEY_POWERS_MIC ? GPIO_PULLUP_DISABLE : GPIO_PULLUP_ENABLE,
                       .pull_down_en = EAR_KEY_POWERS_MIC ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&k);   // record key: pressed = HIGH when it powers the mic, else LOW
    // keep these pins as they are during doze (light sleep): the key's pull and the low clock lines hold
    gpio_sleep_sel_dis(EAR_PTT_GPIO);
    gpio_sleep_sel_dis(EAR_KEY_GPIO);
    gpio_sleep_sel_dis(CONFIG_TASR_I2S_BCLK);
    gpio_sleep_sel_dis(CONFIG_TASR_I2S_WS);
#if EAR_KEY_POWERS_MIC
    if (!ear_key()) ear_mic_power(0);   // key up: the mic has no power, so stop its clocks right away
#endif
    uart_config_t u = {.baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
                       .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT};
    uart_driver_install(UART_NUM_1, 256, 2048, 0, NULL, 0);
    uart_param_config(UART_NUM_1, &u);
    uart_set_pin(UART_NUM_1, EAR_TX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    ear_radio_start();
    esp_ota_mark_app_valid_cancel_rollback();   // this version starts fine: keep it (after an update, else the old one comes back)
    printf("BTL ear board: firmware %s\n", BTL_EAR_VERSION);
    ear_send("BTLE", EAR_KEY_POWERS_MIC ? "ready (Oido speech model): hold the record key (GPIO 12) to talk"
                                         : "ready (Oido speech model): hold the record key (GPIO 12) or BOOT to talk");
    ear_send("BTLI", BTL_EAR_VERSION);
}

// Utterance mode for the NeMo engine:''')

rep('''        int fed = 0;
        for (;;) {
            size_t got = xStreamBufferReceive(g_ring, in, sizeof(in), portMAX_DELAY);
            const int n = tasr_seg_feed(&seg, in, (int)(got / 2));
''', '''        int fed = 0, armed = 0, was_ptt = 0;
        int64_t rel_t = 0, last_use = esp_timer_get_time(), mic_on_t = 0;
        ear_init();
        printf(EAR_KEY_POWERS_MIC ? "BTL ear board: hold the record key (GPIO 12) to talk, let go to finish (the key powers the mic, so BOOT alone records silence)\\n"
                                  : "BTL ear board: hold the record key (GPIO 12) or BOOT to talk, let go to finish\\n");
        for (;;) {
            // a timeout, so key presses and the doze timer are still seen while no audio comes in (mic off)
            size_t got = xStreamBufferReceive(g_ring, in, sizeof(in), pdMS_TO_TICKS(50));
#if EAR_KEY_POWERS_MIC
            {
                const int key = ear_key();
                if (key && !g_mic_on) { ear_mic_power(1); mic_on_t = esp_timer_get_time(); got = 0; }
                else if (!key && g_mic_on) { ear_mic_power(0); got = 0; }
                if (got && esp_timer_get_time() - mic_on_t < EAR_MIC_WARMUP_US) got = 0;   // mic still starting up: drop it
            }
#endif
            const int ptt = ear_ptt();
            if (ptt && !was_ptt) {  // pressed: start fresh
                tasr_seg_next(&seg);
                tasr_nemo_stream_reset(st);
                fed = 0; hearing = 0; armed = 1; rel_t = 0; last_use = esp_timer_get_time();
                ear_send("BTLL", "");
                oled_status("* key held: listening");
            }
            if (!ptt && was_ptt) rel_t = esp_timer_get_time();
            was_ptt = ptt;
            seg.hang = ptt ? 1000000 : CONFIG_TASR_SEG_HANG_MS / 20;  // while the key is held a pause doesn't end it
            int n = 0;
            // key up: no feeding at all with the cut-off wiring (the mic is off, so it would only learn silence as room noise)
            if (got && (armed || !EAR_KEY_POWERS_MIC)) n = tasr_seg_feed(&seg, in, (int)(got / 2));
            if (armed && !ptt && rel_t && esp_timer_get_time() - rel_t > 300000) {  // 0.3 s after letting go: finish
                if (!n && seg.speech) n = seg.n;
                if (!n) {
                    ear_send("BTLV", "");
                    armed = 0; hearing = 0; fed = 0;
                    tasr_seg_next(&seg);
                    tasr_nemo_stream_reset(st);
                    oled_status(idle);
                    continue;
                }
            }
            if (!armed) {  // key not held: ignore speech (old wiring: the segmenter keeps learning the room's noise)
                if (seg.speech || n) tasr_seg_next(&seg);
                hearing = 0;
                if (g_updating) last_use = esp_timer_get_time();   // receiving an update: stay awake
                if (!ptt && esp_timer_get_time() - last_use > (int64_t)EAR_DOZE_MIN * 60 * 1000000) {
                    ear_doze();
                    last_use = esp_timer_get_time();
                    was_ptt = 0;   // the press that woke it starts listening on the next block
                }
                continue;
            }
''')

rep('''            printf("\\r%s   [%.1f s audio, final text %.0f ms after the pause was detected]\\n", text, n / 16000.0, dt * 1000);
''', '''            printf("\\r%s   [%.1f s audio, final text %.0f ms after the pause was detected]\\n", text, n / 16000.0, dt * 1000);
            {   // how loud the recording was, to tell a quiet or clipped mic from a model miss
                int pk = 0, clip = 0;
                for (int i = 0; i < n; i++) { int v = utt[i] < 0 ? -utt[i] : utt[i]; if (v > pk) pk = v; if (v >= 32767) clip++; }
                printf("   level: peak %d of 32767, %d clipped samples, gain %.1f, %d voiced blocks, text \\"%s\\"\\n", pk, clip, seg.gain, seg.voiced, text);
            }
            ear_send("BTLV", text);
            armed = 0;
''')
# The version the bridge's voice page compares with the install site's version.json (set by the build)
ver = re.sub(r"[^0-9A-Za-z.\-]", "", os.environ.get("BTL_EAR_VERSION", "dev"))[:40] or "dev"
s = s.replace("@@BTL_EAR_VERSION@@", ver)
mic.write_text(s)

# Flash layout with two app slots (updates over the air go into the spare one), the speech model and word
# list at the same places as before. Picked by CONFIG_PARTITION_TABLE_CUSTOM_FILENAME in sdkconfig.ear.
(root / "esp32/firmware/partitions_btl_ear.csv").write_text("""# BTL Ear: two 3 MB app slots, speech model, word list (16 MB flash, N16R8)
# Name,   Type, SubType, Offset,   Size
nvs,      data, nvs,     0x9000,   0x4000
otadata,  data, ota,     0xd000,   0x2000
phy_init, data, phy,     0xf000,   0x1000
ota_0,    app,  ota_0,   0x10000,  0x300000
ota_1,    app,  ota_1,   0x310000, 0x300000
model,    data, 0x40,    0x610000, 0x850000
lm,       data, 0x42,    0xE60000, 0x150000
audio,    data, 0x41,    0xFB0000, 0x50000
""")

c = cm.read_text()
if "esp_driver_uart" not in c:
    c2 = c.replace("esp_driver_i2s", "esp_driver_i2s esp_driver_uart esp_driver_gpio esp_wifi esp_event esp_netif nvs_flash app_update", 1)
    if c2 == c:
        sys.exit("patch: CMakeLists REQUIRES not found")
    cm.write_text(c2)
print("ear patch applied")
