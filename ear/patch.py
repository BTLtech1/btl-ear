"""Turns Oido's live-microphone firmware into the BTL "ear board":
- hold the record key (GPIO 12) to talk, let go to finish (no always-on listening). With EAR_KEY_POWERS_MIC 1
  (the default) the key also switches the microphone's power: 3V3 -> key -> INMP441 VDD, and a jumper from
  the mic side of the key to GPIO 12. While the key is up the mic has no power and its clocks are stopped,
  so it cannot hear anything (a hardware privacy cut-off). BOOT alone then records silence.
  With EAR_KEY_POWERS_MIC 0 the key goes between GPIO 12 and GND, and BOOT works as a record key too;
- each result is sent to the bridge over the air (ESP-NOW, board to board: no router or password) and
  also over a wire (TX on GPIO 17 at 115200 baud): "BTLL" (listening), "BTLV <text>" (what it heard),
  "BTLE <status>". Over the air it finds the bridge by calling "BTLH" on each channel until it answers "BTLA";
- only when the bridge asks for it ("BTLA1": its owner set up a PC to turn speech into text more accurately), the
  recording itself goes to the bridge too, just before the words. Otherwise no sound ever leaves the board.
With EAR_BOARD=waveshare-audio in the environment it builds for the Waveshare ESP32-S3-AUDIO-Board instead: its own two
mics (through an ES7210 chip), its keys K1-K3 (on a TCA9555 expander) and BOOT. Nothing to wire, no doze, no wire output.
Run from the root of an Oido checkout (lokutor-ai/oido). Changes are kept small on purpose."""
import sys, pathlib, os, re
root = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".")
mic = root / "esp32/firmware/main/mic.c"
cm = root / "esp32/firmware/main/CMakeLists.txt"
s = mic.read_text()
WS = os.environ.get("EAR_BOARD", "") == "waveshare-audio"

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

rep('#include "driver/i2s_std.h"\n', '#include "driver/i2s_std.h"\n#include "driver/gpio.h"\n#include "driver/uart.h"\n#include "esp_wifi.h"\n#include "esp_now.h"\n#include "esp_event.h"\n#include "esp_netif.h"\n#include "nvs_flash.h"\n#include "freertos/queue.h"\n#include "esp_sleep.h"\n#include "esp_ota_ops.h"\n#include "esp_app_desc.h"\n#include "freertos/semphr.h"\n#include "btl_adpcm.h"\n#include <string.h>\n')

rep('// Utterance mode for the NeMo engine:', r'''// ---- BTL ear board: push-to-talk on the record key, results to the bridge over the air (ESP-NOW) and over UART1
#define EAR_PTT_GPIO 0    // the board's BOOT button
#define EAR_KEY_GPIO 12    // record key
// 1: 3V3 -> record key -> INMP441 VDD, with a jumper from the mic side of the key (VDD) to GPIO 12. The mic only
//    has power while the key is held (pressed = GPIO 12 HIGH, internal pull-down). BOOT alone records silence.
// 0: the key goes between GPIO 12 and GND (pressed = LOW, internal pull-up) and the mic is always powered.
#define EAR_KEY_POWERS_MIC 0   // for now the published build uses the simple wiring (key between GPIO 12 and GND)
#define EAR_MIC_WARMUP_US 300000   // INMP441 start-up after power-on is about 85-260 ms: throw that audio away
#define EAR_TX_GPIO 17
typedef struct { uint8_t len, aud; char d[250]; } ear_msg_t;   // aud: the recording in g_aud goes first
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

// The recording, for a PC (only while the bridge asks for it). Just before "BTLV" the ear sends:
//   "BTLW" id 0 pieces(2) samples(4)   may I?          -> "BTLG" id (go ahead) or "BTLN" id (no)
//   "BTLS" id piece(2) data            240 bytes each (packed with btl_adpcm.h)
//   "BTLZ" id                          that was all    -> "BTLR" id n piece(2)... the n pieces still missing (0 = has it all)
// If any of it fails the words still go out as always.
#define AUD_PIECE 240
#define EAR_AUD_MAX_US 7000000   // never hold the words back longer than about this
static volatile int g_want_audio;
static uint8_t *g_aud;
static int g_aud_cap, g_aud_len, g_aud_n;   // bytes there is room for, bytes used, samples
static volatile int g_aud_busy;             // g_aud holds a recording that hasn't been sent yet
static int g_aud_new;                       // the next BTLV belongs to it
static uint8_t g_aud_id;
static volatile int g_aud_ans;              // the bridge's answer: 'G', 'N' or 'R' (0 = none yet)
static uint16_t g_aud_miss[110];
static volatile int g_aud_nmiss;
static SemaphoreHandle_t g_sent_sem;
static void ear_audio_init(void)
{
    static const int sizes[3] = {80000, 56000, 40000};   // 10, 7 or 5 seconds
    for (int i = 0; i < 3 && !g_aud; i++)
        if (heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) >= sizes[i] + 24 * 1024) {
            g_aud = heap_caps_malloc(sizes[i], MALLOC_CAP_SPIRAM);
            g_aud_cap = g_aud ? sizes[i] : 0;
        }
    printf("BTL ear board: room to send %d s of sound to a PC (PSRAM left %u)\n", g_aud_cap / 8000, (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
}
static void ear_audio_take(const int16_t *pcm, int n)   // keep a packed copy, since the next recording reuses pcm
{
    if (!g_want_audio || !g_aud || g_aud_busy || g_updating || n < 1600 || (n + 1) / 2 > g_aud_cap) return;
    btl_adpcm_t st = {0};
    btl_adpcm_encode(&st, pcm, n, g_aud);
    g_aud_n = n; g_aud_len = (n + 1) / 2; g_aud_id++;
    g_aud_busy = 1; g_aud_new = 1;
}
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
            if (off == 0 && n >= 112 && strncmp((const char *)m.d + 8 + 80, esp_app_get_description()->project_name, 32)) {
                ear_upd_reply("BTLX", 0, "that update is for another kind of ear");   // the app's project name differs
                esp_ota_abort(h); h = 0; g_updating = 0; continue;
            }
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
    if (len >= 4 && !memcmp(data, "BTLA", 4)) {
        memcpy(g_bridge, info->src_addr, 6);
        g_want_audio = len >= 5 && data[4] == '1';
        g_acked = 1;
        return;
    }
    if (len >= 5 && g_have_bridge && !memcmp(info->src_addr, g_bridge, 6) && !memcmp(data, "BTL", 3) &&
        (data[3] == 'G' || data[3] == 'N' || data[3] == 'R')) {   // about the recording being sent
        if (data[4] != g_aud_id) return;
        if (data[3] == 'R') {
            int n = len >= 6 ? data[5] : 0;
            if (len < 6 + 2 * n || n > 110) return;
            memcpy(g_aud_miss, data + 6, 2 * n);
            g_aud_nmiss = n;
        }
        g_aud_ans = data[3];
        return;
    }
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
    if (g_sent_sem) xSemaphoreGive(g_sent_sem);
}
static int ear_now_send_wait(const uint8_t *mac, const void *d, int len)
{
    xSemaphoreTake(g_sent_sem, 0);
    g_sent = 0; g_sent_ok = 0;
    if (esp_now_send(mac, d, len) != ESP_OK) return 0;
    // up to 150 ms for the radio's answer
    const int64_t until = esp_timer_get_time() + 150000;
    while (!g_sent && esp_timer_get_time() < until) xSemaphoreTake(g_sent_sem, 2);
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
static int ear_audio_ask(const uint8_t *msg, int len, int tries, int ms)   // send, wait for the bridge's answer
{
    for (int t = 0; t < tries; t++) {
        g_aud_ans = 0;
        if (!ear_now_send_wait(g_bridge, msg, len) && !g_aud_ans) { vTaskDelay(2); continue; }
        const int64_t until = esp_timer_get_time() + ms * 1000LL;
        while (!g_aud_ans && esp_timer_get_time() < until) vTaskDelay(1);
        if (g_aud_ans) return g_aud_ans;
    }
    return 0;
}
static int ear_audio_piece(int i)
{
    uint8_t b[7 + AUD_PIECE] = {'B', 'T', 'L', 'S', g_aud_id, (uint8_t)i, (uint8_t)(i >> 8)};
    int n = g_aud_len - i * AUD_PIECE;
    if (n > AUD_PIECE) n = AUD_PIECE;
    memcpy(b + 7, g_aud + i * AUD_PIECE, n);
    for (int t = 0; t < 4; t++) {
        if (ear_now_send_wait(g_bridge, b, 7 + n)) return 1;
        vTaskDelay(1);
    }
    return 0;
}
static void ear_audio_send(void)
{
    const int64_t t0 = esp_timer_get_time();
    const int pieces = (g_aud_len + AUD_PIECE - 1) / AUD_PIECE;
    const uint32_t smp = g_aud_n;
    uint8_t w[12] = {'B', 'T', 'L', 'W', g_aud_id, 0, (uint8_t)pieces, (uint8_t)(pieces >> 8)};
    memcpy(w + 8, &smp, 4);
    const uint8_t z[5] = {'B', 'T', 'L', 'Z', g_aud_id};
    int ok = 0, again = 0, lost = 0;
    if (ear_audio_ask(w, sizeof w, 5, 400) == 'G') {
        for (int i = 0; i < pieces && lost < 4 && esp_timer_get_time() - t0 < EAR_AUD_MAX_US; i++) lost = ear_audio_piece(i) ? 0 : lost + 1;   // 4 in a row: out of reach, give up
        for (int r = 0; r < 20 && !ok && lost < 4 && esp_timer_get_time() - t0 < EAR_AUD_MAX_US; r++) {
            if (ear_audio_ask(z, sizeof z, 5, 400) != 'R') break;
            const int n = g_aud_nmiss;
            if (!n) { ok = 1; break; }
            for (int k = 0; k < n && lost < 4; k++) if (g_aud_miss[k] < pieces) { again++; lost = ear_audio_piece(g_aud_miss[k]) ? 0 : lost + 1; }
        }
    }
    printf("BTL ear board: recording %s (%.1f s of sound, %d pieces, %d sent again, took %d ms)\n", ok ? "sent" : "not sent, the words go alone",
           g_aud_n / 16000.0, pieces, again, (int)((esp_timer_get_time() - t0) / 1000));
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
        if (m.aud) {
            if (g_want_audio) ear_audio_send();
            g_aud_busy = 0;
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
    g_sent_sem = xSemaphoreCreateBinary();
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
        m.aud = g_aud_new && !memcmp(kind, "BTLV", 4);
        if (m.aud) g_aud_new = 0;
        if (xQueueSend(g_earq, &m, 0) != pdTRUE) { printf("BTL ear board: radio queue full\n"); if (m.aud) g_aud_busy = 0; }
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
    ear_audio_init();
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
            ear_audio_take(utt, n);
            ear_send("BTLV", text);
            armed = 0;
''')
if WS:
    rep('#include "esp_app_desc.h"\n', '#include "esp_app_desc.h"\n#include "driver/i2c_master.h"\n#include "esp_codec_dev.h"\n#include "esp_codec_dev_defaults.h"\n')
    # the mic chip: ES7210 on I2C (SDA 11, SCL 10), I2S MCLK 12, BCLK 13, LRCK 14, data in 15; keys on a TCA9555 at 0x20
    rep('static volatile int g_cap_idle = 0;   // the capture task has seen g_mic_on == 0 and is not reading\n', '''static volatile int g_cap_idle = 0;   // the capture task has seen g_mic_on == 0 and is not reading
#define WS_MIC_GAIN_DB 36.0f   // the ES7210's gain (BabyTalk's Waveshare edition uses the same)
static i2c_master_bus_handle_t g_i2c;
static i2c_master_dev_handle_t g_exp;
static esp_codec_dev_handle_t g_mic;
static int g_mic_err;   // the microphone chip didn't start
static int exp_write(uint8_t reg, uint8_t v) { uint8_t b[2] = {reg, v}; return i2c_master_transmit(g_exp, b, 2, 50); }
static void ws_mic_start(void)
{
    i2c_master_bus_config_t bc = {.i2c_port = I2C_NUM_0, .sda_io_num = 11, .scl_io_num = 10,
                                  .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true};
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &g_i2c));
    i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = 0x20, .scl_speed_hz = 100000};
    ESP_ERROR_CHECK(i2c_master_bus_add_device(g_i2c, &dc, &g_exp));
    exp_write(0x03, 0xFE);   // port 1: P1.0 (speaker amp) an output, low = off; the keys stay inputs
    exp_write(0x07, 0xFE);
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.dma_desc_num = 8;
    cc.dma_frame_num = 320;
    ESP_ERROR_CHECK(i2s_new_channel(&cc, NULL, &g_rx));
    i2s_std_config_t sc = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(16000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {.mclk = 12, .bclk = 13, .ws = 14, .dout = I2S_GPIO_UNUSED, .din = 15},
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
    int rc = -1;
    esp_codec_dev_sample_info_t fs = {.sample_rate = 16000, .channel = 2, .bits_per_sample = 16};
    for (int i = 0; i < 5 && g_mic && rc != ESP_CODEC_DEV_OK; i++) {   // the chip can be slow to start from cold
        rc = esp_codec_dev_open(g_mic, &fs);
        if (rc != ESP_CODEC_DEV_OK) vTaskDelay(pdMS_TO_TICKS(200));
    }
    if (rc == ESP_CODEC_DEV_OK) esp_codec_dev_set_in_gain(g_mic, WS_MIC_GAIN_DB);
    else { g_mic_err = 1; g_mic = NULL; printf("BTL ear board: the microphone chip (ES7210) didn't start\\n"); }
}
''')
    # capture: the two mics averaged instead of the INMP441's 24-bit samples
    rep('''        if (i2s_channel_read(g_rx, raw, sizeof(raw), &got, pdMS_TO_TICKS(50)) != ESP_OK || !got) continue;
        int n = got / 4;
        for (int i = 0; i < n; i++) {  // 24-bit left-justified -> 16-bit with DC removal
            float x = (float)(raw[i] >> 8) / 256.0f;
''', '''        static int16_t st[2 * 320];
        (void)got; (void)raw;
        if (!g_mic || esp_codec_dev_read(g_mic, st, sizeof st) != ESP_CODEC_DEV_OK) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        int n = 320;
        for (int i = 0; i < n; i++) {  // the two mics averaged, with DC removal
            float x = 0.5f * ((float)st[2 * i] + (float)st[2 * i + 1]);
''')
    rep('''    ESP_ERROR_CHECK(i2s_new_channel(&cc, NULL, &g_rx));
    i2s_std_config_t sc = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(16000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {.mclk = I2S_GPIO_UNUSED, .bclk = CONFIG_TASR_I2S_BCLK, .ws = CONFIG_TASR_I2S_WS,
                     .dout = I2S_GPIO_UNUSED, .din = CONFIG_TASR_I2S_DIN},
    };
    sc.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;  // INMP441 with L/R tied to GND
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(g_rx, &sc));
    ESP_ERROR_CHECK(i2s_channel_enable(g_rx));
''', '''    (void)cc;
    ws_mic_start();
''')
    # keys: K1-K3 on the expander (pressed = low), read at most every 15 ms
    rep('''#if EAR_KEY_POWERS_MIC
static int ear_key(void) { return gpio_get_level(EAR_KEY_GPIO) == 1; }
#define EAR_KEY_WAKE GPIO_INTR_HIGH_LEVEL
#else
static int ear_key(void) { return gpio_get_level(EAR_KEY_GPIO) == 0; }
#define EAR_KEY_WAKE GPIO_INTR_LOW_LEVEL
#endif''', '''static int ear_key(void)   // any of K1-K3
{
    static int64_t at;
    static int last;
    const int64_t now = esp_timer_get_time();
    if (now - at < 15000) return last;
    at = now;
    uint8_t reg = 0x01, v = 0xFF;   // input port 1: P1.1-P1.3
    if (i2c_master_transmit_receive(g_exp, &reg, 1, &v, 1, 50) == ESP_OK) last = (v & 0x0E) != 0x0E;
    return last;
}
#define EAR_KEY_WAKE GPIO_INTR_LOW_LEVEL''')
    # no record-key pin, no wire, no doze (its keys can't wake it)
    rep('''    gpio_config_t k = {.pin_bit_mask = 1ULL << EAR_KEY_GPIO, .mode = GPIO_MODE_INPUT,''', '''#if 0
    gpio_config_t k = {.pin_bit_mask = 1ULL << EAR_KEY_GPIO, .mode = GPIO_MODE_INPUT,''')
    rep('''    uart_set_pin(UART_NUM_1, EAR_TX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
''', '''    uart_set_pin(UART_NUM_1, EAR_TX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
#endif
''')
    rep('''    line[n++] = '\\n';
    uart_write_bytes(UART_NUM_1, line, n);''', '''    (void)n;''')
    rep('''    uart_wait_tx_done(UART_NUM_1, pdMS_TO_TICKS(200));
''', '')
    rep('''                if (!ptt && esp_timer_get_time() - last_use > (int64_t)EAR_DOZE_MIN''', '''                if (0 && !ptt && esp_timer_get_time() - last_use > (int64_t)EAR_DOZE_MIN''')
    rep('''    ear_send("BTLE", EAR_KEY_POWERS_MIC ? "ready (Oido speech model): hold the record key (GPIO 12) to talk"
                                         : "ready (Oido speech model): hold the record key (GPIO 12) or BOOT to talk");''',
        '''    ear_send("BTLE", g_mic_err ? "the board's microphone chip didn't start: unplug it for a few seconds and plug it back in"
                               : "ready (Oido speech model, Waveshare audio board): hold any of its keys to talk");''')
    rep('''        printf(EAR_KEY_POWERS_MIC ? "BTL ear board: hold the record key (GPIO 12) to talk, let go to finish (the key powers the mic, so BOOT alone records silence)\\n"
                                  : "BTL ear board: hold the record key (GPIO 12) or BOOT to talk, let go to finish\\n");''',
        '''        printf("BTL ear board (Waveshare audio board): hold K1, K2, K3 or BOOT to talk, let go to finish\\n");''')
# The version the bridge's voice page compares with the install site's version.json (set by the build)
ver = re.sub(r"[^0-9A-Za-z.\-]", "", os.environ.get("BTL_EAR_VERSION", "dev"))[:40] or "dev"
s = s.replace("@@BTL_EAR_VERSION@@", ver)
mic.write_text(s)
(mic.parent / "btl_adpcm.h").write_text((pathlib.Path(__file__).parent / "btl_adpcm.h").read_text())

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
    c2 = c.replace("esp_driver_i2s", "esp_driver_i2s esp_driver_uart esp_driver_gpio esp_wifi esp_event esp_netif nvs_flash app_update" +
                   (" esp_driver_i2c" if WS else ""), 1)
    if c2 == c:
        sys.exit("patch: CMakeLists REQUIRES not found")
    cm.write_text(c2)
if WS:
    (root / "esp32/firmware/main/idf_component.yml").write_text('dependencies:\n  espressif/esp_codec_dev: "^1.6.2"\n')
    top = root / "esp32/firmware/CMakeLists.txt"
    t = top.read_text()
    if "project(tinyasr_fw)" not in t:
        sys.exit("patch: project() not found")
    top.write_text(t.replace("project(tinyasr_fw)", "project(tinyasr_fw_ws)"))
print("ear patch applied" + (" (Waveshare audio board)" if WS else ""))
