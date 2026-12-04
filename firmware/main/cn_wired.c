/*
 * cn_wired.c - Protocollo CN_WIRED sul connettore CN_WIR del fan coil Daikin FWT
 *
 * Livello fisico (misurato sull'FWT, vedi docs/PROTOCOL.md): linea attiva bassa, riposo alto,
 * sync basso ~2,6 ms, start alto ~1 ms, poi 64 bit LSB-first (spazio basso ~300 us,
 * alto ~400 us = 0 / ~1000 us = 1), poi basso ~300 us, alto 16 ms, basso 2 ms (trailer).
 * L'unita' manda una trama al secondo; il controller risponde DOPO la trama dell'unita'.
 *
 * Ricezione: canale RMT RX su CNW_RX_GPIO (pin 4 del CN_WIR tramite il MOSFET Q2, che
 * inverte: con CNW_RX_INVERTED l'RMT reinverte in ingresso, quindi i simboli ricevuti hanno
 * i livelli della linea). 96 simboli di memoria (2 blocchi da 48): una trama ne occupa 66, quindi
 * entra intera senza ricezione a pezzi. Il callback (ISR) passa solo numero di simboli
 * e istante al task; il task decodifica e riarma la ricezione.
 *
 * Trasmissione: canale RMT TX su CNW_TX_GPIO, che pilota il gate del MOSFET (GPIO alto =
 * linea bassa). I simboli sono scritti gia' invertiti (livello GPIO = !livello linea) invece
 * di usare flags.invert_out: cosi' il livello di riposo del canale (0) e il livello di fine
 * trasmissione (eot_level = 0) lasciano il MOSFET spento, senza dipendere da come il driver
 * applica l'inversione prima della prima trasmissione.
 *
 * Logica dei comandi (verificata con lo sketch Arduino di test):
 *  - si risponde con il comando solo alle trame di stato (tipo 1), 25 ms dopo l'ultimo bit;
 *  - l'unita' applica il comando dopo 3 frame uguali accettati, poi manda ~5 report e
 *    infine lo stato aggiornato: si ripete finche' lo stato non conferma (scarti occasionali);
 *  - senza comandi non si trasmette nulla (modalita' A), oppure, con la modalita' B attiva,
 *    si risponde con lo stato attuale ("status confirm" come send_command_() del port ESPHome).
 */

#include "cn_wired.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "config.h"
#include "zigbee.h"

static const char *TAG = "cnwired";

#define CNW_LEN            8
#define RX_MEM_SYMBOLS     96
#define TX_MAX_SYMBOLS     68
#define LINK_CHECK_MS      500

/* Byte 7: nibble basso = tipo */
#define TYPE_REPORT        0   /* dall'unita': report temperatura ambiente; dal controller: comando */
#define TYPE_STATUS        1

/* Byte 3 (modo) */
#define MODE_BIT_OFF       0x10
#define MODE_RAW_FAN       0x01
#define MODE_RAW_COOL      0x02
#define MODE_RAW_HEAT      0x04
#define MODE_RAW_AUTO      0x08
#define MODE_RAW_DRY       0x20

/* Byte 4 (ventola) */
#define FAN_RAW_AUTO       0x01
#define FAN_RAW_HIGH       0x02
#define FAN_RAW_TURBO      0x03
#define FAN_RAW_MED        0x04
#define FAN_RAW_LOW        0x08
#define FAN_RAW_QUIET      0x09

/* Byte 5 dello stato */
#define ST5_SWING          0x10
#define ST5_SLEEP          0x20
#define ST5_FROM_IR        0x40
#define ST5_LED            0x80

/* ── Eventi verso il task ─────────────────────────────────────────────── */
typedef enum { EVT_RX = 0, EVT_CMD, EVT_ECHO } evt_type_t;

typedef struct {
    uint8_t  type;
    uint8_t  field;
    int32_t  value;
    uint32_t n_symbols;
    int64_t  t_us;
} cnw_evt_t;

static QueueHandle_t        s_evt_q;
static rmt_channel_handle_t s_rx_chan;
static rmt_channel_handle_t s_tx_chan;
static rmt_encoder_handle_t s_copy_enc;
static rmt_symbol_word_t    s_rx_buf[RX_MEM_SYMBOLS];
static rmt_symbol_word_t    s_tx_buf[TX_MAX_SYMBOLS];

static volatile bool        s_have_rx;
static volatile uint32_t    s_last_rx_ms;
static cnw_stats_t          s_stats;

/* ── Stato del protocollo (solo nel task cnwired) ─────────────────────── */
typedef struct {
    uint8_t setpoint_bcd;
    uint8_t mode_raw;     /* byte 3 senza il bit di spento */
    uint8_t fan_raw;
    bool    power;
    bool    swing;
    bool    sleep;
    bool    led;
} unit_cmd_t;

static uint8_t    s_status[CNW_LEN];
static bool       s_have_status;
static bool       s_reply_always;

static bool       s_pending;
static unit_cmd_t s_want;
static uint8_t    s_cmd_frame[CNW_LEN];
static int        s_sends;
static int64_t    s_pending_since_us;

static uint8_t    s_echo_frame[CNW_LEN];

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ── Utilita' ─────────────────────────────────────────────────────────── */
/* Checksum: somma dei nibble (verificato su tutte le trame, vedi docs/PROTOCOL.md). */
static uint8_t cnw_checksum(const uint8_t *d)
{
    uint8_t type = d[7] & 0x0F;
    uint8_t crc  = type;
    for (int i = 0; i < 7; i++) {
        crc += (d[i] >> 4) + (d[i] & 0x0F);
    }
    if (type > 1) {
        crc = 0x0F - crc;
    }
    return (uint8_t)((crc << 4) | type);
}

static uint8_t to_bcd(uint8_t v)   { return (uint8_t)(((v / 10) << 4) | (v % 10)); }
static uint8_t from_bcd(uint8_t v) { return (uint8_t)((v >> 4) * 10 + (v & 0x0F)); }

static void hex8(const uint8_t *d, char *out)   /* out >= 24 */
{
    snprintf(out, 24, "%02X %02X %02X %02X %02X %02X %02X %02X",
             d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
}

static uint8_t mode_code_from_raw(uint8_t mode_raw)
{
    if (mode_raw & MODE_RAW_DRY) return CNW_MODE_DRY;
    switch (mode_raw & 0x0F) {
    case MODE_RAW_COOL: return CNW_MODE_COOL;
    case MODE_RAW_HEAT: return CNW_MODE_HEAT;
    case MODE_RAW_FAN:  return CNW_MODE_FAN;
    default:            return 0;   /* es. auto 0x08: non esposto */
    }
}

static uint8_t mode_raw_from_code(int code)
{
    switch (code) {
    case CNW_MODE_COOL: return MODE_RAW_COOL;
    case CNW_MODE_HEAT: return MODE_RAW_HEAT;
    case CNW_MODE_FAN:  return MODE_RAW_FAN;
    case CNW_MODE_DRY:  return MODE_RAW_DRY;
    default:            return 0;
    }
}

static uint8_t fan_code_from_raw(uint8_t f)
{
    switch (f) {
    case FAN_RAW_AUTO:  return CNW_FAN_AUTO;
    case FAN_RAW_LOW:   return CNW_FAN_LOW;
    case FAN_RAW_MED:   return CNW_FAN_MED;
    case FAN_RAW_HIGH:  return CNW_FAN_HIGH;
    case FAN_RAW_QUIET: return CNW_FAN_QUIET;
    case FAN_RAW_TURBO: return CNW_FAN_TURBO;
    default:            return 0;
    }
}

static uint8_t fan_raw_from_code(int code)
{
    switch (code) {
    case CNW_FAN_AUTO:  return FAN_RAW_AUTO;
    case CNW_FAN_LOW:   return FAN_RAW_LOW;
    case CNW_FAN_MED:   return FAN_RAW_MED;
    case CNW_FAN_HIGH:  return FAN_RAW_HIGH;
    case CNW_FAN_QUIET: return FAN_RAW_QUIET;
    case CNW_FAN_TURBO: return FAN_RAW_TURBO;
    default:            return 0;
    }
}

static unit_cmd_t cmd_from_status(const uint8_t *r)
{
    unit_cmd_t c = {
        .setpoint_bcd = r[0],
        .mode_raw     = (uint8_t)(r[3] & ~MODE_BIT_OFF),
        .fan_raw      = r[4],
        .power        = (r[3] & MODE_BIT_OFF) == 0,
        .swing        = (r[5] & ST5_SWING) != 0,
        .sleep        = (r[5] & ST5_SLEEP) != 0,
        .led          = (r[5] & ST5_LED) != 0,
    };
    return c;
}

/* Trama di comando (tipo 0), stessa costruzione dello sketch verificato e di
 * send_command_() del port ESPHome:
 * [0] set-point BCD [1] 0x04 [2] 0x50 [3] modo (+0x10 spento) [4] ventola
 * [5] specials: swing 0x70, LED 0x80  [6] 0x10 | swing 0x01 | sleep 0x02 | LED 0x08 */
static void build_cmd_frame(const unit_cmd_t *c, uint8_t *out)
{
    uint8_t specials = 0;
    uint8_t write_specials = 0x10;
    if (c->swing) { specials |= 0x70; write_specials |= 0x01; }
    if (c->sleep) { write_specials |= 0x02; }
    if (c->led)   { specials |= 0x80; write_specials |= 0x08; }

    out[0] = c->setpoint_bcd;
    out[1] = 0x04;
    out[2] = 0x50;
    out[3] = (uint8_t)(c->mode_raw | (c->power ? 0 : MODE_BIT_OFF));
    out[4] = c->fan_raw;
    out[5] = specials;
    out[6] = write_specials;
    out[7] = TYPE_REPORT;   /* tipo 0 = comando */
    out[7] = cnw_checksum(out);
}

/* Lo stato ricevuto corrisponde al comando? (LED escluso, come nello sketch) */
static bool status_matches(const unit_cmd_t *c, const uint8_t *r)
{
    uint8_t mode = (uint8_t)(c->mode_raw | (c->power ? 0 : MODE_BIT_OFF));
    uint8_t spec = (uint8_t)((c->swing ? ST5_SWING : 0) | (c->sleep ? ST5_SLEEP : 0));
    return r[0] == c->setpoint_bcd && r[3] == mode && r[4] == c->fan_raw &&
           (r[5] & (ST5_SWING | ST5_SLEEP)) == spec;
}

static cnw_state_t ha_state_from_status(const uint8_t *r)
{
    cnw_state_t s = {
        .power    = (r[3] & MODE_BIT_OFF) == 0,
        .setpoint = from_bcd(r[0]),
        .mode     = mode_code_from_raw((uint8_t)(r[3] & ~MODE_BIT_OFF)),
        .fan      = fan_code_from_raw(r[4]),
        .swing    = (r[5] & ST5_SWING) != 0,
        .sleep    = (r[5] & ST5_SLEEP) != 0,
    };
    return s;
}

static void log_status_frame(const uint8_t *r)
{
    static const char *mode_name[] = { "?", "raffreddamento", "caldo", "ventilazione", "deumidifica" };
    static const char *fan_name[]  = { "?", "auto", "bassa", "media", "alta", "quiet", "turbo" };
    char hex[24];
    hex8(r, hex);
    cnw_state_t s = ha_state_from_status(r);
    ESP_LOGI(TAG, "STATO %s | %s %s set %u C ventola %s swing %s sleep %s%s",
             hex, s.power ? "ACCESO" : "SPENTO", mode_name[s.mode], s.setpoint, fan_name[s.fan],
             s.swing ? "on" : "off", s.sleep ? "on" : "off",
             (r[5] & ST5_FROM_IR) ? " [da telecomando IR]" : "");
}

/* ── Decodifica dei simboli RMT ───────────────────────────────────────── */
static bool in_range(uint32_t v, uint32_t lo, uint32_t hi) { return v > lo && v < hi; }

/* Cerca sync + start + 64 bit. Tolleranze uguali allo sketch verificato.
 * last_low_us = durata del basso dopo l'ultimo bit (serve a ritrovare la fine dell'ultimo bit). */
static bool decode_frame(const rmt_symbol_word_t *sym, size_t n, uint8_t out[CNW_LEN],
                         uint32_t *last_low_us)
{
    static uint8_t  lv[RX_MEM_SYMBOLS * 2];
    static uint16_t du[RX_MEM_SYMBOLS * 2];
    size_t m = 0;
    for (size_t i = 0; i < n && m + 1 < sizeof(lv); i++) {
        if (sym[i].duration0 == 0) break;
        lv[m] = sym[i].level0; du[m] = sym[i].duration0; m++;
        if (sym[i].duration1 == 0) break;
        lv[m] = sym[i].level1; du[m] = sym[i].duration1; m++;
    }

    for (size_t i = 0; i + 1 < m; i++) {
        if (!(lv[i] == 0 && in_range(du[i], 2200, 3200) &&
              lv[i + 1] == 1 && in_range(du[i + 1], 700, 1400))) {
            continue;
        }
        size_t j = i + 2;
        memset(out, 0, CNW_LEN);
        int bit;
        for (bit = 0; bit < 64; bit++, j += 2) {
            if (j + 1 >= m) break;
            if (!(lv[j] == 0 && in_range(du[j], 150, 650)) || lv[j + 1] != 1) break;
            uint32_t h = du[j + 1];
            if (in_range(h, 200, 700)) {
                /* bit 0 */
            } else if (h >= 700 && h < 1400) {
                out[bit >> 3] |= (uint8_t)(1u << (bit & 7));   /* LSB-first */
            } else {
                break;
            }
        }
        if (bit == 64) {
            *last_low_us = (j < m && lv[j] == 0) ? du[j] : CNW_T_SPACE_US;
            return true;
        }
    }
    return false;
}

/* ── Trasmissione ─────────────────────────────────────────────────────── */
static rmt_symbol_word_t sym(uint16_t gpio0_us, uint16_t gpio1_us)
{
    /* level0 = 1 (GPIO alto) = linea BASSA per gpio0_us, poi level1 = 0 = linea rilasciata */
    rmt_symbol_word_t s = { .level0 = 1, .duration0 = gpio0_us, .level1 = 0, .duration1 = gpio1_us };
    return s;
}

static void transmit_frame(const uint8_t d[CNW_LEN])
{
    size_t k = 0;
    s_tx_buf[k++] = sym(CNW_T_SYNC_US, CNW_T_START_US);
    for (int i = 0; i < CNW_LEN; i++) {
        for (int b = 0; b < 8; b++) {
            s_tx_buf[k++] = sym(CNW_T_SPACE_US, (d[i] >> b) & 1 ? CNW_T_BIT1_US : CNW_T_BIT0_US);
        }
    }
    s_tx_buf[k++] = sym(CNW_T_SPACE_US, CNW_T_IDLE_US);
    s_tx_buf[k++] = sym(CNW_T_TERM_US, 10);

    rmt_transmit_config_t tc = { .loop_count = 0, .flags.eot_level = 0 };
    esp_err_t err = rmt_transmit(s_tx_chan, s_copy_enc, s_tx_buf, k * sizeof(rmt_symbol_word_t), &tc);
    if (err == ESP_OK) {
        err = rmt_tx_wait_all_done(s_tx_chan, 300);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "TX fallita: %s", esp_err_to_name(err));
    }
}

/* Aspetta fino a CNW_REPLY_DELAY_US dopo la fine dell'ultimo bit e trasmette.
 * La fine dell'ultimo bit e' il fronte di discesa che precede l'ultimo basso; il
 * callback RMT arriva CNW_RX_IDLE_US dopo il fronte di salita che lo chiude. */
static bool reply_with(const uint8_t d[CNW_LEN], int64_t rx_done_us, uint32_t last_low_us)
{
    int64_t last_bit_end = rx_done_us - CNW_RX_IDLE_US - last_low_us;
    int64_t tx_at        = last_bit_end + CNW_REPLY_DELAY_US;
    int64_t wait         = tx_at - esp_timer_get_time();
    if (wait < -5000) {
        ESP_LOGW(TAG, "Risposta saltata: in ritardo di %lld us", (long long)-wait);
        return false;
    }
    if (wait > 2000) {
        vTaskDelay(pdMS_TO_TICKS((wait - 1000) / 1000));
    }
    wait = tx_at - esp_timer_get_time();
    if (wait > 0) {
        esp_rom_delay_us((uint32_t)wait);
    }
    transmit_frame(d);
    return true;
}

/* ── Gestione eventi ──────────────────────────────────────────────────── */
static void finish_pending(const char *why)
{
    s_pending = false;
    if (s_have_status) {
        cnw_state_t st = ha_state_from_status(s_status);
        zigbee_notify_unit_state(&st, true);   /* HA torna allo stato vero */
    }
    ESP_LOGW(TAG, "Comando abbandonato: %s", why);
}

static void handle_command(uint8_t field, int32_t value)
{
    if (!s_have_status) {
        ESP_LOGW(TAG, "Comando %u=%" PRId32 " ignorato: nessuna trama di stato ricevuta", field, value);
        return;
    }
    unit_cmd_t c = s_pending ? s_want : cmd_from_status(s_status);
    switch (field) {
    case CNW_F_POWER:
        c.power = value != 0;
        break;
    case CNW_F_SETPOINT:
        if (value < CNW_SETPOINT_MIN || value > CNW_SETPOINT_MAX) goto invalid;
        c.setpoint_bcd = to_bcd((uint8_t)value);
        break;
    case CNW_F_MODE:
        if (mode_raw_from_code(value) == 0) goto invalid;
        c.mode_raw = mode_raw_from_code(value);
        break;
    case CNW_F_FAN:
        if (fan_raw_from_code(value) == 0) goto invalid;
        c.fan_raw = fan_raw_from_code(value);
        break;
    case CNW_F_SWING:
        c.swing = value != 0;
        break;
    case CNW_F_SLEEP:
        c.sleep = value != 0;
        break;
    default:
        goto invalid;
    }

    if (status_matches(&c, s_status)) {
        s_pending = false;
        ESP_LOGI(TAG, "Comando %u=%" PRId32 ": l'unita' e' gia' in questo stato", field, value);
        cnw_state_t st = ha_state_from_status(s_status);
        zigbee_notify_unit_state(&st, true);
        return;
    }

    /* Piu' comandi ravvicinati si sommano nello stesso frame (come il port ESPHome);
     * ogni nuova richiesta riparte con il conteggio degli invii e il timeout. */
    s_want = c;
    build_cmd_frame(&s_want, s_cmd_frame);
    s_pending          = true;
    s_sends            = 0;
    s_pending_since_us = esp_timer_get_time();
    char hex[24];
    hex8(s_cmd_frame, hex);
    ESP_LOGI(TAG, "Comando %u=%" PRId32 " in coda: %s (parte alla prossima trama di stato)", field, value, hex);
    return;

invalid:
    ESP_LOGW(TAG, "Comando %u=%" PRId32 " non valido, ignorato", field, value);
    if (s_have_status) {
        cnw_state_t st = ha_state_from_status(s_status);
        zigbee_notify_unit_state(&st, true);
    }
}

static void handle_status(const uint8_t *r, int64_t t_us, uint32_t last_low_us)
{
    s_stats.rx_status++;
    bool changed   = !s_have_status || memcmp(r, s_status, 7) != 0;
    /* 0x40 = ultimo cambio arrivato dal telecomando IR: conta solo se lo stato e' cambiato
     * (il flag sembra restare acceso finche' non arriva un cambio via filo - da verificare). */
    bool ir_change = s_have_status && changed && (r[5] & ST5_FROM_IR);
    memcpy(s_status, r, CNW_LEN);
    s_have_status = true;
    if (changed) {
        log_status_frame(r);
    }

    if (s_pending) {
        int64_t elapsed_ms = (esp_timer_get_time() - s_pending_since_us) / 1000;
        if (status_matches(&s_want, r)) {
            s_pending = false;
            s_stats.cmd_ok++;
            ESP_LOGI(TAG, "Comando confermato dall'unita' (%d invii, %lld ms)", s_sends, (long long)elapsed_ms);
        } else if (ir_change) {
            s_stats.cmd_ir_cancel++;
            finish_pending("cambio dal telecomando IR");
        } else if (s_sends >= CNW_CMD_MAX_SENDS || elapsed_ms > CNW_CMD_TIMEOUT_MS) {
            s_stats.cmd_failed++;
            finish_pending(s_sends >= CNW_CMD_MAX_SENDS ? "invii esauriti" : "tempo scaduto");
        } else if (reply_with(s_cmd_frame, t_us, last_low_us)) {
            s_sends++;
            s_stats.tx_cmd++;
            ESP_LOGD(TAG, "TX comando (invio %d)", s_sends);
        }
    }

    cnw_state_t st = ha_state_from_status(r);
    zigbee_notify_unit_state(&st, false);

    if (!s_pending && s_reply_always) {
        unit_cmd_t cur = cmd_from_status(r);
        build_cmd_frame(&cur, s_echo_frame);
        if (reply_with(s_echo_frame, t_us, last_low_us)) {
            s_stats.tx_echo++;
        }
    }
}

static void handle_report(const uint8_t *r, int64_t t_us, uint32_t last_low_us)
{
    s_stats.rx_report++;
    int temp = from_bcd(r[0]);
    ESP_LOGD(TAG, "REPORT temperatura ambiente %d C (byte 1 = 0x%02X)", temp, r[1]);
    zigbee_notify_room_temp(temp);

#if CNW_ECHO_ON_REPORTS
    if (!s_pending && s_reply_always && s_have_status) {
        unit_cmd_t cur = cmd_from_status(s_status);
        build_cmd_frame(&cur, s_echo_frame);
        if (reply_with(s_echo_frame, t_us, last_low_us)) {
            s_stats.tx_echo++;
        }
    }
#else
    (void)t_us;
    (void)last_low_us;
#endif
}

static void handle_rx(const cnw_evt_t *e)
{
    uint8_t  f[CNW_LEN];
    uint32_t last_low = CNW_T_SPACE_US;
    bool ok = decode_frame(s_rx_buf, e->n_symbols, f, &last_low);

    /* riarma subito: il buffer e' gia' stato letto */
    rmt_receive_config_t rc = {
        .signal_range_min_ns = CNW_RX_GLITCH_NS,
        .signal_range_max_ns = CNW_RX_IDLE_US * 1000,
    };
    esp_err_t err = rmt_receive(s_rx_chan, s_rx_buf, sizeof(s_rx_buf), &rc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_receive: %s", esp_err_to_name(err));
    }

    if (!ok) {
        /* Nessuna trama: e' il basso finale di 2 ms del trailer, che arriva dopo i 16 ms
         * di pausa e viene ricevuto da solo (uno per ogni trama). Si ignora. */
        return;
    }
    if (cnw_checksum(f) != f[7]) {
        s_stats.rx_bad_crc++;
        char hex[24];
        hex8(f, hex);
        ESP_LOGW(TAG, "Checksum errato: %s", hex);
        return;
    }

    s_last_rx_ms = now_ms();
    s_have_rx    = true;

    switch (f[7] & 0x0F) {
    case TYPE_STATUS:
        handle_status(f, e->t_us, last_low);
        break;
    case TYPE_REPORT:
        handle_report(f, e->t_us, last_low);
        break;
    default: {
        s_stats.rx_other++;
        char hex[24];
        hex8(f, hex);
        ESP_LOGW(TAG, "Trama di tipo sconosciuto: %s", hex);
        break;
    }
    }
}

static void cnw_task(void *pv)
{
    bool link_reported = false;
    bool link_last     = false;
    uint32_t last_link_check = 0;

    for (;;) {
        cnw_evt_t e;
        if (xQueueReceive(s_evt_q, &e, pdMS_TO_TICKS(LINK_CHECK_MS)) == pdTRUE) {
            switch (e.type) {
            case EVT_RX:
                handle_rx(&e);
                break;
            case EVT_CMD:
                handle_command(e.field, e.value);
                break;
            case EVT_ECHO:
                s_reply_always = e.value != 0;
                ESP_LOGI(TAG, "Modalita' risposta: %s", s_reply_always
                         ? "B (rispondi sempre con lo stato attuale)" : "A (solo con un comando)");
                break;
            default:
                break;
            }
        }

        uint32_t now = now_ms();
        if (now - last_link_check >= LINK_CHECK_MS) {
            last_link_check = now;
            bool link = cnw_link_ok();
            if (!link_reported || link != link_last) {
                if (link_reported) {
                    if (link) ESP_LOGI(TAG, "Unita' collegata");
                    else      ESP_LOGW(TAG, "Nessuna trama dall'unita' da %d s", CNW_LINK_TIMEOUT_MS / 1000);
                }
                if (!link && s_pending) {
                    s_stats.cmd_failed++;
                    finish_pending("unita' non risponde");
                }
                zigbee_notify_link(link);
                link_reported = true;
                link_last     = link;
            }
        }
    }
}

/* ── ISR RMT ──────────────────────────────────────────────────────────── */
static bool rx_done_cb(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t *edata, void *ctx)
{
    (void)ch;
    (void)ctx;
    cnw_evt_t e = {
        .type      = EVT_RX,
        .n_symbols = (uint32_t)edata->num_symbols,
        .t_us      = esp_timer_get_time(),
    };
    BaseType_t hp = pdFALSE;
    xQueueSendFromISR(s_evt_q, &e, &hp);
    return hp == pdTRUE;
}

/* ── API ──────────────────────────────────────────────────────────────── */
esp_err_t cnw_init(int rx_gpio, int tx_gpio)
{
    s_evt_q = xQueueCreate(16, sizeof(cnw_evt_t));
    if (s_evt_q == NULL) {
        return ESP_ERR_NO_MEM;
    }

    rmt_tx_channel_config_t txc = {
        .gpio_num          = tx_gpio,
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = 1000000,   /* 1 tick = 1 us */
        .mem_block_symbols = 48,        /* ricarica a ping-pong del driver */
        .trans_queue_depth = 2,
    };
    esp_err_t err = rmt_new_tx_channel(&txc, &s_tx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Canale RMT TX: %s", esp_err_to_name(err));
        return err;
    }
    rmt_copy_encoder_config_t cec = {};
    ESP_RETURN_ON_ERROR(rmt_new_copy_encoder(&cec, &s_copy_enc), TAG, "copy encoder");
    ESP_RETURN_ON_ERROR(rmt_enable(s_tx_chan), TAG, "abilitazione TX");

    rmt_rx_channel_config_t rxc = {
        .gpio_num          = rx_gpio,
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = 1000000,
        .mem_block_symbols = RX_MEM_SYMBOLS,   /* 2 blocchi: trama intera (66 simboli) */
        .flags.invert_in   = CNW_RX_INVERTED,  /* Q2 inverte: si torna ai livelli della linea */
    };
    err = rmt_new_rx_channel(&rxc, &s_rx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Canale RMT RX: %s", esp_err_to_name(err));
        return err;
    }
    rmt_rx_event_callbacks_t cbs = { .on_recv_done = rx_done_cb };
    ESP_RETURN_ON_ERROR(rmt_rx_register_event_callbacks(s_rx_chan, &cbs, NULL), TAG, "callback RX");
    ESP_RETURN_ON_ERROR(rmt_enable(s_rx_chan), TAG, "abilitazione RX");

    rmt_receive_config_t rc = {
        .signal_range_min_ns = CNW_RX_GLITCH_NS,
        .signal_range_max_ns = CNW_RX_IDLE_US * 1000,
    };
    ESP_RETURN_ON_ERROR(rmt_receive(s_rx_chan, s_rx_buf, sizeof(s_rx_buf), &rc), TAG, "avvio RX");

    xTaskCreate(cnw_task, "cnwired", 4096, NULL, 6, NULL);
    ESP_LOGI(TAG, "CN_WIRED pronto: RX GPIO%d, TX GPIO%d", rx_gpio, tx_gpio);
    return ESP_OK;
}

void cnw_command(cnw_field_t field, int value)
{
    cnw_evt_t e = { .type = EVT_CMD, .field = (uint8_t)field, .value = value };
    if (s_evt_q == NULL || xQueueSend(s_evt_q, &e, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Coda piena, comando %d=%d scartato", (int)field, value);
    }
}

void cnw_set_reply_always(bool on)
{
    cnw_evt_t e = { .type = EVT_ECHO, .value = on ? 1 : 0 };
    if (s_evt_q == NULL || xQueueSend(s_evt_q, &e, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGW(TAG, "Coda piena, modalita' risposta non cambiata");
    }
}

bool cnw_link_ok(void)
{
    return s_have_rx && (now_ms() - s_last_rx_ms) < CNW_LINK_TIMEOUT_MS;
}

void cnw_get_stats(cnw_stats_t *out)
{
    *out = s_stats;
}
