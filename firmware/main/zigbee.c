/*
 * zigbee.c - Stack Zigbee/ZHA e ponte verso il fan coil (cn_wired.c).
 *
 * Join/keepalive/watchdog/factory reset e interruttori di manutenzione EP20-23.
 * Niente OTA Zigbee: il livello di compatibilita' 1.x di esp-zigbee-lib 2.x non
 * lo supporta; aggiornamento via BLE (EP20).
 *
 * esp-zigbee-lib 2.x (senza ZBOSS) tramite il livello di compatibilita' 1.x
 * (CONFIG_ZB_SDK_1xx). Tutte le chiamate all'SDK avvengono nel task Zigbee
 * (callback e allarmi): cn_wired.c passa i valori solo in memoria
 * (zigbee_notify_*), i comandi vanno a cn_wired.c con cnw_command() (coda,
 * non bloccante). Quindi niente lock.
 */

#include "zigbee.h"

#include <inttypes.h>
#include <math.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_zigbee_core.h"
#include "esp_zigbee_cluster.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "zdo/esp_zigbee_zdo_command.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "ble_log.h"
#include "ble_update.h"
#include "cn_wired.h"
#include "config.h"
#include "led.h"
#include "maint.h"

static const char *TAG = "zigbee";

/* ── Configurazione Zigbee ───────────────────────────────────────────── */
#define INSTALLCODE_POLICY_ENABLE    false
#define MAX_CHILDREN                 10
#define ESP_ZB_PRIMARY_CHANNEL_MASK  ESP_ZB_TRANSCEIVER_ALL_CHANNELS_MASK   /* canali 11-26 (scelto con l'utente) */

#define ESP_MANUFACTURER_NAME  "\x0A""Scavenrage"
#define ESP_MODEL_IDENTIFIER   "\x0E""FancoilCNWired"

#define ESP_ZB_ZR_CONFIG() {                                        \
    .esp_zb_role         = ESP_ZB_DEVICE_TYPE_ROUTER,               \
    .install_code_policy = INSTALLCODE_POLICY_ENABLE,               \
    .nwk_cfg.zczr_cfg    = { .max_children = MAX_CHILDREN },        \
}
#define ESP_ZB_DEFAULT_RADIO_CONFIG() { .radio_mode = ZB_RADIO_MODE_NATIVE }
#define ESP_ZB_DEFAULT_HOST_CONFIG()  { .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE }

/* ── Endpoint fissi (vedi zigbee.h per la mappatura) ─────────────────── */
#define EP_POWER       1   /* On/Off            -> accensione                   */
#define EP_SETPOINT    2   /* Analog Output     -> set-point                    */
#define EP_MODE        3   /* Analog Output     -> modo 1..4                    */
#define EP_FAN         4   /* Analog Output     -> ventola 1..6                 */
#define EP_ROOM_TEMP   5   /* Temperature Meas. -> temperatura ambiente         */
#define EP_SWING       6   /* On/Off            -> swing                        */
#define EP_SLEEP       7   /* On/Off            -> sleep                        */
#define EP_ECHO        8   /* On/Off            -> rispondi sempre (modalita' B) */
#define EP_LINK        9   /* Binary Input      -> unita' collegata             */

/* Interruttori virtuali di manutenzione (On/Off) */
#define BLE_SWITCH_EP      20  /* riavvia in modalita' aggiornamento BLE              */
#define PROG_SWITCH_EP     21  /* riavvia in modalita' programmazione (download)      */
#define FACTORY_SWITCH_EP  22  /* factory reset Zigbee (RESCRED)                      */
#define LOG_SWITCH_EP      23  /* log via BLE: On attiva, Off disattiva (riavvio)     */
#define IS_VIRTUAL_EP(ep)  ((ep) >= BLE_SWITCH_EP && (ep) <= LOG_SWITCH_EP)

/* Unita' BACnet (attributo engineering_units): ZHA le converte con
 * BACNET_UNITS_TO_HA_UNITS (zha/application/platforms/number/bacnet.py). */
#define BACNET_UNIT_DEGREES_CELSIUS  62
#define BACNET_UNIT_NO_UNITS         95

/* Cluster diagnostico privato su EP1 */
#define DIAG_CLUSTER_ID    0xFF11
#define DIAG_ATTR_UPTIME   0x0000   /* U32, secondi dall'avvio */

/* NVS: modalita' di risposta (EP8) */
#define NVS_NAMESPACE   "fancoil"
#define NVS_KEY_ECHO    "echo"

static bool s_zigbee_ready          = false;
static bool s_coordinator_confirmed = false;
static uint8_t s_ping_tick           = 0;
static uint8_t s_ping_fail_count     = 0;
static bool    s_ping_in_flight      = false;
static uint8_t s_steering_fail_count = 0;

static void zigbee_factory_reset_and_restart(void);

bool zigbee_is_ready(void)
{
    return s_zigbee_ready && s_coordinator_confirmed;
}

/* ── Stato del fan coil -> attributi Zigbee ──────────────────────────────
 * cn_wired.c non chiama MAI API
 * Zigbee, scrive solo valore + flag "dirty". zb_attr_sync_cb gira nel task
 * Zigbee ogni secondo e spedisce i valori cambiati (set_attribute_val +
 * report one-shot al coordinator), ma solo dopo che
 * setup_reporting() ha configurato reporting e binding verso il coordinator.
 */
typedef enum {
    K_ONOFF,    /* On/Off: 0/1                            -> bool   */
    K_FLOAT,    /* present_value Analog Output             -> single */
    K_TEMP,     /* Temperature Measurement: centesimi      -> int16  */
    K_BINARY,   /* Binary Input present_value              -> bool   */
} zb_kind_t;

typedef enum {
    M_POWER = 0,
    M_SETPOINT,
    M_MODE,
    M_FAN,
    M_ROOM_TEMP,
    M_SWING,
    M_SLEEP,
    M_ECHO,
    M_LINK,
    M_COUNT
} map_id_t;

typedef struct {
    uint8_t         ep;
    uint16_t        cluster;
    uint16_t        attr;
    zb_kind_t       kind;
    int             field;      /* cnw_field_t comandabile, -1 = sola lettura/locale */
    float           min, max;   /* solo Analog Output: valori accettati da HA */
    volatile float  value;
    volatile bool   valid;
    volatile bool   dirty;
    /* Dopo un comando da HA: fino a questo tick le letture dal bus diverse dal
     * valore comandato sono considerate vecchie e ignorate (l'unita' conferma
     * dopo ~8-9 s, con ripetizioni anche di piu'). La fine del comando
     * (confermato/annullato/abbandonato) arriva con force=true e la azzera. */
    volatile TickType_t hold_until;
} zb_mapping_t;

#define HA_WRITE_HOLD_MS  (CNW_CMD_TIMEOUT_MS + 10000)

#define MAP_ONOFF(e, f)        { .ep = (e), .cluster = ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, .attr = ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, .kind = K_ONOFF, .field = (f) }
#define MAP_AO(e, f, lo, hi)   { .ep = (e), .cluster = ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, .attr = ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, .kind = K_FLOAT, .field = (f), .min = (lo), .max = (hi) }

static zb_mapping_t s_map[M_COUNT] = {
    [M_POWER]     = MAP_ONOFF(EP_POWER, CNW_F_POWER),
    [M_SETPOINT]  = MAP_AO(EP_SETPOINT, CNW_F_SETPOINT, CNW_SETPOINT_MIN, CNW_SETPOINT_MAX),
    [M_MODE]      = MAP_AO(EP_MODE,     CNW_F_MODE,     CNW_MODE_COOL,    CNW_MODE_DRY),
    [M_FAN]       = MAP_AO(EP_FAN,      CNW_F_FAN,      CNW_FAN_AUTO,     CNW_FAN_TURBO),
    [M_ROOM_TEMP] = { .ep = EP_ROOM_TEMP, .cluster = ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT,
                      .attr = ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID, .kind = K_TEMP, .field = -1 },
    [M_SWING]     = MAP_ONOFF(EP_SWING, CNW_F_SWING),
    [M_SLEEP]     = MAP_ONOFF(EP_SLEEP, CNW_F_SLEEP),
    [M_ECHO]      = MAP_ONOFF(EP_ECHO, -1),
    [M_LINK]      = { .ep = EP_LINK, .cluster = ESP_ZB_ZCL_CLUSTER_ID_BINARY_INPUT,
                      .attr = ESP_ZB_ZCL_ATTR_BINARY_INPUT_PRESENT_VALUE_ID, .kind = K_BINARY, .field = -1 },
};

static bool              s_reporting_ready;
static volatile uint32_t s_reports_sent;

uint32_t zigbee_reports_sent(void)
{
    return s_reports_sent;
}

/* Solo memoria: chiamabile da qualunque task. */
static void update_value(map_id_t id, float v, bool force)
{
    zb_mapping_t *m = &s_map[id];
    if (force) {
        m->hold_until = 0;
    } else if (m->hold_until != 0) {
        if (v != m->value && (int32_t)(xTaskGetTickCount() - m->hold_until) < 0) {
            return;   /* stato vecchio mentre un comando da HA e' in corso */
        }
        m->hold_until = 0;
    }
    if (!m->valid || v != m->value) {
        m->value = v;
        m->valid = true;
        m->dirty = true;
    }
}

void zigbee_notify_unit_state(const cnw_state_t *s, bool force)
{
    update_value(M_POWER,    s->power ? 1.0f : 0.0f, force);
    update_value(M_SETPOINT, (float)s->setpoint,      force);
    if (s->mode != 0) {
        update_value(M_MODE, (float)s->mode, force);
    }
    if (s->fan != 0) {
        update_value(M_FAN, (float)s->fan, force);
    }
    update_value(M_SWING, s->swing ? 1.0f : 0.0f, force);
    update_value(M_SLEEP, s->sleep ? 1.0f : 0.0f, force);
}

void zigbee_notify_room_temp(int celsius)
{
    update_value(M_ROOM_TEMP, (float)celsius, true);
}

void zigbee_notify_link(bool connected)
{
    update_value(M_LINK, connected ? 1.0f : 0.0f, true);
}

/* ── Comandi da HA (task Zigbee) ─────────────────────────────────────── */
static zb_mapping_t *find_map(uint8_t ep, uint16_t cluster)
{
    for (int i = 0; i < M_COUNT; i++) {
        if (s_map[i].ep == ep && s_map[i].cluster == cluster) {
            return &s_map[i];
        }
    }
    return NULL;
}

static void queue_ha_command(zb_mapping_t *m, float value)
{
    /* la copia interna prende subito il valore comandato, cosi'
     * non rimandiamo a HA quello vecchio mentre l'unita' non ha ancora confermato */
    m->value      = value;
    m->valid      = true;
    m->dirty      = false;   /* l'attributo l'ha gia' aggiornato lo stack */
    m->hold_until = xTaskGetTickCount() + pdMS_TO_TICKS(HA_WRITE_HOLD_MS);
    if (m->hold_until == 0) {
        m->hold_until = 1;
    }
    cnw_command((cnw_field_t)m->field, (int)lroundf(value));
}

/* Da qui in giu' tutto gira nel task Zigbee (callback/alarm). */
static void mark_all_dirty(void)
{
    for (int i = 0; i < M_COUNT; i++) {
        if (s_map[i].valid) {
            s_map[i].dirty = true;
        }
    }
}

/* Report singolo verso il coordinator (0x0000, endpoint 1 di ZHA). Serve per TUTTI i valori:
 * in esp-zigbee-lib 2.0.5 i report automatici si fermano dopo 2^31 ms di uptime (24,8 giorni)
 * e ripartono solo con un riavvio. Questo comando non usa quel timer. */
static void report_to_coordinator(uint8_t ep, uint16_t cluster, uint16_t attr)
{
    esp_zb_zcl_report_attr_cmd_t rep = {0};
    rep.address_mode                        = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    rep.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000;
    rep.zcl_basic_cmd.dst_endpoint          = 1;
    rep.zcl_basic_cmd.src_endpoint          = ep;
    rep.clusterID    = cluster;
    rep.attributeID  = attr;
    rep.direction    = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI;
    rep.manuf_code   = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC;
    esp_err_t err = esp_zb_zcl_report_attr_cmd_req(&rep);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "EP%d: report cluster 0x%04x attr 0x%04x fallito: %s",
                 ep, cluster, attr, esp_err_to_name(err));
        return;
    }
    s_reports_sent++;
}

static uint32_t uptime_s(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000000);
}

static void report_uptime(void)
{
    uint32_t v = uptime_s();
    esp_zb_zcl_set_attribute_val(EP_POWER, DIAG_CLUSTER_ID, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 DIAG_ATTR_UPTIME, &v, false);
    report_to_coordinator(EP_POWER, DIAG_CLUSTER_ID, DIAG_ATTR_UPTIME);
}

static void push_dirty(void)
{
    for (int i = 0; i < M_COUNT; i++) {
        zb_mapping_t *m = &s_map[i];
        if (!m->valid || !m->dirty) {
            continue;
        }
        esp_zb_zcl_status_t st;
        switch (m->kind) {
        case K_ONOFF:
        case K_BINARY: {
            uint8_t b = m->value != 0.0f ? 1 : 0;
            st = esp_zb_zcl_set_attribute_val(m->ep, m->cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, m->attr, &b, false);
            break;
        }
        case K_TEMP: {
            int16_t t = (int16_t)lroundf(m->value * 100.0f);
            st = esp_zb_zcl_set_attribute_val(m->ep, m->cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, m->attr, &t, false);
            break;
        }
        default: {
            float f = m->value;
            st = esp_zb_zcl_set_attribute_val(m->ep, m->cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, m->attr, &f, false);
            break;
        }
        }
        if (st != ESP_ZB_ZCL_STATUS_SUCCESS) {
            ESP_LOGW(TAG, "EP%d: valore %g rifiutato dal cluster (status 0x%02x)",
                     m->ep, (double)m->value, st);
        }
        if (s_reporting_ready) {
            report_to_coordinator(m->ep, m->cluster, m->attr);
            m->dirty = false;
        }
    }
}

static void zb_attr_sync_cb(uint8_t param)
{
    (void)param;
    if (zigbee_is_ready()) {
        push_dirty();
    }
    esp_zb_scheduler_alarm(zb_attr_sync_cb, 0, 1000);
}

static void reporting_ready_cb(uint8_t param)
{
    (void)param;
    s_reporting_ready = true;
    mark_all_dirty();
    ESP_LOGI(TAG, "Reporting e binding verso il coordinator pronti");
}

/* Configura il reporting in
 * locale e fa il bind di ogni cluster verso l'endpoint 1 del coordinator.
 * Ogni endpoint ha un solo cluster mappato, quindi una voce = un bind. */
static void setup_reporting(const esp_zb_ieee_addr_t coord_ieee)
{
    uint16_t own_addr = esp_zb_get_short_address();
    static uint8_t bool_change  = 1;
    static int16_t temp_change  = 10;    /* 0,1 gradi */
    static float   float_change = 0.1f;

    for (int i = 0; i < M_COUNT; i++) {
        const zb_mapping_t *m = &s_map[i];

        esp_zb_zcl_config_report_record_t rec = {0};
        rec.direction    = ESP_ZB_ZCL_REPORT_DIRECTION_SEND;
        rec.attributeID  = m->attr;
        rec.min_interval = 0;
        rec.max_interval = 300;
        switch (m->kind) {
        case K_ONOFF:
        case K_BINARY:
            rec.attrType          = ESP_ZB_ZCL_ATTR_TYPE_BOOL;
            rec.reportable_change = &bool_change;
            break;
        case K_TEMP:
            rec.attrType          = ESP_ZB_ZCL_ATTR_TYPE_S16;
            rec.reportable_change = &temp_change;
            break;
        default:
            rec.attrType          = ESP_ZB_ZCL_ATTR_TYPE_SINGLE;
            rec.reportable_change = &float_change;
            break;
        }

        esp_zb_zcl_config_report_cmd_t cfg = {0};
        cfg.address_mode                        = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
        cfg.zcl_basic_cmd.dst_addr_u.addr_short = own_addr;
        cfg.zcl_basic_cmd.src_endpoint          = m->ep;
        cfg.zcl_basic_cmd.dst_endpoint          = m->ep;
        cfg.clusterID     = m->cluster;
        cfg.record_number = 1;
        cfg.record_field  = &rec;
        esp_zb_zcl_config_report_cmd_req(&cfg);

        esp_zb_zdo_bind_req_param_t bind = {0};
        bind.cluster_id    = m->cluster;
        bind.dst_addr_mode = ESP_ZB_ZDO_BIND_DST_ADDR_MODE_64_BIT_EXTENDED;
        bind.dst_endp      = 1;
        bind.req_dst_addr  = own_addr;
        bind.src_endp      = m->ep;
        esp_zb_ieee_address_by_short(own_addr, bind.src_address);
        memcpy(bind.dst_address_u.addr_long, coord_ieee, sizeof(esp_zb_ieee_addr_t));
        esp_zb_zdo_device_bind_req(&bind, NULL, NULL);
    }

    esp_zb_scheduler_alarm(reporting_ready_cb, 0, 500);
}

/* ── Costruzione endpoint ─────────────────────────────────────────────── */
static esp_zb_attribute_list_t *create_basic_cluster(void)
{
    esp_zb_basic_cluster_cfg_t cfg = {
        .zcl_version  = ESP_ZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE,
        .power_source = 0x01,
    };
    esp_zb_attribute_list_t *c = esp_zb_basic_cluster_create(&cfg);
    esp_zb_basic_cluster_add_attr(c, ESP_ZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, ESP_MANUFACTURER_NAME);
    esp_zb_basic_cluster_add_attr(c, ESP_ZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID,  ESP_MODEL_IDENTIFIER);
    esp_zb_basic_cluster_add_attr(c, ESP_ZB_ZCL_ATTR_BASIC_SW_BUILD_ID,          FW_SW_BUILD_ID);
    return c;
}

/* Basic + Identify, comuni a tutti gli endpoint */
static esp_zb_cluster_list_t *new_cluster_list(void)
{
    esp_zb_cluster_list_t *cl = esp_zb_zcl_cluster_list_create();
    esp_zb_cluster_list_add_basic_cluster(cl, create_basic_cluster(),
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_identify_cluster_cfg_t id_cfg = { .identify_time = 0 };
    esp_zb_cluster_list_add_identify_cluster(cl,
        esp_zb_identify_cluster_create(&id_cfg), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    return cl;
}

static void register_ep(esp_zb_ep_list_t *ep_list, esp_zb_cluster_list_t *cl,
                        uint8_t ep, uint16_t device_id, const char *what)
{
    esp_zb_endpoint_config_t epcfg = {
        .endpoint           = ep,
        .app_profile_id     = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id      = device_id,
        .app_device_version = 0,
    };
    esp_zb_ep_list_add_ep(ep_list, cl, epcfg);
    ESP_LOGI(TAG, "EP%d: %s", ep, what);
}

/* Aggiunge un attributo opzionale e segnala se la libreria non lo accetta */
static void add_opt_attr(esp_err_t (*add)(esp_zb_attribute_list_t *, uint16_t, void *),
                         esp_zb_attribute_list_t *attrs, uint16_t id, void *val, uint8_t ep)
{
    if (add(attrs, id, val) != ESP_OK) {
        ESP_LOGW(TAG, "EP%d: attributo 0x%04x non aggiunto", ep, id);
    }
}

/* Cluster diagnostico: uptime. Lo invia il firmware a ogni keepalive riuscito (report_uptime):
 * il reporting di ZHA non va configurato su questo attributo. */
static void add_diag_cluster(esp_zb_cluster_list_t *cl)
{
    static uint32_t s_uptime_val;
    esp_zb_attribute_list_t *d = esp_zb_zcl_attr_list_create(DIAG_CLUSTER_ID);
    if (d == NULL) {
        ESP_LOGE(TAG, "creazione cluster 0x%04x fallita", DIAG_CLUSTER_ID);
        return;
    }
    s_uptime_val = uptime_s();
    esp_err_t err = esp_zb_custom_cluster_add_custom_attr(d, DIAG_ATTR_UPTIME, ESP_ZB_ZCL_ATTR_TYPE_U32,
        ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING, &s_uptime_val);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "attributo uptime non aggiunto: %s", esp_err_to_name(err));
    }
    esp_zb_cluster_list_add_custom_cluster(cl, d, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
}

/* On/Off (solo SERVER: niente "Opening") */
static void add_onoff_endpoint(esp_zb_ep_list_t *ep_list, uint8_t ep, bool initial_on, const char *what)
{
    esp_zb_cluster_list_t *cl = new_cluster_list();
    esp_zb_on_off_cluster_cfg_t oo = { .on_off = initial_on ? 1 : 0 };
    esp_zb_cluster_list_add_on_off_cluster(cl,
        esp_zb_on_off_cluster_create(&oo), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    if (ep == EP_POWER) {
        add_diag_cluster(cl);
    }
    register_ep(ep_list, cl, ep, ESP_ZB_HA_ON_OFF_OUTPUT_DEVICE_ID, what);
}

/* Analog Output -> entita' "Numero" in HA.
 * description = nome dell'entita', min/max/resolution = limiti e passo in HA. */
static void add_number_endpoint(esp_zb_ep_list_t *ep_list, const zb_mapping_t *m, float *min_v,
                                float *max_v, float *step, uint16_t *units, char *description)
{
    esp_zb_cluster_list_t *cl = new_cluster_list();

    esp_zb_analog_output_cluster_cfg_t ao_cfg = {
        .out_of_service = false, .present_value = *min_v, .status_flags = 0,
    };
    esp_zb_attribute_list_t *ao = esp_zb_analog_output_cluster_create(&ao_cfg);
    add_opt_attr(esp_zb_analog_output_cluster_add_attr, ao, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_MIN_PRESENT_VALUE_ID, min_v, m->ep);
    add_opt_attr(esp_zb_analog_output_cluster_add_attr, ao, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_MAX_PRESENT_VALUE_ID, max_v, m->ep);
    add_opt_attr(esp_zb_analog_output_cluster_add_attr, ao, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_RESOLUTION_ID,        step,  m->ep);
    add_opt_attr(esp_zb_analog_output_cluster_add_attr, ao, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_ENGINEERING_UNITS_ID, units, m->ep);
    add_opt_attr(esp_zb_analog_output_cluster_add_attr, ao, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_DESCRIPTION_ID,       description, m->ep);
    esp_zb_cluster_list_add_analog_output_cluster(cl, ao, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    /* CLIENT role necessario perche' report_attr_cmd_req con direction=TO_CLI
       non vada in assert (esp-idf#15962) */
    esp_zb_cluster_list_add_analog_output_cluster(cl,
        esp_zb_analog_output_cluster_create(&ao_cfg), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);

    register_ep(ep_list, cl, m->ep, 0x000D /* device ID generico */, "Analog Output");
}

/* EP5: Temperature Measurement -> temperatura ambiente */
static void add_room_temp_endpoint(esp_zb_ep_list_t *ep_list)
{
    esp_zb_cluster_list_t *cl = new_cluster_list();
    esp_zb_temperature_meas_cluster_cfg_t t_cfg = {
        .measured_value = ESP_ZB_ZCL_TEMP_MEASUREMENT_MEASURED_VALUE_DEFAULT,
        .min_value      = 0,
        .max_value      = 5000,
    };
    esp_zb_cluster_list_add_temperature_meas_cluster(cl,
        esp_zb_temperature_meas_cluster_create(&t_cfg), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    /* CLIENT role: vedi nota sugli Analog Output (esp-idf#15962) */
    esp_zb_cluster_list_add_temperature_meas_cluster(cl,
        esp_zb_temperature_meas_cluster_create(&t_cfg), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);
    register_ep(ep_list, cl, EP_ROOM_TEMP, ESP_ZB_HA_TEMPERATURE_SENSOR_DEVICE_ID, "Temperature Measurement -> ambiente");
}

/* EP9: Binary Input -> binary sensor in HA (nome da description) */
static void add_binary_input_endpoint(esp_zb_ep_list_t *ep_list, uint8_t ep, char *description)
{
    esp_zb_cluster_list_t *cl = new_cluster_list();
    esp_zb_binary_input_cluster_cfg_t bi_cfg = {
        .out_of_service = false, .status_flags = 0, .present_value = false,
    };
    esp_zb_attribute_list_t *bi = esp_zb_binary_input_cluster_create(&bi_cfg);
    add_opt_attr(esp_zb_binary_input_cluster_add_attr, bi, ESP_ZB_ZCL_ATTR_BINARY_INPUT_DESCRIPTION_ID, description, ep);
    esp_zb_cluster_list_add_binary_input_cluster(cl, bi, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_cluster_list_add_binary_input_cluster(cl,
        esp_zb_binary_input_cluster_create(&bi_cfg), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);
    register_ep(ep_list, cl, ep, ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID, "Binary Input -> unita' collegata");
}

/* ── Endpoint virtuali di manutenzione ───────────────────────────────── */
static void add_virtual_switch_endpoint(esp_zb_ep_list_t *ep_list, uint8_t ep, const char *what,
                                        bool initial_on)
{
    esp_zb_cluster_list_t *cl = esp_zb_zcl_cluster_list_create();
    esp_zb_cluster_list_add_basic_cluster(cl, create_basic_cluster(),
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_on_off_cluster_cfg_t oo = { .on_off = initial_on ? 1 : 0 };
    esp_zb_cluster_list_add_on_off_cluster(cl,
        esp_zb_on_off_cluster_create(&oo), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_endpoint_config_t epcfg = {
        .endpoint           = ep,
        .app_profile_id     = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id      = ESP_ZB_HA_ON_OFF_OUTPUT_DEVICE_ID,
        .app_device_version = 0,
    };
    esp_zb_ep_list_add_ep(ep_list, cl, epcfg);
    ESP_LOGI(TAG, "EP%d: interruttore virtuale %s", ep, what);
}

static void create_endpoints(esp_zb_ep_list_t *ep_list)
{
    /* Stringhe ZCL: primo byte = lunghezza in byte (UTF-8: "à" = 2 byte) */
    static char d_setpoint[] = "\x09""Set-point";
    static char d_mode[]     = "\x04""Modo";
    static char d_fan[]      = "\x07""Ventola";
    static char d_link[]     = "\x10""Unit\xC3\xA0"" collegata";
    static float    sp_min = CNW_SETPOINT_MIN, sp_max = CNW_SETPOINT_MAX;
    static float    mo_min = CNW_MODE_COOL,    mo_max = CNW_MODE_DRY;
    static float    fa_min = CNW_FAN_AUTO,     fa_max = CNW_FAN_TURBO;
    static float    step_1 = 1.0f;
    static uint16_t u_degc = BACNET_UNIT_DEGREES_CELSIUS;
    static uint16_t u_none = BACNET_UNIT_NO_UNITS;

    add_onoff_endpoint(ep_list, EP_POWER, false, "On/Off -> accensione");
    add_number_endpoint(ep_list, &s_map[M_SETPOINT], &sp_min, &sp_max, &step_1, &u_degc, d_setpoint);
    add_number_endpoint(ep_list, &s_map[M_MODE],     &mo_min, &mo_max, &step_1, &u_none, d_mode);
    add_number_endpoint(ep_list, &s_map[M_FAN],      &fa_min, &fa_max, &step_1, &u_none, d_fan);
    add_room_temp_endpoint(ep_list);
    add_onoff_endpoint(ep_list, EP_SWING, false, "On/Off -> swing");
    add_onoff_endpoint(ep_list, EP_SLEEP, false, "On/Off -> sleep");
    add_onoff_endpoint(ep_list, EP_ECHO,  s_map[M_ECHO].value != 0.0f, "On/Off -> rispondi sempre (modalita' B)");
    add_binary_input_endpoint(ep_list, EP_LINK, d_link);

    add_virtual_switch_endpoint(ep_list, BLE_SWITCH_EP,     "aggiornamento BLE",        false);
    add_virtual_switch_endpoint(ep_list, PROG_SWITCH_EP,    "modalita' programmazione", false);
    add_virtual_switch_endpoint(ep_list, FACTORY_SWITCH_EP, "factory reset Zigbee",     false);
    add_virtual_switch_endpoint(ep_list, LOG_SWITCH_EP,     "log via BLE",              ble_log_enabled());
}

/* ── Modalita' di risposta (EP8), salvata in NVS ─────────────────────── */
static bool echo_load(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, NVS_KEY_ECHO, &v);
        nvs_close(h);
    }
    return v != 0;
}

static void echo_save(bool on)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, NVS_KEY_ECHO, on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
}

/* ── Interruttori virtuali: azioni ───────────────────────────────────── */
/* L'azione parte da un task a parte, cosi' la risposta Zigbee al comando fa in tempo a partire. */
typedef void (*maint_action_t)(void);

static void maint_action_task(void *pv)
{
    vTaskDelay(pdMS_TO_TICKS(1500));
    ((maint_action_t)pv)();
    vTaskDelete(NULL);
}

static void log_switch_task(void *pv)
{
    vTaskDelay(pdMS_TO_TICKS(1500));
    ble_log_set_enabled_and_restart((bool)(uintptr_t)pv);
    vTaskDelete(NULL);
}

/* Report singolo On/Off degli EP virtuali verso il coordinator (0x0000, endpoint 1 di ZHA):
 * senza, dopo un riavvio HA continua a mostrare l'ultimo valore (es. EP20 ON dopo
 * l'aggiornamento BLE). Chiamato dalla callback del ping (contesto Zigbee): niente lock. */
static void report_virtual_switches(void)
{
    static const uint8_t eps[] = { BLE_SWITCH_EP, PROG_SWITCH_EP, FACTORY_SWITCH_EP, LOG_SWITCH_EP };
    for (size_t i = 0; i < sizeof(eps); i++) {
        esp_zb_zcl_report_attr_cmd_t cmd = {0};
        cmd.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000;
        cmd.zcl_basic_cmd.dst_endpoint = 1;
        cmd.zcl_basic_cmd.src_endpoint = eps[i];
        cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
        cmd.clusterID = ESP_ZB_ZCL_CLUSTER_ID_ON_OFF;
        cmd.direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI;
        cmd.manuf_code = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC;
        cmd.attributeID = ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID;
        esp_err_t err = esp_zb_zcl_report_attr_cmd_req(&cmd);
        ESP_LOGI(TAG, "EP%d: report stato interruttore virtuale: %s", eps[i], esp_err_to_name(err));
    }
}

static esp_err_t handle_virtual_switch(const esp_zb_zcl_set_attr_value_message_t *msg)
{
    static bool requested = false;
    if (requested) return ESP_OK;
    const bool on = *(bool *)msg->attribute.data.value;

    /* Il log via BLE si attiva e si disattiva; gli altri reagiscono solo a ON. */
    if (msg->info.dst_endpoint == LOG_SWITCH_EP) {
        if (on == ble_log_enabled()) return ESP_OK;
        requested = true;
        ESP_LOGW(TAG, "Zigbee: log via BLE %s - riavvio tra 1.5 s", on ? "ON" : "OFF");
        xTaskCreate(log_switch_task, "log_sw", 4096, (void *)(uintptr_t)on, 5, NULL);
        return ESP_OK;
    }
    if (!on) return ESP_OK;

    maint_action_t action;
    const char *what;
    switch (msg->info.dst_endpoint) {
    case BLE_SWITCH_EP:
        action = ble_update_request_and_restart;   what = "modalita' aggiornamento BLE"; break;
    case PROG_SWITCH_EP:
        action = maint_enter_download_mode;        what = "modalita' programmazione";    break;
    case FACTORY_SWITCH_EP:
        action = zigbee_factory_reset_and_restart; what = "factory reset Zigbee";        break;
    default:
        return ESP_OK;
    }
    requested = true;
    ESP_LOGW(TAG, "Zigbee: richiesta %s - avvio tra 1.5 s", what);
    xTaskCreate(maint_action_task, "maint_act", 4096, action, 5, NULL);
    return ESP_OK;
}

/* ── Handler comandi in arrivo da Zigbee (Zigbee -> CN_WIR) ──────────── */
static esp_err_t handle_on_off(const esp_zb_zcl_set_attr_value_message_t *msg)
{
    if (msg->attribute.id != ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID) return ESP_OK;
    if (msg->attribute.data.type != ESP_ZB_ZCL_ATTR_TYPE_BOOL) return ESP_OK;
    if (IS_VIRTUAL_EP(msg->info.dst_endpoint)) return handle_virtual_switch(msg);

    bool state = *(bool *)msg->attribute.data.value;

    if (msg->info.dst_endpoint == EP_ECHO) {
        /* locale: niente comando all'unita' */
        s_map[M_ECHO].value = state ? 1.0f : 0.0f;
        s_map[M_ECHO].valid = true;
        echo_save(state);
        cnw_set_reply_always(state);
        return ESP_OK;
    }

    zb_mapping_t *m = find_map(msg->info.dst_endpoint, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF);
    if (m == NULL || m->field < 0) return ESP_OK;
    queue_ha_command(m, state ? 1.0f : 0.0f);
    return ESP_OK;
}

static esp_err_t handle_analog_output(const esp_zb_zcl_set_attr_value_message_t *msg)
{
    if (msg->attribute.id != ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID) return ESP_OK;
    zb_mapping_t *m = find_map(msg->info.dst_endpoint, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT);
    if (m == NULL || m->field < 0) return ESP_OK;

    float value = *(float *)msg->attribute.data.value;
    if (value < m->min || value > m->max || value != roundf(value)) {
        /* fuori limiti o non intero: ignorato, l'attributo torna al valore vero */
        ESP_LOGW(TAG, "EP%d: valore %g non valido, ignorato", m->ep, (double)value);
        m->dirty = m->valid;
        return ESP_OK;
    }
    queue_ha_command(m, value);
    return ESP_OK;
}

static esp_err_t zb_attribute_handler(const esp_zb_zcl_set_attr_value_message_t *msg)
{
    ESP_RETURN_ON_FALSE(msg, ESP_FAIL, TAG, "msg vuoto");
    ESP_RETURN_ON_FALSE(msg->info.status == ESP_ZB_ZCL_STATUS_SUCCESS,
        ESP_ERR_INVALID_ARG, TAG, "status errore");

    if (msg->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_ON_OFF)
        return handle_on_off(msg);
    if (msg->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT)
        return handle_analog_output(msg);
    return ESP_OK;
}

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t cb_id, const void *msg)
{
    switch (cb_id) {
    case ESP_ZB_CORE_SET_ATTR_VALUE_CB_ID:
        return zb_attribute_handler((esp_zb_zcl_set_attr_value_message_t *)msg);
    case ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID:
    case ESP_ZB_CORE_CMD_DEFAULT_RESP_CB_ID:
    case ESP_ZB_CORE_CMD_REPORT_CONFIG_RESP_CB_ID:
    case ESP_ZB_CORE_IDENTIFY_EFFECT_CB_ID:
        return ESP_OK;
    default:
        ESP_LOGW(TAG, "Azione non gestita: 0x%x", cb_id);
        return ESP_OK;
    }
}

/* ── Segnali Zigbee (join/steering/keepalive) ─────────────────────────
 * Gestisce steering, island detection tramite ping ZDO periodico al coordinator e:
 *  - coordinator irraggiungibile per COORDINATOR_PING_MAX_FAILS ping: deep sleep 3 s e
 *    riavvio CON le credenziali (rejoin automatico quando il coordinator torna);
 *  - steering fallito STEERING_MAX_FAILS volte: cancella solo phy_init (credenziali intatte);
 *  - hard reset con cancellazione delle credenziali SOLO per l'indirizzo 0xFFFF dopo uno
 *    steering "riuscito" (stato dello stack non recuperabile). */
#define COORDINATOR_PING_TICK_MS       60000
#define COORDINATOR_PING_TICKS         5        /* 5 x 60s = 5 min tra i ping */
#define COORDINATOR_PING_MAX_FAILS     6        /* poi deep sleep 3 s, credenziali conservate */
#define COORDINATOR_PING_TIMEOUT_MS    40000
#define STEERING_MAX_FAILS             10

static void coordinator_ping_cb(uint8_t param);
static void coordinator_ping_timeout_cb(uint8_t param);

static void zigbee_hard_reset(const char *reason)
{
    /* 2.x: credenziali nel namespace NVS "zigbee" (+ zb_fct, vecchia zb_storage):
     * cancellate da maint_erase_zigbee_credentials. */
    ESP_LOGW(TAG, "*** ZIGBEE HARD RESET (%s) - cancello credenziali Zigbee ***", reason);
    led_set_state(LED_ERROR);
    maint_erase_zigbee_credentials(true);
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

/* Factory reset Zigbee (GPIO9 tenuto 5 s oppure EP22): riavvio voluto, senza deep sleep. */
static void zigbee_factory_reset_and_restart(void)
{
    ESP_LOGW(TAG, "*** FACTORY RESET ZIGBEE - cancello credenziali... ***");
    led_set_state(LED_FACTORY_RESET);
    maint_mark_commanded_restart();
    maint_erase_zigbee_credentials(false);
    ESP_LOGW(TAG, "Riavvio...");
    vTaskDelay(pdMS_TO_TICKS(50));
    esp_restart();
}

static void zigbee_phy_reset(const char *reason)
{
    ESP_LOGW(TAG, "*** ZIGBEE PHY RESET (%s) - cancello phy_init ***", reason);
    led_set_state(LED_ERROR);
    const esp_partition_t *p = esp_partition_find_first(
        ESP_PARTITION_TYPE_ANY, ESP_PARTITION_SUBTYPE_ANY, "phy_init");
    if (p) {
        esp_err_t err = esp_partition_erase_range(p, 0, p->size);
        ESP_LOGW(TAG, "  'phy_init': %s", err == ESP_OK ? "OK" : esp_err_to_name(err));
    }
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

static void bdb_start_cb(uint8_t mode_mask)
{
    ESP_RETURN_ON_FALSE(
        esp_zb_bdb_start_top_level_commissioning(mode_mask) == ESP_OK,
        , TAG, "Errore commissioning BDB");
}

static void coordinator_ping_result(esp_zb_zdp_status_t zdo_status,
                                     esp_zb_zdo_ieee_addr_rsp_t *resp,
                                     void *user_ctx)
{
    s_ping_in_flight = false;
    if (!s_zigbee_ready) return;

    if (zdo_status == ESP_ZB_ZDP_STATUS_SUCCESS) {
        s_ping_tick       = 0;
        s_ping_fail_count = 0;

        if (!s_coordinator_confirmed) {
            s_coordinator_confirmed = true;
            ESP_LOGI(TAG, "Coordinator raggiungibile - operativo");
            led_set_state(LED_OPERATIONAL);
            setup_reporting(resp->ieee_addr);
            /* Stato reale degli interruttori virtuali EP20-23 (dopo un riavvio HA mostrava l'ultimo). */
            report_virtual_switches();
        }

        /* Ogni keepalive riuscito (5 min): reinvia tutto, HA resta allineato. */
        mark_all_dirty();
        report_uptime();

        esp_zb_scheduler_alarm(coordinator_ping_cb, 0, COORDINATOR_PING_TICK_MS);
    } else {
        s_ping_fail_count++;
        ESP_LOGW(TAG, "Coordinator irraggiungibile (0x%02x) - fail %d/%d",
                 zdo_status, s_ping_fail_count, COORDINATOR_PING_MAX_FAILS);
        s_zigbee_ready          = false;
        s_coordinator_confirmed = false;
        s_reporting_ready       = false;
        s_ping_tick             = 0;
        led_set_state(LED_ZIGBEE_SEARCHING);

        if (s_ping_fail_count >= COORDINATOR_PING_MAX_FAILS) {
            /* Coordinator irraggiungibile da ~4-5 min. NON si cancellano le credenziali: il caso
             * tipico e' il coordinator spento (manutenzione di HA, chiavetta guasta) e cancellarle
             * obbligherebbe a riassociare il dispositivo. Si riavvia passando dal deep sleep di 3 s
             * (reinizializza il radio come un power cycle) mantenendo le credenziali: all'avvio lo
             * stack 2.x tenta il rejoin con i dati salvati. Se il coordinator e' ancora spento il
             * ciclo si ripete ogni ~5 min finche' non torna.
             * Il risveglio da deep sleep (ESP_RST_DEEPSLEEP) e' un avvio normale in app_main. */
            ESP_LOGW(TAG, "Coordinator irraggiungibile da %d ping - deep sleep 3s, credenziali conservate",
                     s_ping_fail_count);
            vTaskDelay(pdMS_TO_TICKS(100));
            esp_sleep_enable_timer_wakeup(3ULL * 1000 * 1000);
            esp_deep_sleep_start();
        }
        esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_cb,
                               ESP_ZB_BDB_MODE_NETWORK_STEERING, 30000);
    }
}

static void coordinator_ping_timeout_cb(uint8_t param)
{
    (void)param;
    if (!s_ping_in_flight) return;
    ESP_LOGW(TAG, "Keepalive: nessuna risposta ZDO in %ds - forzo fallimento",
             COORDINATOR_PING_TIMEOUT_MS / 1000);
    coordinator_ping_result(ESP_ZB_ZDP_STATUS_TIMEOUT, NULL, NULL);
}

static void coordinator_ping_cb(uint8_t param)
{
    (void)param;
    if (!s_zigbee_ready) return;

    s_ping_tick++;
    if (s_ping_tick < COORDINATOR_PING_TICKS) {
        esp_zb_scheduler_alarm(coordinator_ping_cb, 0, COORDINATOR_PING_TICK_MS);
        return;
    }
    s_ping_tick = 0;

    esp_zb_zdo_ieee_addr_req_param_t req = {
        .dst_nwk_addr     = 0x0000,
        .addr_of_interest = 0x0000,
        .request_type     = 0,
        .start_index      = 0,
    };
    s_ping_in_flight = true;
    esp_zb_zdo_ieee_addr_req(&req, coordinator_ping_result, NULL);
    esp_zb_scheduler_alarm(coordinator_ping_timeout_cb, 0, COORDINATOR_PING_TIMEOUT_MS);
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *sig)
{
    uint32_t *p                   = sig->p_app_signal;
    esp_err_t err                 = sig->esp_err_status;
    esp_zb_app_signal_type_t type = *p;

    switch (type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Stack inizializzato");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;

    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Avvio steering...");
            led_set_state(LED_ZIGBEE_SEARCHING);
            esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
        } else {
            ESP_LOGW(TAG, "Init fallita, riprovo...");
            led_set_state(LED_ERROR);
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_cb,
                                   ESP_ZB_BDB_MODE_INITIALIZATION, 1000);
        }
        break;

    case ESP_ZB_ZDO_SIGNAL_LEAVE:
        s_zigbee_ready          = false;
        s_coordinator_confirmed = false;
        s_reporting_ready       = false;
        ESP_LOGW(TAG, "Segnale LEAVE ricevuto - riprovo steering tra 30s...");
        led_set_state(LED_ZIGBEE_SEARCHING);
        esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_cb,
                               ESP_ZB_BDB_MODE_NETWORK_STEERING, 30000);
        break;

    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err == ESP_OK) {
            if (esp_zb_get_short_address() == 0xFFFF) {
                zigbee_hard_reset("addr=0xFFFF");
            }
            s_steering_fail_count = 0;
            s_zigbee_ready = true;
            ESP_LOGI(TAG, "Rete trovata: canale %d, PAN 0x%04hx, addr 0x%04hx - verifico coordinator...",
                     esp_zb_get_current_channel(), esp_zb_get_pan_id(), esp_zb_get_short_address());
            s_ping_tick = COORDINATOR_PING_TICKS - 1;
            /* una sola catena di keepalive (con la lib 2.x se ne possono creare due) */
            esp_zb_scheduler_alarm_cancel(coordinator_ping_cb, 0);
            esp_zb_scheduler_alarm(coordinator_ping_cb, 0, 1000);
        } else {
            s_steering_fail_count++;
            ESP_LOGW(TAG, "Steering fallito (%d/%d), riprovo tra 30s...",
                     s_steering_fail_count, STEERING_MAX_FAILS);
            if (s_steering_fail_count >= STEERING_MAX_FAILS) {
                zigbee_phy_reset("steering loop");
            }
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_cb,
                                   ESP_ZB_BDB_MODE_NETWORK_STEERING, 30000);
        }
        break;

    case ESP_ZB_NWK_SIGNAL_NO_ACTIVE_LINKS_LEFT:
        if (s_zigbee_ready) {
            s_zigbee_ready          = false;
            s_coordinator_confirmed = false;
            s_reporting_ready       = false;
            ESP_LOGW(TAG, "Nessun link attivo (0x18) - forzo riconnessione");
            led_set_state(LED_ZIGBEE_SEARCHING);
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_cb,
                                   ESP_ZB_BDB_MODE_NETWORK_STEERING, 1000);
        }
        break;

    case ESP_ZB_NLME_STATUS_INDICATION:
    case ESP_ZB_ZDO_DEVICE_UNAVAILABLE:
        break;

    default:
        ESP_LOGI(TAG, "Segnale: %s (0x%x) %s",
                 esp_zb_zdo_signal_to_string(type), type, esp_err_to_name(err));
        break;
    }
}

/* ── Watchdog applicativo Zigbee ─────────────────────────────────────── */
#define ZB_WDT_FEED_INTERVAL_MS   60000
#define ZB_WDT_TIMEOUT_MS         180000
#define ZB_WDT_CHECK_INTERVAL_MS  30000

static volatile TickType_t s_zb_last_feed = 0;

static void zb_wdt_feed_cb(uint8_t param)
{
    (void)param;
    s_zb_last_feed = xTaskGetTickCount();
    esp_zb_scheduler_alarm(zb_wdt_feed_cb, 0, ZB_WDT_FEED_INTERVAL_MS);
}

static void zb_watchdog_task(void *pv)
{
    vTaskDelay(pdMS_TO_TICKS(ZB_WDT_FEED_INTERVAL_MS + 30000));
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(ZB_WDT_CHECK_INTERVAL_MS));
        TickType_t elapsed = xTaskGetTickCount() - s_zb_last_feed;
        if (elapsed > pdMS_TO_TICKS(ZB_WDT_TIMEOUT_MS)) {
            ESP_LOGE("zb_wdt", "Stack Zigbee non risponde da %lu s - deep sleep 3s",
                     (unsigned long)(elapsed * portTICK_PERIOD_MS / 1000));
            vTaskDelay(pdMS_TO_TICKS(100));
            esp_sleep_enable_timer_wakeup(3ULL * 1000 * 1000);
            esp_deep_sleep_start();
        }
    }
}

/* ── Factory reset Zigbee (pulsante BOOT / GPIO9) ────────────────────── */
#define FACTORY_RESET_GPIO       GPIO_NUM_9
#define FACTORY_RESET_HOLD_S     5

static void factory_reset_task(void *pv)
{
    gpio_config_t btn = {
        .pin_bit_mask = (1ULL << FACTORY_RESET_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&btn);

    vTaskDelay(pdMS_TO_TICKS(10000)); /* ignora i primi 10s (DTR/RTS al boot) */

    for (;;) {
        if (gpio_get_level(FACTORY_RESET_GPIO) != 0) {
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        ESP_LOGW(TAG, "GPIO9 premuto - tieni premuto %ds per factory reset Zigbee...",
                 FACTORY_RESET_HOLD_S);
        led_set_state(LED_FACTORY_RESET);

        bool held = true;
        int held_ticks = 0;
        for (int i = 0; i < FACTORY_RESET_HOLD_S * 10; i++) {
            vTaskDelay(pdMS_TO_TICKS(100));
            if (gpio_get_level(FACTORY_RESET_GPIO) != 0) {
                held = false;
                held_ticks = i + 1;
                break;
            }
        }

        if (!held) {
            /* Pressione breve (0.3 s - 5 s) con il log via BLE attivo: lo disattiva e riavvia. */
            if (held_ticks >= 3 && ble_log_enabled()) {
                ESP_LOGW(TAG, "GPIO9: pressione breve - disattivo il log via BLE");
                ble_log_set_enabled_and_restart(false);
            }
            ESP_LOGI(TAG, "GPIO9 rilasciato - annullato");
            led_set_state(s_zigbee_ready ? LED_OPERATIONAL : LED_ZIGBEE_SEARCHING);
            continue;
        }

        zigbee_factory_reset_and_restart();
    }
}

/* ── Task Zigbee ───────────────────────────────────────────────────── */
static void esp_zb_task(void *pv)
{
    esp_zb_cfg_t cfg = ESP_ZB_ZR_CONFIG();
    esp_zb_init(&cfg);

    esp_zb_ep_list_t *ep_list = esp_zb_ep_list_create();
    create_endpoints(ep_list);

    esp_zb_device_register(ep_list);
    esp_zb_core_action_handler_register(zb_action_handler);
    esp_zb_set_primary_network_channel_set(ESP_ZB_PRIMARY_CHANNEL_MASK);

    ESP_ERROR_CHECK(esp_zb_start(false));

    s_zb_last_feed = xTaskGetTickCount();
    esp_zb_scheduler_alarm(zb_wdt_feed_cb, 0, ZB_WDT_FEED_INTERVAL_MS);
    /* Keepalive avviato solo dopo STEERING riuscito: avviarlo anche qui puo'
     * creare due catene di allarmi con la lib 2.x */
    esp_zb_scheduler_alarm(zb_attr_sync_cb, 0, 2000);

    esp_zb_stack_main_loop();
}

/* nvs_flash_init, controllo del reset non pulito e modalita' aggiornamento BLE
 * sono in app_main (main.c), prima di questa funzione. */
void zigbee_start(void)
{
    esp_zb_platform_config_t config = {
        .radio_config = ESP_ZB_DEFAULT_RADIO_CONFIG(),
        .host_config  = ESP_ZB_DEFAULT_HOST_CONFIG(),
    };
    ESP_ERROR_CHECK(esp_zb_platform_config(&config));
    maint_serial_start();
    ble_log_start_if_enabled();

    /* modalita' di risposta salvata (EP8): prima di create_endpoints, che ne usa il valore */
    bool echo = echo_load();
    s_map[M_ECHO].value = echo ? 1.0f : 0.0f;
    s_map[M_ECHO].valid = true;
    s_map[M_ECHO].dirty = true;
    cnw_set_reply_always(echo);

    gpio_install_isr_service(0);
    xTaskCreate(factory_reset_task, "factory_rst", 2048, NULL, 1, NULL);
    xTaskCreate(zb_watchdog_task, "zb_wdt", 2048, NULL, 2, NULL);
    xTaskCreate(esp_zb_task, "Zigbee_main", 8192, NULL, 5, NULL);
}
