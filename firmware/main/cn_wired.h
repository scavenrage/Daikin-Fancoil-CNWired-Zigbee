/*
 * cn_wired.h - Protocollo CN_WIRED ("Daikin wired 64") sul connettore CN_WIR del fan coil FWT
 *
 * Unico modulo che conosce il bus. Ricezione e trasmissione con la periferica RMT,
 * un task dedicato possiede tutto lo stato del protocollo. Zigbee non viene mai
 * chiamato da qui: i valori passano a zigbee.c solo in memoria (zigbee_notify_*),
 * i comandi arrivano da zigbee.c tramite una coda (cnw_command).
 *
 * Protocollo e comportamento dell'unita': docs/PROTOCOL.md (verificato
 * sull'FWT04CATNMV1).
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/* Codici esposti a HA (Numero "Modo" e "Ventola"), scelti con l'utente il 17/11/2026.
 * 0 = valore riportato dall'unita' ma non previsto (es. modo auto 0x08). */
enum {
    CNW_MODE_COOL = 1,
    CNW_MODE_HEAT = 2,
    CNW_MODE_FAN  = 3,
    CNW_MODE_DRY  = 4,
};

enum {
    CNW_FAN_AUTO  = 1,
    CNW_FAN_LOW   = 2,
    CNW_FAN_MED   = 3,
    CNW_FAN_HIGH  = 4,
    CNW_FAN_QUIET = 5,
    CNW_FAN_TURBO = 6,
};

/* Campi comandabili da HA */
typedef enum {
    CNW_F_POWER = 0,   /* 0/1                                   */
    CNW_F_SETPOINT,    /* gradi C interi                         */
    CNW_F_MODE,        /* CNW_MODE_*                             */
    CNW_F_FAN,         /* CNW_FAN_*                              */
    CNW_F_SWING,       /* 0/1                                    */
    CNW_F_SLEEP,       /* 0/1                                    */
} cnw_field_t;

/* Stato dell'unita' tradotto per HA */
typedef struct {
    bool    power;
    uint8_t setpoint;  /* gradi C                                 */
    uint8_t mode;      /* CNW_MODE_*, 0 = non previsto            */
    uint8_t fan;       /* CNW_FAN_*, 0 = non previsto             */
    bool    swing;
    bool    sleep;
} cnw_state_t;

typedef struct {
    uint32_t rx_status;     /* trame di stato (tipo 1) valide              */
    uint32_t rx_report;     /* trame di report (tipo 0) valide             */
    uint32_t rx_other;      /* trame valide di tipo sconosciuto            */
    uint32_t rx_bad_crc;    /* 64 bit ricevuti ma checksum errato          */
    uint32_t tx_cmd;        /* invii di comando                            */
    uint32_t tx_echo;       /* invii di "status confirm" (modalita' B)     */
    uint32_t cmd_ok;        /* comandi confermati dallo stato              */
    uint32_t cmd_failed;    /* comandi abbandonati (invii/tempo esauriti)  */
    uint32_t cmd_ir_cancel; /* comandi annullati da un cambio da telecomando */
} cnw_stats_t;

/** Configura RMT RX/TX e avvia il task del protocollo. Una sola volta, prima di zigbee_start(). */
esp_err_t cnw_init(int rx_gpio, int tx_gpio);

/** Richiede un cambio da HA (sicura da qualunque task, non blocca). */
void cnw_command(cnw_field_t field, int value);

/** Attiva/disattiva la risposta continua con lo stato attuale (modalita' B). */
void cnw_set_reply_always(bool on);

/** true se l'unita' ha mandato una trama negli ultimi CNW_LINK_TIMEOUT_MS. */
bool cnw_link_ok(void);

/** Copia dei contatori (per il log di stato). */
void cnw_get_stats(cnw_stats_t *out);
