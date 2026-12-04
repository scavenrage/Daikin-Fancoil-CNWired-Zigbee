/*
 * zigbee.h - Ponte tra il fan coil (cn_wired.c) e la rete Zigbee/ZHA
 *
 * Mappatura scelta con l'utente il 17/11/2026 (niente entita' climate di HA):
 *   EP1  On/Off                  -> Accensione
 *   EP2  Analog Output (Numero)  -> Set-point (16-30 C)
 *   EP3  Analog Output (Numero)  -> Modo: 1 raffreddamento, 2 caldo, 3 ventilazione, 4 deumidifica
 *   EP4  Analog Output (Numero)  -> Ventola: 1 auto, 2 bassa, 3 media, 4 alta, 5 quiet, 6 turbo
 *   EP5  Temperature Measurement -> Temperatura ambiente (dai report di tipo 0)
 *   EP6  On/Off                  -> Swing
 *   EP7  On/Off                  -> Sleep
 *   EP8  On/Off                  -> Rispondi sempre (modalita' B, salvata in NVS)
 *   EP9  Binary Input            -> Unita' collegata
 *   EP20-23 On/Off               -> manutenzione BLE / PROG / RESCRED / LOG
 *
 * Gli attributi riportano solo lo stato confermato dall'unita' (vedi zigbee.c).
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "cn_wired.h"

/** Avvia piattaforma e task Zigbee. Una sola volta da app_main(), dopo cnw_init(). */
void zigbee_start(void);

/** true se il dispositivo e' in rete e il coordinator ha risposto all'ultimo keepalive. */
bool zigbee_is_ready(void);

/**
 * Stato dell'unita' ricevuto dal bus. Solo memoria, sicura da qualunque task.
 * force = true: scavalca la finestra di attesa dopo un comando da HA (comando
 * confermato, annullato o abbandonato: HA deve tornare allo stato vero).
 */
void zigbee_notify_unit_state(const cnw_state_t *s, bool force);

/** Temperatura ambiente dai report dell'unita' (gradi C interi). Solo memoria. */
void zigbee_notify_room_temp(int celsius);

/** Collegamento con l'unita' (trame ricevute di recente). Solo memoria. */
void zigbee_notify_link(bool connected);

/** Numero di report inviati al coordinator dall'avvio (per il log di stato). */
uint32_t zigbee_reports_sent(void);
