/*
 * config.h - Costanti del firmware fancoil_cnwired (fan coil Daikin FWT via CN_WIR)
 *
 * Pin allineati allo schema in hardware/ (PCB definitivo, ESP32-H2-MINI-1-N4, 17/11/2026):
 *   IO5  <- drain di Q2 (2N7002), pull-up R8 10k verso 3,3 V. Il gate di Q2 e' sul pin 4
 *           del CN_WIR (dati dall'unita', 5 V), con R4 100k verso GND. Ingresso INVERTITO:
 *           linea alta (riposo) = Q2 acceso = IO5 basso.
 *   IO4  -> gate di Q1 (2N7002, R9 100k gate->GND), drain sul pin 2 del CN_WIR:
 *           GPIO alto = linea bassa (uscita invertita)
 *   IO9  pulsante BOOT (factory reset), IO22 LED di stato (vedi led.h)
 * IO4/IO5 non sono pin di strapping.
 */

#pragma once

/* Versione (Basic 0x4000): stringa ZCL, primo byte = lunghezza.
 * Tenere uguale a PROJECT_VER in firmware/CMakeLists.txt. */
#define FW_SW_BUILD_ID           "\x06""v1.0.1"

/* ------------------------------------------------------------------ */
/*  CN_WIR                                                             */
/* ------------------------------------------------------------------ */
#define CNW_RX_GPIO              5
#define CNW_TX_GPIO              4

/* 1 = segnale RX invertito dall'interfaccia (MOSFET Q2 sul PCB definitivo): l'RMT lo
 * reinverte in ingresso (flags.invert_in), cosi' la decodifica lavora sui livelli della linea.
 * 0 = ingresso non invertito (partitore resistivo, come nelle prime prove). */
#define CNW_RX_INVERTED          1

/* Tempi di trasmissione (us): driver di riferimento (Faikout / port ESPHome),
 * verificati sull'FWT con lo sketch Arduino di test (vedi docs/PROTOCOL.md). */
#define CNW_T_SYNC_US            2600
#define CNW_T_START_US           1000
#define CNW_T_SPACE_US           300
#define CNW_T_BIT0_US            400
#define CNW_T_BIT1_US            1000
#define CNW_T_IDLE_US            16000
#define CNW_T_TERM_US            2000

/* Risposta: 25 ms dopo la fine dell'ultimo bit della trama dell'unita'
 * (il trailer dell'unita' finisce a ~18,5 ms). Valore usato nelle prove con lo sketch. */
#define CNW_REPLY_DELAY_US       25000

/* Ricezione RMT: fine trama quando la linea resta ferma per CNW_RX_IDLE_US.
 * Il livello piu' lungo dentro una trama e' il sync (~2,6 ms); il trailer
 * dell'unita' ha 16 ms di alto dopo l'ultimo bit, quindi 8 ms chiudono la
 * ricezione subito dopo il 64esimo bit. */
#define CNW_RX_IDLE_US           8000
#define CNW_RX_GLITCH_NS         1500

/* Un comando e' applicato dall'unita' solo dopo 3 frame uguali accettati
 * (verificato). Si ripete finche' lo stato non lo conferma, al massimo
 * CNW_CMD_MAX_SENDS invii o CNW_CMD_TIMEOUT_MS, poi si rinuncia. */
#define CNW_CMD_MAX_SENDS        9
#define CNW_CMD_TIMEOUT_MS       60000

/* Modalita' "rispondi sempre" (EP8): in assenza di comandi si risponde con lo
 * stato attuale alle trame di stato, come il port ESPHome. Se a 1 si risponde
 * anche ai report, come Faikout originale. Mai provato sull'FWT: va verificato. */
#define CNW_ECHO_ON_REPORTS      0

/* Senza trame dall'unita' per questo tempo il collegamento e' considerato perso. */
#define CNW_LINK_TIMEOUT_MS      10000

/* Range del set-point esposto a HA (16 e 30 C verificati sull'FWT via filo). */
#define CNW_SETPOINT_MIN         16
#define CNW_SETPOINT_MAX         30

/* ------------------------------------------------------------------ */
/*  Diagnostica                                                        */
/* ------------------------------------------------------------------ */
#define STATUS_LOG_PERIOD_MS     30000
