"""Scavenrage FancoilCNWired (fan coil Daikin FWT via connettore CN_WIR): nomi delle entità.

Firmware: firmware/main/zigbee.c. I Numeri (EP2-4, Analog Output) e il sensore
"Unità collegata" (EP9, Binary Input) prendono il nome dall'attributo description:
qui si danno i nomi agli interruttori On/Off e alla temperatura ambiente.
Scritto per zha-quirks 2.4.1 (QuirkBuilder).
"""

from zigpy.zcl.clusters.general import BinaryInput, OnOff
from zigpy.zcl.clusters.measurement import TemperatureMeasurement

from zhaquirks.builder import EntityType, QuirkBuilder


def _name(builder, endpoint_id, cluster_id, key, name, primary=False, enabled=True, category=None):
    """Dà un nome all'entità del cluster sull'endpoint."""
    return builder.change_entity_metadata(
        endpoint_id=endpoint_id,
        cluster_id=cluster_id,
        new_primary=primary,
        new_translation_key=key,
        new_fallback_name=name,
        new_entity_registry_enabled_default=enabled,
        new_entity_category=category,
    )


# "Handmade!" = nome del produttore nei firmware precedenti: i dispositivi gia'
# associati lo mantengono in ZHA finche' non vengono riassociati.
builder = (
    QuirkBuilder("Scavenrage", "FancoilCNWired")
    .applies_to("Handmade!", "FancoilCNWired")
)

# Comandi del fan coil (lo stato arriva solo dalla conferma dell'unità).
builder = _name(builder, 1, OnOff.cluster_id, "fancoil_power", "Accensione", primary=True)
builder = _name(builder, 5, TemperatureMeasurement.cluster_id, "room_temperature", "Temperatura ambiente")
builder = _name(builder, 6, OnOff.cluster_id, "fancoil_swing", "Swing")
builder = _name(builder, 7, OnOff.cluster_id, "fancoil_sleep", "Sleep")

# EP8 = modalità B: rispondi sempre con lo stato attuale, come il comando a parete.
# Impostazione di configurazione, spenta di default nel firmware.
builder = _name(builder, 8, OnOff.cluster_id, "reply_always", "Rispondi sempre",
                category=EntityType.CONFIG)
# EP9 = l'unità ha mandato una trama negli ultimi 10 s.
builder = _name(builder, 9, BinaryInput.cluster_id, "unit_link", "Unità collegata",
                category=EntityType.DIAGNOSTIC)

# Interruttori virtuali di manutenzione:
# EP20 = BLE (riavvia in modalità aggiornamento via Bluetooth),
# EP21 = PROG (modalità programmazione / download seriale),
# EP22 = RESCRED (cancella le credenziali Zigbee),
# EP23 = LOG (log via BLE: ON attiva e resta attivo anche dopo i riavvii, OFF o BOOT breve lo spegne).
builder = _name(builder, 20, OnOff.cluster_id, "ble_update", "BLE")
builder = _name(builder, 21, OnOff.cluster_id, "programming_mode", "PROG")
builder = _name(builder, 22, OnOff.cluster_id, "zigbee_factory_reset", "RESCRED")
builder = _name(builder, 23, OnOff.cluster_id, "ble_log", "LOG")

builder.add_to_registry()
