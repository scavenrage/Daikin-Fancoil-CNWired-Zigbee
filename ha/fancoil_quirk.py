"""Scavenrage FancoilCNWired (fan coil Daikin FWT via connettore CN_WIR): nomi delle entità.

Firmware: firmware/main/zigbee.c. I Numeri (EP2-4, Analog Output) e il sensore
"Unità collegata" (EP9, Binary Input) prendono il nome dall'attributo description:
qui si danno i nomi agli interruttori On/Off e alla temperatura ambiente.
Scritto per zha-quirks 2.4.1 (QuirkBuilder).
"""

from typing import Final

import zigpy.types as t
from zigpy.zcl.clusters.general import BinaryInput, OnOff
from zigpy.zcl.clusters.measurement import TemperatureMeasurement
from zigpy.zcl.foundation import BaseAttributeDefs, ZCLAttributeDef

from zhaquirks.builder import EntityType, QuirkBuilder, SensorDeviceClass, UnitOfTime
from zhaquirks.clusters import CustomCluster


class FancoilDiag(CustomCluster):
    """Cluster diagnostico privato (EP1)."""

    cluster_id: t.uint16_t = 0xFF11
    name: str = "Fancoil Diag"
    ep_attribute: str = "fancoil_diag"

    class AttributeDefs(BaseAttributeDefs):
        """Attribute definitions."""

        # is_manufacturer_specific=False: sul firmware l'attributo e' registrato senza
        # codice costruttore, e zigpy per i cluster 0xFC00+ lo aggiungerebbe ai frame.
        uptime_s: Final = ZCLAttributeDef(
            id=0x0000, type=t.uint32_t, access="rp", is_manufacturer_specific=False
        )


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
    .replaces(FancoilDiag)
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

# Secondi dall'avvio: il firmware lo invia da solo ogni 5 minuti, quindi niente reporting_config.
builder = builder.sensor(
    attribute_name=FancoilDiag.AttributeDefs.uptime_s.name,
    cluster_id=FancoilDiag.cluster_id,
    endpoint_id=1,
    entity_type=EntityType.DIAGNOSTIC,
    device_class=SensorDeviceClass.DURATION,
    unit=UnitOfTime.SECONDS,
    translation_key="uptime",
    fallback_name="Uptime",
)

builder.add_to_registry()
