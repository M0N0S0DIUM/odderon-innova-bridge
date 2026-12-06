"""Optional MQTT publisher for Odderon Lab / Olsa / Drive Recorder integration."""

from __future__ import annotations

import json
from typing import Any


def publish_json(
    broker: str,
    topic: str,
    payload: dict[str, Any],
    port: int = 1883,
    retain: bool = False,
) -> None:
    import paho.mqtt.publish as publish

    publish.single(
        topic=topic,
        payload=json.dumps(payload),
        hostname=broker,
        port=port,
        retain=retain,
    )
