# SPDX-License-Identifier: GPL-3.0-or-later
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text_sensor

from . import HT3_LISTENER_SCHEMA, Ht3Listener, ht3_receiver_ns, register_listener

Ht3TextSensor = ht3_receiver_ns.class_(
    "Ht3TextSensor", text_sensor.TextSensor, Ht3Listener
)

CONF_OFFSET = "offset"
CONF_SIZE = "size"
CONF_MASK = "mask"
CONF_MAP = "map"

# Without `offset` the sensor shows the raw hex of the last telegram with this message id
# (diagnostics). With `offset` + `map` the byte is translated to a label, like EMS-ESP enums:
#   offset: 0
#   map: {1: nofrost, 2: eco, 3: heat}
_SCHEMA = (
    text_sensor.text_sensor_schema(Ht3TextSensor)
    .extend(HT3_LISTENER_SCHEMA)
    .extend(
        {
            cv.Optional(CONF_OFFSET): cv.int_range(min=0, max=255),
            cv.Optional(CONF_SIZE, default=1): cv.one_of(1, 2, 3, 4, int=True),
            cv.Optional(CONF_MASK, default=0): cv.hex_uint32_t,
            cv.Optional(CONF_MAP): cv.Schema({cv.uint32_t: cv.string}),
        }
    )
)


def _check(config):
    if CONF_MAP in config and CONF_OFFSET not in config:
        raise cv.Invalid("'map' requires 'offset'")
    return config


CONFIG_SCHEMA = cv.All(_SCHEMA, _check)


async def to_code(config):
    var = await text_sensor.new_text_sensor(config)
    await register_listener(var, config)
    if CONF_OFFSET in config:
        cg.add(var.set_offset(config[CONF_OFFSET]))
        cg.add(var.set_size(config[CONF_SIZE]))
        cg.add(var.set_mask(config[CONF_MASK]))
        for key, label in config.get(CONF_MAP, {}).items():
            cg.add(var.add_mapping(key, label))
