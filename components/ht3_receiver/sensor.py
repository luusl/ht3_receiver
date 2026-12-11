# SPDX-License-Identifier: GPL-3.0-or-later
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor

from . import HT3_LISTENER_SCHEMA, Ht3Listener, ht3_receiver_ns, register_listener

Ht3Sensor = ht3_receiver_ns.class_("Ht3Sensor", sensor.Sensor, Ht3Listener)

CONF_OFFSET = "offset"
CONF_SIZE = "size"
CONF_SIGNED = "signed"
CONF_DIVISOR = "divisor"
CONF_MASK = "mask"
CONF_SKIP_INVALID = "skip_invalid"
CONF_MAX_RAW = "max_raw"

CONFIG_SCHEMA = (
    sensor.sensor_schema(Ht3Sensor, accuracy_decimals=1)
    .extend(HT3_LISTENER_SCHEMA)
    .extend(
        {
            # payload position, same numbering as the python decoder (raw_index - header size)
            cv.Required(CONF_OFFSET): cv.int_range(min=0, max=255),
            cv.Optional(CONF_SIZE, default=2): cv.one_of(1, 2, 3, 4, int=True),
            cv.Optional(CONF_SIGNED, default=False): cv.boolean,
            cv.Optional(CONF_DIVISOR, default=1.0): cv.positive_float,
            # AND-mask applied to the raw value (e.g. 0x03 for a mode field)
            cv.Optional(CONF_MASK, default=0): cv.hex_uint32_t,
            # NaN for the "sensor not available" markers 0xFF/0xFFFF/0x8000/32000.
            # Default: on for 2 byte values.
            cv.Optional(CONF_SKIP_INVALID): cv.boolean,
            # raw values above this are NaN (e.g. 0x6FFF for DHW temperatures)
            cv.Optional(CONF_MAX_RAW): cv.hex_uint32_t,
        }
    )
)


async def to_code(config):
    var = await sensor.new_sensor(config)
    await register_listener(var, config)
    cg.add(var.set_offset(config[CONF_OFFSET]))
    cg.add(var.set_size(config[CONF_SIZE]))
    cg.add(var.set_signed(config[CONF_SIGNED]))
    cg.add(var.set_divisor(config[CONF_DIVISOR]))
    cg.add(var.set_mask(config[CONF_MASK]))
    cg.add(var.set_skip_invalid(config.get(CONF_SKIP_INVALID, config[CONF_SIZE] == 2)))
    if CONF_MAX_RAW in config:
        cg.add(var.set_max_raw(config[CONF_MAX_RAW]))
