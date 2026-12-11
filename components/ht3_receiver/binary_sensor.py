# SPDX-License-Identifier: GPL-3.0-or-later
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor

from . import HT3_LISTENER_SCHEMA, Ht3Listener, ht3_receiver_ns, register_listener

Ht3BinarySensor = ht3_receiver_ns.class_(
    "Ht3BinarySensor", binary_sensor.BinarySensor, Ht3Listener
)

CONF_OFFSET = "offset"
CONF_BIT = "bit"
CONF_MASK = "mask"

CONFIG_SCHEMA = cv.All(
    binary_sensor.binary_sensor_schema(Ht3BinarySensor)
    .extend(HT3_LISTENER_SCHEMA)
    .extend(
        {
            cv.Required(CONF_OFFSET): cv.int_range(min=0, max=255),
            cv.Optional(CONF_BIT): cv.int_range(min=0, max=7),
            # alternative to `bit`: ON if (byte & mask) != 0
            cv.Optional(CONF_MASK): cv.hex_uint8_t,
        }
    ),
    cv.has_exactly_one_key(CONF_BIT, CONF_MASK),
)


async def to_code(config):
    var = await binary_sensor.new_binary_sensor(config)
    await register_listener(var, config)
    cg.add(var.set_offset(config[CONF_OFFSET]))
    mask = config[CONF_MASK] if CONF_MASK in config else (1 << config[CONF_BIT])
    cg.add(var.set_mask(mask))
