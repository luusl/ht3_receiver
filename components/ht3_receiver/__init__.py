# SPDX-License-Identifier: GPL-3.0-or-later
"""ESPHome external component: passive receiver for Junkers/Bosch HT3 (Heatronic/EMS) bus.

C++ port of the 'pure raw-data' decoding path of https://github.com/norberts1/hometop_HT3
(GPL-3.0, (c) Norbert S.) for the receive-only HT3_Mini_Adapter / HT3_Micro_Adapter.
"""
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import uart
from esphome.const import CONF_ID

CODEOWNERS = []
DEPENDENCIES = ["uart"]
AUTO_LOAD = ["sensor", "binary_sensor", "text_sensor"]

ht3_receiver_ns = cg.esphome_ns.namespace("ht3_receiver")
Ht3Receiver = ht3_receiver_ns.class_("Ht3Receiver", cg.Component, uart.UARTDevice)
Ht3Listener = ht3_receiver_ns.class_("Ht3Listener")

CONF_HT3_RECEIVER_ID = "ht3_receiver_id"
CONF_IDLE_FLUSH = "idle_flush"
CONF_LOG_TELEGRAMS = "log_telegrams"
CONF_LOG_RAW = "log_raw"
CONF_MESSAGE_ID = "message_id"
CONF_SOURCE = "source"
CONF_TARGET = "target"

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(Ht3Receiver),
            # After this much bus silence the buffered bytes are decoded even if the
            # 40 byte look-ahead of the original algorithm has not been filled.
            cv.Optional(
                CONF_IDLE_FLUSH, default="10ms"
            ): cv.positive_time_period_microseconds,
            # Log every decoded telegram with its hometop_HT3 message id (INFO).
            cv.Optional(CONF_LOG_TELEGRAMS, default=False): cv.boolean,
            # Log every received byte (hex, idle-separated chunks). Only for capturing a bus trace.
            cv.Optional(CONF_LOG_RAW, default=False): cv.boolean,
        }
    )
    .extend(uart.UART_DEVICE_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "ht3_receiver",
    baud_rate=9600,
    require_rx=True,
    data_bits=8,
    parity="NONE",
    stop_bits=1,
)

# Schema fragment shared by every platform
HT3_LISTENER_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_HT3_RECEIVER_ID): cv.use_id(Ht3Receiver),
        # message id as used by hometop_HT3 (24, 25, 52, 367, 677, ...)
        cv.Required(CONF_MESSAGE_ID): cv.int_range(min=1, max=65791),
        # optional sender filter, e.g. 0x08 (= 0x88 on the wire, the boiler)
        cv.Optional(CONF_SOURCE): cv.hex_uint8_t,
        # optional destination filter (0 = broadcast)
        cv.Optional(CONF_TARGET): cv.hex_uint8_t,
    }
)


async def register_listener(var, config):
    hub = await cg.get_variable(config[CONF_HT3_RECEIVER_ID])
    cg.add(var.set_message_id(config[CONF_MESSAGE_ID]))
    if CONF_SOURCE in config:
        cg.add(var.set_source(config[CONF_SOURCE]))
    if CONF_TARGET in config:
        cg.add(var.set_target(config[CONF_TARGET]))
    cg.add(hub.register_listener(var))


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    cg.add(var.set_idle_flush_us(config[CONF_IDLE_FLUSH].total_microseconds))
    cg.add(var.set_log_telegrams(config[CONF_LOG_TELEGRAMS]))
    cg.add(var.set_log_raw(config[CONF_LOG_RAW]))
