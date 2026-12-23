"""Auto Batch Doser (hw1.0 and hw2.1): talks to the doser's STM32 over the Grove UART."""

import esphome.codegen as cg
from esphome.components import switch, uart
import esphome.config_validation as cv
from esphome.const import CONF_ID

CODEOWNERS = ["@ChillingSilence"]
DEPENDENCIES = ["uart"]
MULTI_CONF = True

CONF_AUTO_BATCH_DOSER_ID = "auto_batch_doser_id"
CONF_DIRECTIONS = "directions"

auto_batch_doser_ns = cg.esphome_ns.namespace("auto_batch_doser")
AutoBatchDoser = auto_batch_doser_ns.class_("AutoBatchDoser", cg.Component, uart.UARTDevice)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(AutoBatchDoser),
            # Each pump's direction switch. The doser forgets them whenever it restarts.
            cv.Optional(CONF_DIRECTIONS): cv.ensure_list(cv.use_id(switch.Switch)),
        }
    )
    .extend(uart.UART_DEVICE_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "auto_batch_doser", baud_rate=115200, require_tx=True, require_rx=True
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    for direction in config.get(CONF_DIRECTIONS, []):
        cg.add(var.add_direction(await cg.get_variable(direction)))
