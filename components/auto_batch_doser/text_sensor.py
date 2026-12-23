import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv

from . import CONF_AUTO_BATCH_DOSER_ID, AutoBatchDoser

DEPENDENCIES = ["auto_batch_doser"]

CONF_FIRMWARE_VERSION = "firmware_version"
CONF_CALIBRATION_STATUS = "calibration_status"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_AUTO_BATCH_DOSER_ID): cv.use_id(AutoBatchDoser),
        cv.Optional(CONF_FIRMWARE_VERSION): text_sensor.text_sensor_schema(),
        cv.Optional(CONF_CALIBRATION_STATUS): text_sensor.text_sensor_schema(),
    }
)


async def to_code(config):
    doser = await cg.get_variable(config[CONF_AUTO_BATCH_DOSER_ID])
    if sensor_config := config.get(CONF_FIRMWARE_VERSION):
        sensor = await text_sensor.new_text_sensor(sensor_config)
        cg.add(doser.set_firmware_version_text_sensor(sensor))
    if sensor_config := config.get(CONF_CALIBRATION_STATUS):
        sensor = await text_sensor.new_text_sensor(sensor_config)
        cg.add(doser.set_calibration_status_text_sensor(sensor))
