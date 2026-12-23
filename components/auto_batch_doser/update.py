"""The doser firmware bundled into this build, offered as an update in Home Assistant."""

from pathlib import Path
import re
import struct
import zlib

import esphome.codegen as cg
from esphome.components import update
import esphome.config_validation as cv
from esphome.const import CONF_RAW_DATA_ID, DEVICE_CLASS_FIRMWARE
from esphome.core import CORE

from . import CONF_AUTO_BATCH_DOSER_ID, AutoBatchDoser, auto_batch_doser_ns

DEPENDENCIES = ["auto_batch_doser"]

CONF_FIRMWARE = "firmware"
CONF_HARDWARE = "hardware"

# Which doser board this ESPHome build is for. Both run firmware 6.0.0 and up, and each
# image says which board it's built for (the doser's bootloader checks that too).
HARDWARE = {
    "1.0": "hw1.0",  # 4 pumps
    "2.1": "hw2.1",  # 6 pumps
}

# The doser firmware runs behind a 16 KB bootloader on the STM32F401RC
APP_START = 0x08004000
APP_END = 0x08040000
RAM_START = 0x20000000
RAM_END = 0x20010000
# The board tag sits just past the vector table: "ABDI", board[8], version[8]
INFO_OFFSET = 0x200
INFO_MAGIC = 0x49444241
BUNDLED_DIR = Path(__file__).parent / "firmware"

DoserFirmwareUpdate = auto_batch_doser_ns.class_(
    "DoserFirmwareUpdate",
    update.UpdateEntity,
    cg.Component,
    cg.Parented.template(AutoBatchDoser),
)


def _hardware(value):
    value = cv.string(value)  # "hardware: 1.0" arrives as a number
    if value not in HARDWARE:
        raise cv.Invalid(f"hardware must be one of {', '.join(HARDWARE)} (the doser board revision)")
    return value


def _firmware_path(config) -> Path:
    if CONF_FIRMWARE in config:
        return Path(CORE.relative_config_path(str(config[CONF_FIRMWARE])))
    pattern = f"ABD_hwV{config[CONF_HARDWARE].replace('.', '-')}_FW*.bin"
    found = sorted(BUNDLED_DIR.glob(pattern))
    if len(found) != 1:
        raise cv.Invalid(f"Expected one doser firmware {pattern} in {BUNDLED_DIR}, found {len(found)}")
    return found[0]


def _read_firmware(path: Path, board: str) -> tuple[bytes, str]:
    data = path.read_bytes()
    data += b"\xff" * (-len(data) % 4)  # the bootloader writes whole words
    if not INFO_OFFSET + 20 <= len(data) <= APP_END - APP_START:
        raise cv.Invalid(f"{path.name} is {len(data)} bytes, which doesn't fit on the doser")
    sp, pc = struct.unpack_from("<II", data)
    if not (RAM_START < sp <= RAM_END and APP_START <= pc < APP_START + len(data) and pc & 1):
        raise cv.Invalid(
            f"{path.name} isn't doser firmware built to run behind the bootloader "
            f"(it has to be linked at {APP_START:#010x})"
        )
    magic, tag_board, tag_version = struct.unpack_from("<I8s8s", data, INFO_OFFSET)
    tag_board = tag_board.rstrip(b"\0").decode(errors="replace")
    tag_version = tag_version.rstrip(b"\0").decode(errors="replace")
    if magic != INFO_MAGIC:
        raise cv.Invalid(f"{path.name} has no board tag, so the doser's bootloader would refuse it")
    if tag_board != board:
        raise cv.Invalid(f"{path.name} is firmware for {tag_board}, not {board}")
    match = re.search(rb"FW:(\d+(?:\.\d+)*) (hw[\d.]+)\n", data)
    if match is None:
        raise cv.Invalid(f"Couldn't find the 'FW:x.y.z {board}' version string in {path.name}")
    version, fw_board = match.group(1).decode(), match.group(2).decode()
    if (version, fw_board) != (tag_version, tag_board):
        raise cv.Invalid(
            f"{path.name} says FW:{version} {fw_board} but its board tag says {tag_version} {tag_board}"
        )
    return data, version


def _validate(config):
    _read_firmware(_firmware_path(config), HARDWARE[config[CONF_HARDWARE]])
    return config


CONFIG_SCHEMA = cv.All(
    update.update_schema(DoserFirmwareUpdate, device_class=DEVICE_CLASS_FIRMWARE)
    .extend(
        {
            cv.GenerateID(CONF_AUTO_BATCH_DOSER_ID): cv.use_id(AutoBatchDoser),
            cv.Required(CONF_HARDWARE): _hardware,
            cv.Optional(CONF_FIRMWARE): cv.file_,
            cv.GenerateID(CONF_RAW_DATA_ID): cv.declare_id(cg.uint8),
        }
    )
    .extend(cv.COMPONENT_SCHEMA),
    _validate,
)


async def to_code(config):
    var = await update.new_update(config)
    await cg.register_component(var, config)
    await cg.register_parented(var, config[CONF_AUTO_BATCH_DOSER_ID])
    doser = await cg.get_variable(config[CONF_AUTO_BATCH_DOSER_ID])
    cg.add(doser.set_update(var))

    board = HARDWARE[config[CONF_HARDWARE]]
    data, version = _read_firmware(_firmware_path(config), board)
    raw = cg.progmem_array(config[CONF_RAW_DATA_ID], list(data))
    cg.add(var.set_firmware(raw, len(data), zlib.crc32(data) & 0xFFFFFFFF, version, board))
