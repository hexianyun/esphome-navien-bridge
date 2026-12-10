import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor
from . import CONF_NAVIEN_ID, NavienBus

DEPENDENCIES = ["navien_bus"]

CONF_KIND = "kind"

CONFIG_SCHEMA = binary_sensor.binary_sensor_schema().extend(
    {
        cv.GenerateID(CONF_NAVIEN_ID): cv.use_id(NavienBus),
        cv.Required(CONF_KIND): cv.one_of("power", "burning", "inserted", lower=True),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_NAVIEN_ID])
    var = await binary_sensor.new_binary_sensor(config)
    kind = config[CONF_KIND]
    if kind == "power":
        cg.add(hub.set_power_binary(var))
    elif kind == "burning":
        cg.add(hub.set_burning_binary(var))
    else:
        cg.add(hub.set_inserted_binary(var))
