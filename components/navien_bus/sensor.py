import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    DEVICE_CLASS_TEMPERATURE,
    STATE_CLASS_MEASUREMENT,
    UNIT_CELSIUS,
)
from . import CONF_NAVIEN_ID, NavienBus

DEPENDENCIES = ["navien_bus"]

CONF_KIND = "kind"

CONFIG_SCHEMA = sensor.sensor_schema(
    unit_of_measurement=UNIT_CELSIUS,
    accuracy_decimals=0,
    device_class=DEVICE_CLASS_TEMPERATURE,
    state_class=STATE_CLASS_MEASUREMENT,
).extend(
    {
        cv.GenerateID(CONF_NAVIEN_ID): cv.use_id(NavienBus),
        cv.Required(CONF_KIND): cv.one_of("water", "setpoint", lower=True),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_NAVIEN_ID])
    var = await sensor.new_sensor(config)
    if config[CONF_KIND] == "water":
        cg.add(hub.set_water_sensor(var))
    else:
        cg.add(hub.set_setpoint_sensor(var))
