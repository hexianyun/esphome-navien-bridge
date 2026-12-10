import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import number
from esphome.const import CONF_ID, DEVICE_CLASS_TEMPERATURE, UNIT_CELSIUS
from . import CONF_NAVIEN_ID, NavienBus, NavienNumber

DEPENDENCIES = ["navien_bus"]

CONFIG_SCHEMA = number.number_schema(
    NavienNumber,
    unit_of_measurement=UNIT_CELSIUS,
    device_class=DEVICE_CLASS_TEMPERATURE,
).extend(
    {
        cv.GenerateID(CONF_NAVIEN_ID): cv.use_id(NavienBus),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_NAVIEN_ID])
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await number.register_number(var, config, min_value=40, max_value=80, step=1)
    cg.add(var.set_hub(hub))
