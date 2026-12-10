import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import switch
from esphome.const import CONF_ID
from . import CONF_NAVIEN_ID, NavienBus, NavienSwitch

DEPENDENCIES = ["navien_bus"]

CONF_KIND = "kind"
KINDS = {"override": 0, "remote_power": 1, "inserted": 2}

CONFIG_SCHEMA = switch.switch_schema(NavienSwitch).extend(
    {
        cv.GenerateID(CONF_NAVIEN_ID): cv.use_id(NavienBus),
        cv.Required(CONF_KIND): cv.one_of(*KINDS, lower=True),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_NAVIEN_ID])
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await switch.register_switch(var, config)
    cg.add(var.set_hub(hub))
    cg.add(var.set_kind(KINDS[config[CONF_KIND]]))
