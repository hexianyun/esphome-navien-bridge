import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins
from esphome.components import number, switch
from esphome.const import CONF_ID

CODEOWNERS = ["@local"]

navien_ns = cg.esphome_ns.namespace("navien_bus")
NavienBus = navien_ns.class_("NavienBus", cg.PollingComponent)
NavienSwitch = navien_ns.class_("NavienSwitch", switch.Switch, cg.Component)
NavienNumber = navien_ns.class_("NavienNumber", number.Number, cg.Component)

CONF_RX_A_PIN = "rx_a_pin"
CONF_TX_A_PIN = "tx_a_pin"
CONF_RX_B_PIN = "rx_b_pin"
CONF_TX_B_PIN = "tx_b_pin"
CONF_RELAY1_PIN = "relay1_pin"
CONF_RELAY2_PIN = "relay2_pin"
CONF_AUTO_INSERT = "auto_insert"
CONF_NAVIEN_ID = "navien_bus_id"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(NavienBus),
        cv.Required(CONF_RX_A_PIN): pins.gpio_input_pin_schema,
        cv.Required(CONF_TX_A_PIN): pins.gpio_output_pin_schema,
        cv.Required(CONF_RX_B_PIN): pins.gpio_input_pin_schema,
        cv.Required(CONF_TX_B_PIN): pins.gpio_output_pin_schema,
        cv.Required(CONF_RELAY1_PIN): pins.gpio_output_pin_schema,
        cv.Required(CONF_RELAY2_PIN): pins.gpio_output_pin_schema,
        cv.Optional(CONF_AUTO_INSERT, default=False): cv.boolean,
    }
).extend(cv.polling_component_schema("1s"))


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    pin = await cg.gpio_pin_expression(config[CONF_RX_A_PIN])
    cg.add(var.set_rx_a_pin(pin))
    pin = await cg.gpio_pin_expression(config[CONF_TX_A_PIN])
    cg.add(var.set_tx_a_pin(pin))
    pin = await cg.gpio_pin_expression(config[CONF_RX_B_PIN])
    cg.add(var.set_rx_b_pin(pin))
    pin = await cg.gpio_pin_expression(config[CONF_TX_B_PIN])
    cg.add(var.set_tx_b_pin(pin))
    pin = await cg.gpio_pin_expression(config[CONF_RELAY1_PIN])
    cg.add(var.set_relay1_pin(pin))
    pin = await cg.gpio_pin_expression(config[CONF_RELAY2_PIN])
    cg.add(var.set_relay2_pin(pin))
    cg.add(var.set_auto_insert(config[CONF_AUTO_INSERT]))
