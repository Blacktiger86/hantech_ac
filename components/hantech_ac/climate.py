import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import climate, select, sensor, uart
from esphome.const import CONF_SENSOR

DEPENDENCIES = ["uart"]
AUTO_LOAD = ["sensor", "select"]

ns = cg.esphome_ns.namespace("hantech_ac")
HantechClimate = ns.class_("HantechClimate", climate.Climate, cg.Component, uart.UARTDevice)
HantechVane = ns.class_("HantechVane", select.Select)

# Reihenfolge muss zu den Codes in hantech_ac.h passen
VERTICAL = ["Aus", "Oben-Unten swingen", "Oben swingen", "Unten swingen", "Oben", "Mitte", "Unten"]
HORIZONTAL = ["Aus", "Links-Rechts swingen", "Links swingen", "Mitte swingen", "Rechts swingen",
              "Links", "Mitte", "Rechts"]

CONFIG_SCHEMA = (
    climate.climate_schema(HantechClimate)
    .extend(
        {
            cv.Optional(CONF_SENSOR): cv.use_id(sensor.Sensor),
            cv.Optional("vertical_vane"): select.select_schema(HantechVane),
            cv.Optional("horizontal_vane"): select.select_schema(HantechVane),
        }
    )
    .extend(uart.UART_DEVICE_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    var = await climate.new_climate(config)
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    if CONF_SENSOR in config:
        sens = await cg.get_variable(config[CONF_SENSOR])
        cg.add(var.set_sensor(sens))
    for key, options, horizontal in (("vertical_vane", VERTICAL, False), ("horizontal_vane", HORIZONTAL, True)):
        if key in config:
            sel = await select.new_select(config[key], options=options)
            cg.add(sel.setup_vane(var, horizontal))
            cg.add(var.set_vane(sel, horizontal))
