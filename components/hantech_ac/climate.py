import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import climate, sensor, uart
from esphome.const import CONF_SENSOR

DEPENDENCIES = ["uart"]
AUTO_LOAD = ["sensor"]

ns = cg.esphome_ns.namespace("hantech_ac")
HantechClimate = ns.class_("HantechClimate", climate.Climate, cg.Component, uart.UARTDevice)

CONFIG_SCHEMA = (
    climate.climate_schema(HantechClimate)
    .extend({cv.Optional(CONF_SENSOR): cv.use_id(sensor.Sensor)})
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
