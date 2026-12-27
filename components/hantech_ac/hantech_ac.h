#pragma once
#include <cmath>
#include <vector>
#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/components/climate/climate.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/uart/uart.h"

namespace esphome {
namespace hantech_ac {

static const char *const TAG = "hantech_ac";

class HantechClimate : public climate::Climate, public Component, public uart::UARTDevice {
 public:
  void set_sensor(sensor::Sensor *s) { this->sensor_ = s; }

  void setup() override {
    this->mode = climate::CLIMATE_MODE_OFF;
    this->target_temperature = 22;
    if (this->sensor_ != nullptr) {
      this->sensor_->add_on_state_callback([this](float v) {
        this->current_temperature = v;
        this->publish_state();
      });
      this->current_temperature = this->sensor_->state;
    }
  }

  void loop() override {
    uint8_t c;
    while (this->available() && this->read_byte(&c)) {
      if (this->rx_.empty() && c != 0xBB)
        continue;
      this->rx_.push_back(c);
      if (this->rx_.size() >= 5) {
        size_t total = this->rx_[4] + 6;
        if (total > 80) {
          this->rx_.clear();
        } else if (this->rx_.size() >= total) {
          this->parse_();
          this->rx_.clear();
        }
      }
    }
    if (millis() - this->last_poll_ >= 5000) {
      this->last_poll_ = millis();
      // Statusabfrage wie vom Originalstick
      static const uint8_t POLL[] = {0xBB, 0x00, 0x01, 0x04, 0x02, 0x01, 0x00, 0xBD};
      this->write_array(POLL, sizeof(POLL));
    }
  }

  climate::ClimateTraits traits() override {
    climate::ClimateTraits t;
    t.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE);
    t.set_supported_modes({climate::CLIMATE_MODE_OFF, climate::CLIMATE_MODE_HEAT, climate::CLIMATE_MODE_COOL,
                           climate::CLIMATE_MODE_DRY, climate::CLIMATE_MODE_FAN_ONLY,
                           climate::CLIMATE_MODE_HEAT_COOL});
    t.set_visual_min_temperature(16);
    t.set_visual_max_temperature(31);
    t.set_visual_target_temperature_step(0.5f);
    t.set_visual_current_temperature_step(0.1f);
    return t;
  }

 protected:
  void control(const climate::ClimateCall &call) override {
    if (call.get_mode().has_value())
      this->mode = *call.get_mode();
    if (call.get_target_temperature().has_value())
      this->target_temperature = *call.get_target_temperature();

    bool on = this->mode != climate::CLIMATE_MODE_OFF;
    switch (this->mode) {
      case climate::CLIMATE_MODE_HEAT: this->set_mode_ = 0x01; break;
      case climate::CLIMATE_MODE_DRY: this->set_mode_ = 0x02; break;
      case climate::CLIMATE_MODE_COOL: this->set_mode_ = 0x03; break;
      case climate::CLIMATE_MODE_FAN_ONLY: this->set_mode_ = 0x07; break;
      case climate::CLIMATE_MODE_HEAT_COOL: this->set_mode_ = 0x08; break;
      default: break;  // Aus: letzten Modus beibehalten
    }
    int halves = (int) lroundf(this->target_temperature * 2);
    if (halves < 32) halves = 32;
    if (halves > 62) halves = 62;

    uint8_t f[39] = {0xBB, 0x00, 0x01, 0x03, 0x21};
    f[7] = on ? 0x64 : 0x60;
    f[8] = this->set_mode_;
    f[9] = 0x50 | (31 - halves / 2);
    f[11] = (halves % 2) ? 0x02 : 0x00;
    f[33] = 0x80;
    for (int i = 0; i < 38; i++)
      f[38] ^= f[i];
    this->write_array(f, sizeof(f));
    this->publish_state();
  }

  void parse_() {
    uint8_t x = 0;
    for (uint8_t b : this->rx_)
      x ^= b;
    if (x != 0) {
      ESP_LOGW(TAG, "Pruefsumme falsch");
      return;
    }
    const auto &d = this->rx_;
    if (d.size() != 61 || (d[3] != 0x03 && d[3] != 0x04))
      return;

    static const climate::ClimateMode MODES[] = {
        climate::CLIMATE_MODE_COOL, climate::CLIMATE_MODE_FAN_ONLY, climate::CLIMATE_MODE_DRY,
        climate::CLIMATE_MODE_HEAT, climate::CLIMATE_MODE_HEAT_COOL};
    static const uint8_t SET_CODES[] = {0x03, 0x07, 0x02, 0x01, 0x08};
    int m = d[7] & 0x0F;
    if (m >= 1 && m <= 5) {
      this->set_mode_ = SET_CODES[m - 1];
      this->mode = (d[7] & 0x10) ? MODES[m - 1] : climate::CLIMATE_MODE_OFF;
    }
    this->target_temperature = 16 + (d[8] & 0x0F) + ((d[9] & 0x02) ? 0.5f : 0.0f);
    if (this->sensor_ == nullptr)
      this->current_temperature = (((d[17] << 8) | d[18]) / 374.0f - 32.0f) / 1.8f;
    this->publish_state();
  }

  sensor::Sensor *sensor_{nullptr};
  std::vector<uint8_t> rx_;
  uint32_t last_poll_{0};
  uint8_t set_mode_{0x01};
};

}  // namespace hantech_ac
}  // namespace esphome
