// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"

#include "ht3_parser.h"

namespace esphome {
namespace ht3_receiver {

/// A validated telegram. `data` = payload after the header (4 bytes, 6 for EMS2 "FF" types).
struct Ht3Telegram {
  uint8_t src;      // raw sender byte (always > 0x80, e.g. 0x88 = boiler)
  uint8_t dest;     // 0x00 = broadcast
  uint32_t msgid;   // hometop_HT3 message id (24, 25, 52, 367, 677 ...)
  uint8_t offset;   // offset of the first data byte inside the complete message
  const uint8_t *data;
  size_t data_len;
  const uint8_t *raw;  // src .. crc
  size_t raw_len;
};

class Ht3Listener {
 public:
  void set_message_id(uint32_t id) { this->msgid_ = id; }
  void set_source(uint8_t src) { this->source_ = src & 0x7F; }
  void set_target(uint8_t dst) { this->target_ = dst; }

  bool matches(const Ht3Telegram &t) const {
    if (t.msgid != this->msgid_)
      return false;
    if (this->source_ >= 0 && (t.src & 0x7F) != this->source_)
      return false;
    if (this->target_ >= 0 && t.dest != this->target_)
      return false;
    return true;
  }
  virtual void on_telegram(const Ht3Telegram &t) = 0;

 protected:
  /// Big-endian read of `size` bytes at payload position `pos` (same numbering as the Python decoder,
  /// i.e. raw_index - first_payload_index). False if this (partial) message does not cover it.
  static bool extract_(const Ht3Telegram &t, uint8_t pos, uint8_t size, uint32_t &raw) {
    if (pos < t.offset)
      return false;
    size_t idx = pos - t.offset;
    if (idx + size > t.data_len)
      return false;
    raw = 0;
    for (uint8_t i = 0; i < size; i++)
      raw = (raw << 8) | t.data[idx + i];
    return true;
  }

  uint32_t msgid_{0};
  int16_t source_{-1};
  int16_t target_{-1};
};

class Ht3Sensor : public sensor::Sensor, public Ht3Listener {
 public:
  void set_offset(uint8_t v) { this->offset_ = v; }
  void set_size(uint8_t v) { this->size_ = v; }
  void set_signed(bool v) { this->signed_ = v; }
  void set_divisor(float v) { this->divisor_ = v; }
  void set_mask(uint32_t v) { this->mask_ = v; }
  void set_skip_invalid(bool v) { this->skip_invalid_ = v; }
  void set_max_raw(uint32_t v) { this->max_raw_ = v; }
  void on_telegram(const Ht3Telegram &t) override;

 protected:
  uint8_t offset_{0};
  uint8_t size_{2};
  bool signed_{false};
  float divisor_{1.0f};
  uint32_t mask_{0};
  bool skip_invalid_{false};
  uint32_t max_raw_{0xFFFFFFFFu};
};

class Ht3BinarySensor : public binary_sensor::BinarySensor, public Ht3Listener {
 public:
  void set_offset(uint8_t v) { this->offset_ = v; }
  void set_mask(uint8_t v) { this->mask_ = v; }
  void on_telegram(const Ht3Telegram &t) override;

 protected:
  uint8_t offset_{0};
  uint8_t mask_{0x01};
};

/// Without `offset`: raw hex of the telegram. With `offset`: the byte(s) are looked up in a label map
/// (like EMS-ESP enums, e.g. 1 = nofrost, 2 = eco, 3 = heat).
class Ht3TextSensor : public text_sensor::TextSensor, public Ht3Listener {
 public:
  void set_offset(uint8_t v) {
    this->offset_ = v;
    this->decode_ = true;
  }
  void set_size(uint8_t v) { this->size_ = v; }
  void set_mask(uint32_t v) { this->mask_ = v; }
  void add_mapping(uint32_t key, const std::string &label) { this->map_[key] = label; }
  void on_telegram(const Ht3Telegram &t) override;

 protected:
  bool decode_{false};
  uint8_t offset_{0};
  uint8_t size_{1};
  uint32_t mask_{0};
  std::map<uint32_t, std::string> map_;
  std::string last_;
};

class Ht3Receiver : public Component, public uart::UARTDevice {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void set_idle_flush_us(uint32_t us) { this->idle_flush_us_ = us; }
  void set_log_telegrams(bool v) { this->log_telegrams_ = v; }
  void set_log_raw(bool v) { this->log_raw_ = v; }
  void register_listener(Ht3Listener *l) { this->listeners_.push_back(l); }

 protected:
  void dispatch_(const ht3::StreamParser::Message &m);

  std::vector<Ht3Listener *> listeners_;
  ht3::StreamParser parser_;
  HighFrequencyLoopRequester high_freq_;
  uint32_t last_rx_us_{0};
  uint32_t idle_flush_us_{10000};
  bool log_telegrams_{false};
  bool log_raw_{false};
  std::vector<uint8_t> raw_;
  uint32_t last_msgs_{0};
  uint32_t last_unparsed_{0};
};

}  // namespace ht3_receiver
}  // namespace esphome
