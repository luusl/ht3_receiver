// SPDX-License-Identifier: GPL-3.0-or-later
#include "ht3_receiver.h"
#include "esphome/core/log.h"

namespace esphome {
namespace ht3_receiver {

static const char *const TAG = "ht3_receiver";

static std::string hex_str(const uint8_t *d, size_t n) {
  static const char *H = "0123456789abcdef";
  std::string s;
  s.reserve(n * 3);
  for (size_t i = 0; i < n; i++) {
    if (i)
      s += ' ';
    s += H[d[i] >> 4];
    s += H[d[i] & 0x0F];
  }
  return s;
}

// ------------------------------------------------------------------ listeners

void Ht3Sensor::on_telegram(const Ht3Telegram &t) {
  uint32_t raw;
  if (!extract_(t, this->offset_, this->size_, raw))
    return;

  // IsSensorAvailable() of the original: 0xFF, 0xFFFF, 0x8000 and 32000 mean "no sensor"
  if (this->skip_invalid_ && (raw == 0xFF || raw == 0xFFFF || raw == 0x8000 || raw == 32000)) {
    this->publish_state(NAN);
    return;
  }
  if (raw > this->max_raw_) {
    this->publish_state(NAN);
    return;
  }
  if (this->mask_ != 0)
    raw &= this->mask_;

  float value;
  if (this->signed_) {
    int32_t s;
    switch (this->size_) {
      case 1: s = static_cast<int8_t>(raw); break;
      case 2: s = static_cast<int16_t>(raw); break;
      case 3: s = (raw & 0x800000) ? static_cast<int32_t>(raw | 0xFF000000u) : static_cast<int32_t>(raw); break;
      default: s = static_cast<int32_t>(raw); break;
    }
    value = static_cast<float>(s) / this->divisor_;
  } else {
    value = static_cast<float>(raw) / this->divisor_;
  }
  this->publish_state(value);
}

void Ht3BinarySensor::on_telegram(const Ht3Telegram &t) {
  uint32_t raw;
  if (!extract_(t, this->offset_, 1, raw))
    return;
  this->publish_state((raw & this->mask_) != 0);
}

void Ht3TextSensor::on_telegram(const Ht3Telegram &t) {
  std::string out;
  if (!this->decode_) {
    out = hex_str(t.raw, t.raw_len);
  } else {
    uint32_t raw;
    if (!extract_(t, this->offset_, this->size_, raw))
      return;
    if (this->mask_ != 0)
      raw &= this->mask_;
    auto it = this->map_.find(raw);
    if (it != this->map_.end()) {
      out = it->second;
    } else {
      char buf[24];
      snprintf(buf, sizeof(buf), "unknown (%u)", (unsigned) raw);
      out = buf;
    }
  }
  if (out != this->last_ || !this->has_state()) {  // publish on change only
    this->last_ = out;
    this->publish_state(out);
  }
}

// ------------------------------------------------------------------ hub

void Ht3Receiver::setup() {
  // Telegram boundaries are found from the byte stream, but the bus-idle flush needs a fast loop.
  this->high_freq_.start();
  this->last_rx_us_ = micros();
  this->set_interval("ht3_stats", 60000, [this]() {
    const auto &p = this->parser_;
    ESP_LOGD(TAG, "messages=%lu (+%lu/min) | dropped: %lu bytes (no-header=%lu, unparsed-heads=%lu, overflow=%lu) | no-break=%lu | implausible=%lu",
             p.messages(), p.messages() - this->last_msgs_, p.dropped_bytes(), p.dropped_align(), p.unparsed(),
             p.dropped_bytes() - p.dropped_align() - p.unparsed(), p.nobreak(), p.implausible());
    if (p.implausible() > 0) {
      ESP_LOGD(TAG, "  last implausible (ignored) telegram: src=0x%02X id=%u", p.last_implausible_src(),
               (unsigned) p.last_implausible_id());
    }
    if (p.unparsed() != this->last_unparsed_ && !p.last_unparsed_head().empty()) {
      ESP_LOGD(TAG, "  last unparsed head (+%lu in the last minute): %s", p.unparsed() - this->last_unparsed_,
               hex_str(p.last_unparsed_head().data(), p.last_unparsed_head().size()).c_str());
    }
    if (p.messages() == 0 && p.dropped_bytes() > 2000) {
      ESP_LOGW(TAG, "Bytes are received but no valid HT3 telegram found. Check wiring/polarity (9600 8N1).");
    }
    this->last_msgs_ = p.messages();
    this->last_unparsed_ = p.unparsed();
  });
}

void Ht3Receiver::loop() {
  auto cb = [this](const ht3::StreamParser::Message &m) { this->dispatch_(m); };

  bool got = false;
  while (this->available()) {
    uint8_t b;
    if (!this->read_byte(&b))
      break;
    this->parser_.push(b);
    if (this->log_raw_)
      this->raw_.push_back(b);
    got = true;
  }
  if (this->log_raw_ && this->raw_.size() >= 48) {
    ESP_LOGI(TAG, "RAW %s", hex_str(this->raw_.data(), this->raw_.size()).c_str());
    this->raw_.clear();
  }
  const uint32_t now = micros();
  if (got) {
    this->last_rx_us_ = now;
    this->parser_.process(false, cb);
    return;
  }
  if ((now - this->last_rx_us_) >= this->idle_flush_us_) {
    if (this->log_raw_ && !this->raw_.empty()) {
      ESP_LOGI(TAG, "RAW %s", hex_str(this->raw_.data(), this->raw_.size()).c_str());
      this->raw_.clear();
    }
    if (this->parser_.size() > 0)
      this->parser_.process(true, cb);
  }
}

void Ht3Receiver::dispatch_(const ht3::StreamParser::Message &m) {
  const uint8_t *d = m.data;
  const size_t hdr = ht3::header_len(d);
  if (m.len < hdr + 2)  // header + crc + break
    return;

  Ht3Telegram t{};
  t.src = d[0];
  t.dest = d[1];
  t.msgid = m.msgid;
  t.offset = d[3];
  t.data = d + hdr;
  t.data_len = m.len - hdr - 2;
  t.raw = d;
  t.raw_len = m.len - 1;

  if (this->log_telegrams_) {
    ESP_LOGI(TAG, "id=%u_%u src=0x%02X dst=0x%02X len=%u | %s", (unsigned) t.msgid, (unsigned) t.offset, t.src,
             t.dest, (unsigned) t.data_len, hex_str(d, t.raw_len).c_str());
  }
  for (auto *l : this->listeners_) {
    if (l->matches(t))
      l->on_telegram(t);
  }
}

void Ht3Receiver::dump_config() {
  ESP_LOGCONFIG(TAG, "HT3 receiver (passive, RX only; port of hometop_HT3 'pure raw-data' decoding)");
  ESP_LOGCONFIG(TAG, "  Idle flush: %lu us", this->idle_flush_us_);
  ESP_LOGCONFIG(TAG, "  Listeners: %u", (unsigned) this->listeners_.size());
}

}  // namespace ht3_receiver
}  // namespace esphome
