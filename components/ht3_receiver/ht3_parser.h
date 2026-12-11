// SPDX-License-Identifier: GPL-3.0-or-later
// Dependency-free C++ port of the "pure raw-data" decoding path of
// hometop_HT3 (lib/ht_discode.py: cht_discode.discoder / GetMessageID,
// lib/ht_utils.py: crc_testen).
// Derived from hometop_HT3, Copyright (c) 2013 Norbert S., GPL-3.0-or-later
// (https://github.com/norberts1/hometop_HT3). C++ port and changes: see git history.
//
// Input : raw byte stream of the passive HT3 receiver. Every telegram ends with
//         <crc><0x00(break)>, bus polls are single address bytes followed by 0x00.
// Output: validated messages [src dest type offset data.. crc 0x00] + message id.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace esphome {
namespace ht3_receiver {
namespace ht3 {

// ---- CRC (table of the original == shift-left with feedback 0x19) -------------
inline uint8_t crc_step(uint8_t c) {
  return (c & 0x80) ? static_cast<uint8_t>((c << 1) ^ 0x19) : static_cast<uint8_t>(c << 1);
}

/// Original crc_testen(buffer, bufferlength): `len` includes the CRC byte AND the break byte.
inline bool crc_ok(const uint8_t *b, size_t len) {
  if (len < 3)
    return false;
  uint8_t crc = 0;
  for (size_t i = 0; i < len - 2; i++) {
    crc = crc_step(crc);
    crc ^= b[i];
  }
  return crc == b[len - 2];
}

// ---- message id (GetMessageID) -------------------------------------------------
/// `avail` = number of bytes available in the buffer (the original only checks len > 7).
inline uint32_t message_id(const uint8_t *p, size_t avail) {
  uint32_t msgid = 0;
  if (avail >= 3 && p[2] < 0xF0) {
    msgid = p[2];  // EMS1 type: no look-ahead needed (short telegrams like id 26 are only 7 bytes long)
  } else if (avail > 7) {
    if (p[2] >= 0xF0) {
      if (p[2] == 0xFF) {
        const uint32_t ems2 = 0x100;
        if (p[5] == 0xFF) {
          msgid = ems2 + p[6] * 256u + p[7];
        } else {
          msgid = ems2 + p[5] * 256u + p[6];
          if (p[4] < 0xF0)
            msgid = ems2 + p[4] * 256u + p[5];
        }
      } else {
        msgid = 0;
      }
    }
  }
  if (p[1] & 0x80)  // read request
    msgid = 0;
  return msgid;
}

/// Number of header bytes in front of the payload as used by the original decoders.
inline size_t header_len(const uint8_t *p) { return p[2] >= 0xF0 ? 6 : 4; }

// ---- address / message plausibility tables (copied from the original) ----------
inline bool in_list(const uint8_t *l, size_t n, uint32_t v) {
  for (size_t i = 0; i < n; i++)
    if (l[i] == v)
      return true;
  return false;
}

inline bool valid_source_target(uint8_t src, uint8_t dst) {
  static const uint8_t WL[] = {0x08, 0x0a, 0x0b, 0x0c, 0x0d, 0x10, 0x18, 0x19, 0x1a, 0x1b, 0x20,
                               0x21, 0x22, 0x23, 0x28, 0x29, 0x30, 0x31, 0x40, 0x41, 0x48};
  if (src > 0x80 && dst < 0x80) {
    if (in_list(WL, sizeof(WL), src & 0x7f) && (dst == 0 || in_list(WL, sizeof(WL), dst)))
      return true;
  }
  return false;
}

/// _IsValidMessageID && !_IsInBlacklist
inline bool message_plausible(uint8_t src, uint32_t msgid) {
  if (msgid == 0)
    return false;
  const uint8_t dev = src & 0x7f;
  static const uint8_t L10[] = {10, 11, 12, 24, 46, 47, 61, 64, 100, 106};
  static const uint8_t L1b[] = {10, 17, 35, 56, 74, 89};
  static const uint8_t L2x[] = {10, 13, 14, 15, 21, 23, 24, 25, 29, 45, 49,
                                51, 61, 81, 88, 92, 95, 97, 101, 104, 107};
  if (dev == 0x10 && in_list(L10, sizeof(L10), msgid))
    return false;
  if (dev == 0x1b && in_list(L1b, sizeof(L1b), msgid))
    return false;
  if (dev >= 0x20 && dev <= 0x23 && in_list(L2x, sizeof(L2x), msgid))
    return false;
  if (dev == 0x30) {
    static const uint16_t M30[] = {259, 260, 866, 867, 868, 870, 872, 873, 874, 906, 910, 913};
    bool ok = false;
    for (uint16_t m : M30)
      ok = ok || (m == msgid);
    return ok;
  }
  return true;
}

// ---- stream parser --------------------------------------------------------------
class StreamParser {
 public:
  struct Message {
    const uint8_t *data;  // src dest type offset ... crc break
    size_t len;           // includes crc + break
    size_t avail;         // bytes in buffer starting at data (for message_id)
    uint32_t msgid;
  };

  static constexpr size_t FILL = 40;  // original reads at least 40 bytes before searching
  static constexpr size_t MAX_BUF = 512;

  void push(uint8_t b) {
    if (buf_.size() >= MAX_BUF) {
      buf_.erase(buf_.begin(), buf_.begin() + MAX_BUF / 2);
      dropped_overflow_ += MAX_BUF / 2;
    }
    buf_.push_back(b);
  }
  size_t size() const { return buf_.size(); }
  void clear() { buf_.clear(); }

  uint32_t messages() const { return messages_; }
  /// all bytes discarded (poll bytes, noise, unparsable heads, overflow)
  uint32_t dropped_bytes() const { return dropped_align_ + dropped_unparsed_ + dropped_overflow_; }
  /// bytes skipped because no valid "src dest" header was found (bus polls, other traffic) - harmless
  uint32_t dropped_align() const { return dropped_align_; }
  /// number of times a valid-looking header was found but no CRC-valid telegram followed (possible loss)
  uint32_t unparsed() const { return dropped_unparsed_; }
  /// CRC-valid telegram whose byte after the CRC was not the break (0x00)
  uint32_t nobreak() const { return nobreak_; }
  /// CRC-valid telegrams rejected by the plausibility lists of the original (ids of other devices)
  uint32_t implausible() const { return implausible_; }
  uint8_t last_implausible_src() const { return last_imp_src_; }
  uint32_t last_implausible_id() const { return last_imp_id_; }
  /// first bytes of the most recent unparsable header (diagnostics)
  const std::vector<uint8_t> &last_unparsed_head() const { return last_unparsed_; }
  uint32_t unparsed_seq() const { return dropped_unparsed_; }

  /// Extract all messages currently decidable. `flush`: no more data is expected soon (bus idle).
  template <typename F>
  void process(bool flush, F &&on_message) {
    while (true) {
      while (buf_.size() >= 2) {
        if (!valid_source_target(buf_[0], buf_[1])) {
          buf_.erase(buf_.begin());
          dropped_align_++;
        } else if (buf_.size() >= 4 && buf_[1] == 0 && buf_[2] == buf_[0] && valid_source_target(buf_[2], buf_[3])) {
          buf_.erase(buf_.begin(), buf_.begin() + 2);  // poll of this device directly followed by its telegram
          dropped_align_ += 2;
        } else {
          break;
        }
      }
      if (buf_.size() < 2) {
        if (flush)
          buf_.clear();
        return;
      }
      if (remove_black_sequences_())
        continue;  // buffer changed -> re-align
      if (!flush && buf_.size() < FILL)
        return;

      const size_t n = buf_.size();
      const size_t max_l = flush ? n : (n >= 3 ? n - 3 : 0);  // original: range(6, n-2)
      size_t L = 0;
      bool crc_without_break = false;
      for (size_t l = 6; l <= max_l; l++) {
        if (!crc_ok(buf_.data(), l))
          continue;
        // A CRC byte matches by chance 1 in 256 at every position. The original takes the first match, which
        // truncates long telegrams now and then. Here a candidate must also end with the break (0x00) and be
        // followed by something that looks like the next bus item (a header "src dest" or a poll "x 00").
        if (buf_[l - 1] != 0 || !next_item_plausible_(l, n)) {
          crc_without_break = true;
          continue;
        }
        L = l;
        break;
      }
      if (L == 0 && crc_without_break)
        nobreak_++;
      if (L > 6) {
        {
          uint32_t id = message_id(buf_.data(), n);
          if (message_plausible(buf_[0], id)) {
            messages_++;
            on_message(Message{buf_.data(), L, n, id});
          } else {
            implausible_++;
            last_imp_src_ = buf_[0];
            last_imp_id_ = id;
          }
        }
        buf_.erase(buf_.begin(), buf_.begin() + L);
      } else {
        dropped_unparsed_++;
        last_unparsed_.assign(buf_.begin(), buf_.begin() + std::min<size_t>(buf_.size(), 24));
        buf_.erase(buf_.begin());
      }
    }
  }

 private:
  /// After a candidate message of length `l`: is the next byte(s) a plausible start of the next item?
  bool next_item_plausible_(size_t l, size_t n) const {
    if (l + 1 >= n)  // nothing / not enough data yet to judge
      return true;
    const uint8_t a = buf_[l], b = buf_[l + 1];
    if (b == 0)  // poll byte followed by break
      return true;
    return (a > 0x80 && b < 0x80);  // src dest
  }

  /// _remove_black_sequences(): polling patterns without data content.
  bool remove_black_sequences_() {
    static const std::vector<std::vector<uint8_t>> SEQ = {
        {9, 0, 0x89, 0, 0x30, 0, 0xb0, 0, 9, 0, 0x89, 0},
        {9, 0, 0x89, 0},
        {0x20, 0, 0xa0, 0, 0x21, 0, 0xa1, 0, 0x22, 0, 0xa2, 0},
        {0x20, 0, 0xa0, 0, 0x21, 0, 0xa1, 0},
        {0x90, 0, 0x1b, 0, 0x30, 0},
        {0x90, 0, 0x19, 0, 0x30, 0},
        {0xa1, 0, 0xa2, 0, 0x0d, 0},
        {0x18, 0, 0x98, 0, 0x18, 0},
        {0x19, 0, 0x99, 0, 0x18, 0},
        {0x1a, 0, 0x9a, 0, 0x18, 0},
        {0x1b, 0, 0x9b, 0, 0x18, 0},
        {0x18, 0, 0x98, 0, 0x0d, 0},
        {0x19, 0, 0x99, 0, 0x0d, 0},
        {0x1a, 0, 0x9a, 0, 0x0d, 0},
        {0x1b, 0, 0x9b, 0, 0x0d, 0},
        {0x20, 0, 0xa0, 0, 0x20, 0},
        {0x21, 0, 0xa1, 0, 0x20, 0},
        {0x22, 0, 0xa2, 0, 0x20, 0},
        {0x23, 0, 0xa3, 0, 0x20, 0},
        {0x20, 0, 0xa0, 0, 0x11, 0},
        {0x21, 0, 0xa1, 0, 0x11, 0},
        {0x22, 0, 0xa2, 0, 0x11, 0},
        {0x23, 0, 0xa3, 0, 0x11, 0},
    };
    bool changed = false;
    for (const auto &s : SEQ) {
      while (true) {
        auto it = std::search(buf_.begin(), buf_.end(), s.begin(), s.end());
        if (it == buf_.end())
          break;
        size_t idx = static_cast<size_t>(it - buf_.begin());
        if (buf_.size() > idx + s.size()) {
          buf_.erase(it, it + s.size());
          changed = true;
        } else {
          break;
        }
      }
    }
    return changed;
  }

  std::vector<uint8_t> buf_;
  std::vector<uint8_t> last_unparsed_;
  uint32_t messages_{0}, dropped_align_{0}, dropped_unparsed_{0}, dropped_overflow_{0};
  uint32_t implausible_{0}, nobreak_{0}, last_imp_id_{0};
  uint8_t last_imp_src_{0};
};

}  // namespace ht3
}  // namespace ht3_receiver
}  // namespace esphome
