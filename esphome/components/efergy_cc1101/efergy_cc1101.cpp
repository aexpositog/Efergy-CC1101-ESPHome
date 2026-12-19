#include "efergy_cc1101.h"
#include <cstring>
#include "esphome/core/helpers.h"

namespace esphome {
namespace efergy_cc1101 {

EfergyCc1101Component *EfergyCc1101Component::instance_ = nullptr;

float EfergyCc1101Component::get_setup_priority() const { return setup_priority::DATA; }

void EfergyCc1101Component::setup() {
  instance_ = this;
  apply_preferred_tx_id_();
  begin_radio_();
  last_rearm_ms_ = millis();
}

void EfergyCc1101Component::loop() {
  service_capture_();

  const uint32_t now = millis();
  if ((now - last_rearm_ms_) >= REARM_INTERVAL_MS) {
    rearm_if_needed_();
    last_rearm_ms_ = now;
  }

  DecodeResult decoded;
  if (poll_packet_(decoded)) {
    publish_decoded_(decoded);
  }
}

void EfergyCc1101Component::dump_config() {
  ESP_LOGCONFIG(TAG, "Efergy CC1101:");
  ESP_LOGCONFIG(TAG, "  Mains voltage: %.1fV", mains_voltage_);
  ESP_LOGCONFIG(TAG, "  Preferred TX: %s", preferred_tx_id_spec_.c_str());
  ESP_LOGCONFIG(TAG, "  Raw bytes publish: %s", YESNO(publish_raw_bytes_));
  LOG_SPI_DEVICE(this);
  ESP_LOGCONFIG(TAG, "  GDO pins: GDO0=%u GDO2=%u", pin_gdo0_, pin_gdo2_);
}

void EfergyCc1101Component::begin_radio_() {
  static bool spi_ready = false;
  if (!spi_ready) {
    this->spi_setup();
    spi_ready = true;
  }
  pinMode(pin_gdo0_, INPUT);
  pinMode(pin_gdo2_, INPUT);
  delay(10);

  detachInterrupt(digitalPinToInterrupt(pin_gdo0_));
  detachInterrupt(digitalPinToInterrupt(pin_gdo2_));
  active_ = false;
  packet_ready_ = false;
  edge_count_ = 0;
  ready_count_ = 0;

  strobe_(0x30);
  delay(10);
  strobe_(0x36);
  strobe_(0x3A);
  strobe_(0x3B);

  wr_(0x00, 0x0E);
  wr_(0x01, 0x2E);
  wr_(0x02, 0x0D);
  wr_(0x03, 0x47);
  wr_(0x06, 0xFF);
  wr_(0x07, 0x00);
  wr_(0x08, 0x32);
  wr_(0x0B, 0x06);
  wr_(0x0C, 0x00);
  wr_(0x0D, 0x10);
  wr_(0x0E, 0xAC);
  wr_(0x0F, 0x4E);
  wr_(0x10, 0x69);
  wr_(0x11, 0x5C);
  wr_(0x12, 0x00);
  wr_(0x13, 0x02);
  wr_(0x14, 0xF8);
  wr_(0x15, 0x45);
  wr_(0x17, 0x00);
  wr_(0x18, 0x18);
  wr_(0x19, 0x16);
  wr_(0x1A, 0x6C);
  wr_(0x1B, 0x43);
  wr_(0x1C, 0x40);
  wr_(0x1D, 0x91);
  wr_(0x20, 0xFB);
  wr_(0x21, 0xB6);
  wr_(0x23, 0xE9);
  wr_(0x24, 0x2A);
  wr_(0x25, 0x00);
  wr_(0x26, 0x1F);
  wr_(0x2C, 0x81);
  wr_(0x2D, 0x35);
  wr_(0x2E, 0x09);

  attachInterrupt(digitalPinToInterrupt(pin_gdo0_), on_gdo0_change_isr_, CHANGE);
  // GDO2 disabled

  strobe_(0x34);
  ESP_LOGI(TAG, "CC1101 ready: 433.55 MHz FSK RX (GDO0=%u, GDO2=%u)", pin_gdo0_, pin_gdo2_);
}

void EfergyCc1101Component::rearm_if_needed_() {
  uint8_t marc = read_status_(0x35) & 0x1F;
  uint8_t ver = read_status_(0x31);
  if (marc != 0x0D) {
    ESP_LOGW(TAG, "CC1101 not in RX (MARC=0x%02X VER=0x%02X), re-init", marc, ver);
    begin_radio_();
  } else {
    ESP_LOGI(TAG, "CC1101 alive: MARC=0x0D RSSI=%d isr=%u rej=%u nod=%u",
             rssi_dbm_(), (unsigned) isr_edge_count_, (unsigned) tx_rejected_count_, (unsigned) no_decode_count_);
    isr_edge_count_ = 0;
    tx_rejected_count_ = 0;
    no_decode_count_ = 0;
  }
}

void EfergyCc1101Component::service_capture_() {
  if (!active_)
    return;

  const uint32_t now = micros();
  const uint32_t since_last_edge = now - last_edge_us_;
  const bool timed_out = (!carrier_high_ && since_last_edge >= FINAL_GAP_US) || (now - capture_started_us_ >= MAX_CAPTURE_US);
  if (!timed_out)
    return;

  noInterrupts();
  finalize_capture_(now);
  interrupts();
}

bool EfergyCc1101Component::poll_packet_(DecodeResult &out) {
  uint16_t durations[MAX_EDGES];
  uint8_t levels[MAX_EDGES];
  int count = 0;

  noInterrupts();
  if (!packet_ready_) {
    interrupts();
    return false;
  }
  count = ready_count_;
  if (count > MAX_EDGES)
    count = MAX_EDGES;
  for (int i = 0; i < count; i++) {
    durations[i] = ready_durations_[i];
    levels[i] = ready_levels_[i];
  }
  packet_ready_ = false;
  ready_count_ = 0;
  interrupts();

  if (count < 16) {
    short_burst_count_++;
    if (count >= 4 || (short_burst_count_ % 20U) == 1U) {
      ESP_LOGD(TAG, "FSK burst too short (%d edges, dropped=%u)", count, (unsigned) short_burst_count_);
    }
    return false;
  }

  short_burst_count_ = 0;
  log_preview_(durations, levels, count);

  DecodeResult decoded;
  if (!decode_packet_(durations, levels, count, decoded)) {
    if (!decode_elite_(durations, levels, count, decoded)) {
      no_decode_count_++;
      ESP_LOGD(TAG, "No decode (fsk edges=%d)", count);
      return false;
    }
    const uint32_t t = millis();
    if (last_good_amps_ > 0.0f && (t - last_good_ms_) > 1800000UL)
      last_good_amps_ = 0.0f;
    if (decoded.quality < 99 && last_good_amps_ > 0.0f) {
      const float a = decoded.amps;
      const bool near_last = a < last_good_amps_ * 2.5f && a > last_good_amps_ / 2.5f;
      if (!near_last) {
        const bool confirmed = pending_amps_ > 0.0f && (t - pending_ms_) < 90000UL &&
                               a < pending_amps_ * 1.15f && a > pending_amps_ / 1.15f;
        if (!confirmed) {
          pending_amps_ = a;
          pending_ms_ = t;
          return false;
        }
      }
    }
    pending_amps_ = 0.0f;
    last_good_amps_ = decoded.amps;
    last_good_ms_ = t;
  } else {
    last_good_amps_ = decoded.amps;
    last_good_ms_ = millis();
  }

  if (!accept_candidate_(decoded)) {
    ESP_LOGD(TAG, "Suppressed candidate tx=%04X q=%d raw=%s", decoded.tx_id, decoded.quality, decoded.raw);
    return false;
  }

  out = decoded;
  return true;
}

bool EfergyCc1101Component::decode_packet_(const uint16_t *durations, const uint8_t *levels, int count, DecodeResult &out) {
  static const int full_modes[] = {0, 1, 2};
  static const int full_thresholds[] = {108, 100, 116, 124, 92, 132, 140, 148};

  const int *modes = full_modes;
  const size_t mode_count = 3;
  const int *thresholds = full_thresholds;
  const size_t threshold_count = sizeof(full_thresholds) / sizeof(full_thresholds[0]);

  for (size_t mode_idx = 0; mode_idx < mode_count; mode_idx++) {
    int mode = modes[mode_idx];
    uint16_t seq[MAX_EDGES];
    int seq_n = 0;
    int syncs = 0;
    int data = 0;
    int noise = 0;

    uint16_t clean_dur[MAX_EDGES];
    uint8_t clean_lvl[MAX_EDGES];
    int clean_n = 0;
    for (int i = 0; i < count; i++) {
      uint16_t d = durations[i];
      if (d < NOISE_MIN) {
        noise++;
        if (clean_n > 0 && i + 1 < count) {
          uint32_t merged = (uint32_t) clean_dur[clean_n - 1] + d + durations[i + 1];
          if (merged <= 200) {
            clean_dur[clean_n - 1] = (uint16_t) merged;
            i++;
          }
        }
        continue;
      }
      clean_dur[clean_n] = d;
      clean_lvl[clean_n] = levels[i];
      clean_n++;
    }
    for (int i = 0; i < clean_n && seq_n < MAX_EDGES; i++) {
      if (mode == 1 && clean_lvl[i] == 0)
        continue;
      if (mode == 2 && clean_lvl[i] != 0)
        continue;
      uint16_t duration = clean_dur[i];
      seq[seq_n++] = duration;
      if (duration >= SYNC_MIN)
        syncs++;
      else
        data++;
    }

    if (seq_n < 48)
      continue;

    for (size_t threshold_idx = 0; threshold_idx < threshold_count; threshold_idx++) {
      int threshold = thresholds[threshold_idx];
      if (decode_sync_windows_(seq, seq_n, threshold, out, syncs, data, noise, mode))
        return true;
      if (decode_sliding_windows_(seq, seq_n, threshold, out, syncs, data, noise, mode))
        return true;
    }
  }

  return false;
}

static bool elite_check_ok_(const char *zbits, int zl, uint8_t X, uint8_t Y, uint8_t E) {
  if (zl < 6)
    return true;
  if (zl > 8)
    zl = 8;
  const int pred = (uint8_t) (X + Y + E + 0x25);
  int zv = 0;
  for (int k = 0; k < zl; k++)
    zv = (zv << 1) | (zbits[k] == '1' ? 1 : 0);
  const int lo = zv << (8 - zl);
  const int hi = lo + (1 << (8 - zl)) - 1;
  return hi >= pred && lo <= pred + 2;
}

bool EfergyCc1101Component::decode_elite_(const uint16_t *durations, const uint8_t *levels, int count,
                                          DecodeResult &out) {
  if (active_target_tx_id_() != 0x2869)
    return false;
  int i0 = -1;
  for (int i = 0; i < count; i++) {
    if (levels[i] && durations[i] >= 2000) {
      i0 = i;
      break;
    }
  }
  if (i0 < 0) {
    for (int i = 0; i < count; i++) {
      if (levels[i] && durations[i] > 400) {
        i0 = i;
        break;
      }
    }
  }
  static const uint16_t elite_thrs[] = {114, 108, 122};
  for (uint16_t thr : elite_thrs) {
    char bits[100];
    int nb = 0;
    uint32_t gap = 0;
    for (int i = i0 + 1; i < count && nb < 96; i++) {
      if (!levels[i]) {
        gap += durations[i];
        continue;
      }
      if (durations[i] < NOISE_MIN)
        continue;
      uint32_t cell = gap + durations[i];
      if (nb >= 30 && !(cell > 160 && cell < 240))
        break;
      bits[nb++] = durations[i] >= thr ? '1' : '0';
      gap = 0;
    }
    static const char *const PAT = "010100010000000";
    static const char *const FLG = "10000000";
    for (int pass = 0; pass < 2; pass++) {
      const int plen = pass == 0 ? 15 : 8;
      const char *pat = pass == 0 ? PAT : FLG;
      const int smax = pass == 0 ? nb : 12;
      for (int s = 0; s <= smax && s + plen + 24 <= nb; s++) {
        if (memcmp(bits + s, pat, plen) != 0)
          continue;
        uint8_t b[3] = {0, 0, 0};
        for (int k = 0; k < 24; k++)
          b[k / 8] = (uint8_t) ((b[k / 8] << 1) | (bits[s + plen + k] == '1' ? 1 : 0));
        const uint8_t X = b[0], Y = b[1], E = b[2];
        if (X < 0x80 || E < 2 || E > 11)
          continue;
        if (!elite_check_ok_(bits + s + plen + 24, nb - (s + plen + 24), X, Y, E))
          continue;
        const float mant = (float) ((X << 8) | Y);
        out.tx_id = 0x2869;
        out.battery_ok = true;
        out.pairing = false;
        out.interval_s = 10;
        out.amps = (mant / 32768.0f) * (float) (1UL << (E >> 1));
        out.watts = out.amps * mains_voltage_ * 0.6f;
        snprintf(out.raw, sizeof(out.raw), "28 80 %02X %02X %02X", X, Y, E);
        out.quality = 99;
        return true;
      }
    }
    for (int s = 2; nb >= 33 && s <= 12 && s + 24 <= nb; s++) {
      const int tail = nb - (s + 24);
      if (tail < 6 || tail > 9)
        continue;
      if (bits[s] != '1' || memcmp(bits + s + 16, "0000", 4) != 0)
        continue;
      uint8_t b[3] = {0, 0, 0};
      for (int k = 0; k < 24; k++)
        b[k / 8] = (uint8_t) ((b[k / 8] << 1) | (bits[s + k] == '1' ? 1 : 0));
      const uint8_t X = b[0], Y = b[1], E = b[2];
      if (E < 2 || E > 11)
        continue;
      if (!elite_check_ok_(bits + s + 24, tail, X, Y, E))
        continue;
      const float mant = (float) ((X << 8) | Y);
      out.tx_id = 0x2869;
      out.battery_ok = true;
      out.pairing = false;
      out.interval_s = 10;
      out.amps = (mant / 32768.0f) * (float) (1UL << (E >> 1));
      out.watts = out.amps * mains_voltage_ * 0.6f;
      snprintf(out.raw, sizeof(out.raw), "-- -- %02X %02X %02X", X, Y, E);
      out.quality = 90;
      return true;
    }
  }
  return false;
}

bool EfergyCc1101Component::decode_sync_windows_(const uint16_t *seq, int seq_n, int threshold, DecodeResult &out, int syncs,
                                                 int data, int noise, int mode) {
  for (int i = 0; i < seq_n; i++) {
    if (seq[i] < SYNC_MIN || seq[i] > SYNC_MAX)
      continue;

    uint8_t bits[80]{};
    int nbits = 0;
    for (int j = i + 1; j < seq_n && nbits < 80; j++) {
      if (seq[j] >= SYNC_MIN)
        break;
      if (seq[j] > DATA_LONG_MAX)
        break;
      bits[nbits++] = (seq[j] >= threshold) ? 1 : 0;
    }

    if (try_decode_bits_(bits, nbits, out, threshold, mode, syncs, data, noise))
      return true;
  }

  return false;
}

bool EfergyCc1101Component::decode_sliding_windows_(const uint16_t *seq, int seq_n, int threshold, DecodeResult &out,
                                                    int syncs, int data, int noise, int mode) {
  uint8_t bits[80]{};
  const int min_win = (active_target_tx_id_() == 0x2869) ? 48 : 64;
  for (int start = 0; start + min_win <= seq_n; start++) {
    int nbits = 0;
    for (int j = start; j < seq_n && nbits < 80; j++) {
      if (seq[j] >= SYNC_MIN)
        continue;
      if (seq[j] > DATA_LONG_MAX)
        break;
      bits[nbits++] = (seq[j] >= threshold) ? 1 : 0;
    }

    if (try_decode_bits_(bits, nbits, out, threshold, mode, syncs, data, noise))
      return true;
  }

  return false;
}

bool EfergyCc1101Component::try_decode_bits_(const uint8_t *bits, int nbits, DecodeResult &out, int threshold, int mode,
                                             int syncs, int data, int noise) {
  const uint16_t target_tx_direct = active_target_tx_id_();
  if (target_tx_direct == 0x2869 && nbits >= 48) {
    auto try_accept_2869 = [&](const uint8_t b[8], int quality) -> bool {
      unsigned s16 = 0;
      for (int i = 1; i <= 6; i++) s16 += b[i];
      uint8_t hdr = (uint8_t) ((b[7] - (s16 & 0xFFU)) & 0xFFU);
      if (hdr != 0x14 && hdr != 0x15 && hdr != 0x16 && hdr != 0x0D && hdr != 0x0C)
        return false;
      if (b[6] > 0x07)
        return false;
      int exp = b[6] >> 1;
      float amps = ((float) ((b[4] << 8) | b[5]) / 32768.0f) * (float) (1U << exp);
      if (amps < 0.0f || amps > 200.0f)
        return false;
      out.tx_id = 0x2869;
      out.pairing = false;
      out.battery_ok = true;
      out.interval_s = 10;
      out.amps = amps;
      out.watts = amps * mains_voltage_ * 0.6f;
      out.quality = quality;
      snprintf(out.raw, sizeof(out.raw), "%02X %02X %02X %02X %02X %02X %02X %02X",
               hdr, b[1], b[2], b[3], b[4], b[5], b[6], b[7]);
      return true;
    };

    if (nbits >= 56) {
      for (int start = 0; start <= nbits - 56; start++) {
        uint8_t b[8]{};
        for (int i = 0; i < 56; i++) {
          if (bits[start + i])
            b[1 + (i / 8)] |= (uint8_t) (1U << (7 - (i % 8)));
        }
        if (b[1] == 0x96 && b[2] == 0xD7 && b[3] == 0x7F) {
          for (int i = 1; i <= 7; i++) b[i] = (uint8_t) ~b[i];
        }
        if (b[1] == 0x69 && b[2] == 0x28 && (b[3] == 0x80 || b[3] == 0x00)) {
          if (try_accept_2869(b, 20))
            return true;
        }
      }
    }

    // 48-bit fallback when preamble clips 0x69 (strictly requires b[6] in {0x02, 0x03})
    for (int start = 0; start <= nbits - 48; start++) {
      uint8_t b[8]{};
      b[1] = 0x69;
      for (int i = 0; i < 48; i++) {
        if (bits[start + i])
          b[2 + (i / 8)] |= (uint8_t) (1U << (7 - (i % 8)));
      }
      if (b[2] == 0xD7 && b[3] == 0x7F) {
        for (int i = 2; i <= 7; i++) b[i] = (uint8_t) ~b[i];
      }
      if (b[2] == 0x28 && (b[3] == 0x80 || b[3] == 0x00) && b[6] >= 0x01 && b[6] <= 0x05) {
        if (try_accept_2869(b, 18))
          return true;
        if (mode == 1 && threshold == 108) {
          for (int byte_i = 4; byte_i <= 7; byte_i++) {
            for (int bit_i = 0; bit_i < 8; bit_i++) {
              uint8_t orig = b[byte_i];
              b[byte_i] = (uint8_t) (orig ^ (1U << bit_i));
              if (try_accept_2869(b, 17))
                return true;
              b[byte_i] = orig;
            }
          }
        }
      }
    }

    return false;
  }
  if (nbits < 64)
    return false;

  for (int start = 0; start <= nbits - 64; start++) {
    int candidate_bits = nbits - start;
    if (candidate_bits > 80)
      candidate_bits = 80;

    uint8_t bytes[16]{};
    int candidate_bytes = (candidate_bits + 7) / 8;

    for (int i = 0; i < candidate_bits; i++) {
      if (bits[start + i]) {
        bytes[i / 8] |= (uint8_t) (1U << (7 - (i % 8)));
      }
    }

    const uint16_t target_tx_pre = active_target_tx_id_();
    if (target_tx_pre == 0) {
      int num_bits = candidate_bits;
      while ((bytes[0] & 0xF0) != 0xF0 && (bytes[0] & 0xF0) != 0x00) {
        num_bits -= 1;
        if (num_bits < 64)
          break;
        shift_left_(bytes, candidate_bytes);
      }
      if (num_bits < 64)
        continue;
      if (bytes[0] & 0xF0) {
        for (int i = 0; i < 8; i++) {
          bytes[i] = (uint8_t) ~bytes[i];
        }
      }
    } else {
      uint16_t raw_tx = (uint16_t) ((bytes[2] << 8) | bytes[1]);
      uint16_t inv_tx = (uint16_t) (((uint8_t)~bytes[2] << 8) | (uint8_t)~bytes[1]);
      if (inv_tx == target_tx_pre && raw_tx != target_tx_pre) {
        for (int i = 0; i < 8; i++) {
          bytes[i] = (uint8_t) ~bytes[i];
        }
      } else if (raw_tx != target_tx_pre) {
        continue;
      }
    }

    int zero_count = 0;
    for (int i = 0; i < 8; i++) {
      if (bytes[i] == 0)
        zero_count++;
    }
    if (zero_count > 5)
      continue;

    unsigned checksum = 0;
    for (int i = 0; i < 7; i++) {
      checksum += bytes[i];
    }
    if ((checksum & 0xFFU) == 0)
      continue;
    if ((checksum & 0xFFU) != bytes[7])
      continue;

    uint16_t tx_id = (uint16_t) ((bytes[2] << 8) | bytes[1]);
    const uint16_t target_tx = active_target_tx_id_();
    if (target_tx != 0 && tx_id != target_tx)
      continue;

    uint8_t flags = bytes[3];
    bool pairing = (flags & 0x80) != 0;
    bool battery_ok = (flags & 0x40) != 0;
    int interval_s = 0;
    switch (flags & 0x30) {
      case 0x00:
        interval_s = 10;
        break;
      case 0x10:
        interval_s = 15;
        break;
      case 0x20:
        interval_s = 20;
        break;
      default:
        interval_s = (((flags & 0x30) >> 4) + 1) * 6;
        break;
    }

    int fact = 15 - (int) (int8_t) bytes[6];
    if (fact < 7 || fact > 23)
      continue;

    float amps = (float) ((bytes[4] << 8) | bytes[5]) / (float) (1UL << fact);
    if (!(amps >= 0.0f && amps <= 200.0f))
      continue;

    int quality = 0;
    if (bytes[0] == 0x0D)
      quality += 6;
    if ((bytes[3] & 0x0F) == 0x00)
      quality += 2;
    if ((bytes[3] & 0x80) == 0)
      quality += 2;
    if ((bytes[3] & 0x40) != 0)
      quality += 2;
    if (bytes[1] != 0x00 || bytes[2] != 0x80)
      quality += 3;
    if (amps >= 0.1f && amps <= 120.0f)
      quality += 4;
    if (data >= 120)
      quality += 2;
    if (noise <= 80)
      quality += 1;
    if (tx_id == 0x0080)
      quality -= 8;
    if (bytes[0] == 0x00 && bytes[3] == 0x80)
      quality -= 8;
    if (bytes[4] == 0x00 && bytes[5] == 0x80 && bytes[6] == 0x00)
      quality -= 6;
    if (bytes[4] == 0x00 && bytes[5] == 0x04 && bytes[6] == 0x00)
      quality -= 4;

    out.tx_id = tx_id;
    out.battery_ok = battery_ok;
    out.pairing = pairing;
    out.interval_s = interval_s;
    out.amps = amps;
    out.watts = amps * mains_voltage_;
    out.quality = quality;
    snprintf(out.raw, sizeof(out.raw), "%02X %02X %02X %02X %02X %02X %02X %02X", bytes[0], bytes[1], bytes[2],
             bytes[3], bytes[4], bytes[5], bytes[6], bytes[7]);
    return true;
  }

  return false;
}

bool EfergyCc1101Component::accept_candidate_(const DecodeResult &candidate) {
  const uint32_t now = millis();

  if (preferred_tx_id_ != 0) {
    return candidate.tx_id == preferred_tx_id_ && candidate.quality >= 4;
  }

  if (locked_tx_id_ != 0) {
    return candidate.tx_id == locked_tx_id_ && candidate.quality >= 4;
  }

  if (candidate.quality < 4)
    return false;

  if (candidate.tx_id == last_tx_id_ && (now - last_tx_seen_ms_) <= 30000U) {
    if (last_tx_hits_ < 255)
      last_tx_hits_++;
  } else {
    last_tx_id_ = candidate.tx_id;
    last_tx_hits_ = 1;
  }
  last_tx_seen_ms_ = now;

  if (candidate.quality >= 10 && last_tx_hits_ >= 2) {
    locked_tx_id_ = candidate.tx_id;
    ESP_LOGI(TAG, "Locked TX candidate %04X after %u good frames", locked_tx_id_, last_tx_hits_);
    return true;
  }

  return candidate.quality >= 12;
}

uint16_t EfergyCc1101Component::active_target_tx_id_() const {
  if (preferred_tx_id_ != 0)
    return preferred_tx_id_;
  return locked_tx_id_;
}

void EfergyCc1101Component::publish_decoded_(const DecodeResult &decoded) {
  const uint32_t now = millis();
  if (last_packet_rx_ms_ != 0 && (now - last_packet_rx_ms_) < 2000U) {
    return;
  }
  last_packet_rx_ms_ = now;
  int8_t freqest = (int8_t) read_status_(0x32);
  ESP_LOGI(TAG, "Packet tx=%04X %.3fA %.1fW batt=%s int=%ds [%s] (q=%d rssi=%d rej=%u nod=%u)",
           decoded.tx_id, decoded.amps, decoded.watts,
           decoded.battery_ok ? "OK" : "LOW", decoded.interval_s, decoded.raw, decoded.quality, rssi_dbm_(),
           (unsigned) tx_rejected_count_, (unsigned) no_decode_count_);
  tx_rejected_count_ = 0;
  no_decode_count_ = 0;

  if (current_sensor_ != nullptr)
    current_sensor_->publish_state(decoded.amps);
  if (power_sensor_ != nullptr)
    power_sensor_->publish_state(decoded.watts);
  if (interval_sensor_ != nullptr)
    interval_sensor_->publish_state((float) decoded.interval_s);
  if (pairing_sensor_ != nullptr)
    pairing_sensor_->publish_state(decoded.pairing);
  if (tx_id_sensor_ != nullptr) {
    char txbuf[6];
    snprintf(txbuf, sizeof(txbuf), "%u", (unsigned) decoded.tx_id);
    tx_id_sensor_->publish_state(txbuf);
  }
  if (battery_state_sensor_ != nullptr)
    battery_state_sensor_->publish_state(decoded.battery_ok ? "OK" : "LOW");
  if (publish_raw_bytes_ && raw_bytes_sensor_ != nullptr)
    raw_bytes_sensor_->publish_state(decoded.raw);
}

void EfergyCc1101Component::log_preview_(const uint16_t *durations, const uint8_t *levels, int count) {
  int syncs = 0;
  int data = 0;
  int noise = 0;
  for (int i = 0; i < count; i++) {
    if (durations[i] < NOISE_MIN)
      noise++;
    else if (durations[i] >= SYNC_MIN)
      syncs++;
    else
      data++;
  }

  ESP_LOGD(TAG, "fsk edges=%d sync>=%d:%d data:%d noise<%d:%d", count, SYNC_MIN, syncs, data, NOISE_MIN, noise);
  char buf[280];
  int pos = snprintf(buf, sizeof(buf), "RLE(%d):", count);
  for (int i = 0; i < count && i < 40 && pos < (int) sizeof(buf) - 8; i++) {
    pos += snprintf(buf + pos, sizeof(buf) - pos, " %c%u", levels[i] ? 'H' : 'L', durations[i]);
  }
  ESP_LOGD(TAG, "%s", buf);

}

void EfergyCc1101Component::on_gdo0_change_isr_() {
  if (instance_ != nullptr)
    instance_->on_gdo0_change_();
}

void EfergyCc1101Component::on_gdo2_change_isr_() {
  if (instance_ != nullptr)
    instance_->on_gdo2_change_();
}

void EfergyCc1101Component::on_gdo2_change_() {
  bool high = digitalRead(pin_gdo2_);
  uint32_t now = micros();

  if (high) {
    carrier_high_ = true;
    active_ = true;
    packet_ready_ = false;
    edge_count_ = 0;
    capture_started_us_ = now;
    last_edge_us_ = now;
    last_level_ = digitalRead(pin_gdo0_);
    return;
  }

  if (!active_)
    return;
  carrier_high_ = false;
}

void EfergyCc1101Component::on_gdo0_change_() {
  isr_edge_count_++;
  uint32_t now = micros();
  uint32_t duration = now - last_edge_us_;
  // Reset capture cleanly on any >=1.5ms HIGH preamble (or >=2ms gap) even if already active on noise
  if (((last_level_ != 0 && duration >= 1500) || duration >= 2000) && !packet_ready_) {
    active_ = true;
    carrier_high_ = false;
    edge_count_ = 0;
    capture_started_us_ = now;
    last_edge_us_ = now;
    last_level_ = digitalRead(pin_gdo0_);
    return;
  }
  if (!active_) {
    last_edge_us_ = now;
    last_level_ = digitalRead(pin_gdo0_);
    return;
  }
  if (edge_count_ >= 260 && duration >= 2000) {
    finalize_capture_(now);
    return;
  }

  if (edge_count_ < MAX_EDGES) {
    edge_durations_[edge_count_] = (duration > 65535UL) ? 65535 : (uint16_t) duration;
    edge_levels_[edge_count_] = last_level_;
    edge_count_++;
  }
  last_edge_us_ = now;
  last_level_ = digitalRead(pin_gdo0_);

  if (edge_count_ >= MAX_EDGES) {
    finalize_capture_(now);
  }
}

void EfergyCc1101Component::finalize_capture_(uint32_t now) {
  if (!active_)
    return;

  uint32_t duration = now - last_edge_us_;
  if (edge_count_ < MAX_EDGES) {
    edge_durations_[edge_count_] = (duration > 65535UL) ? 65535 : (uint16_t) duration;
    edge_levels_[edge_count_] = last_level_;
    edge_count_++;
  }

  int count = edge_count_;
  if (count > MAX_EDGES)
    count = MAX_EDGES;

  bool tx_like = false;
  int good_high = 0;
  for (int i = 0; i < count; i++) {
    if (edge_durations_[i] >= 2000) {
      tx_like = true;
      break;
    }
    if (edge_levels_[i] != 0 &&
        ((edge_durations_[i] >= 62 && edge_durations_[i] <= 100) ||
         (edge_durations_[i] >= 132 && edge_durations_[i] <= 180))) {
      good_high++;
      if (good_high >= 28) {
        tx_like = true;
        break;
      }
    }
  }
  if (!tx_like) {
    if (count >= 40)
      tx_rejected_count_++;
    active_ = false;
    carrier_high_ = false;
    return;
  }

  for (int i = 0; i < count; i++) {
    ready_durations_[i] = edge_durations_[i];
    ready_levels_[i] = edge_levels_[i];
  }

  ready_count_ = count;
  packet_ready_ = count > 0;
  active_ = false;
  carrier_high_ = false;
}

void EfergyCc1101Component::strobe_(uint8_t cmd) {
  this->enable();
  this->write_byte(cmd);
  this->disable();
}

void EfergyCc1101Component::wr_(uint8_t addr, uint8_t val) {
  this->enable();
  this->write_byte(addr & 0x3F);
  this->write_byte(val);
  this->disable();
}

uint8_t EfergyCc1101Component::read_status_(uint8_t addr) {
  this->enable();
  this->write_byte(0xC0 | (addr & 0x3F));
  uint8_t value = this->read_byte();
  this->disable();
  return value;
}

int EfergyCc1101Component::rssi_dbm_() {
  uint8_t raw = read_status_(0x34);
  return (raw >= 128) ? ((int) (int8_t) raw / 2) - 74 : (raw / 2) - 74;
}

uint16_t EfergyCc1101Component::parse_id_(const char *spec) const {
  if (spec == nullptr || *spec == '\0')
    return 0;

  while (*spec == ' ' || *spec == '\t')
    spec++;
  if (*spec == '\0' || strcasecmp(spec, "auto") == 0)
    return 0;

  bool has_hex_alpha = false;
  bool all_digits = true;
  for (const char *p = spec; *p != '\0'; ++p) {
    if ((*p >= 'A' && *p <= 'F') || (*p >= 'a' && *p <= 'f'))
      has_hex_alpha = true;
    if (*p < '0' || *p > '9')
      all_digits = false;
  }

  char *end = nullptr;
  unsigned long value = 0;
  if ((spec[0] == '0' && (spec[1] == 'x' || spec[1] == 'X')) || has_hex_alpha) {
    value = strtoul(spec, &end, 16);
  } else if (all_digits) {
    value = strtoul(spec, &end, 10);
  } else {
    value = strtoul(spec, &end, 0);
  }

  if (end == spec || *end != '\0' || value == 0 || value > 0xFFFFUL)
    return 0;
  return (uint16_t) value;
}

void EfergyCc1101Component::apply_preferred_tx_id_() {
  preferred_tx_id_ = parse_id_(preferred_tx_id_spec_.c_str());
  locked_tx_id_ = preferred_tx_id_;
  last_tx_id_ = preferred_tx_id_;
  last_tx_hits_ = 0;
  if (preferred_tx_id_ == 0) {
    ESP_LOGI(TAG, "TX selection: auto");
  } else {
    ESP_LOGI(TAG, "TX selection fixed to %04X", preferred_tx_id_);
  }
}

void EfergyCc1101Component::shift_left_(uint8_t *bytes, int nbytes) {
  for (int i = 0; i < nbytes; i++) {
    uint8_t next = (i + 1 < nbytes) ? bytes[i + 1] : 0;
    bytes[i] = (uint8_t) ((bytes[i] << 1) | ((next & 0x80) ? 1 : 0));
  }
}

}  // namespace efergy_cc1101
}  // namespace esphome
