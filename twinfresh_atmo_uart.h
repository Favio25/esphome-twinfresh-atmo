#pragma once

#include "esphome.h"
#include <deque>
#include <string>
#include <vector>

namespace twinfresh {

static const char *const TAG = "twinfresh";

struct TwinFreshState {
  bool valid_power = false;
  bool power = false;
  std::string speed = "low";
  std::string airflow = "heat_recovery";
  int man_speed_pct = 40;
  int humidity = -1;
  int fan1_rpm = -1;
  float machine_hours = -1.0f;
  std::string filter_time_left;
  std::string alarm_text = "no alarm";
  std::string firmware;
  std::string unit_type;
  bool boost = false;
  bool filter_replace = false;
  bool relay_status = false;
  bool alarm_active = false;
  bool humidity_sensor_en = false;
  bool relay_sensor_en = false;
  bool analogv_sensor_en = false;
  int humidity_threshold = -1;
  int boost_time = -1;
  int analogv_threshold = -1;

  bool dirty = false;
};

class TwinFreshBridge {
 public:
  TwinFreshState st;
  uint32_t current_baud = 115200;
  bool ready_for_ipd = false;
  std::string device_id;
  std::string password;

  void begin(esphome::uart::UARTComponent *uart) {
    uart_ = uart;
    send_str("\r\nready\r\n");
  }

  void switch_baud(uint32_t baud) {
    if (baud == current_baud || !uart_) return;
    uart_->set_baud_rate(baud);
    uart_->load_settings();
    current_baud = baud;
    rx_line_.clear();
    expect_send_bytes_ = 0;
    raw_buf_.clear();
    ESP_LOGI(TAG, "UART switched to %u baud", (unsigned)baud);
  }

  void queue_read(uint16_t param_id) {
    if (device_id.empty() || password.empty()) return;
    std::vector<uint8_t> p = {uint8_t(param_id >> 8), uint8_t(param_id & 0xFF)};
    poll_queue_.push_back(build_packet(0x01, p));
  }

  void queue_write(uint16_t param_id, uint32_t value) {
    if (device_id.empty() || password.empty()) return;
    uint8_t hi = (param_id >> 8) & 0xFF;
    uint8_t lo = param_id & 0xFF;
    std::vector<uint8_t> val_bytes;
    if (value <= 0xFF) {
      val_bytes.push_back(uint8_t(value));
    } else {
      val_bytes.push_back(uint8_t(value & 0xFF));
      val_bytes.push_back(uint8_t((value >> 8) & 0xFF));
    }
    std::vector<uint8_t> out;
    if (hi != 0x00) {
      out.push_back(0xFF);
      out.push_back(hi);
    }
    if (val_bytes.size() > 1) {
      out.push_back(0xFE);
      out.push_back(uint8_t(val_bytes.size()));
    }
    out.push_back(lo);
    out.insert(out.end(), val_bytes.begin(), val_bytes.end());
    ESP_LOGI(TAG, "TX write 0x%04X = %u", param_id, (unsigned)value);
    cmd_queue_.push_back(build_packet(0x03, out));
    last_cmd_ms_ = millis();
  }

  void queue_fast_poll() {
    if (!ready_for_ipd || device_id.empty()) return;
    if (poll_queue_.size() > 16) return;
    queue_read(0x0001);  // state
    queue_read(0x0025);  // humidity
    queue_read(0x004A);  // fan1_speed (RPM)
    queue_read(0x0032);  // relay_status
  }

  void queue_slow_poll() {
    if (!ready_for_ipd || device_id.empty()) return;
    if (poll_queue_.size() > 24) return;
    queue_read(0x007E);  // machine_hours
    queue_read(0x0064);  // filter_timer_countdown
    queue_read(0x000F);  // humidity_sensor_state
    queue_read(0x0014);  // relay_sensor_state
    queue_read(0x0016);  // analogV_sensor_state
    queue_read(0x0019);  // humidity_treshold
    queue_read(0x0066);  // boost_time
    queue_read(0x00B8);  // analogV_treshold
  }

  void queue_static_poll() {
    if (!ready_for_ipd || device_id.empty()) return;
    queue_read(0x0086);  // firmware
    queue_read(0x00B9);  // unit_type
  }

  bool cmd_in_flight() const {
    return !cmd_queue_.empty() || (last_cmd_ms_ != 0 && (millis() - last_cmd_ms_ < 1500));
  }

  void loop(esphome::uart::UARTComponent *uart) {
    if (!uart_) uart_ = uart;
    if (!uart_) return;
    uint32_t now = millis();

    while (uart_->available()) {
      uint8_t b;
      uart_->read_byte(&b);
      last_rx_byte_ms_ = now;

      if (expect_send_bytes_ > 0) {
        raw_buf_.push_back(b);
        expect_send_bytes_--;
        if (expect_send_bytes_ == 0) {
          handle_cipsend_payload(raw_buf_);
          send_str("\r\nRecv " + std::to_string(raw_buf_.size()) + " bytes\r\n\r\nSEND OK\r\n");
          raw_buf_.clear();
        }
        continue;
      }

      if (b == '\n') {
        handle_line(rx_line_);
        rx_line_.clear();
      } else if (rx_line_.size() < 256) {
        rx_line_.push_back(static_cast<char>(b));
      }
    }

    // Pump one queued +IPD packet every 220 ms when UART is idle (FIFO writes first)
    if (ready_for_ipd && expect_send_bytes_ == 0 &&
        (!cmd_queue_.empty() || !poll_queue_.empty()) &&
        (now - last_ipd_ms_ >= 220) && (now - last_rx_byte_ms_ >= 25)) {
      std::vector<uint8_t> pkt;
      if (!cmd_queue_.empty()) {
        pkt = std::move(cmd_queue_.front());
        cmd_queue_.pop_front();
      } else {
        pkt = std::move(poll_queue_.front());
        poll_queue_.pop_front();
      }
      send_ipd(pkt);
      last_ipd_ms_ = now;
    }
  }

 private:
  esphome::uart::UARTComponent *uart_ = nullptr;
  std::string rx_line_;
  std::vector<uint8_t> raw_buf_;
  std::deque<std::vector<uint8_t>> cmd_queue_;
  std::deque<std::vector<uint8_t>> poll_queue_;
  int expect_send_bytes_ = 0;
  uint32_t last_rx_byte_ms_ = 0;
  uint32_t last_ipd_ms_ = 0;
  uint32_t last_cmd_ms_ = 0;
  bool did_initial_poll_ = false;

  void send_str(const std::string &s) {
    uart_->write_array(reinterpret_cast<const uint8_t *>(s.data()), s.size());
    uart_->flush();
  }

  void send_ipd(const std::vector<uint8_t> &pkt) {
    std::string peer = WiFi.gatewayIP().toString().c_str();
    if (peer.empty() || peer == "0.0.0.0") peer = "192.168.4.2";
    std::string hdr = "\r\n+IPD,0," + std::to_string(pkt.size()) + "," + peer + ",4000:";
    uart_->write_array(reinterpret_cast<const uint8_t *>(hdr.data()), hdr.size());
    uart_->write_array(pkt.data(), pkt.size());
    uart_->flush();
  }

  std::vector<uint8_t> build_packet(uint8_t func, const std::vector<uint8_t> &params) {
    std::vector<uint8_t> body;
    body.push_back(0x02);
    body.push_back(uint8_t(device_id.size()));
    for (char c : device_id) body.push_back(uint8_t(c));
    body.push_back(uint8_t(password.size()));
    for (char c : password) body.push_back(uint8_t(c));
    body.push_back(func);
    body.insert(body.end(), params.begin(), params.end());

    uint32_t sum = 0;
    for (uint8_t x : body) sum += x;
    uint16_t crc = uint16_t(sum & 0xFFFF);

    std::vector<uint8_t> pkt;
    pkt.push_back(0xFD);
    pkt.push_back(0xFD);
    pkt.insert(pkt.end(), body.begin(), body.end());
    pkt.push_back(uint8_t(crc & 0xFF));
    pkt.push_back(uint8_t((crc >> 8) & 0xFF));
    return pkt;
  }

  void handle_line(std::string line) {
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n'))
      line.pop_back();
    if (line.empty()) return;

    size_t at_pos = line.find("AT");
    if (at_pos == std::string::npos) return;
    if (at_pos > 0) line = line.substr(at_pos);

    if (line.rfind("AT+CWJAP", 0) == 0) {
      ESP_LOGI(TAG, "STM32: AT+CWJAP -> WIFI GOT IP");
      send_str("WIFI CONNECTED\r\nWIFI GOT IP\r\n\r\nOK\r\n");
    } else if (line.rfind("AT+UART_CUR=", 0) == 0 || line.rfind("AT+UART_DEF=", 0) == 0) {
      uint32_t new_baud = atoi(line.c_str() + 12);
      send_str("\r\nOK\r\n");
      if (new_baud >= 9600 && new_baud <= 921600) {
        switch_baud(new_baud);
        if (new_baud == 345600) ready_for_ipd = true;
      }
    } else if (line == "AT+CIFSR") {
      std::string ip = WiFi.localIP().toString().c_str();
      std::string mac = WiFi.macAddress().c_str();
      for (char &c : mac) c = static_cast<char>(tolower(static_cast<unsigned char>(c)));
      send_str("+CIFSR:STAIP,\"" + ip + "\"\r\n+CIFSR:STAMAC,\"" + mac + "\"\r\n\r\nOK\r\n");
    } else if (line == "AT+CIPSTATUS") {
      send_str("STATUS:2\r\n+CIPSTATUS:0,\"UDP\",\"1.1.1.1\",80,4000,0\r\n\r\nOK\r\n");
    } else if (line.rfind("AT+CIPSTART=4,", 0) == 0) {
      ESP_LOGD(TAG, "STM32: cloud CIPSTART=4 (emulated locally)");
      send_str("\r\n4,CONNECT\r\n\r\nOK\r\n");
    } else if (line.rfind("AT+CIPSEND=", 0) == 0) {
      size_t c1 = line.find(',');
      if (c1 != std::string::npos) {
        expect_send_bytes_ = atoi(line.c_str() + c1 + 1);
        raw_buf_.clear();
      }
      send_str("\r\nOK\r\n> ");
    } else {
      send_str("\r\nOK\r\n");
    }
  }

  void handle_cipsend_payload(const std::vector<uint8_t> &data) {
    if (data.size() < 10 || data[0] != 0xFD || data[1] != 0xFD || data[2] != 0x02) return;

    // Validate 16-bit LE checksum over data[2..-2]
    uint32_t sum = 0;
    for (size_t i = 2; i < data.size() - 2; i++) sum += data[i];
    uint16_t exp_crc = uint16_t(sum & 0xFFFF);
    uint16_t got_crc = uint16_t(data[data.size() - 2]) | (uint16_t(data[data.size() - 1]) << 8);
    if (exp_crc != got_crc) {
      ESP_LOGW(TAG, "Bad checksum in STM32 packet (got 0x%04X exp 0x%04X)", got_crc, exp_crc);
      return;
    }

    size_t ptr = 3;
    uint8_t id_len = data[ptr++];
    if (ptr + id_len >= data.size() - 2) return;
    if (device_id.empty() && id_len > 0 && id_len <= 32) {
      device_id.assign(reinterpret_cast<const char *>(&data[ptr]), id_len);
    }
    ptr += id_len;

    uint8_t pwd_len = data[ptr++];
    if (ptr + pwd_len >= data.size() - 2) return;
    if (password.empty() && pwd_len > 0 && pwd_len <= 32) {
      password.assign(reinterpret_cast<const char *>(&data[ptr]), pwd_len);
      ESP_LOGI(TAG, "Auto-learned TwinFresh device_id=%s", device_id.c_str());
    }
    ptr += pwd_len;

    if (ptr >= data.size() - 2) return;
    uint8_t func = data[ptr++];
    // Accept both FUNC_RESPONSE (0x06) and 500ms broadcast sync (0x02)
    if (func != 0x06 && func != 0x02) return;

    if (!did_initial_poll_ && !device_id.empty()) {
      did_initial_poll_ = true;
      ready_for_ipd = true;
      queue_fast_poll();
      queue_slow_poll();
      queue_static_poll();
    }

    // Parse parameter TLVs
    std::vector<uint8_t> resp;
    int ext_fn = 0;
    int val_cnt = 1;
    uint8_t hi_byte = 0;
    int is_param = 1;

    for (size_t i = ptr; i < data.size() - 2; i++) {
      uint8_t p = data[i];
      if (is_param && p == 0xFF) {
        ext_fn = 0xFF;
      } else if (is_param && p == 0xFE) {
        ext_fn = 0xFE;
      } else if (is_param && p == 0xFD) {
        ext_fn = 0xFD;
      } else {
        if (ext_fn == 0xFF) {
          hi_byte = p;
          ext_fn = 1;
        } else if (ext_fn == 0xFE) {
          val_cnt = p;
          ext_fn = 2;
        } else if (ext_fn == 0xFD) {
          ext_fn = 0;
        } else {
          if (is_param == 1) {
            resp.push_back(hi_byte);
            is_param = 0;
          } else {
            val_cnt--;
          }
          resp.push_back(p);
        }
      }

      if (val_cnt <= 0) {
        is_param = 1;
        val_cnt = 1;
        hi_byte = 0;
        if (resp.size() >= 3) {
          uint16_t pid = (uint16_t(resp[0]) << 8) | resp[1];
          decode_param(pid, resp.data() + 2, resp.size() - 2, func);
        }
        resp.clear();
      }
    }
  }

  void decode_param(uint16_t pid, const uint8_t *v, size_t len, uint8_t func) {
    if (len == 0) return;
    if (func == 0x06) {
      ESP_LOGD(TAG, "RX resp 0x%04X len=%u v0=0x%02X", pid, (unsigned)len, v[0]);
    }
    switch (pid) {
      case 0x0001:  // state (only trust direct 0x06 responses; 0x02 broadcast can report 0)
        if (func == 0x06) {
          st.power = (v[0] == 1);
          st.valid_power = true;
          st.dirty = true;
        }
        break;
      case 0x0002:  // speed
        if (v[0] == 0) st.speed = "standby";
        else if (v[0] == 1) st.speed = "low";
        else if (v[0] == 2) st.speed = "medium";
        else if (v[0] == 3) st.speed = "high";
        else if (v[0] == 0xFF) st.speed = "manual";
        st.dirty = true;
        break;
      case 0x00B7:  // airflow
        if (v[0] == 0) st.airflow = "ventilation";
        else if (v[0] == 1) st.airflow = "heat_recovery";
        else if (v[0] == 2) st.airflow = "air_supply";
        st.dirty = true;
        break;
      case 0x0044:  // man_speed (0..255 -> 1..100%)
        st.man_speed_pct = std::max(1, std::min(100, int(std::lround(v[0] * 100.0 / 255.0))));
        st.dirty = true;
        break;
      case 0x0025:  // humidity
        st.humidity = v[0];
        st.dirty = true;
        break;
      case 0x004A:  // fan1_speed (2B LE)
        if (len >= 2) st.fan1_rpm = int(v[len - 2]) | (int(v[len - 1]) << 8);
        else st.fan1_rpm = v[0];
        st.dirty = true;
        break;
      case 0x0006:  // boost_status
        st.boost = (v[0] == 1);
        st.dirty = true;
        break;
      case 0x0032:  // relay_status
        st.relay_status = (v[0] == 1);
        st.dirty = true;
        break;
      case 0x0088:  // filter_replacement_status
        st.filter_replace = (v[0] == 1);
        st.dirty = true;
        break;
      case 0x0083:  // alarm_status
        st.alarm_active = (v[0] != 0);
        st.alarm_text = (v[0] == 1) ? "alarm" : (v[0] == 2 ? "warning" : "no alarm");
        st.dirty = true;
        break;
      case 0x000F:  // humidity_sensor_state
        st.humidity_sensor_en = (v[0] == 1);
        st.dirty = true;
        break;
      case 0x0014:  // relay_sensor_state
        st.relay_sensor_en = (v[0] == 1);
        st.dirty = true;
        break;
      case 0x0016:  // analogV_sensor_state
        st.analogv_sensor_en = (v[0] == 1);
        st.dirty = true;
        break;
      case 0x0019:  // humidity_treshold
        st.humidity_threshold = v[0];
        st.dirty = true;
        break;
      case 0x0066:  // boost_time
        st.boost_time = v[0];
        st.dirty = true;
        break;
      case 0x00B8:  // analogV_treshold
        st.analogv_threshold = v[0];
        st.dirty = true;
        break;
      case 0x007E:  // machine_hours: [minutes, hours, days_lo, days_hi]
        if (len >= 4) {
          uint8_t mins = v[len - 4];
          uint8_t hrs = v[len - 3];
          uint16_t days = uint16_t(v[len - 2]) | (uint16_t(v[len - 1]) << 8);
          st.machine_hours = std::round((days * 24.0f + hrs + mins / 60.0f) * 10.0f) / 10.0f;
          st.dirty = true;
        }
        break;
      case 0x0064:  // filter_timer_countdown
        if (len >= 3) {
          uint8_t d = (len >= 4) ? v[len - 2] : v[len - 1];
          uint8_t h = (len >= 4) ? v[len - 3] : v[len - 2];
          uint8_t m = (len >= 4) ? v[len - 4] : v[len - 3];
          char buf[24];
          snprintf(buf, sizeof(buf), "%ud %02uh %02um", d, h, m);
          st.filter_time_left = buf;
          st.dirty = true;
        }
        break;
      case 0x0086:  // firmware (6 bytes)
        if (len >= 6) {
          uint16_t yr = uint16_t(v[4]) | (uint16_t(v[5]) << 8);
          char buf[32];
          snprintf(buf, sizeof(buf), "%u.%u (%04u-%02u-%02u)", v[0], v[1], yr, v[3], v[2]);
          st.firmware = buf;
          st.dirty = true;
        }
        break;
      default:
        break;
    }
  }
};

static TwinFreshBridge bridge;

}  // namespace twinfresh
