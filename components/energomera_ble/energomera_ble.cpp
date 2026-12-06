#include "energomera_ble.h"

#include "esphome/core/log.h"
#include "esphome/core/application.h"
#include "esphome/core/hal.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>

#include <esp_gatt_defs.h>
#include <esp_heap_caps.h>
#include <esp_system.h>

#define SET_STATE(st) \
  { \
    ESP_LOGV(TAG, "State change request:"); \
    if (st == FsmState::ERROR) { \
      this->error_states++; \
    } \
    this->set_state_(st); \
  }

static constexpr uint32_t BOOT_TIMEOUT_MS = 10 * 1000;
static constexpr uint32_t SAFEGUARD_INTERVAL_MS = 30 * 1000;

namespace esphome {
namespace energomera_ble {

static const char *const TAG = "energomera_ble";

namespace espbt = esphome::esp32_ble_tracker;

static const espbt::ESPBTUUID ENERGOMERA_SERVICE_UUID =
    espbt::ESPBTUUID::from_raw("b91b0100-8bef-45e2-97c3-1cd862d914df");
static const espbt::ESPBTUUID ENERGOMERA_VER_UUID = espbt::ESPBTUUID::from_raw("b91b0101-8bef-45e2-97c3-1cd862d914df");
static const espbt::ESPBTUUID ENERGOMERA_TXN_UUID = espbt::ESPBTUUID::from_raw("b91b0105-8bef-45e2-97c3-1cd862d914df");
static const espbt::ESPBTUUID ENERGOMERA_RX_UUIDS[RX_HANDLES_NUM] = {
    espbt::ESPBTUUID::from_raw("b91b0106-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b0107-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b0108-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b0109-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b010a-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b010b-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b010c-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b010d-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b010e-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b010f-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b0110-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b0111-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b0112-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b0113-8bef-45e2-97c3-1cd862d914df"),
    espbt::ESPBTUUID::from_raw("b91b0114-8bef-45e2-97c3-1cd862d914df"),
};

static char empty_str[] = "";

static char format_hex_char(uint8_t v) { return v >= 10 ? 'A' + (v - 10) : '0' + v; }

static std::string format_frame_pretty(const uint8_t *data, size_t length) {
  if (length == 0)
    return "";
  std::string ret;
  ret.resize(3 * length - 1);
  std::ostringstream ss(ret);

  for (size_t i = 0; i < length; i++) {
    switch (data[i]) {
      case 0x00:
        ss << "<NUL>";
        break;
      case 0x01:
        ss << "<SOH>";
        break;
      case 0x02:
        ss << "<STX>";
        break;
      case 0x03:
        ss << "<ETX>";
        break;
      case 0x04:
        ss << "<EOT>";
        break;
      case 0x05:
        ss << "<ENQ>";
        break;
      case 0x06:
        ss << "<ACK>";
        break;
      case 0x0d:
        ss << "<CR>";
        break;
      case 0x0a:
        ss << "<LF>";
        break;
      case 0x15:
        ss << "<NAK>";
        break;
      case 0x20:
        ss << "<SP>";
        break;
      default:
        if (data[i] <= 0x20 || data[i] >= 0x7f) {
          ss << "<" << format_hex_char((data[i] & 0xF0) >> 4) << format_hex_char(data[i] & 0x0F) << ">";
        } else {
          ss << (char) data[i];
        }
        break;
    }
  }
  if (length > 4)
    ss << " (" << length << ")";
  return ss.str();
}

static uint8_t apply_even_parity(uint8_t value) {
  uint8_t bit_count = 0;
  for (uint8_t bit = 0; bit < 7; bit++) {
    bit_count += (value >> bit) & 0x01;
  }
  uint8_t with_msb = value | 0x80;
  if ((bit_count & 0x01) != 0) {
    return with_msb;
  }
  return with_msb & 0x7F;
}

void EnergomeraBleComponent::setup() {
  ESP_LOGCONFIG(TAG, "Setting up Energomera BLE component");

  if (this->parent_ == nullptr) {
    ESP_LOGE(TAG, "BLE client parent not configured");
    this->mark_failed();
    return;
  }

  this->request_iter = this->sensors_.begin();
  this->sensor_iter = this->sensors_.begin();

  if (this->parent_->get_remote_bda() != nullptr) {
    esp_ble_gattc_cache_clean(this->parent_->get_remote_bda());
  }

  this->set_timeout(BOOT_TIMEOUT_MS, [this]() {
    ESP_LOGD(TAG, "Boot timeout, component is ready to use");
    SET_STATE(FsmState::IDLE);
  });

  if (this->scheduled_polling_) {
    for (const auto &entry : this->sensors_) {
      uint32_t interval = entry.second->get_poll_interval();
      if (interval == 0)
        interval = this->get_update_interval();

      auto &item = this->schedule_[entry.first];

      if (item.interval_ms == 0 || interval < item.interval_ms)
        item.interval_ms = interval;
    }

    ESP_LOGI(TAG, "Scheduled polling enabled: %u registers",
             static_cast<unsigned>(this->schedule_.size()));
  }

  this->internal_safeguard_();
  ESP_LOGI(TAG, "Energomera BLE setup complete.");
}

void EnergomeraBleComponent::diag_finish_request_(bool success) {
  if (!this->diag_pending_)
    return;

  this->diag_pending_ = false;
  const uint32_t now = millis();

  if (success) {
    const uint32_t elapsed = now - this->diag_started_ms_;
    ++this->diag_success_;
    this->diag_sum_ms_ += elapsed;
    this->diag_max_ms_ = std::max(this->diag_max_ms_, elapsed);
    this->diag_last_success_ms_ = now;
    this->retry_attempts_ = 0;
  } else {
    ++this->diag_failed_;
  }
}

void EnergomeraBleComponent::schedule_reconnect_() {
  if (!this->scheduled_polling_ || this->ota_paused_ ||
      this->retry_wait_)
    return;

  const uint8_t exponent = this->retry_attempts_ > 0
      ? std::min<uint8_t>(this->retry_attempts_ - 1, 4)
      : 0;

  this->retry_delay_ = std::min<uint32_t>(
      30000U, 2000U << exponent);

  this->retry_since_ = millis();
  this->retry_wait_ = true;

  ESP_LOGI(TAG, "BLE retry delay: %lu ms",
           static_cast<unsigned long>(this->retry_delay_));
}

float EnergomeraBleComponent::diag_success_rate() const {
  const uint64_t total =
      uint64_t(this->diag_success_) + this->diag_failed_;

  return total
      ? 100.0 * this->diag_success_ / total
      : NAN;
}

float EnergomeraBleComponent::diag_average_ms() const {
  return this->diag_success_
      ? double(this->diag_sum_ms_) / this->diag_success_
      : NAN;
}

float EnergomeraBleComponent::diag_age_seconds() const {
  if (!this->diag_success_)
    return NAN;

  return (millis() - this->diag_last_success_ms_) / 1000.0f;
}

float EnergomeraBleComponent::diag_connection_seconds() const {
  if (!this->diag_ready_ || !this->parent_->connected())
    return 0;

  return (millis() - this->diag_connected_ms_) / 1000.0f;
}

float EnergomeraBleComponent::diag_heap_free() const {
  return heap_caps_get_free_size(
      MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

float EnergomeraBleComponent::diag_heap_min() const {
  return heap_caps_get_minimum_free_size(
      MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

float EnergomeraBleComponent::diag_heap_largest() const {
  return heap_caps_get_largest_free_block(
      MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

std::string EnergomeraBleComponent::diag_ble_state() const {
  if (this->ota_paused_)
    return "Пауза OTA";

  if (this->parent_ == nullptr)
    return "Нет BLE-клиента";

  if (this->state_ == FsmState::NOT_INITIALIZED)
    return "Инициализация";

  if (this->parent_->connected() &&
      this->flags_.notifications_enabled)
    return "Подключено";

  if (this->state_ == FsmState::STARTING)
    return "Подключение";

  if (this->retry_wait_)
    return "Ожидание переподключения";

  return "Отключено";
}

std::string EnergomeraBleComponent::diag_reset_reason() const {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "Включение питания";
    case ESP_RST_SW: return "Программная перезагрузка";
    case ESP_RST_PANIC: return "Критическая ошибка";
    case ESP_RST_INT_WDT: return "Interrupt watchdog";
    case ESP_RST_TASK_WDT: return "Task watchdog";
    case ESP_RST_WDT: return "Watchdog";
    case ESP_RST_DEEPSLEEP: return "Выход из Deep Sleep";
    case ESP_RST_BROWNOUT: return "Просадка питания";
    case ESP_RST_EXT: return "Внешний сброс";
    default:
      return "Код " + std::to_string(
          static_cast<int>(esp_reset_reason()));
  }
}

void EnergomeraBleComponent::update() {
  if (this->ota_paused_)
    return;

  if (this->scheduled_polling_) {
    if (this->parent_->connected() &&
        this->flags_.notifications_enabled) {
      if (this->signal_strength_ != nullptr)
        this->signal_strength_->publish_state(this->rssi_);
      return;
    }

    return;
  }

  this->try_connect();
}

bool EnergomeraBleComponent::select_due_request_() {
  const uint32_t now = millis();

  auto selected = this->schedule_.end();
  uint32_t best_lateness = 0;

  for (auto it = this->schedule_.begin();
       it != this->schedule_.end(); ++it) {

    const auto &item = it->second;

    const uint32_t age = now - item.last_attempt_ms;

    if (item.attempted && age < item.interval_ms)
      continue;

    const uint32_t lateness =
        item.attempted ? age - item.interval_ms : 0;

    if (selected == this->schedule_.end() ||
        lateness > best_lateness ||
        (lateness == best_lateness &&
         item.interval_ms < selected->second.interval_ms)) {

      selected = it;
      best_lateness = lateness;
    }
  }

  if (selected == this->schedule_.end())
    return false;

  this->request_iter = this->sensors_.find(selected->first);

  return this->request_iter != this->sensors_.end();
}

void EnergomeraBleComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "Energomera BLE Component");
  if (this->parent_ != nullptr) {
    ESP_LOGCONFIG(TAG, "  target address: %s", this->parent_->address_str());
  } else {
    ESP_LOGCONFIG(TAG, "  target address: not set");
  }
}

void EnergomeraBleComponent::register_sensor(EnergomeraBleSensorBase *sensor) {
  this->sensors_.insert({sensor->get_request(), sensor});
}

#ifdef USE_TIME
void EnergomeraBleComponent::sync_device_time() {
  if (this->time_source_ == nullptr) {
    ESP_LOGE(TAG, "Time source not set. Time can not be synced.");
    return;
  }
  auto time = this->time_source_->now();
  if (!time.is_valid()) {
    ESP_LOGW(TAG, "Time is not yet valid.  Time can not be synced.");
    return;
  }
  this->time_sync_requested_ = true;
}
#endif

void EnergomeraBleComponent::loop() {
  if (this->ota_paused_)
    return;

  if (this->persistent_connection_) {
    const uint32_t elapsed =
        millis() - this->state_started_at_;

    if ((this->state_ == FsmState::STARTING &&
         elapsed > 30000) ||
        ((this->state_ == FsmState::SENDING_COMMAND ||
          this->state_ == FsmState::READING_RESPONSE) &&
         elapsed > 10000)) {
      ESP_LOGW(TAG, "BLE operation timeout");
      SET_STATE(FsmState::ERROR);
    }

    if (this->state_ == FsmState::ERROR) {
      this->ble_defer_fn_ = nullptr;
      this->flags_.notifications_enabled = false;
      SET_STATE(FsmState::DISCONNECTED);
      this->parent_->disconnect();
      return;
    }

    if (this->state_ == FsmState::DISCONNECTED) {
      if (this->parent_->state() == espbt::ClientState::IDLE) {
        SET_STATE(FsmState::IDLE);
      }
      return;
    }
  }

  ValueRefsArray vals;                                 // values from brackets, refs to this->buffers_.in
  char *in_param_ptr = (char *) &this->rx_buffer_[1];  // ref to second byte, first is STX/SOH in R1 requests

  switch (this->state_) {
    case FsmState::IDLE: {
      if (this->scheduled_polling_ &&
          this->parent_->connected() &&
          this->flags_.notifications_enabled &&
          millis() - this->schedule_last_check_ >= 50) {

        this->schedule_last_check_ = millis();

        if (this->select_due_request_())
          SET_STATE(FsmState::PREPARING_COMMAND);
      } else if (this->scheduled_polling_ &&
                 this->parent_->state() == espbt::ClientState::IDLE) {
        this->try_connect();
      }
    } break;

    case FsmState::STARTING: {
      if (this->flags_.notifications_enabled) {
        if (this->scheduled_polling_ && !this->diag_ready_) {
          this->diag_ready_ = true;
          this->diag_connected_ms_ = millis();
          ++this->diag_connections_;
        }
        SET_STATE(FsmState::PREPARING_COMMAND);
      }
    } break;

    case FsmState::PREPARING_COMMAND: {
      if (this->scheduled_polling_) {
        if (!this->select_due_request_()) {
          SET_STATE(FsmState::IDLE);
          break;
        }
      }

      if (this->request_iter == this->sensors_.end()) {
        this->error_states = 0;  // reset error count on successful completion
        SET_STATE(FsmState::PUBLISH);
        if (!this->persistent_connection_) {
          this->parent_->disconnect();
        }
        break;
      }

      SET_STATE(FsmState::SENDING_COMMAND);

      this->rx_len_ = 0;

      this->flags_.tx_error = false;
      this->flags_.rx_reply = false;

      auto req = this->request_iter->first;

      if (this->scheduled_polling_) {
        auto &item = this->schedule_.at(req);
        item.attempted = true;
        item.last_attempt_ms = millis();
        this->diag_started_ms_ = item.last_attempt_ms;
        this->diag_pending_ = true;
      }

      this->prepare_request_frame_(req.c_str());
      ESP_LOGI(TAG, "Sending request %s (%u bytes payload)", req.c_str(), this->tx_data_remaining_);
      this->send_next_fragment_();
    } break;

    case FsmState::SENDING_COMMAND: {
      if (this->flags_.tx_error) {
        ESP_LOGE(TAG, "Error sending data");
        SET_STATE(FsmState::ERROR);
      } else if (this->tx_data_remaining_ == 0) {
        SET_STATE(FsmState::READING_RESPONSE);
      }
    } break;

    case FsmState::READING_RESPONSE: {
      if (this->flags_.rx_reply) {
        SET_STATE(FsmState::GOT_RESPONSE);
      }
    } break;

    case FsmState::GOT_RESPONSE: {
      bool response_ok = false;
      do {
        if (this->rx_len_ == 0)
          break;

        auto brackets_found = get_values_from_brackets_(in_param_ptr, vals);
        if (!brackets_found)
          break;

        ESP_LOGD(TAG,
                 "Received name: '%s', values: %d, idx: 1(%s), 2(%s), 3(%s), "
                 "4(%s), 5(%s), 6(%s), 7(%s), 8(%s), 9(%s), "
                 "10(%s), 11(%s), 12(%s)",
                 in_param_ptr, brackets_found, vals[0], vals[1], vals[2], vals[3], vals[4], vals[5], vals[6], vals[7],
                 vals[8], vals[9], vals[10], vals[11]);

        if (in_param_ptr[0] == '\0') {
          if (vals[0][0] == 'E' && vals[0][1] == 'R' && vals[0][2] == 'R') {
            ESP_LOGE(TAG, "Request '%s' either not supported or malformed. Error code %s", in_param_ptr, vals[0]);
          } else {
            ESP_LOGE(TAG, "Request '%s' either not supported or malformed.", in_param_ptr);
          }
          break;
        }

        auto req = this->request_iter->first;
        if (this->request_iter->second->get_function() != in_param_ptr) {
          ESP_LOGE(TAG, "Returned data name mismatch. Skipping frame");
          break;
        }

        auto range = sensors_.equal_range(req);
        response_ok = true;
        for (auto it = range.first; it != range.second; ++it) {
          if (this->scheduled_polling_) {
            it->second->reset();

            if (set_sensor_value_(it->second, vals)) {
              it->second->publish();
              this->error_states = 0;
            } else {
              response_ok = false;
            }
          } else if (!it->second->is_failed()) {
            set_sensor_value_(it->second, vals);
          }
        }
      } while (0);

      if (this->scheduled_polling_)
        this->diag_finish_request_(response_ok);

      if (!this->scheduled_polling_)
        this->request_iter = this->sensors_.upper_bound(this->request_iter->first);
      this->rx_len_ = 0;
      SET_STATE(FsmState::PREPARING_COMMAND);
    } break;

    case FsmState::PUBLISH: {
      if (this->sensor_iter != this->sensors_.end()) {
        this->sensor_iter->second->publish();
        this->sensor_iter++;
      } else {
        if (this->signal_strength_ != nullptr) {
          this->signal_strength_->publish_state(this->rssi_);
        }
        SET_STATE(FsmState::IDLE);
      }
    } break;

    case FsmState::NOT_INITIALIZED:
    case FsmState::DISCONNECTED:
    case FsmState::ERROR:
      // do nothing
      break;
  }
}

uint8_t EnergomeraBleComponent::get_values_from_brackets_(char *line, ValueRefsArray &vals) {
  // line = "VOLTA(100.1)VOLTA(200.1)VOLTA(300.1)VOLTA(400.1)"
  vals.fill(empty_str);

  uint8_t idx = 0;
  bool got_param_name{false};
  char *p = line;
  while (*p && idx < VAL_NUM) {
    if (*p == '(') {
      if (!got_param_name) {
        got_param_name = true;
        *p = '\0';  // null-terminate param name
      }
      char *start = p + 1;
      char *end = strchr(start, ')');
      if (end) {
        *end = '\0';  // null-terminate value
        if (idx < VAL_NUM) {
          vals[idx++] = start;
        }
        p = end;
      }
    }
    p++;
  }
  return idx;  // at least one bracket found
}

bool char2float(const char *str, float &value) {
  if (str == nullptr || *str == '\0')
    return false;

  char *end = nullptr;
  errno = 0;
  value = strtof(str, &end);

  if (end == str || errno == ERANGE || !std::isfinite(value))
    return false;

  return *end == '\0' || *end == '*' || *end == '#';
}

// Get N-th value from comma-separated string, 1-based index
// line = "20.08.24,0.45991"
// get_nth_value_from_csv_(line, 1) -> "20.08.24"
// get_nth_value_from_csv_(line, 2) -> "0.45991"
char *EnergomeraBleComponent::get_nth_value_from_csv_(char *line, uint8_t idx) {
  if (idx == 0) {
    return line;
  }
  char *ptr = line;
  while (--idx > 0) {
    ptr = strchr(ptr, ',');
    if (ptr == nullptr)
      return nullptr;
    ++ptr;
  }

  char *end = strchr(ptr, ',');
  if (end != nullptr)
    *end = '\0';

  return ptr;
}

bool EnergomeraBleComponent::set_sensor_value_(EnergomeraBleSensorBase *sensor, ValueRefsArray &vals) {
  auto type = sensor->get_type();
  bool ret = true;

  uint8_t idx = sensor->get_index() - 1;
  if (idx >= VAL_NUM) {
    ESP_LOGE(TAG, "Invalid sensor index %u", idx);
    return false;
  }
  if (vals[idx] == nullptr || vals[idx][0] == '\0')
    return false;

  char str_buffer[128] = {'\0'};
  if (strlen(vals[idx]) >= sizeof(str_buffer)) {
    ESP_LOGW(TAG, "Sensor response value too long");
    return false;
  }

  strncpy(str_buffer, vals[idx], sizeof(str_buffer) - 1);

  char *str = str_buffer;
  uint8_t sub_idx = sensor->get_sub_index();
  if (sub_idx == 0) {
    ESP_LOGV(TAG, "Setting value for sensor '%s', idx = %d to '%s'", sensor->get_request().c_str(), idx + 1, str);
  } else {
    ESP_LOGV(TAG, "Extracting value for sensor '%s', idx = %d, sub_idx = %d from '%s'", sensor->get_request().c_str(),
             idx + 1, sub_idx, str);
    str = this->get_nth_value_from_csv_(str, sub_idx);
    if (str == nullptr) {
      ESP_LOGE(TAG,
               "Cannot extract sensor value by sub-index %d. Is data "
               "comma-separated? Also note that sub-index starts "
               "from 1",
               sub_idx);
      return false;
    }
    ESP_LOGV(TAG, "Setting value using sub-index = %d, extracted sensor value is '%s'", sub_idx, str);
  }

#ifdef USE_SENSOR
  if (type == SensorType::SENSOR) {
    float f = 0;
    // todo: for non-energomeras... value can be "100.0" or "100.0*kWh" or
    // "100.0#A"
    ret = str && str[0] && char2float(str, f);
    if (ret) {
      static_cast<EnergomeraBleSensor *>(sensor)->set_value(f);
    } else {
      ESP_LOGE(TAG,
               "Cannot convert incoming data to a number. Consider using a "
               "text sensor. Invalid data: '%s'",
               str);
    }
  }
#endif
#ifdef USE_TEXT_SENSOR
  if (type == SensorType::TEXT_SENSOR) {
    static_cast<EnergomeraBleTextSensor *>(sensor)->set_value(str);
  }
#endif
  return ret;
}

const char *ble_client_state_to_string(espbt::ClientState state) {
  switch (state) {
    case espbt::ClientState::INIT:
      return "INIT";
    case espbt::ClientState::DISCONNECTING:
      return "DISCONNECTING";
    case espbt::ClientState::IDLE:
      return "IDLE";
    case espbt::ClientState::DISCOVERED:
      return "DISCOVERED";
    case espbt::ClientState::CONNECTING:
      return "CONNECTING";
    case espbt::ClientState::CONNECTED:
      return "CONNECTED";
    case espbt::ClientState::ESTABLISHED:
      return "ESTABLISHED";
    default:
      return "UNKNOWN";
  }
}

void EnergomeraBleComponent::internal_safeguard_() {
  static uint16_t ble_connectings = 0;

  if (this->state_ == FsmState::ERROR) {
    error_states++;
  }

  auto my_ble_state = this->node_state;
  auto parent_ble_state = this->parent_->state();
  if (my_ble_state == espbt::ClientState::CONNECTING) {
    ble_connectings++;
  }

  ESP_LOGV(TAG,
           "Internal safeguard. FSM state is %s, My BLE state is %s, Parent "
           "BLE state is %s. Error states count: %u, BLE connecting states count: %u. Tries till reboot: %u",
           this->state_to_string_(this->state_), ble_client_state_to_string(my_ble_state),
           ble_client_state_to_string(parent_ble_state), error_states, ble_connectings,
           tries_till_reboot_ - error_states);

  if (!this->ota_paused_ && error_states > tries_till_reboot_) {  // || ble_connectings > tries_till_reboot_) {
    ESP_LOGE(TAG, "Too many errors or BLE connecting states. Rebooting.");
    ble_connectings = 0;
    error_states = 0;
    SET_STATE(FsmState::IDLE);
    this->parent_->disconnect();
    delay(100);
    App.reboot();
  }

  this->set_timeout("energomera_internal_safeguard", SAFEGUARD_INTERVAL_MS, [this]() { this->internal_safeguard_(); });
}

void EnergomeraBleComponent::remove_bonding() {
  if (this->parent_ == nullptr) {
    return;
  }
  if (this->parent_->get_remote_bda() != nullptr) {
    auto status = esp_ble_remove_bond_device(this->parent_->get_remote_bda());
    ESP_LOGI(TAG, "Bond removal. Status %d", status);
    esp_ble_gattc_cache_clean(this->parent_->get_remote_bda());
  }
  SET_STATE(FsmState::IDLE);
}

void EnergomeraBleComponent::pause_for_ota() {
  ESP_LOGI(TAG, "Pausing meter polling for OTA");
  this->ota_paused_ = true;
  this->diag_pending_ = false;
  this->retry_wait_ = false;
  this->ble_defer_fn_ = nullptr;
  this->flags_.raw = 0;
  SET_STATE(FsmState::IDLE);
  if (this->parent_ != nullptr)
    this->parent_->disconnect();
}

void EnergomeraBleComponent::resume_after_ota() {
  ESP_LOGI(TAG, "Resuming meter polling after OTA error");
  this->ota_paused_ = false;
}

void EnergomeraBleComponent::try_connect() {
  if (this->ota_paused_)
    return;

  if (this->state_ != FsmState::IDLE) {
    ESP_LOGW(TAG, "Not in IDLE state, can't start data collection. Current state is %s",
             this->state_to_string_(this->state_));
    return;
  }
  const bool reuse_connection =
      this->persistent_connection_ &&
      this->parent_->connected() &&
      this->flags_.notifications_enabled &&
      this->ch_handle_tx_ != 0;

  if (this->persistent_connection_ && !reuse_connection &&
      this->parent_->state() != espbt::ClientState::IDLE) {
    if (this->parent_->connected())
      this->parent_->disconnect();
    return;
  }

  if (this->scheduled_polling_ && !reuse_connection) {
    if (this->retry_wait_ &&
        millis() - this->retry_since_ < this->retry_delay_)
      return;

    this->retry_wait_ = false;

    if (this->retry_attempts_ < 5)
      ++this->retry_attempts_;
  }

  ESP_LOGI(TAG, "Initiating data collection from Energomera BLE device");

  SET_STATE(FsmState::STARTING);

  if (!reuse_connection) {
    for (auto &entry : this->schedule_)
      entry.second.attempted = false;

    this->ch_handle_tx_ = 0;
    this->ch_handle_cccd_ = 0;
    memset(this->ch_handles_rx_, 0, sizeof(this->ch_handles_rx_));
  }
  this->tx_fragment_started_ = false;
  this->tx_sequence_counter_ = 0;
  this->tx_ptr_ = nullptr;
  this->tx_data_remaining_ = 0;
  this->rx_len_ = 0;
  this->rx_fragments_expected_ = 0;
  this->rx_current_fragment_ = 0;
  this->flags_.raw = 0;
  this->flags_.notifications_enabled = reuse_connection;
  this->ble_defer_fn_ = nullptr;

  for (auto &entry : this->sensors_) {
    entry.second->reset();
  }

  this->request_iter = this->sensors_.begin();
  this->sensor_iter = this->sensors_.begin();

  if (reuse_connection) {
    ESP_LOGI(TAG, "Reusing persistent BLE connection");
    SET_STATE(FsmState::PREPARING_COMMAND);
    return;
  }

  esp_ble_gatt_set_local_mtu(DESIRED_MTU);

  esp_ble_auth_req_t auth_req = ESP_LE_AUTH_REQ_SC_MITM_BOND;
  esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(auth_req));

  esp_ble_io_cap_t iocap = ESP_IO_CAP_IN;
  esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(iocap));

  uint8_t key_size = 16;
  esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(key_size));

  uint8_t oob_support = ESP_BLE_OOB_DISABLE;
  esp_ble_gap_set_security_param(ESP_BLE_SM_OOB_SUPPORT, &oob_support, sizeof(oob_support));

  uint8_t bonding = ESP_BLE_ENC_KEY_MASK;
  esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &bonding, sizeof(uint8_t));
  // uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
  // esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(init_key));

  // uint8_t resp_key = ESP_BLE_ID_KEY_MASK;
  // esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &resp_key, sizeof(resp_key));

  this->parent_->connect();
}

void EnergomeraBleComponent::send_next_fragment_() {
  this->run_in_ble_thread_([this]() {
    if (!this->ble_send_next_fragment_()) {
      this->ble_set_error_();
    }
  });
}

void EnergomeraBleComponent::ble_set_error_() {
  this->parent_->run_later([this]() { this->flags_.tx_error = true; });
}

bool EnergomeraBleComponent::ble_discover_characteristics_() {
  bool result{true};
  esphome::ble_client::BLECharacteristic *chr;
  ESP_LOGV(TAG, "Discovering Energomera characteristics...");
  if (!this->ch_handle_tx_) {
    chr = this->parent_->get_characteristic(ENERGOMERA_SERVICE_UUID, ENERGOMERA_TXN_UUID);
    if (chr == nullptr) {
      ESP_LOGW(TAG, "No TX/Notify found");
      result = false;
    } else {
      this->ch_handle_tx_ = chr->handle;
    }
  }
  auto *descr = this->parent_->get_config_descriptor(this->ch_handle_tx_);
  if (descr == nullptr) {
    ESP_LOGW(TAG, "No CCCD descriptor found");
    result = false;
  } else {
    this->ch_handle_cccd_ = descr->handle;
  }

  for (size_t i = 0; i < sizeof(this->ch_handles_rx_) / sizeof(this->ch_handles_rx_[0]); i++) {
    if (this->ch_handles_rx_[i] == 0) {
      chr = this->parent_->get_characteristic(ENERGOMERA_SERVICE_UUID, ENERGOMERA_RX_UUIDS[i]);
      if (chr == nullptr) {
        ESP_LOGW(TAG, "No RX%zu found", i);
        result = false;
      } else {
        this->ch_handles_rx_[i] = chr->handle;
      }
    }
  }

  return result;
}

void EnergomeraBleComponent::prepare_request_frame_(const std::string &request) {
  // Prepare the command frame
  size_t len = snprintf((char *) this->tx_buffer_, TX_BUFFER_SIZE, "/?!\x01R1\x02%s\x03", request.c_str());
  len++;  // include null terminator

  // Check sum
  int checksum = 0;
  for (size_t i = 0; i < len - 5; i++) {
    checksum += this->tx_buffer_[i + 4];
  }
  this->tx_buffer_[len - 1] = static_cast<uint8_t>(checksum & 0x7F);

  // Parity
  for (size_t i = 0; i < len; i++) {
    this->tx_buffer_[i] = apply_even_parity(this->tx_buffer_[i]);
  }

  this->tx_data_remaining_ = len;
  this->tx_ptr_ = &this->tx_buffer_[0];

  this->tx_fragment_started_ = false;
  this->tx_sequence_counter_ = 0;
}

uint16_t EnergomeraBleComponent::get_max_payload_() const {
  if (this->mtu_ <= 4)
    return 0;
  return this->mtu_ - 4;
}

void EnergomeraBleComponent::run_in_ble_thread_(const ble_defer_fn_t &fn) {
  if (this->parent_ == nullptr) {
    return;
  }
  this->ble_defer_fn_ = fn;
  esp_ble_gap_read_rssi(this->parent_->get_remote_bda());
}

bool EnergomeraBleComponent::ble_send_next_fragment_() {
  if (this->parent_ == nullptr || this->ch_handle_tx_ == 0) {
    ESP_LOGV(TAG, "BLE component not ready");
    return false;
  }

  if (this->tx_ptr_ == nullptr || this->tx_data_remaining_ == 0) {
    ESP_LOGV(TAG, "No data to send");
    return false;
  }

  uint16_t max_payload = this->get_max_payload_();
  if (max_payload == 0) {
    ESP_LOGW(TAG, "MTU too small to carry command data");
    return false;
  }

  bool more_after_this = this->tx_data_remaining_ > max_payload;
  uint16_t payload_len = more_after_this ? max_payload : this->tx_data_remaining_;

  const uint8_t packet_len = payload_len + 1;
  uint8_t packet[packet_len];

  if (!this->tx_fragment_started_) {
    this->tx_fragment_started_ = true;
    this->tx_sequence_counter_ = 0;
    if (more_after_this) {
      packet[0] = 0x00;
    } else {
      packet[0] = 0x80;
      if (this->mtu_ > 23)
        packet[0] |= 0x40;
    }
  } else {
    this->tx_sequence_counter_ = (this->tx_sequence_counter_ + 1) & 0x7F;
    packet[0] = this->tx_sequence_counter_;
    if (!more_after_this)
      packet[0] |= 0x80;
  }
  memcpy(packet + 1, this->tx_ptr_, payload_len);

  esp_err_t status =
      esp_ble_gattc_write_char(this->parent_->get_gattc_if(), this->parent_->get_conn_id(), this->ch_handle_tx_,
                               packet_len, packet, ESP_GATT_WRITE_TYPE_NO_RSP, ESP_GATT_AUTH_REQ_NONE);
  if (status != ESP_OK) {
    ESP_LOGW(TAG, "esp_ble_gattc_write_char failed: %d", status);
    return false;
  }

#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
  char hex_buf[format_hex_pretty_size(TX_BUFFER_SIZE + 1)];
  ESP_LOGV(TAG, "TX: %s", format_hex_pretty_to(hex_buf, sizeof(hex_buf), packet, packet_len, '.'));
#endif

  if (more_after_this) {
    this->tx_ptr_ += payload_len;
    this->tx_data_remaining_ -= payload_len;
    this->send_next_fragment_();
  } else {
    this->tx_ptr_ = nullptr;
    this->tx_data_remaining_ = 0;
  }
  return true;
}

// Hex dump at VERY_VERBOSE, split into short lines: keeps the stack buffer small
// and stays under the logger's line length limit.
void EnergomeraBleComponent::log_hex_(const char *dir, const uint8_t *data, size_t len) {
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERY_VERBOSE
  static constexpr size_t CHUNK = 32;
  char hex_buf[format_hex_pretty_size(CHUNK)];
  for (size_t off = 0; off < len; off += CHUNK) {
    size_t n = std::min(CHUNK, len - off);
    ESP_LOGVV(TAG, "%s[%u]: %s", dir, static_cast<unsigned>(off), format_hex_pretty_to(hex_buf, data + off, n, '.'));
  }
#endif
}

void EnergomeraBleComponent::ble_initiate_fragment_reads_(uint8_t fragments_to_read) {
  uint8_t fragments = fragments_to_read;

  if (fragments == 0) {
    ESP_LOGW(TAG, "Meter reported 0 fragments to read, reading 1");
    fragments = 1;
  }
  if (fragments > RX_HANDLES_NUM)
    fragments = RX_HANDLES_NUM;

  this->rx_fragments_expected_ = fragments;
  this->rx_current_fragment_ = 0;
  this->rx_len_ = 0;

  this->ble_request_next_fragment_();
}

void EnergomeraBleComponent::ble_request_next_fragment_() {
  if (this->rx_current_fragment_ >= this->rx_fragments_expected_) {
    this->flags_.rx_reply = true;
    if (this->rx_len_ == 0) {
      return;
    }
    for (size_t i = 0; i < this->rx_len_; i++) {
      this->rx_buffer_[i] = this->rx_buffer_[i] & 0x7F;
    }
    this->rx_buffer_[this->rx_len_] = '\0';
    ESP_LOGV(TAG, "RX: %s", format_frame_pretty(this->rx_buffer_, this->rx_len_).c_str());
    this->log_hex_("RX", this->rx_buffer_, this->rx_len_);
    return;
  }

  uint16_t handle = this->ch_handles_rx_[this->rx_current_fragment_];
  if (handle == 0) {
    ESP_LOGW(TAG, "Response characteristic index %u not resolved, next", this->rx_current_fragment_);
    this->rx_current_fragment_++;
    this->ble_request_next_fragment_();
    return;
  }

  esp_err_t status = esp_ble_gattc_read_char(this->parent_->get_gattc_if(), this->parent_->get_conn_id(), handle,
                                             ESP_GATT_AUTH_REQ_NONE);
  if (status != ESP_OK) {
    ESP_LOGW(TAG, "Failed to request response read (handle 0x%04X): %d", handle, status);
    SET_STATE(FsmState::ERROR);
  }
}

void EnergomeraBleComponent::ble_read_fragment_(const esp_ble_gattc_cb_param_t::gattc_read_char_evt_param &param) {
  if (param.status != ESP_GATT_OK) {
    ESP_LOGW(TAG, "Response read failed (handle 0x%04X): %d", param.handle, param.status);
    SET_STATE(FsmState::ERROR);
    return;
  }

  if (this->rx_len_ + param.value_len >= RX_BUFFER_SIZE) {
    ESP_LOGE(TAG, "BLE response buffer overflow");
    SET_STATE(FsmState::ERROR);
    return;
  }

  memcpy(this->rx_buffer_ + this->rx_len_, param.value, param.value_len);
  this->rx_len_ += param.value_len;

  this->rx_current_fragment_++;
  this->ble_request_next_fragment_();
}

void EnergomeraBleComponent::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                                 esp_ble_gattc_cb_param_t *param) {
  switch (event) {
    case ESP_GATTC_OPEN_EVT: {
      if (!this->parent_->check_addr(param->open.remote_bda))
        break;

      if (param->open.status == ESP_GATT_OK) {
        esp_ble_gattc_send_mtu_req(this->parent_->get_gattc_if(), this->parent_->get_conn_id());
        break;
      }

      if (!this->flags_.already_disconnected) {
        ESP_LOGW(TAG, "Failed to open GATT connection: status=%d", param->open.status);
        SET_STATE(FsmState::ERROR);
      }

      break;
    }

    case ESP_GATTC_CFG_MTU_EVT: {
      if (param->cfg_mtu.status == ESP_GATT_OK) {
        this->mtu_ = param->cfg_mtu.mtu;
      }
      break;
    }

    case ESP_GATTC_SEARCH_CMPL_EVT: {
      if (param->search_cmpl.conn_id != this->parent_->get_conn_id())
        break;
      ESP_LOGVV(TAG, "ESP_GATTC_SEARCH_CMPL_EVT: connected=%s, paired=%s", this->parent_->connected() ? "YES" : "NO",
                this->parent_->is_paired() ? "YES" : "NO");

      if (!this->ble_discover_characteristics_()) {
        SET_STATE(FsmState::ERROR);
        this->parent_->disconnect();
        break;
      }

      // TODO: check if characteristics not found - we need to disconnect, then
      //       remove bond, and retry connection to re-establish the bond

      esp_err_t status = esp_ble_gattc_register_for_notify(this->parent_->get_gattc_if(),
                                                           this->parent_->get_remote_bda(), this->ch_handle_tx_);
      if (status != ESP_OK) {
        ESP_LOGW(TAG, "esp_ble_gattc_register_for_notify failed: %d (continuing)", status);
      }

      uint16_t notify_en = 0x0001;
      auto err = esp_ble_gattc_write_char_descr(this->parent_->get_gattc_if(), this->parent_->get_conn_id(),
                                                this->ch_handle_cccd_, sizeof(notify_en), (uint8_t *) &notify_en,
                                                ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE);

      if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to enable notifications on handle 0x%04X: %d", this->ch_handle_cccd_, err);
        SET_STATE(FsmState::ERROR);
        this->parent_->disconnect();
        return;
      }

    } break;

    case ESP_GATTC_READ_CHAR_EVT: {
      if (param->read.conn_id != this->parent_->get_conn_id())
        break;
      this->ble_read_fragment_(param->read);
      break;
    }

    case ESP_GATTC_WRITE_DESCR_EVT: {
      if (param->write.conn_id != this->parent_->get_conn_id())
        break;
      ESP_LOGVV(TAG, "ESP_GATTC_WRITE_DESCR_EVT received (handle = 0x%04X, status=%d)", param->write.handle,
                param->write.status);

      if (param->write.status == ESP_GATT_OK) {
        this->flags_.notifications_enabled = true;
      } else {
        ESP_LOGW(TAG, "Failed to enable notifications: %d", param->write.status);
        SET_STATE(FsmState::ERROR);
        this->parent_->disconnect();
      }
      break;
    }

    case ESP_GATTC_NOTIFY_EVT: {
      if (param->notify.conn_id != this->parent_->get_conn_id())
        break;

      ESP_LOGV(TAG, "Notification received (handle = 0x%04X, len = %u)", param->notify.handle, param->notify.value_len);

      if (!param->notify.is_notify)
        break;

      if (!param->notify.value || param->notify.value_len == 0) {
        ESP_LOGW(TAG, "Notification with empty payload received");
        break;
      }

      uint8_t fragment_count = param->notify.value[0];
      ESP_LOGV(TAG, "Notification received (%u fragments to read)", fragment_count);
      this->ble_initiate_fragment_reads_(fragment_count);
      break;
    }

    case ESP_GATTC_DISCONNECT_EVT: {
      if (!this->parent_->check_addr(param->disconnect.remote_bda))
        break;

      if (this->scheduled_polling_) {
        if (!this->ota_paused_) {
          this->diag_finish_request_(false);

          if (this->diag_ready_)
            ++this->diag_disconnects_;

          this->schedule_reconnect_();
        }
        this->diag_ready_ = false;
      }

      if (param->disconnect.reason == 0x16) {
        ESP_LOGVV(TAG, "GATT client disconnected: reason=0x%02X", param->disconnect.reason);
      } else {
        ESP_LOGW(TAG, "GATT client disconnected unexpectedly: reason=0x%02X", param->disconnect.reason);
        this->error_states++;
      }

      this->ch_handle_tx_ = 0;
      this->ch_handle_cccd_ = 0;
      memset(this->ch_handles_rx_, 0, sizeof(this->ch_handles_rx_));

      this->tx_fragment_started_ = false;
      this->tx_sequence_counter_ = 0;
      this->mtu_ = 23;
      this->tx_ptr_ = nullptr;
      this->tx_data_remaining_ = 0;
      this->rx_len_ = 0;
      this->rx_fragments_expected_ = 0;
      this->rx_current_fragment_ = 0;
      this->flags_.already_disconnected = true;
      this->flags_.notifications_enabled = false;
      this->ble_defer_fn_ = nullptr;

      if (this->state_ != FsmState::PUBLISH) {
        SET_STATE(FsmState::IDLE);
      }
      break;
    }
    default:
      break;
  }
}

void EnergomeraBleComponent::gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  switch (event) {
    case ESP_GAP_BLE_PASSKEY_REQ_EVT:
      if (!this->parent_->check_addr(param->ble_security.ble_req.bd_addr)) {
        break;
      }
      this->flags_.pin_code_was_requested = true;
      ESP_LOGV(TAG, "Supplying configured PIN");
      esp_ble_passkey_reply(param->ble_security.ble_req.bd_addr, true, this->passkey_);
      break;

    case ESP_GAP_BLE_SEC_REQ_EVT: {
      if (!this->parent_->check_addr(param->ble_security.ble_req.bd_addr)) {
        break;
      }
      auto auth_cmpl = param->ble_security.auth_cmpl;
      ESP_LOGV(TAG, "ESP_GAP_BLE_SEC_REQ_EVT success: %d, fail reason: %d, auth mode: %d", auth_cmpl.success,
               auth_cmpl.fail_reason, auth_cmpl.auth_mode);
      esp_err_t sec_rsp = esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
      ESP_LOGV(TAG, "esp_ble_gap_security_rsp result: %d", sec_rsp);
      break;
    }

    case ESP_GAP_BLE_AUTH_CMPL_EVT: {
      if (!this->parent_->check_addr(param->ble_security.auth_cmpl.bd_addr)) {
        break;
      }

      if (param->ble_security.auth_cmpl.success) {
        ESP_LOGVV(TAG, "Pairing completed successfully. Did we tell PIN to device ? %s ***",
                  this->flags_.pin_code_was_requested ? "YES" : "NO");

      } else {
        ESP_LOGE(TAG, "*** Pairing FAILED, reason=%d ***", param->ble_security.auth_cmpl.fail_reason);
      }
    } break;

    case ESP_GAP_BLE_READ_RSSI_COMPLETE_EVT: {
      if (!this->parent_->check_addr(param->read_rssi_cmpl.remote_addr)) {
        break;
      }

      this->rssi_ = param->read_rssi_cmpl.rssi;
      if (this->ble_defer_fn_ != nullptr) {
        auto fn = this->ble_defer_fn_;
        this->ble_defer_fn_ = nullptr;
        fn();
      }
    }
    default:
      break;
  }
}

const char *EnergomeraBleComponent::state_to_string_(FsmState state) const {
  switch (state) {
    case FsmState::NOT_INITIALIZED:
      return "NOT_INITIALIZED";
    case FsmState::IDLE:
      return "IDLE";
    case FsmState::STARTING:
      return "STARTING";
    case FsmState::PREPARING_COMMAND:
      return "PREPARING_COMMAND";
    case FsmState::SENDING_COMMAND:
      return "SENDING_COMMAND";
    case FsmState::READING_RESPONSE:
      return "READING_RESPONSE";
    case FsmState::GOT_RESPONSE:
      return "GOT_RESPONSE";
    case FsmState::PUBLISH:
      return "PUBLISH";
    case FsmState::ERROR:
      return "ERROR";
    case FsmState::DISCONNECTED:
      return "DISCONNECTED";
    default:
      return "UNKNOWN";
  }
}

void EnergomeraBleComponent::set_state_(FsmState state) {
  if (this->scheduled_polling_ &&
      state == FsmState::ERROR &&
      this->state_ != FsmState::ERROR &&
      !this->ota_paused_) {
    this->diag_finish_request_(false);
    this->schedule_reconnect_();
  }

  ESP_LOGV(TAG, "State change: %s -> %s", state_to_string_(this->state_), state_to_string_(state));
  this->state_ = state;
  this->state_started_at_ = millis();
}

}  // namespace energomera_ble
}  // namespace esphome
