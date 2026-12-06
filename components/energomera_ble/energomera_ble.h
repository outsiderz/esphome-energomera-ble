#pragma once

#include "esphome/components/ble_client/ble_client.h"
#include "esphome/core/component.h"

#ifdef USE_TIME
#include "esphome/components/time/real_time_clock.h"
#endif

#include <esp_gattc_api.h>

#include <cmath>
#include <array>
#include <map>
#include <string>
#include <vector>

#include "energomera_ble_sensor.h"

namespace esphome {
namespace energomera_ble {

const uint8_t VAL_NUM = 12;
using ValueRefsArray = std::array<char *, VAL_NUM>;
using SensorMap = std::multimap<std::string, EnergomeraBleSensorBase *>;

using ble_defer_fn_t = std::function<void()>;  // NOLINT

static constexpr size_t RX_HANDLES_NUM = 15;
static constexpr size_t TX_BUFFER_SIZE = 64;
static constexpr size_t RX_BUFFER_SIZE = 256;

static constexpr size_t DESIRED_MTU = 64;

class EnergomeraBleComponent : public PollingComponent, public ble_client::BLEClientNode {
 public:
  EnergomeraBleComponent(){};

  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_BLUETOOTH; };

  void set_passkey(uint32_t passkey) { this->passkey_ = passkey % 1000000U; };
  void set_signal_strength(sensor::Sensor *signal_strength) { signal_strength_ = signal_strength; }
  void set_tries_till_reboot(uint16_t tries) { this->tries_till_reboot_ = tries; };
  void register_sensor(EnergomeraBleSensorBase *sensor);

  void set_persistent_connection(bool enabled) {
    this->persistent_connection_ = enabled;
  }

  void set_scheduled_polling(bool enabled) {
    this->scheduled_polling_ = enabled;
  }

  float diag_connections() const { return diag_connections_; }
  float diag_disconnects() const { return diag_disconnects_; }
  float diag_success() const { return diag_success_; }
  float diag_failed() const { return diag_failed_; }
  float diag_max_ms() const { return diag_success_ ? diag_max_ms_ : NAN; }

  float diag_success_rate() const;
  float diag_average_ms() const;
  float diag_age_seconds() const;
  float diag_connection_seconds() const;
  float diag_heap_free() const;
  float diag_heap_min() const;
  float diag_heap_largest() const;
  std::string diag_ble_state() const;
  std::string diag_reset_reason() const;

  void pause_for_ota();
  void resume_after_ota();
  void try_connect();
  void remove_bonding();

#ifdef USE_TIME
  void set_time_source(time::RealTimeClock *rtc) { this->time_source_ = rtc; };
  void sync_device_time();  // set current time from RTC
#endif

 protected:
  void log_hex_(const char *dir, const uint8_t *data, size_t len);
  bool set_sensor_value_(EnergomeraBleSensorBase *sensor, ValueRefsArray &vals);

  enum class FsmState : uint8_t {
    NOT_INITIALIZED = 0,
    IDLE,
    STARTING,
    PREPARING_COMMAND,
    SENDING_COMMAND,
    READING_RESPONSE,
    GOT_RESPONSE,
    PUBLISH,
    ERROR,
    DISCONNECTED
  };
  FsmState state_{FsmState::NOT_INITIALIZED};
  bool persistent_connection_{false};
  bool ota_paused_{false};
  bool scheduled_polling_{false};
  uint32_t schedule_last_check_{0};

  uint32_t diag_connections_{0};
  uint32_t diag_disconnects_{0};
  uint32_t diag_success_{0};
  uint32_t diag_failed_{0};
  uint32_t diag_max_ms_{0};
  uint64_t diag_sum_ms_{0};

  uint32_t diag_started_ms_{0};
  uint32_t diag_last_success_ms_{0};
  uint32_t diag_connected_ms_{0};
  bool diag_pending_{false};
  bool diag_ready_{false};

  bool retry_wait_{false};
  uint32_t retry_since_{0};
  uint32_t retry_delay_{2000};
  uint8_t retry_attempts_{0};

  void diag_finish_request_(bool success);
  void schedule_reconnect_();

  struct RequestSchedule {
    uint32_t interval_ms{0};
    uint32_t last_attempt_ms{0};
    bool attempted{false};
  };

  std::map<std::string, RequestSchedule> schedule_;

  bool select_due_request_();
  uint32_t state_started_at_{0};
  const char *state_to_string_(FsmState state) const;
  void set_state_(FsmState state);

  void prepare_request_frame_(const std::string &request);
  void send_next_fragment_();

  // BLE send/receive
  uint16_t get_max_payload_() const;
  void run_in_ble_thread_(const ble_defer_fn_t &fn);
  ble_defer_fn_t ble_defer_fn_{nullptr};

  // BLE Thread functions
  bool ble_discover_characteristics_();
  void ble_set_error_();
  bool ble_send_next_fragment_();
  void ble_initiate_fragment_reads_(uint8_t slots);
  void ble_request_next_fragment_();
  void ble_read_fragment_(const esp_ble_gattc_cb_param_t::gattc_read_char_evt_param &param);

  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;
  void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) override;

  uint16_t mtu_{23};

  union {
    uint8_t raw;
    struct {
      bool notifications_enabled : 1;
      bool pin_code_was_requested : 1;
      bool tx_error : 1;
      bool rx_reply : 1;
      bool already_disconnected : 1;
      bool connection_successful : 1;
    };
  } flags_{0};

  // Handles
  uint16_t ch_version_{0};
  uint16_t ch_handle_tx_{0};
  uint16_t ch_handle_cccd_{0};
  uint16_t ch_handles_rx_[RX_HANDLES_NUM]{0};

  uint8_t tx_buffer_[TX_BUFFER_SIZE];
  uint8_t *tx_ptr_{nullptr};
  uint8_t tx_data_remaining_{0};
  uint8_t tx_packet_size_{19};
  uint8_t tx_sequence_counter_{0};
  bool tx_fragment_started_{false};

  uint8_t rx_buffer_[RX_BUFFER_SIZE];
  size_t rx_len_{0};
  uint8_t rx_fragments_expected_{0};
  uint8_t rx_current_fragment_{0};

  int8_t rssi_{0};
  uint32_t passkey_{0};

  uint16_t error_states{0};
    uint16_t tries_till_reboot_{60};

#ifdef USE_TIME
  time::RealTimeClock *time_source_{nullptr};
  bool time_sync_requested_{false};
#endif

  SensorMap sensors_{};
  SensorMap::iterator request_iter{nullptr};
  SensorMap::iterator sensor_iter{nullptr};
  sensor::Sensor *signal_strength_{nullptr};

  void internal_safeguard_();

  char *get_nth_value_from_csv_(char *line, uint8_t idx);
  uint8_t get_values_from_brackets_(char *line, ValueRefsArray &vals);
};

}  // namespace energomera_ble
}  // namespace esphome
