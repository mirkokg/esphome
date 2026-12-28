#include "ir_rf_base.h"

#include <algorithm>
#include <cinttypes>

#include "esphome/core/application.h"
#include "esphome/core/log.h"

#ifdef USE_API
#include "esphome/components/api/api_connection.h"
#include "esphome/components/api/api_server.h"
#endif

namespace esphome::ir_rf_base {

ESPHOME_LOG_TAG(TAG, "ir_rf");

// Limits on a transmit request: a blocking transmitter busy-waits the whole schedule on the main
// loop, with interrupts off for each frame, so neither one mark or space nor the repeated frame
// may hold it for long
static constexpr uint32_t MAX_TIMING_US = 500000;
static constexpr uint32_t MAX_REPEAT_COUNT = 100;
static constexpr uint32_t MAX_AIR_TIME_US = 5000000;
// Air time all entities may still use, refilled at a quarter of the time that passes, so
// back-to-back requests (several API messages handled in one loop pass, queued web requests)
// cannot keep the main loop busy much longer than one request may
static constexpr uint32_t AIR_CREDIT_REFILL_DIVISOR = 4;
static uint32_t air_credit_us = MAX_AIR_TIME_US;
static uint32_t air_credit_time_ms = 0;

#if defined(USE_API) && defined(USE_IR_RF)
// A missing completion is answered as failed this long after the frame should have left the
// wire, and an owed reply the client never reads is dropped this long after the first refusal
static constexpr uint32_t API_REPLY_TIMEOUT_MS = 30000;
#endif
#ifdef USE_IR_RF_TRANSMIT_COMPLETE
// the deadline plus the longest air time must stay within the signed 16 bit tick window loop() compares against
static_assert((API_REPLY_TIMEOUT_MS >> 4) + ((MAX_AIR_TIME_US / 1000) >> 4) < INT16_MAX);
#endif

#if defined(USE_API) && defined(USE_IR_RF)
static uint16_t api_reply_ticks_from_now() {
  return static_cast<uint16_t>((App.get_loop_component_start_time() >> 4) + (API_REPLY_TIMEOUT_MS >> 4));
}
#endif

void IrRfEntity::setup() {
  // merged, not assigned: a platform may have set a flag for its own hardware before setup()
  if (this->has_transmitter())
    this->supports_transmitter_ = true;
  if (this->has_receiver())
    this->supports_receiver_ = true;
}

bool IrRfEntity::transmit_raw_(const IrRfCallData &call, uint32_t carrier_frequency_hz) {
  if (this->transmitter_ == nullptr) {
    ESP_LOGW(TAG, "No transmitter configured");
    return false;
  }

  if (!call.has_raw_timings()) {
    ESP_LOGE(TAG, "No raw timings provided");
    return false;
  }

  auto transmit_call = this->transmitter_->transmit();
  auto *transmit_data = transmit_call.get_data();
  transmit_data->set_carrier_frequency(carrier_frequency_hz);

  if (call.is_packed()) {
    // Zero-copy from packed protobuf data
    transmit_data->set_data_from_packed_sint32(call.get_packed_data(), call.get_packed_length(),
                                               call.get_packed_count());
    ESP_LOGD(TAG, "Transmitting packed raw timings: count=%" PRIu16 ", repeat=%" PRIu32, call.get_packed_count(),
             call.get_repeat_count());
  } else if (call.is_base64url()) {
    // Decode base64url (URL-safe) into transmit buffer
    if (!transmit_data->set_data_from_base64url(call.get_base64url_data())) {
      ESP_LOGE(TAG, "Invalid base64url data");
      return false;
    }
    ESP_LOGD(TAG, "Transmitting base64url raw timings: count=%zu, repeat=%" PRIu32, transmit_data->get_data().size(),
             call.get_repeat_count());
  } else {
    // From vector (lambdas/automations)
    transmit_data->set_data(call.get_raw_timings());
    ESP_LOGD(TAG, "Transmitting raw timings: count=%zu, repeat=%" PRIu32, call.get_raw_timings().size(),
             call.get_repeat_count());
  }

  // one answer for every backend: a frame that decoded to nothing is refused here
  if (transmit_data->get_data().empty()) {
    ESP_LOGE(TAG, "No raw timings provided");
    return false;
  }

  const uint32_t send_times = std::max<uint32_t>(call.get_repeat_count(), 1);
  if (send_times > MAX_REPEAT_COUNT) {
    ESP_LOGE(TAG, "Invalid repeat count: %" PRIu32 " (max %" PRIu32 ")", send_times, MAX_REPEAT_COUNT);
    return false;
  }
  uint64_t frame_us = 0;
  for (const int32_t timing : transmit_data->get_data()) {
    // unsigned negation, so INT32_MIN cannot overflow
    const uint32_t abs_timing = timing < 0 ? 0u - static_cast<uint32_t>(timing) : static_cast<uint32_t>(timing);
    if (abs_timing > MAX_TIMING_US) {
      ESP_LOGE(TAG, "Invalid timing value: %" PRId32 " µs (max %" PRIu32 ")", timing, MAX_TIMING_US);
      return false;
    }
    frame_us += abs_timing;
  }
  const uint64_t air_us = frame_us * send_times;
  if (air_us > MAX_AIR_TIME_US) {
    ESP_LOGE(TAG, "Air time too long: %" PRIu32 " ms (max %" PRIu32 ")", static_cast<uint32_t>(air_us / 1000),
             MAX_AIR_TIME_US / 1000);
    return false;
  }
  const uint32_t now = App.get_loop_component_start_time();
  const uint64_t refilled =
      air_credit_us + static_cast<uint64_t>(now - air_credit_time_ms) * 1000 / AIR_CREDIT_REFILL_DIVISOR;
  air_credit_time_ms = now;
  air_credit_us = static_cast<uint32_t>(std::min<uint64_t>(refilled, MAX_AIR_TIME_US));
  if (air_us > air_credit_us) {
    ESP_LOGW(TAG, "Transmitting too often: %" PRIu32 " ms of air time left", air_credit_us / 1000);
    return false;
  }
  air_credit_us -= static_cast<uint32_t>(air_us);
  transmit_call.set_send_times(send_times);

#ifdef USE_IR_RF_TRANSMIT_COMPLETE
  // only the API frame expect_api_reply_() armed claims the seq and extends its deadline
  if (call.wants_api_reply() && this->api_reply_ == ApiReply::API_REPLY_WAITING) {
    this->inflight_seq_ = transmit_call.get_seq();
    // a long frame must not be answered as failed while still on the wire: the 30 s safety net
    // starts after this frame's own air time
    this->api_reply_deadline_ += static_cast<uint16_t>((air_us / 1000) >> 4);
  }
#endif
  transmit_call.perform();
  return true;
}

bool IrRfEntity::on_receive(remote_base::RemoteReceiveData data) {
#if defined(USE_API) && defined(USE_IR_RF)
  // Internal entities are not listed to API clients, and their key may match a listed one
  if (api::global_api_server != nullptr && !this->is_internal()) {
#ifdef USE_DEVICES
    uint32_t device_id = this->get_device_id();
#else
    uint32_t device_id = 0;
#endif
    api::global_api_server->send_infrared_rf_receive_event(device_id, this->get_entity_key(), data.get_raw_data());
  }
#endif
  return false;  // Don't consume the event, allow other listeners to process it
}

#if defined(USE_API) && defined(USE_IR_RF)

#ifdef USE_IR_RF_TRANSMIT_COMPLETE
void IrRfEntity::on_transmit_complete(remote_base::RemoteTransmitterBase *transmitter, uint16_t seq, bool sent) {
  // only the frame this entity submitted; YAML automations and other entities share the transmitter
  if (transmitter == this->transmitter_ && seq == this->inflight_seq_ &&
      this->api_reply_ == ApiReply::API_REPLY_WAITING)
    this->finish_api_reply_(sent);
}
#endif

bool IrRfEntity::expect_api_reply_(api::APIConnection *conn) {
  // only an unpaced client gets here: its earlier request is answered as not started, and a reply
  // the buffer still owes gets one last try; if that fails too the slot stays with it and the
  // new request is refused rather than answered to nobody
  if (this->api_reply_ == ApiReply::API_REPLY_WAITING)
    this->finish_api_reply_(false);
  if (this->api_reply_ != ApiReply::API_REPLY_NONE && !this->send_api_reply_()) {
    ESP_LOGW(TAG, "'%s': transmit %s", LOG_STR_ARG(this->get_log_name()), LOG_STR_LITERAL("refused, reply still owed"));
    this->refuse_api_call_(conn);
    return false;
  }
  this->api_reply_connection_ = conn;
  this->api_reply_deadline_ = api_reply_ticks_from_now();
  this->api_reply_ = ApiReply::API_REPLY_WAITING;
  return true;
}

void IrRfEntity::refuse_api_call_(api::APIConnection *conn) {
  uint32_t device_id = 0;
#ifdef USE_DEVICES
  device_id = this->get_device_id();
#endif
  // no slot to retry from; a drop here is covered by the client's own timeout
  if (!conn->send_infrared_rf_transmit_complete(device_id, this->get_entity_key(), false)) {
    API_LOG_MSG_DROPPED(TAG, "IR/RF reply");
  }
}

void IrRfEntity::finish_api_reply_(bool success) {
  this->api_reply_ = success ? ApiReply::API_REPLY_OWED_OK : ApiReply::API_REPLY_OWED_FAILED;
  if (!this->send_api_reply_()) {
    // the retry gets its own window
    this->api_reply_deadline_ = api_reply_ticks_from_now();
  }
}

bool IrRfEntity::send_api_reply_() {
  uint32_t device_id = 0;
#ifdef USE_DEVICES
  device_id = this->get_device_id();
#endif
  // Refused by a full TCP buffer: the reply stays owed and loop() retries it, since a lost
  // reply would stall the client's pacing for good (same shape as bluetooth_proxy)
  if (!this->api_reply_connection_->send_infrared_rf_transmit_complete(device_id, this->get_entity_key(),
                                                                       this->api_reply_ == ApiReply::API_REPLY_OWED_OK))
    return false;
  this->clear_api_reply_();
  return true;
}

// Only runs while an API reply is pending: retries an owed one until it goes out or the client is
// gone, and expires a transmit that never reported (a platform overriding control() without wiring
// its transmitter's completion)
void IrRfEntity::loop() {
  if (this->api_reply_ == ApiReply::API_REPLY_NONE) {
    this->disable_loop();
    return;
  }
  const auto remaining = static_cast<int16_t>(this->api_reply_deadline_ - (App.get_loop_component_start_time() >> 4));
  if (this->api_reply_ != ApiReply::API_REPLY_WAITING) {
    if (this->send_api_reply_() || remaining > 0)
      return;
    ESP_LOGW(TAG, "'%s': transmit %s", LOG_STR_ARG(this->get_log_name()),
             LOG_STR_LITERAL("reply dropped, client not reading"));
    this->clear_api_reply_();
    return;
  }
  if (remaining > 0)
    return;
  ESP_LOGW(TAG, "'%s': transmit %s", LOG_STR_ARG(this->get_log_name()), LOG_STR_LITERAL("never reported completion"));
  this->finish_api_reply_(false);
}

void IrRfEntity::on_api_connection_closed(api::APIConnection *conn) {
  if (this->api_reply_connection_ == conn) {
    this->clear_api_reply_();
  }
}
#endif

}  // namespace esphome::ir_rf_base

#ifdef USE_IR_RF_TRANSMIT_COMPLETE
namespace esphome::remote_base {

void ir_rf_transmit_complete(RemoteTransmitterBase *transmitter, uint16_t seq, bool sent) {
#ifdef USE_INFRARED
  for (auto *entity : App.get_infrareds()) {
    entity->on_transmit_complete(transmitter, seq, sent);
  }
#endif
#ifdef USE_RADIO_FREQUENCY
  for (auto *entity : App.get_radio_frequencies()) {
    entity->on_transmit_complete(transmitter, seq, sent);
  }
#endif
}

}  // namespace esphome::remote_base
#endif
