#include "flamekeeper_panel.h"


#include "esphome/components/flamekeeper/tuning.h"
#include "esphome/core/log.h"

namespace esphome {
namespace flamekeeper_panel {

using flamekeeper::PanelSetting;
using flamekeeper::PanelType;

static const char *const TAG = "flamekeeper.panel";

static char type_char(PanelType t) { return t == PanelType::A ? 'A' : t == PanelType::B ? 'B' : '-'; }

void PanelPort::setup() {
  this->power_->setup();
  this->power_->digital_write(false);
  this->hub_->controller().set_panel(&this->log_);
  this->answer_ = new flamekeeper::PanelBAnswer(this->hub_->controller());
  this->answer_a_ = new flamekeeper::PanelAAnswer(this->hub_->controller());
}

void PanelPort::loop() {
  const uint32_t now = millis();
  const int32_t setting = this->hub_->controller().tuning().extra(flamekeeper::P_PANEL);
  flamekeeper::PanelListener &l = this->log_.listener();
  l.set_setting(PanelSetting(setting), now);
  this->log_.tick(now);
  this->power_->digital_write(l.power());

  const PanelType t = l.listening();
  if (t != this->baud_type_) {
    this->baud_type_ = t;
    if (t != PanelType::NONE) {
      this->parent_->set_baud_rate(flamekeeper::panel_baud(t));
      this->parent_->load_settings(false);
      ESP_LOGD(TAG, "Listening for a type %c panel at %u baud", type_char(t), unsigned(flamekeeper::panel_baud(t)));
    }
  }
  uint8_t b;
  while (this->available() > 0 && this->read_byte(&b)) {
    if (!this->log_.feed(b, now))
      continue;
    if (this->log_.fresh())
      this->frame_();
    if (l.listening() == PanelType::A) {
      int8_t room;
      if (flamekeeper::panel_a_room(l.frame(), l.size(), &room))
        this->hub_->controller().room().panel(room, now);  // the panel's room sensor
      if (this->answer_a_->on_frame(l.frame(), l.size(), now, this->reply_a_) > 0) {
        this->reply_a_due_ = (now + 10) | 1;
        this->fast_.start();
      }
      this->log_refusal_('A', this->answer_a_->refused());
    }
    if (l.listening() == PanelType::B) {
      uint8_t reply[flamekeeper::PanelBAnswer::REPLY_SIZE];
      const size_t n = this->answer_->on_frame(l.frame(), l.size(), now, reply);
      if (n > 0)
        this->write_array(reply, n);
      this->log_refusal_('B', this->answer_->refused());
    }
  }
  if (this->reply_a_due_ != 0 && int32_t(now - this->reply_a_due_) >= 0) {
    this->reply_a_due_ = 0;
    this->fast_.stop();
    if (l.listening() == PanelType::A) {
      this->log_.sent(this->reply_a_, sizeof(this->reply_a_));
      this->write_array(this->reply_a_, sizeof(this->reply_a_));
    }
  }
  this->answer_->tick(now);
  this->answer_a_->tick(now);
  if (l.found() != this->found_) {
    this->found_ = l.found();
    if (this->found_ == PanelType::NONE)
      ESP_LOGI(TAG, "No panel heard");
    else
      ESP_LOGI(TAG, "Type %c panel heard", type_char(this->found_));
  }
}

// A refusal from a panel's answer, once each time it changes.
void PanelPort::log_refusal_(char type, const char *refused) {
  if (refused[0] == 0)
    this->logged_refusal_ = nullptr;
  else if (refused != this->logged_refusal_) {
    this->logged_refusal_ = refused;
    ESP_LOGW(TAG, "Type %c panel: refused: %s", type, refused);
  }
}

// A frame that differs from the last one: to the log, with how often the last one came.
void PanelPort::frame_() {
  const flamekeeper::PanelLog::Entry *e = this->log_.recent(0);
  const flamekeeper::PanelLog::Entry *before = this->log_.recent(1);
  char line[160];
  flamekeeper::panel_describe(e->type, e->frame, e->size, line, sizeof(line));
  char hex[3 * flamekeeper::PanelFrames::MAX + 1] = "";
  for (size_t i = 0; i < e->size; i++)
    snprintf(hex + 3 * i, 4, i + 1 < e->size ? "%02X " : "%02X", e->frame[i]);
  ESP_LOGI(TAG, "%s (the last frame came %u times; %u bad) %s", line, unsigned(before != nullptr ? before->count : 0),
           unsigned(this->log_.listener().bad()), hex);
}

void PanelPort::dump_config() {
  ESP_LOGCONFIG(TAG, "Panel port (answers type A and type B):");
  LOG_PIN("  5 V switch: ", this->power_);
}

}  // namespace flamekeeper_panel
}  // namespace esphome
