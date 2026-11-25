// mio_say — the robot's speaker as a ROS node: the first slice of H4.4.
//
// Speaks every line that arrives on /mio/say, offline, one at a time, in Urdu when the text is in
// Arabic script and in English otherwise (the same rule as `mio_voice say`). mio_gateway publishes
// there for a reminder whose moment has come and for the Brain's `voice.speak`, and only says the
// robot can speak while this node is subscribed.
//
// ponytail: a plain queue — no barge-in, no ducking, no priorities. H4.4's state machine replaces
// it; the topic stays.

#include <csignal>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "core.h"
#include "engines.h"

namespace {

using mio::Tts;
using mio::has_arabic_script;
using mio::play;

std::string default_home() {
  if (const char* home = std::getenv("MIO_VOICE_HOME")) return home;
  const char* user = std::getenv("HOME");
  return std::string(user ? user : ".") + "/.cache/mio_voice";
}

class Speaker : public rclcpp::Node {
 public:
  Speaker() : Node("mio_say") {
    home_ = declare_parameter<std::string>("voice_home", default_home());
    play_cmd_ = declare_parameter<std::string>("play_cmd", "aplay -q -t raw -f S16_LE -c 1 -r {rate} -");
    subscription_ = create_subscription<std_msgs::msg::String>(
        "mio/say", 10, [this](const std_msgs::msg::String& message) { enqueue(message.data); });
    worker_ = std::thread([this] { speak_forever(); });
    RCLCPP_INFO(get_logger(), "speaking what arrives on /mio/say (voices in %s/models)", home_.c_str());
  }

  ~Speaker() override {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    ready_.notify_all();
    worker_.join();
  }

 private:
  void enqueue(const std::string& text) {
    if (text.empty()) return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      queue_.push_back(text);
    }
    ready_.notify_one();
  }

  /// One voice per language, loaded the first time it is needed and kept.
  const Tts& voice(const std::string& lang) {
    std::unique_ptr<Tts>& slot = lang == "ur" ? ur_ : en_;
    if (!slot) slot = std::make_unique<Tts>(home_ + "/models/tts-" + lang, 2);
    return *slot;
  }

  void speak_forever() {
    for (;;) {
      std::string text;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
        if (stopping_) return;
        text = std::move(queue_.front());
        queue_.pop_front();
      }
      const std::string lang = has_arabic_script(text) ? "ur" : "en";
      try {
        const Tts::Audio audio = voice(lang).say(text);
        RCLCPP_INFO(get_logger(), "[%s] \"%s\" (%.0f ms to synthesise)", lang.c_str(), text.c_str(), audio.ms);
        play(play_cmd_, audio.samples, audio.sample_rate);
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "could not say \"%s\": %s", text.c_str(), e.what());
      }
    }
  }

  std::string home_, play_cmd_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  std::unique_ptr<Tts> en_, ur_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<std::string> queue_;
  bool stopping_ = false;
  std::thread worker_;
};

}  // namespace

int main(int argc, char** argv) {
  std::signal(SIGPIPE, SIG_IGN);  // a player that goes away must not take the node with it
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Speaker>());
  rclcpp::shutdown();
  return 0;
}
