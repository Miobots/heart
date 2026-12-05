// mjpeg_server — the live view (SIM.H7, UC-5).
//
// Serves /camera/image_raw as MJPEG (multipart/x-mixed-replace) over plain HTTP on the LAN, and
// only to whoever presents a ticket the Brain granted. This node never speaks the external
// protocol: mio_gateway receives `view.grant` and hands the ticket over on `mio/view/grant`
// (mio_msgs/srv/GrantView). Plain HTTP is allowed here for the same reason teleop is: it is a
// media path, and it carries a Brain-issued token. The token, not the network path, is the
// security boundary.
//
//   GET /view?ticket=<ticket>   200 MJPEG until the ticket expires, then the stream is closed
//                               401 for a missing, wrong or expired ticket — no picture at all
//                               503 when max_viewers streams are already open
//
// A ticket may re-open its stream after a Wi-Fi blip but holds one stream at a time: a new one
// replaces the old (protocol `ViewGrantPayload`). A re-grant of the same ticket moves its expiry,
// open stream included. The ticket is never logged; `app_id` is.
//
// Only the gateway may grant (HEART_DECISIONS 54): at start this node writes a random key to a
// 0600 file (`grant_key_file`) and refuses any grant that does not carry it. Anything else on the
// ROS graph can call the service, but cannot read the file.
//
// A request has kRequestDeadline in all to arrive, however slowly it trickles, and connections
// still asking do not hold streaming slots: at most kMaxPending wait, and a new one pushes out the
// oldest. A few sockets dribbling bytes can no longer lock out a ticket holder (slow loris).
//
// Not a control path — it never touches the wheels — but C++ like the rest of the robot.

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <memory>
#include <system_error>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "mio_msgs/srv/grant_view.hpp"

namespace
{

using Clock = std::chrono::steady_clock;
using GrantView = mio_msgs::srv::GrantView;

constexpr size_t kMinTicketChars = 32;   // LiveViewDefaults.MIN_TICKET_CHARS
constexpr size_t kMaxTickets = 32;       // grants held at once; the soonest to expire goes first
constexpr size_t kMaxRequestBytes = 4096;
constexpr auto kRequestDeadline = std::chrono::milliseconds(2500);  // the whole request, not a read
constexpr size_t kMaxPending = 16;     // connections still asking; a new one evicts the oldest
constexpr int kMaxConnections = 64;    // threads at once, whatever they are doing
constexpr char kBoundary[] = "mioframe";

int64_t wall_ms()
{
  // Wall clock, as the Brain stamps `expires_at` — never ROS time, which is the simulator's.
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

// Every byte of both strings is looked at whatever matches, so the time taken says nothing about
// how much of a guess was right.
bool same(const std::string & a, const std::string & b)
{
  size_t diff = a.size() ^ b.size();
  const size_t n = std::max(a.size(), b.size());
  for (size_t i = 0; i < n; ++i) {
    const unsigned char x = i < a.size() ? a[i] : 0;
    const unsigned char y = i < b.size() ? b[i] : 0;
    diff |= x ^ y;
  }
  return diff == 0;
}

bool base64url(const std::string & s)
{
  return std::all_of(s.begin(), s.end(), [](unsigned char c) {
    return std::isalnum(c) || c == '-' || c == '_';
  });
}

struct Ticket
{
  std::string ticket;
  std::string app_id;
  int64_t expires_at_ms;
  uint64_t generation = 0;  // bumped by each stream it opens: an older stream sees it and ends
  int streams = 0;
};

// What the HTTP threads and the ROS callbacks share. Held by shared_ptr so a stream thread can
// outlive the node by the moment it takes to notice `running` is false.
struct Shared
{
  std::mutex mutex;
  std::condition_variable frame_ready;
  std::vector<Ticket> tickets;
  std::condition_variable closed;  // a connection's thread finished
  std::shared_ptr<const std::vector<uchar>> jpeg;
  uint64_t frame_seq = 0;
  Clock::time_point last_raw{};  // when a picture last arrived from the camera
  int open_streams = 0;
  std::deque<int> pending;  // sockets still sending their request, oldest first
  int connections = 0;      // threads serving a connection, streaming or still asking
  std::atomic<bool> running{true};
  std::atomic<int> viewers{0};  // nothing is encoded while nobody watches
  rclcpp::Logger logger = rclcpp::get_logger("mjpeg_server");

  // Index of the ticket that matches, or -1. Looks at every ticket, matching or not.
  int find(const std::string & presented) const
  {
    int found = -1;
    for (size_t i = 0; i < tickets.size(); ++i) {
      if (same(tickets[i].ticket, presented)) {found = static_cast<int>(i);}
    }
    return found;
  }

  // Under the lock, before the socket is closed: a socket in `pending` is always still open, so
  // evicting one never shuts down a number the kernel has handed to someone else.
  void forget_pending(int fd)
  {
    pending.erase(std::remove(pending.begin(), pending.end(), fd), pending.end());
  }

  void prune(int64_t now_ms)
  {
    tickets.erase(
      std::remove_if(tickets.begin(), tickets.end(), [now_ms](const Ticket & t) {
        return t.expires_at_ms <= now_ms && t.streams == 0;
      }),
      tickets.end());
  }
};

bool send_all(int fd, const void * data, size_t size)
{
  auto bytes = static_cast<const char *>(data);
  while (size > 0) {
    const ssize_t n = ::send(fd, bytes, size, MSG_NOSIGNAL);
    if (n <= 0) {return false;}
    bytes += n;
    size -= static_cast<size_t>(n);
  }
  return true;
}

void reply(int fd, const char * status, const std::string & body)
{
  const std::string head = std::string("HTTP/1.1 ") + status +
    "\r\nContent-Type: text/plain\r\nContent-Length: " + std::to_string(body.size()) +
    "\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n";
  send_all(fd, head.data(), head.size()) && send_all(fd, body.data(), body.size());
}

// The value of `name` in the query of `target`, or "". A ticket is base64url, so it never needs
// percent-decoding; anything that does is not a ticket and is refused like any other wrong one.
std::string query_param(const std::string & target, const std::string & name)
{
  const auto q = target.find('?');
  if (q == std::string::npos) {return "";}
  size_t at = q + 1;
  while (at <= target.size()) {
    size_t end = target.find('&', at);
    if (end == std::string::npos) {end = target.size();}
    const std::string pair = target.substr(at, end - at);
    const auto eq = pair.find('=');
    if (eq != std::string::npos && pair.compare(0, eq, name) == 0 && eq == name.size()) {
      return pair.substr(eq + 1);
    }
    at = end + 1;
  }
  return "";
}

struct Limits
{
  int max_viewers;
  std::chrono::milliseconds frame_timeout;
};

// The request head, if it all arrives within kRequestDeadline of the first look.
bool read_request(int fd, std::string & request)
{
  const auto deadline = Clock::now() + kRequestDeadline;
  char buffer[1024];
  while (request.find("\r\n\r\n") == std::string::npos) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - Clock::now()).count();
    if (request.size() >= kMaxRequestBytes || left <= 0) {return false;}
    pollfd pfd{fd, POLLIN, 0};
    if (::poll(&pfd, 1, static_cast<int>(left)) <= 0) {return false;}
    const ssize_t n = ::recv(fd, buffer, sizeof buffer, 0);
    if (n <= 0) {return false;}
    request.append(buffer, static_cast<size_t>(n));
  }
  return true;
}

// One connection, from request to the end of its stream. Runs on its own thread; the caller
// closes the socket.
void serve(int fd, const std::shared_ptr<Shared> & shared, Limits limits)
{
  timeval timeout{2, 0};  // a viewer that stops reading is dropped
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof timeout);

  std::string request;
  const bool asked = read_request(fd, request);
  {
    std::lock_guard<std::mutex> lock(shared->mutex);
    shared->forget_pending(fd);  // asked or not, it no longer holds a waiting slot
  }
  if (!asked) {return;}
  const std::string line = request.substr(0, request.find("\r\n"));
  const auto sp1 = line.find(' ');
  const auto sp2 = line.find(' ', sp1 + 1);
  if (sp1 == std::string::npos || sp2 == std::string::npos) {
    reply(fd, "400 Bad Request", "bad request\n");
    return;
  }
  const std::string method = line.substr(0, sp1);
  const std::string target = line.substr(sp1 + 1, sp2 - sp1 - 1);
  if (method != "GET") {
    reply(fd, "405 Method Not Allowed", "GET only\n");
    return;
  }
  if (target.substr(0, target.find('?')) != "/view") {
    reply(fd, "404 Not Found", "not found\n");
    return;
  }
  const std::string presented = query_param(target, "ticket");

  std::string app_id;
  uint64_t generation = 0;
  {
    std::lock_guard<std::mutex> lock(shared->mutex);
    const int64_t now_ms = wall_ms();
    shared->prune(now_ms);
    const int i = presented.size() >= kMinTicketChars ? shared->find(presented) : -1;
    if (i < 0 || shared->tickets[i].expires_at_ms <= now_ms) {
      reply(fd, "401 Unauthorized", "no valid ticket\n");
      return;
    }
    Ticket & t = shared->tickets[i];
    // This ticket's own older stream does not count: it is about to be replaced.
    if (shared->open_streams - t.streams >= limits.max_viewers) {
      reply(fd, "503 Service Unavailable", "too many viewers\n");
      return;
    }
    // Nobody was watching: the last picture encoded is from an earlier session, not this one.
    if (shared->open_streams == 0) {shared->jpeg.reset();}
    generation = ++t.generation;
    ++t.streams;
    ++shared->open_streams;
    shared->viewers = shared->open_streams;
    app_id = t.app_id;
  }
  // However the stream ends, even by an exception, its slot is given back.
  struct Leave
  {
    const std::shared_ptr<Shared> & shared;
    const std::string & presented;
    ~Leave()
    {
      std::lock_guard<std::mutex> lock(shared->mutex);
      const int i = shared->find(presented);
      if (i >= 0) {--shared->tickets[i].streams;}
      --shared->open_streams;
      shared->viewers = shared->open_streams;
    }
  } leave{shared, presented};
  shared->frame_ready.notify_all();  // the stream this one replaces wakes and ends
  RCLCPP_INFO(shared->logger, "streaming to %s", app_id.c_str());

  const std::string head = std::string(
    "HTTP/1.1 200 OK\r\n"
    "Content-Type: multipart/x-mixed-replace; boundary=") + kBoundary + "\r\n"
    "Cache-Control: no-store\r\nPragma: no-cache\r\nConnection: close\r\n\r\n";
  bool open = send_all(fd, head.data(), head.size());
  uint64_t sent_seq = 0;
  const char * why = "the viewer went away";
  while (open) {
    std::shared_ptr<const std::vector<uchar>> jpeg;
    {
      std::unique_lock<std::mutex> lock(shared->mutex);
      // This stream's ticket, while this stream is still the one it holds. Read afresh each time:
      // a re-grant moves the expiry of a stream already open.
      const auto mine = [&]() -> const Ticket * {
          const int i = shared->find(presented);
          return i >= 0 && shared->tickets[i].generation == generation ? &shared->tickets[i] :
                 nullptr;
        };
      const Ticket * t = mine();
      const int64_t left_ms = t ? t->expires_at_ms - wall_ms() : 0;
      const auto wait = std::chrono::milliseconds(std::clamp<int64_t>(left_ms, 0, 1000));
      shared->frame_ready.wait_for(lock, wait, [&] {
        return !shared->running || !mine() || (shared->jpeg && shared->frame_seq != sent_seq);
      });
      t = mine();
      if (!shared->running) {why = "the server is stopping"; break;}
      if (!t) {why = "replaced"; break;}
      if (wall_ms() >= t->expires_at_ms) {why = "the ticket expired"; break;}
      // H7.3, the camera cut-line: on the robot a hardware switch takes the sensor's power or
      // enable line away, so pictures stop arriving at `on_image`. The stream must then end, not
      // freeze on the last frame — and nothing here may ever turn the camera back on.
      if (Clock::now() - shared->last_raw > limits.frame_timeout) {why = "no pictures"; break;}
      if (shared->frame_seq == sent_seq || !shared->jpeg) {continue;}
      jpeg = shared->jpeg;
      sent_seq = shared->frame_seq;
    }
    const std::string part = std::string("--") + kBoundary +
      "\r\nContent-Type: image/jpeg\r\nContent-Length: " + std::to_string(jpeg->size()) +
      "\r\n\r\n";
    open = send_all(fd, part.data(), part.size()) &&
      send_all(fd, jpeg->data(), jpeg->size()) && send_all(fd, "\r\n", 2);
  }
  RCLCPP_INFO(shared->logger, "stream to %s closed: %s", app_id.c_str(), why);
}

// Where the grant key lives unless `grant_key_file` says: the gateway looks in the same place.
std::string default_key_file()
{
  const char * state = std::getenv("XDG_STATE_HOME");
  const char * home = std::getenv("HOME");
  const std::string base = state ? state : std::string(home ? home : "") + "/.local/state";
  return base + "/mio_media/view_grant.key";
}

// A fresh random key, written where only this user can read it. New each start, so a key that
// leaked dies with the process.
std::string write_key(const std::string & path)
{
  unsigned char raw[32];
  if (::getrandom(raw, sizeof raw, 0) != static_cast<ssize_t>(sizeof raw)) {
    throw std::runtime_error(std::string("no randomness for the grant key: ") +
            std::strerror(errno));
  }
  static const char digits[] = "0123456789abcdef";
  std::string key;
  for (unsigned char b : raw) {key += digits[b >> 4]; key += digits[b & 15];}

  const auto dir = std::filesystem::path(path).parent_path();
  if (!dir.empty() && std::filesystem::create_directories(dir)) {
    std::filesystem::permissions(dir, std::filesystem::perms::owner_all);
  }
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0600);
  const bool written = fd >= 0 && ::fchmod(fd, 0600) == 0 &&
    ::write(fd, key.data(), key.size()) == static_cast<ssize_t>(key.size());
  const int error = errno;
  if (fd >= 0) {::close(fd);}
  if (!written) {
    throw std::runtime_error("cannot write the grant key to " + path + ": " + std::strerror(error));
  }
  return key;
}

class MjpegServer : public rclcpp::Node
{
public:
  MjpegServer()
  : Node("mjpeg_server"), shared_(std::make_shared<Shared>())
  {
    shared_->logger = get_logger();
    port_ = static_cast<uint16_t>(declare_parameter<int>("port", 8081));
    const auto bind_address = declare_parameter<std::string>("bind_address", "0.0.0.0");
    limits_.max_viewers = static_cast<int>(declare_parameter<int>("max_viewers", 2));
    const double max_fps = declare_parameter<double>("max_fps", 10.0);
    frame_every_ = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(1.0 / std::max(max_fps, 0.1)));
    quality_ = static_cast<int>(declare_parameter<int>("jpeg_quality", 70));
    limits_.frame_timeout = std::chrono::milliseconds(
      static_cast<int64_t>(declare_parameter<double>("frame_timeout_s", 5.0) * 1000));
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    const auto key_file =
      declare_parameter<std::string>("grant_key_file", default_key_file(), fixed);
    grant_key_ = write_key(key_file);

    // Without the socket there is no stream, and the gateway must not advertise one: fail before
    // the grant service exists.
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port_);
    if (::inet_pton(AF_INET, bind_address.c_str(), &addr.sin_addr) != 1) {
      throw std::runtime_error("bind_address is not an IPv4 address: " + bind_address);
    }
    listener_ = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    int yes = 1;
    setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
    if (listener_ < 0 ||
      ::bind(listener_, reinterpret_cast<sockaddr *>(&addr), sizeof addr) != 0 ||
      ::listen(listener_, 16) != 0)
    {
      throw std::runtime_error(
              "cannot serve on " + bind_address + ":" + std::to_string(port_) + ": " +
              std::strerror(errno));
    }

    images_ = create_subscription<sensor_msgs::msg::Image>(
      "camera/image_raw", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr image) {on_image(image);});
    grant_ = create_service<GrantView>(
      "mio/view/grant",
      [this](GrantView::Request::ConstSharedPtr request, GrantView::Response::SharedPtr response) {
        on_grant(*request, *response);
      });
    accept_thread_ = std::thread([this] {accept_loop();});
    RCLCPP_INFO(
      get_logger(), "live view on http://%s:%u/view, at most %d viewer(s) and %.1f fps",
      bind_address.c_str(), port_, limits_.max_viewers, max_fps);
  }

  // Stops taking connections, ends every stream and waits for their threads: a request still
  // arriving has at most kRequestDeadline, a viewer that stopped reading the send timeout.
  ~MjpegServer() override
  {
    shared_->running = false;
    shared_->frame_ready.notify_all();
    if (accept_thread_.joinable()) {accept_thread_.join();}
    ::close(listener_);
    std::unique_lock<std::mutex> lock(shared_->mutex);
    for (int fd : shared_->pending) {::shutdown(fd, SHUT_RDWR);}
    if (!shared_->closed.wait_for(lock, std::chrono::seconds(5), [this] {
        return shared_->connections == 0;
      }))
    {
      RCLCPP_WARN(get_logger(), "%d connection(s) still closing", shared_->connections);
    }
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & image)
  {
    const auto now = Clock::now();
    {
      std::lock_guard<std::mutex> lock(shared_->mutex);
      shared_->last_raw = now;
    }
    // Encoding is the only real cost here, so it happens only for someone, and at most max_fps.
    if (shared_->viewers == 0 || now - encoded_at_ < frame_every_) {return;}
    encoded_at_ = now;
    auto jpeg = std::make_shared<std::vector<uchar>>();
    try {
      const auto frame = cv_bridge::toCvShare(image, "bgr8");
      cv::imencode(".jpg", frame->image, *jpeg, {cv::IMWRITE_JPEG_QUALITY, quality_});
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "cannot encode a frame: %s", e.what());
      return;
    }
    {
      std::lock_guard<std::mutex> lock(shared_->mutex);
      shared_->jpeg = std::move(jpeg);
      ++shared_->frame_seq;
    }
    shared_->frame_ready.notify_all();
  }

  void on_grant(const GrantView::Request & request, GrantView::Response & response)
  {
    response.port = port_;
    response.accepted = false;
    const int64_t now_ms = wall_ms();
    std::lock_guard<std::mutex> lock(shared_->mutex);
    if (!same(request.secret, grant_key_)) {
      // Something on the ROS graph that is not the gateway: it cannot mint itself a view.
      response.reason = "unauthorized";
    } else if (request.ticket.size() < kMinTicketChars || !base64url(request.ticket)) {
      response.reason = "invalid_ticket";
    } else if (request.expires_at_ms <= now_ms) {
      response.reason = "ticket_expired";
    } else if (Clock::now() - shared_->last_raw > limits_.frame_timeout) {
      // Honest about a camera that is not sending: no point handing the app a black stream.
      response.reason = "no_camera_frames";
    }
    if (!response.reason.empty()) {
      RCLCPP_WARN(get_logger(), "view for %s refused: %s", request.app_id.c_str(),
        response.reason.c_str());
      return;
    }
    shared_->prune(now_ms);
    const int i = shared_->find(request.ticket);
    if (i >= 0) {
      shared_->tickets[i].expires_at_ms = request.expires_at_ms;
    } else {
      if (shared_->tickets.size() >= kMaxTickets) {
        auto soonest = std::min_element(
          shared_->tickets.begin(), shared_->tickets.end(),
          [](const Ticket & a, const Ticket & b) {return a.expires_at_ms < b.expires_at_ms;});
        soonest->expires_at_ms = 0;  // its stream, if any, sees this and ends
        soonest->generation++;
      }
      shared_->tickets.push_back({request.ticket, request.app_id, request.expires_at_ms});
    }
    response.accepted = true;
    RCLCPP_INFO(
      get_logger(), "view granted to %s for %lld s", request.app_id.c_str(),
      static_cast<long long>((request.expires_at_ms - now_ms) / 1000));
  }

  void accept_loop()
  {
    while (shared_->running) {
      pollfd pfd{listener_, POLLIN, 0};
      if (::poll(&pfd, 1, 500) <= 0) {continue;}
      const int fd = ::accept4(listener_, nullptr, nullptr, SOCK_CLOEXEC);
      if (fd < 0) {continue;}
      {
        std::lock_guard<std::mutex> lock(shared_->mutex);
        // A flood of connections costs a closed socket each, not a thread each.
        if (shared_->connections >= kMaxConnections) {::close(fd); continue;}
        // Someone who has not finished asking yields to someone new, so trickling sockets can
        // delay a viewer by one request at most, never lock them out.
        if (shared_->pending.size() >= kMaxPending) {
          ::shutdown(shared_->pending.front(), SHUT_RDWR);
          shared_->pending.pop_front();
        }
        shared_->pending.push_back(fd);
        ++shared_->connections;
      }
      try {
        std::thread([fd, shared = shared_, limits = limits_] {
          try {
            serve(fd, shared, limits);
          } catch (const std::exception & e) {
            RCLCPP_ERROR(shared->logger, "a connection failed: %s", e.what());
          }
          std::lock_guard<std::mutex> lock(shared->mutex);
          shared->forget_pending(fd);
          ::shutdown(fd, SHUT_RDWR);
          ::close(fd);
          --shared->connections;
          shared->closed.notify_all();
        }).detach();
      } catch (const std::system_error & e) {
        RCLCPP_ERROR(get_logger(), "no thread for a connection: %s", e.what());
        std::lock_guard<std::mutex> lock(shared_->mutex);
        shared_->forget_pending(fd);
        ::close(fd);
        --shared_->connections;
      }
    }
  }

  std::shared_ptr<Shared> shared_;
  Limits limits_{};
  uint16_t port_ = 0;
  int quality_ = 70;
  int listener_ = -1;
  std::string grant_key_;
  Clock::duration frame_every_{};
  Clock::time_point encoded_at_{};
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr images_;
  rclcpp::Service<GrantView>::SharedPtr grant_;
  std::thread accept_thread_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<MjpegServer>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mjpeg_server"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
