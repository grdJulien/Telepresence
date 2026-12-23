// Server node: the hub between the web and every ROS device.
//
// For each name in the `devices` parameter it creates a DeviceBridge that
//   - publishes web commands to   /<name>/cmd
//   - caches the latest message from /<name>/state for the web
//
// HTTPS API
//   GET  /                      control page
//   GET  /ping                  liveness check
//   GET  /api/devices           ["manipulator", ...]
//   POST /api/<name>/cmd        body: comma-separated values, e.g. "512,512,512"
//   GET  /api/<name>/state      {"name":..,"online":..,"age_ms":..,"data":[..]}
//   GET  /api/pen/strokes       {"strokes":[[{x,y},...],...],"char_done":..,"age_ms":..,"bounds":{...}}
//   GET  /api/pen/ocr           {"text":..,"age_ms":..,"history":[..]}
//   POST /api/pen/clear         clears stored pen strokes
//   GET  /api/cameras           [{"id":0,"topic":"/cam0/image_raw","name":"..."}, ...]
//   GET  /api/cam/<n>/stream    MJPEG stream of /cam<n>/image_raw
//
// To add another device TYPE: write a DeviceBridge subclass and add one entry
// to bridgeFactories(). To add another device of an existing type: add its name
// to `devices` (see launch/system.launch.py). No other code changes needed.

#include "httplib.h"
#include "web_page.hpp"

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using Int32Array = std_msgs::msg::Int32MultiArray;
using PointStamped = geometry_msgs::msg::PointStamped;
using StringMsg = std_msgs::msg::String;

// ---------------- JSON string escape helper ----------------
static std::string escapeJson(const std::string &s) {
    std::ostringstream os;
    for (unsigned char c : s) {
        switch (c) {
            case '"':  os << "\\\""; break;
            case '\\': os << "\\\\"; break;
            case '\b': os << "\\b";  break;
            case '\f': os << "\\f";  break;
            case '\n': os << "\\n";  break;
            case '\r': os << "\\r";  break;
            case '\t': os << "\\t";  break;
            default:
                if (c < 0x20) {
                    os << "\\u00";
                    const char hex[] = "0123456789abcdef";
                    os << hex[(c >> 4) & 0x0f] << hex[c & 0x0f];
                } else {
                    os << static_cast<char>(c);
                }
        }
    }
    return os.str();
}

// ---------------- Device bridge interface ----------------
class DeviceBridge {
public:
    virtual ~DeviceBridge() = default;

    // Parse a command body from the web and forward it into ROS.
    // Returns an empty string on success, otherwise an error message.
    virtual std::string handleCommand(const std::string &body) = 0;

    // JSON snapshot of the device's latest state for the web.
    virtual std::string stateJson() = 0;
};

// ---------------- Int32MultiArray device (e.g. the manipulator) ----------------
class Int32ArrayBridge : public DeviceBridge {
public:
    // expectedSize == 0 means "accept any length"; the device validates it.
    Int32ArrayBridge(rclcpp::Node &node, const std::string &name, size_t expectedSize)
        : name_(name), expectedSize_(expectedSize) {
        cmdPub_ = node.create_publisher<Int32Array>("/" + name + "/cmd", 10);
        stateSub_ = node.create_subscription<Int32Array>(
            "/" + name + "/state", 10,
            [this](Int32Array::ConstSharedPtr msg) {
                std::lock_guard<std::mutex> lock(mtx_);
                data_ = msg->data;
                lastRx_ = std::chrono::steady_clock::now();
                hasState_ = true;
            });
    }

    std::string handleCommand(const std::string &body) override {
        std::vector<int32_t> values;
        std::stringstream ss(body);
        std::string token;
        while (std::getline(ss, token, ',')) {
            try {
                size_t pos = 0;
                const int v = std::stoi(token, &pos);
                while (pos < token.size() &&
                       std::isspace(static_cast<unsigned char>(token[pos]))) ++pos;
                if (pos != token.size()) return "Invalid integer: '" + token + "'";
                values.push_back(v);
            } catch (const std::exception &) {
                return "Invalid integer: '" + token + "'";
            }
        }
        if (values.empty()) return "Empty command";
        if (expectedSize_ != 0 && values.size() != expectedSize_) {
            return "Expected " + std::to_string(expectedSize_) + " values, got " +
                   std::to_string(values.size());
        }

        Int32Array msg;
        msg.data = values;
        cmdPub_->publish(msg);
        return "";
    }

    std::string stateJson() override {
        std::lock_guard<std::mutex> lock(mtx_);
        long long ageMs = -1;
        bool online = false;
        if (hasState_) {
            ageMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - lastRx_).count();
            online = ageMs <= kOnlineTimeoutMs;
        }

        std::ostringstream os;
        os << "{\"name\":\"" << escapeJson(name_) << "\",\"online\":" << (online ? "true" : "false")
           << ",\"age_ms\":" << ageMs << ",\"data\":[";
        for (size_t i = 0; i < data_.size(); ++i) {
            if (i) os << ",";
            os << data_[i];
        }
        os << "]}";
        return os.str();
    }

private:
    static constexpr long long kOnlineTimeoutMs = 2000;

    std::string name_;
    size_t expectedSize_;
    rclcpp::Publisher<Int32Array>::SharedPtr cmdPub_;
    rclcpp::Subscription<Int32Array>::SharedPtr stateSub_;

    std::mutex mtx_;
    std::vector<int32_t> data_;
    std::chrono::steady_clock::time_point lastRx_;
    bool hasState_ = false;
};

// ---------------- Device type registry ----------------
// Add new device types here. A factory may declare its own per-device
// parameters (named "<device>.<something>") on the node it is given.
using BridgeFactory = std::function<std::shared_ptr<DeviceBridge>(
    rclcpp::Node &, const std::string &)>;

static const std::map<std::string, BridgeFactory> &bridgeFactories() {
    static const std::map<std::string, BridgeFactory> factories = {
        {"int32_array",
         [](rclcpp::Node &node, const std::string &name) -> std::shared_ptr<DeviceBridge> {
             const int size = node.declare_parameter<int>(name + ".size", 0);
             return std::make_shared<Int32ArrayBridge>(
                 node, name, static_cast<size_t>(std::max(size, 0)));
         }},
    };
    return factories;
}

// ---------------- Camera hub ----------------
// Finds /cam<N>/image_raw topics (see cameras.launch.py) and turns them into
// JPEG frames for the web. A topic is only subscribed to while someone watches it.

// Convert a ROS image to BGR for JPEG encoding. Returns false if unsupported.
static bool toBgr(const sensor_msgs::msg::Image &m, cv::Mat &bgr) {
    if (m.width == 0 || m.height == 0) return false;
    const int h = static_cast<int>(m.height), w = static_cast<int>(m.width);
    const size_t step = m.step;
    if (m.data.size() < step * static_cast<size_t>(h)) return false;
    uint8_t *data = const_cast<uint8_t *>(m.data.data());
    const std::string &e = m.encoding;

    if (e == "bgr8") {
        bgr = cv::Mat(h, w, CV_8UC3, data, step);
    } else if (e == "rgb8") {
        cv::cvtColor(cv::Mat(h, w, CV_8UC3, data, step), bgr, cv::COLOR_RGB2BGR);
    } else if (e == "mono8") {
        cv::cvtColor(cv::Mat(h, w, CV_8UC1, data, step), bgr, cv::COLOR_GRAY2BGR);
    } else if (e == "yuv422_yuy2" || e == "yuyv") {
        cv::cvtColor(cv::Mat(h, w, CV_8UC2, data, step), bgr, cv::COLOR_YUV2BGR_YUY2);
    } else if (e == "yuv422" || e == "uyvy") {
        cv::cvtColor(cv::Mat(h, w, CV_8UC2, data, step), bgr, cv::COLOR_YUV2BGR_UYVY);
    } else {
        return false;
    }
    return true;
}

class CameraHub {
public:
    using Image = sensor_msgs::msg::Image;
    using Jpeg = std::shared_ptr<const std::string>;

    CameraHub(rclcpp::Node &node, int quality, double maxFps)
        : node_(node),
          quality_(std::clamp(quality, 1, 100)),
          minPeriod_(maxFps > 0.0 ? 1.0 / maxFps : 0.0) {}

    // [{"id":0,"topic":"/cam0/image_raw","name":"Integrated Camera"}, ...]
    std::string listJson() {
        std::ostringstream os;
        os << "[";
        bool first = true;
        for (int id : discover()) {
            if (!first) os << ",";
            first = false;
            os << "{\"id\":" << id << ",\"topic\":\"" << topic(id) << "\",\"name\":\""
               << escapeJson(deviceName(id)) << "\"}";
        }
        os << "]";
        return os.str();
    }

    bool exists(int id) { return discover().count(id) > 0; }

    // A viewer starts watching: subscribe if it is the first one.
    void acquire(int id) {
        auto cam = camera(id);
        std::lock_guard<std::mutex> lock(cam->subMtx);
        if (cam->viewers++ == 0) {
            Cam *c = cam.get();  // cams are never erased, so this stays valid
            cam->sub = node_.create_subscription<Image>(
                topic(id), rclcpp::SensorDataQoS(),
                [this, c](Image::ConstSharedPtr msg) { onImage(*c, *msg); });
        }
    }

    // A viewer left: unsubscribe when it was the last one.
    void release(int id) {
        auto cam = camera(id);
        rclcpp::Subscription<Image>::SharedPtr dead;
        {
            std::lock_guard<std::mutex> lock(cam->subMtx);
            if (cam->viewers > 0 && --cam->viewers == 0) dead = std::move(cam->sub);
        }
        if (dead) {
            dead.reset();
            std::lock_guard<std::mutex> lock(cam->frameMtx);
            cam->jpeg.reset();  // don't show a stale frame to the next viewer
        }
    }

    // Wait for a frame newer than `seq`. Returns null on timeout or shutdown.
    Jpeg waitFrame(int id, uint64_t &seq, std::chrono::milliseconds timeout) {
        auto cam = camera(id);
        std::unique_lock<std::mutex> lock(cam->frameMtx);
        cam->frameCv.wait_for(lock, timeout, [&] {
            return stopping_ || (cam->jpeg && cam->seq != seq);
        });
        if (stopping_ || !cam->jpeg || cam->seq == seq) return nullptr;
        seq = cam->seq;
        return cam->jpeg;
    }

    bool stopping() const { return stopping_; }

    // Wake every waiting stream so the HTTP threads can exit.
    void shutdown() {
        stopping_ = true;
        std::lock_guard<std::mutex> lock(mapMtx_);
        for (auto &kv : cams_) {
            { std::lock_guard<std::mutex> l(kv.second->frameMtx); }
            kv.second->frameCv.notify_all();
        }
    }

private:
    struct Cam {
        std::mutex subMtx;
        int viewers = 0;
        rclcpp::Subscription<Image>::SharedPtr sub;

        std::mutex frameMtx;
        std::condition_variable frameCv;
        Jpeg jpeg;
        uint64_t seq = 0;
        std::chrono::steady_clock::time_point lastEncode{};  // executor thread only
    };

    static std::string topic(int id) { return "/cam" + std::to_string(id) + "/image_raw"; }

    static std::string deviceName(int id) {
        std::ifstream f("/sys/class/video4linux/video" + std::to_string(id) + "/name");
        std::string s;
        std::getline(f, s);
        return s;
    }

    std::set<int> discover() {
        static const std::regex re(R"(^/cam(\d{1,6})/image_raw$)");
        std::set<int> ids;
        for (const auto &kv : node_.get_topic_names_and_types()) {
            std::smatch m;
            if (!std::regex_match(kv.first, m, re)) continue;
            const auto &types = kv.second;
            if (std::find(types.begin(), types.end(), "sensor_msgs/msg/Image") == types.end())
                continue;
            if (node_.count_publishers(kv.first) == 0) continue;
            ids.insert(std::stoi(m[1].str()));
        }
        return ids;
    }

    std::shared_ptr<Cam> camera(int id) {
        std::lock_guard<std::mutex> lock(mapMtx_);
        auto &c = cams_[id];
        if (!c) c = std::make_shared<Cam>();
        return c;
    }

    void onImage(Cam &cam, const Image &msg) {
        const auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(now - cam.lastEncode).count() < minPeriod_) return;

        cv::Mat bgr;
        if (!toBgr(msg, bgr)) {
            RCLCPP_WARN_ONCE(node_.get_logger(), "Unsupported camera encoding '%s'",
                             msg.encoding.c_str());
            return;
        }
        std::vector<uchar> buf;
        const std::vector<int> params{static_cast<int>(cv::IMWRITE_JPEG_QUALITY), quality_};
        if (!cv::imencode(".jpg", bgr, buf, params)) return;
        cam.lastEncode = now;

        auto jpeg = std::make_shared<std::string>(buf.begin(), buf.end());
        {
            std::lock_guard<std::mutex> lock(cam.frameMtx);
            cam.jpeg = std::move(jpeg);
            ++cam.seq;
        }
        cam.frameCv.notify_all();
    }

    rclcpp::Node &node_;
    int quality_;
    double minPeriod_;
    std::atomic<bool> stopping_{false};

    std::mutex mapMtx_;
    std::map<int, std::shared_ptr<Cam>> cams_;
};

// ---------------- ROS 2 node ----------------
class ServerNode : public rclcpp::Node {
public:
    struct PenPt { double x, y; };

    ServerNode() : Node("server") {
        rcl_interfaces::msg::ParameterDescriptor ro;
        ro.read_only = true;

        declare_parameter<int>("http_port", 8443, ro);
        declare_parameter<std::string>("cert_file", "cert.pem", ro);
        declare_parameter<std::string>("key_file", "key.pem", ro);
        declare_parameter<std::vector<std::string>>(
            "devices", std::vector<std::string>{"manipulator"}, ro);

        // Pen viewer & OCR topic bridge parameters
        pen_topic_     = declare_parameter<std::string>("pen_position_topic", "pen_position", ro);
        ocr_topic_     = declare_parameter<std::string>("pen_text_topic", "pen_text", ro);
        stroke_gap_s_  = declare_parameter<double>("pen.stroke_gap_s", 0.4, ro);
        char_gap_s_    = declare_parameter<double>("pen.char_gap_s", 1.0, ro);
        max_jump_m_    = declare_parameter<double>("pen.max_jump_m", 0.10, ro);
        view_x_min_    = declare_parameter<double>("pen.view_x_min", -0.85, ro);
        view_x_max_    = declare_parameter<double>("pen.view_x_max", 0.665, ro);
        view_y_min_    = declare_parameter<double>("pen.view_y_min", 0.10, ro);
        view_y_max_    = declare_parameter<double>("pen.view_y_max", 1.00, ro);

        // Camera streaming parameters
        const int camQuality = declare_parameter<int>("camera.jpeg_quality", 70, ro);
        const double camMaxFps = declare_parameter<double>("camera.max_fps", 15.0, ro);
        cameras_ = std::make_unique<CameraHub>(*this, camQuality, camMaxFps);

        const std::vector<std::string> names = get_parameter("devices").as_string_array();
        for (const std::string &name : names) addDevice(name);

        penSub_ = create_subscription<PointStamped>(
            pen_topic_, 20,
            std::bind(&ServerNode::onPenPoint, this, std::placeholders::_1));

        ocrSub_ = create_subscription<StringMsg>(
            ocr_topic_, 10,
            std::bind(&ServerNode::onPenText, this, std::placeholders::_1));

        RCLCPP_INFO(get_logger(), "Server node ready with %zu device(s)", bridges_.size());
    }

    std::shared_ptr<DeviceBridge> device(const std::string &name) const {
        auto it = bridges_.find(name);
        return it == bridges_.end() ? nullptr : it->second;
    }

    std::vector<std::string> deviceNames() const {
        std::vector<std::string> names;
        for (const auto &kv : bridges_) names.push_back(kv.first);
        return names;
    }

    CameraHub &cameras() { return *cameras_; }

    void clearPenStrokes() {
        std::lock_guard<std::mutex> lock(penMtx_);
        strokes_.clear();
        hasLastPtTime_ = false;
        charDone_ = true;
    }

    std::string penStrokesJson() {
        std::lock_guard<std::mutex> lock(penMtx_);
        const auto nowTp = std::chrono::steady_clock::now();

        if (hasLastPtTime_ && !charDone_) {
            const double elapsed =
                std::chrono::duration<double>(nowTp - lastPtTime_).count();
            if (elapsed > char_gap_s_) {
                charDone_ = true;
            }
        }

        const long long ageMs = hasLastPtTime_
            ? std::chrono::duration_cast<std::chrono::milliseconds>(nowTp - lastPtTime_).count()
            : -1;

        std::ostringstream os;
        os << "{\"strokes\":[";
        for (size_t s = 0; s < strokes_.size(); ++s) {
            if (s) os << ",";
            os << "[";
            for (size_t p = 0; p < strokes_[s].size(); ++p) {
                if (p) os << ",";
                os << "{\"x\":" << strokes_[s][p].x << ",\"y\":" << strokes_[s][p].y << "}";
            }
            os << "]";
        }
        os << "],\"char_done\":" << (charDone_ ? "true" : "false")
           << ",\"age_ms\":" << ageMs
           << ",\"bounds\":{\"x_min\":" << view_x_min_
           << ",\"x_max\":" << view_x_max_
           << ",\"y_min\":" << view_y_min_
           << ",\"y_max\":" << view_y_max_ << "}}";
        return os.str();
    }

    std::string penOcrJson() {
        std::lock_guard<std::mutex> lock(ocrMtx_);
        const long long ageMs = hasOcr_
            ? std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::steady_clock::now() - lastOcrTime_).count()
            : -1;

        std::ostringstream os;
        os << "{\"text\":\"" << escapeJson(latestOcr_) << "\""
           << ",\"age_ms\":" << ageMs
           << ",\"history\":[";
        bool first = true;
        for (const auto &h : ocrHistory_) {
            if (!first) os << ",";
            first = false;
            os << "\"" << escapeJson(h) << "\"";
        }
        os << "]}";
        return os.str();
    }

private:
    void addDevice(const std::string &name) {
        if (bridges_.count(name)) {
            RCLCPP_WARN(get_logger(), "Device '%s' listed twice; ignoring duplicate",
                        name.c_str());
            return;
        }
        const std::string type =
            declare_parameter<std::string>(name + ".type", "int32_array");

        auto it = bridgeFactories().find(type);
        if (it == bridgeFactories().end()) {
            throw std::runtime_error("Unknown device type '" + type +
                                     "' for device '" + name + "'");
        }
        bridges_[name] = it->second(*this, name);
        RCLCPP_INFO(get_logger(), "Device '%s' (%s): cmd=/%s/cmd state=/%s/state",
                    name.c_str(), type.c_str(), name.c_str(), name.c_str());
    }

    void onPenPoint(PointStamped::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(penMtx_);
        const auto nowTp = std::chrono::steady_clock::now();
        const PenPt pt{msg->point.x, msg->point.y};

        bool newStroke = strokes_.empty() || !hasLastPtTime_;
        if (!newStroke) {
            const double dt = std::chrono::duration<double>(nowTp - lastPtTime_).count();
            if (dt > stroke_gap_s_) newStroke = true;
        }
        if (!newStroke) {
            const PenPt &prev = strokes_.back().back();
            if (std::hypot(pt.x - prev.x, pt.y - prev.y) > max_jump_m_) {
                newStroke = true;
            }
        }

        if (newStroke) {
            strokes_.push_back({pt});
            if (strokes_.size() > kMaxStrokes) {
                strokes_.erase(strokes_.begin());
            }
        } else {
            strokes_.back().push_back(pt);
        }

        lastPtTime_ = nowTp;
        hasLastPtTime_ = true;
        charDone_ = false;
    }

    void onPenText(StringMsg::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(ocrMtx_);
        latestOcr_ = msg->data;
        lastOcrTime_ = std::chrono::steady_clock::now();
        hasOcr_ = true;
        if (!latestOcr_.empty()) {
            ocrHistory_.push_back(latestOcr_);
            while (ocrHistory_.size() > kMaxHistory) {
                ocrHistory_.pop_front();
            }
        }
    }

    static constexpr size_t kMaxStrokes = 64;
    static constexpr size_t kMaxHistory = 12;

    // Filled in the constructor only; read-only afterwards, so HTTP threads
    // can use it without a lock.
    std::map<std::string, std::shared_ptr<DeviceBridge>> bridges_;

    std::string pen_topic_, ocr_topic_;
    double stroke_gap_s_, char_gap_s_, max_jump_m_;
    double view_x_min_, view_x_max_, view_y_min_, view_y_max_;

    rclcpp::Subscription<PointStamped>::SharedPtr penSub_;
    rclcpp::Subscription<StringMsg>::SharedPtr ocrSub_;

    std::mutex penMtx_;
    std::vector<std::vector<PenPt>> strokes_;
    std::chrono::steady_clock::time_point lastPtTime_;
    bool hasLastPtTime_ = false;
    bool charDone_ = true;

    std::mutex ocrMtx_;
    std::string latestOcr_;
    std::chrono::steady_clock::time_point lastOcrTime_;
    bool hasOcr_ = false;
    std::deque<std::string> ocrHistory_;

    // Created in the constructor only; thread-safe to use from HTTP threads.
    std::unique_ptr<CameraHub> cameras_;
};

// ---------------- Network helper ----------------
static std::string localIp() {
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    std::string ip = "127.0.0.1";
    if (s < 0) return ip;

    sockaddr_in remote{};
    remote.sin_family = AF_INET;
    remote.sin_port = htons(80);
    inet_pton(AF_INET, "8.8.8.8", &remote.sin_addr);

    if (connect(s, reinterpret_cast<sockaddr *>(&remote), sizeof(remote)) == 0) {
        sockaddr_in local{};
        socklen_t len = sizeof(local);
        if (getsockname(s, reinterpret_cast<sockaddr *>(&local), &len) == 0) {
            char buf[INET_ADDRSTRLEN]{};
            if (inet_ntop(AF_INET, &local.sin_addr, buf, sizeof(buf))) ip = buf;
        }
    }
    close(s);
    return ip;
}

// ---------------- HTTP routes ----------------
static void registerRoutes(httplib::SSLServer &svr, ServerNode &server) {
    svr.Get("/", [](const httplib::Request &, httplib::Response &res) {
        res.set_header("Cache-Control", "no-store");
        res.set_content(kWebPage, "text/html; charset=utf-8");
    });

    svr.Get("/ping", [](const httplib::Request &, httplib::Response &res) {
        res.set_content("ok", "text/plain");
    });

    svr.Get("/api/devices", [&server](const httplib::Request &, httplib::Response &res) {
        std::ostringstream os;
        os << "[";
        bool first = true;
        for (const std::string &name : server.deviceNames()) {
            if (!first) os << ",";
            first = false;
            os << "\"" << escapeJson(name) << "\"";
        }
        os << "]";
        res.set_header("Cache-Control", "no-store");
        res.set_content(os.str(), "application/json");
    });

    svr.Post(R"(/api/([^/]+)/cmd)",
             [&server](const httplib::Request &req, httplib::Response &res) {
        auto dev = server.device(req.matches[1].str());
        if (!dev) {
            res.status = 404;
            res.set_content("Unknown device", "text/plain");
            return;
        }
        const std::string err = dev->handleCommand(req.body);
        if (!err.empty()) {
            res.status = 400;
            res.set_content(err, "text/plain");
            return;
        }
        res.set_content("ok", "text/plain");
    });

    svr.Get(R"(/api/([^/]+)/state)",
            [&server](const httplib::Request &req, httplib::Response &res) {
        auto dev = server.device(req.matches[1].str());
        if (!dev) {
            res.status = 404;
            res.set_content("Unknown device", "text/plain");
            return;
        }
        res.set_header("Cache-Control", "no-store");
        res.set_content(dev->stateJson(), "application/json");
    });

    svr.Get("/api/cameras", [&server](const httplib::Request &, httplib::Response &res) {
        res.set_header("Cache-Control", "no-store");
        res.set_content(server.cameras().listJson(), "application/json");
    });

    // MJPEG stream, used as <img src="/api/cam/0/stream">
    svr.Get(R"(/api/cam/(\d{1,6})/stream)",
            [&server](const httplib::Request &req, httplib::Response &res) {
        const int id = std::stoi(req.matches[1].str());
        if (!server.cameras().exists(id)) {
            res.status = 404;
            res.set_content("Unknown camera", "text/plain");
            return;
        }
        server.cameras().acquire(id);
        res.set_header("Cache-Control", "no-store");

        auto seq = std::make_shared<uint64_t>(0);
        res.set_chunked_content_provider(
            "multipart/x-mixed-replace; boundary=frame",
            [&server, id, seq](size_t, httplib::DataSink &sink) {
                CameraHub &hub = server.cameras();
                if (hub.stopping() || !sink.is_writable()) return false;
                auto jpeg = hub.waitFrame(id, *seq, std::chrono::milliseconds(1000));
                if (!jpeg) return true;  // no new frame yet, keep waiting
                std::string part =
                    "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                    std::to_string(jpeg->size()) + "\r\n\r\n";
                part += *jpeg;
                part += "\r\n";
                return sink.write(part.data(), part.size());
            },
            [&server, id](bool) { server.cameras().release(id); });
    });

    svr.Get("/api/pen/strokes", [&server](const httplib::Request &, httplib::Response &res) {
        res.set_header("Cache-Control", "no-store");
        res.set_content(server.penStrokesJson(), "application/json");
    });

    svr.Get("/api/pen/ocr", [&server](const httplib::Request &, httplib::Response &res) {
        res.set_header("Cache-Control", "no-store");
        res.set_content(server.penOcrJson(), "application/json");
    });

    svr.Post("/api/pen/clear", [&server](const httplib::Request &, httplib::Response &res) {
        server.clearPenStrokes();
        res.set_header("Cache-Control", "no-store");
        res.set_content("ok", "text/plain");
    });
}

// ---------------- Main ----------------
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    std::shared_ptr<ServerNode> node;
    try {
        node = std::make_shared<ServerNode>();
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("server"), "Startup failed: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    const int httpPort = static_cast<int>(node->get_parameter("http_port").as_int());
    const std::string certFile = node->get_parameter("cert_file").as_string();
    const std::string keyFile = node->get_parameter("key_file").as_string();

    httplib::SSLServer svr(certFile.c_str(), keyFile.c_str());
    if (!svr.is_valid()) {
        RCLCPP_ERROR(node->get_logger(),
                     "Could not load '%s' / '%s'. Set cert_file and key_file, or run from "
                     "a directory containing them.",
                     certFile.c_str(), keyFile.c_str());
        node.reset();
        rclcpp::shutdown();
        return 1;
    }

    registerRoutes(svr, *node);

    // Each open camera stream holds a worker thread, and the default pool is small.
    svr.new_task_queue = [] { return new httplib::ThreadPool(32); };

    RCLCPP_INFO(node->get_logger(), "HTTPS control page: https://%s:%d",
                localIp().c_str(), httpPort);

    std::thread httpThread([&svr, httpPort]() {
        if (!svr.listen("0.0.0.0", httpPort)) {
            std::cerr << "HTTPS server failed to listen on port " << httpPort << "\n";
        }
    });

    rclcpp::spin(node);

    node->cameras().shutdown();  // wake camera streams so the HTTP threads can exit
    svr.stop();
    if (httpThread.joinable()) httpThread.join();

    node.reset();
    rclcpp::shutdown();
    return 0;
}