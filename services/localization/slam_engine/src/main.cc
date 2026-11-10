// dogistics_slam_server — headless stella_vslam (monocular) behind a tiny TCP protocol.
//
// One TCP connection = one SLAM session (a fresh stella_vslam::system). Sessions are served one at a time.
//
// Client -> server  : frames  [u32 big-endian length L][u8 type][L-1 bytes payload]
//   'H' hello     JSON {"config_yaml": str, "name": str, "snapshot_every": int, "annotated_every": int,
//                       "loop_detector": bool, "map_in": "/maps/..", "map_out": "/maps/..", "mapping": bool}
//                 map_in : load a stella_vslam map database and start in relocalisation mode (startup(false))
//                 map_out: save the map database after shutdown (reported in "done": map_saved)
//                 mapping: false = localisation only (disable_mapping_module)
//   'F' frame     [f64 little-endian timestamp_s][u32 little-endian seq][JPEG bytes]
//   'S' snapshot  (empty) -> send a map snapshot now
//   'E' end       (empty) -> wait for loop BA, final snapshot, shutdown, "done"
// Server -> client  : newline-delimited JSON, one object per line ("type": ready|frame|event|annotated|map|error|done)
//
// Every value sent is read from stella_vslam (tracking state string from frame_publisher, pose returned by
// feed_monocular_frame, keyframes/landmarks from map_publisher, loop edges from the keyframe graph). Nothing is
// interpolated or synthesised here. A frame that is not tracked has "pose_wc": null.

// include order matters: type.h defines id_ordered_set used by graph_node.h
#include <stella_vslam/type.h>
#include <stella_vslam/config.h>
#include <stella_vslam/data/keyframe.h>
#include <stella_vslam/data/graph_node.h>
#include <stella_vslam/data/landmark.h>
#include <stella_vslam/publish/frame_publisher.h>
#include <stella_vslam/publish/map_publisher.h>
#include <stella_vslam/system.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

using clock_t_ = std::chrono::steady_clock;

double ms_since(clock_t_::time_point t0) {
    return std::chrono::duration<double, std::milli>(clock_t_::now() - t0).count();
}

std::string json_escape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                    out += buf;
                }
                else {
                    out += c;
                }
        }
    }
    return out;
}

void put_num(std::string& out, double v) {
    char buf[32];
    if (!std::isfinite(v)) {
        out += "null";
        return;
    }
    std::snprintf(buf, sizeof(buf), "%.6g", v);
    out += buf;
}

// timestamps need full precision (dataset epochs ~1.3e9 s with sub-ms resolution)
void put_ts(std::string& out, double v) {
    char buf[40];
    if (!std::isfinite(v)) {
        out += "null";
        return;
    }
    std::snprintf(buf, sizeof(buf), "%.6f", v);
    out += buf;
}

void put_mat(std::string& out, const stella_vslam::Mat44_t& m) {
    out += '[';
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            if (r || c) out += ',';
            put_num(out, m(r, c));
        }
    }
    out += ']';
}

std::string base64(const std::vector<uchar>& data) {
    static const char* tbl = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve((data.size() + 2) / 3 * 4);
    size_t i = 0;
    for (; i + 2 < data.size(); i += 3) {
        uint32_t n = (data[i] << 16) | (data[i + 1] << 8) | data[i + 2];
        out += tbl[(n >> 18) & 63];
        out += tbl[(n >> 12) & 63];
        out += tbl[(n >> 6) & 63];
        out += tbl[n & 63];
    }
    if (i < data.size()) {
        uint32_t n = data[i] << 16;
        if (i + 1 < data.size()) n |= data[i + 1] << 8;
        out += tbl[(n >> 18) & 63];
        out += tbl[(n >> 12) & 63];
        out += (i + 1 < data.size()) ? tbl[(n >> 6) & 63] : '=';
        out += '=';
    }
    return out;
}

class Conn {
public:
    explicit Conn(int fd) : fd_(fd) {}
    ~Conn() { ::close(fd_); }
    bool read_exact(void* dst, size_t n) {
        auto* p = static_cast<char*>(dst);
        while (n > 0) {
            ssize_t r = ::recv(fd_, p, n, 0);
            if (r <= 0) return false;
            p += r;
            n -= static_cast<size_t>(r);
        }
        return true;
    }
    bool send_line(const std::string& s) {
        std::string line = s + "\n";
        const char* p = line.data();
        size_t n = line.size();
        while (n > 0) {
            ssize_t w = ::send(fd_, p, n, MSG_NOSIGNAL);
            if (w <= 0) return false;
            p += w;
            n -= static_cast<size_t>(w);
        }
        return true;
    }

private:
    int fd_;
};

std::string tracking_state(stella_vslam::system& slam) {
    std::string s = slam.get_frame_publisher()->get_tracking_state();
    return s.empty() ? "Unknown" : s;
}

struct Session {
    Conn& conn;
    std::unique_ptr<stella_vslam::system> slam;
    int snapshot_every = 15;
    int annotated_every = 0;
    uint32_t last_seq = 0;
    uint64_t frames = 0;
    std::string prev_state = "NotStarted";
    std::set<std::pair<unsigned int, unsigned int>> loop_edges_seen;
    int map_resets = 0;
    int relocalizations = 0;
    int loop_closures = 0;
    std::string map_out;

    void event(const std::string& kind, const std::string& extra = "") {
        std::string s = "{\"type\":\"event\",\"kind\":\"" + kind + "\",\"seq\":" + std::to_string(last_seq);
        if (!extra.empty()) s += "," + extra;
        s += "}";
        conn.send_line(s);
    }

    // loop edges are read from the keyframe graph; new pairs are reported once.
    void check_loops(const std::vector<std::shared_ptr<stella_vslam::data::keyframe>>& kfs) {
        for (const auto& kf : kfs) {
            if (!kf || kf->will_be_erased()) continue;
            for (const auto& other : kf->graph_node_->get_loop_edges()) {
                if (!other) continue;
                auto key = std::minmax(kf->id_, other->id_);
                if (loop_edges_seen.insert({key.first, key.second}).second) {
                    ++loop_closures;
                    event("loop_closure", "\"keyframe_ids\":[" + std::to_string(key.first) + "," + std::to_string(key.second) + "]");
                }
            }
        }
    }

    void send_snapshot(bool final_) {
        auto mp = slam->get_map_publisher();
        std::vector<std::shared_ptr<stella_vslam::data::keyframe>> kfs;
        mp->get_keyframes(kfs);
        std::vector<std::shared_ptr<stella_vslam::data::landmark>> lms;
        std::set<std::shared_ptr<stella_vslam::data::landmark>> local;
        mp->get_landmarks(lms, local);

        std::string s;
        s.reserve(64 + kfs.size() * 200 + lms.size() * 40);
        s += "{\"type\":\"map\",\"seq\":" + std::to_string(last_seq) + ",\"final\":" + (final_ ? "true" : "false");
        s += ",\"tracking_state\":\"" + tracking_state(*slam) + "\"";
        s += ",\"current_pose_wc\":";
        // map_publisher keeps the last *tracked* pose; it is only meaningful while tracking.
        if (tracking_state(*slam) == "Tracking") {
            put_mat(s, mp->get_current_cam_pose().inverse());
        }
        else {
            s += "null";
        }
        s += ",\"keyframes\":[";
        bool first = true;
        for (const auto& kf : kfs) {
            if (!kf || kf->will_be_erased()) continue;
            if (!first) s += ',';
            first = false;
            s += "{\"id\":" + std::to_string(kf->id_) + ",\"ts\":";
            put_ts(s, kf->timestamp_);
            s += ",\"pose_wc\":";
            put_mat(s, kf->get_pose_wc());
            auto parent = kf->graph_node_->get_spanning_parent();
            s += ",\"parent\":" + (parent ? std::to_string(parent->id_) : std::string("null"));
            s += ",\"loops\":[";
            bool f2 = true;
            for (const auto& o : kf->graph_node_->get_loop_edges()) {
                if (!o) continue;
                if (!f2) s += ',';
                f2 = false;
                s += std::to_string(o->id_);
            }
            s += "]}";
        }
        s += "],\"landmarks\":{\"xyz\":[";
        first = true;
        std::string local_idx;
        size_t n = 0;
        for (const auto& lm : lms) {
            if (!lm || lm->will_be_erased()) continue;
            const auto p = lm->get_pos_in_world();
            if (!first) s += ',';
            first = false;
            put_num(s, p.x());
            s += ',';
            put_num(s, p.y());
            s += ',';
            put_num(s, p.z());
            if (local.count(lm)) {
                if (!local_idx.empty()) local_idx += ',';
                local_idx += std::to_string(n);
            }
            ++n;
        }
        s += "],\"count\":" + std::to_string(n) + ",\"local_idx\":[" + local_idx + "]}";
        s += ",\"loop_ba_running\":" + std::string(slam->loop_BA_is_running() ? "true" : "false");
        s += "}";
        conn.send_line(s);
    }

    void on_frame(const std::vector<char>& payload, std::vector<uchar>& jpg_scratch) {
        if (payload.size() < 12) {
            conn.send_line("{\"type\":\"error\",\"message\":\"short frame message\"}");
            return;
        }
        double ts;
        uint32_t seq;
        std::memcpy(&ts, payload.data(), 8);
        std::memcpy(&seq, payload.data() + 8, 4);
        last_seq = seq;
        cv::Mat buf(1, static_cast<int>(payload.size() - 12), CV_8UC1, const_cast<char*>(payload.data() + 12));
        cv::Mat img = cv::imdecode(buf, cv::IMREAD_COLOR);
        if (img.empty()) {
            conn.send_line("{\"type\":\"frame\",\"seq\":" + std::to_string(seq) + ",\"decode_error\":true}");
            return;
        }
        auto t0 = clock_t_::now();
        // NOTE: system::feed_monocular_frame returns the camera-to-world pose (cam_pose_wc), see system.cc
        auto pose_wc = slam->feed_monocular_frame(img, ts);
        const double engine_ms = ms_since(t0);
        ++frames;

        auto fp = slam->get_frame_publisher();
        const std::string state = tracking_state(*slam);
        auto kl = fp->get_keypoints_and_landmarks();
        size_t tracked = 0;
        for (const auto& lm : kl.second) {
            if (lm && !lm->will_be_erased()) ++tracked;
        }
        std::vector<std::shared_ptr<stella_vslam::data::keyframe>> kfs;
        auto mp = slam->get_map_publisher();
        const unsigned int nkf = mp->get_keyframes(kfs);
        std::vector<std::shared_ptr<stella_vslam::data::landmark>> lms;
        std::set<std::shared_ptr<stella_vslam::data::landmark>> local;
        const unsigned int nlm = mp->get_landmarks(lms, local);

        // state transitions reported by the tracker
        if (state != prev_state) {
            event("state_change", "\"from\":\"" + prev_state + "\",\"to\":\"" + state + "\"");
            if (prev_state == "Lost" && state == "Tracking") {
                ++relocalizations;
                event("relocalized");
            }
            if (prev_state == "Initializing" && state == "Tracking") {
                event("initialized", "\"num_keyframes\":" + std::to_string(nkf) + ",\"num_landmarks\":" + std::to_string(nlm));
            }
            if ((prev_state == "Tracking" || prev_state == "Lost") && state == "Initializing") {
                ++map_resets;
                loop_edges_seen.clear();
                event("map_reset");
            }
            if (state == "Lost") {
                event("tracking_lost");
            }
            prev_state = state;
        }
        check_loops(kfs);

        std::string s = "{\"type\":\"frame\",\"seq\":" + std::to_string(seq) + ",\"ts\":";
        put_ts(s, ts);
        s += ",\"state\":\"" + state + "\",\"pose_wc\":";
        if (pose_wc && state == "Tracking") {
            put_mat(s, *pose_wc);
        }
        else {
            s += "null";
        }
        s += ",\"num_keypoints\":" + std::to_string(kl.first.size());
        s += ",\"num_tracked_landmarks\":" + std::to_string(tracked);
        s += ",\"num_keyframes\":" + std::to_string(nkf);
        s += ",\"num_landmarks\":" + std::to_string(nlm);
        s += ",\"engine_ms\":";
        put_num(s, engine_ms);
        s += ",\"tracking_ms\":";
        put_num(s, fp->get_tracking_time_elapsed_ms());
        s += ",\"extraction_ms\":";
        put_num(s, fp->get_extraction_time_elapsed_ms());
        s += ",\"width\":" + std::to_string(img.cols) + ",\"height\":" + std::to_string(img.rows);
        s += ",\"loop_ba_running\":" + std::string(slam->loop_BA_is_running() ? "true" : "false");
        s += ",\"counters\":{\"map_resets\":" + std::to_string(map_resets) + ",\"relocalizations\":" + std::to_string(relocalizations) + ",\"loop_closures\":" + std::to_string(loop_closures) + "}";
        s += "}";
        conn.send_line(s);

        if (annotated_every > 0 && (frames % annotated_every) == 0) {
            cv::Mat drawn = fp->draw_frame();
            if (!drawn.empty()) {
                if (drawn.cols != img.cols) {
                    cv::resize(drawn, drawn, img.size(), 0, 0, cv::INTER_AREA);
                }
                jpg_scratch.clear();
                cv::imencode(".jpg", drawn, jpg_scratch, {cv::IMWRITE_JPEG_QUALITY, 75});
                conn.send_line("{\"type\":\"annotated\",\"seq\":" + std::to_string(seq) + ",\"jpeg_b64\":\"" + base64(jpg_scratch) + "\"}");
            }
        }
        if (snapshot_every > 0 && (frames % snapshot_every) == 0) {
            send_snapshot(false);
        }
    }
};

void serve_session(int fd, const std::string& vocab_path) {
    Conn conn(fd);
    std::vector<char> payload;
    std::vector<uchar> jpg_scratch;
    std::unique_ptr<Session> sess;

    while (true) {
        unsigned char hdr[4];
        if (!conn.read_exact(hdr, 4)) break;
        const uint32_t len = (uint32_t(hdr[0]) << 24) | (uint32_t(hdr[1]) << 16) | (uint32_t(hdr[2]) << 8) | uint32_t(hdr[3]);
        if (len == 0 || len > (64u << 20)) {
            conn.send_line("{\"type\":\"error\",\"message\":\"bad message length\"}");
            break;
        }
        char type;
        if (!conn.read_exact(&type, 1)) break;
        payload.resize(len - 1);
        if (len > 1 && !conn.read_exact(payload.data(), len - 1)) break;

        if (type == 'H') {
            if (sess) {
                conn.send_line("{\"type\":\"error\",\"message\":\"session already started\"}");
                continue;
            }
            try {
                YAML::Node hello = YAML::Load(std::string(payload.begin(), payload.end()));
                YAML::Node cfg_node = YAML::Load(hello["config_yaml"].as<std::string>());
                auto cfg = std::make_shared<stella_vslam::config>(cfg_node, "<inline:" + hello["name"].as<std::string>("session") + ">");
                sess.reset(new Session{conn});
                sess->snapshot_every = hello["snapshot_every"].as<int>(15);
                sess->annotated_every = hello["annotated_every"].as<int>(0);
                sess->slam.reset(new stella_vslam::system(cfg, vocab_path));
                // optional map reuse (stella_vslam map database, msgpack). Paths are confined to /maps.
                const std::string map_in = hello["map_in"].as<std::string>("");
                const std::string map_out = hello["map_out"].as<std::string>("");
                const bool mapping = hello["mapping"].as<bool>(true);
                auto safe_path = [](const std::string& p) {
                    return p.rfind("/maps/", 0) == 0 && p.find("..") == std::string::npos;
                };
                if ((!map_in.empty() && !safe_path(map_in)) || (!map_out.empty() && !safe_path(map_out))) {
                    throw std::runtime_error("map paths must be under /maps/");
                }
                bool map_loaded = false;
                if (!map_in.empty()) {
                    if (!sess->slam->load_map_database(map_in)) {
                        throw std::runtime_error("load_map_database failed: " + map_in);
                    }
                    map_loaded = true;
                    // a loaded map starts in relocalisation mode (tracker state Lost), not with initialisation
                    sess->slam->startup(false);
                    sess->prev_state = "Lost";
                    // loop edges that already exist in the loaded map are not new loop closures
                    std::vector<std::shared_ptr<stella_vslam::data::keyframe>> kfs0;
                    sess->slam->get_map_publisher()->get_keyframes(kfs0);
                    for (const auto& kf : kfs0) {
                        if (!kf) continue;
                        for (const auto& o : kf->graph_node_->get_loop_edges()) {
                            if (!o) continue;
                            auto key = std::minmax(kf->id_, o->id_);
                            sess->loop_edges_seen.insert({key.first, key.second});
                        }
                    }
                }
                else {
                    sess->slam->startup();
                }
                if (!mapping) {
                    sess->slam->disable_mapping_module();
                }
                sess->map_out = map_out;
                if (!hello["loop_detector"].as<bool>(true)) {
                    sess->slam->disable_loop_detector();
                }
                std::vector<std::shared_ptr<stella_vslam::data::keyframe>> kfs1;
                std::vector<std::shared_ptr<stella_vslam::data::landmark>> lms1;
                std::set<std::shared_ptr<stella_vslam::data::landmark>> loc1;
                const unsigned int nkf0 = sess->slam->get_map_publisher()->get_keyframes(kfs1);
                const unsigned int nlm0 = sess->slam->get_map_publisher()->get_landmarks(lms1, loc1);
                conn.send_line(std::string("{\"type\":\"ready\",\"engine\":\"stella_vslam\",\"loop_detector\":") + (sess->slam->loop_detector_is_enabled() ? "true" : "false")
                               + ",\"map_loaded\":" + (map_loaded ? "true" : "false") + ",\"map_keyframes\":" + std::to_string(nkf0)
                               + ",\"map_landmarks\":" + std::to_string(nlm0) + ",\"mapping\":" + (mapping ? "true" : "false") + "}");
            }
            catch (const std::exception& e) {
                conn.send_line("{\"type\":\"error\",\"message\":\"" + json_escape(std::string("session start failed: ") + e.what()) + "\"}");
                sess.reset();
                break;
            }
        }
        else if (type == 'F') {
            if (!sess) {
                conn.send_line("{\"type\":\"error\",\"message\":\"frame before hello\"}");
                break;
            }
            sess->on_frame(payload, jpg_scratch);
        }
        else if (type == 'S') {
            if (sess) sess->send_snapshot(false);
        }
        else if (type == 'E') {
            break;
        }
        else {
            conn.send_line("{\"type\":\"error\",\"message\":\"unknown message type\"}");
            break;
        }
    }

    if (sess) {
        // let a running loop bundle adjustment finish (bounded) so the final map is the optimised one
        auto t0 = clock_t_::now();
        while (sess->slam->loop_BA_is_running() && ms_since(t0) < 60000.0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        const bool ba_timeout = sess->slam->loop_BA_is_running();
        sess->send_snapshot(true);
        sess->slam->shutdown();
        bool map_saved = false;
        if (!sess->map_out.empty()) {
            map_saved = sess->slam->save_map_database(sess->map_out);
        }
        conn.send_line(std::string("{\"type\":\"done\",\"frames\":") + std::to_string(sess->frames) + ",\"loop_ba_timeout\":" + (ba_timeout ? "true" : "false")
                       + ",\"map_out\":\"" + json_escape(sess->map_out) + "\",\"map_saved\":" + (map_saved ? "true" : "false") + "}");
        sess.reset();
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGPIPE, SIG_IGN);
    int port = 7100;
    std::string vocab = "/opt/vocab/orb_vocab.fbow";
    for (int i = 1; i + 1 < argc; i += 2) {
        std::string k = argv[i];
        if (k == "--port") port = std::stoi(argv[i + 1]);
        else if (k == "--vocab") vocab = argv[i + 1];
    }
    int srv = ::socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    ::setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 || ::listen(srv, 4) != 0) {
        std::perror("bind/listen");
        return 1;
    }
    std::cerr << "dogistics_slam_server listening on :" << port << " vocab=" << vocab << std::endl;
    while (true) {
        int fd = ::accept(srv, nullptr, nullptr);
        if (fd < 0) continue;
        ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        std::cerr << "session start" << std::endl;
        try {
            serve_session(fd, vocab);
        }
        catch (const std::exception& e) {
            std::cerr << "session aborted: " << e.what() << std::endl;
        }
        std::cerr << "session end" << std::endl;
    }
}
