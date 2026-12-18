// ROS 2 node for the Keyence SZ-16V 2D safety laser scanner.
// Publishes sensor_msgs/msg/LaserScan (/scan) and sensor_msgs/msg/PointCloud2 (/pointcloud).

#include <libusb-1.0/libusb.h>
#include <unistd.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace keyence_sz16v {

static constexpr uint16_t VID          = 0x0720;
static constexpr uint16_t PID          = 0x2006;
static constexpr uint8_t  EP_OUT       = 0x02;
static constexpr uint8_t  EP_IN        = 0x81;
static constexpr int      PACKET_SIZE  = 64;
static constexpr int      SCAN_LEN     = 4096;
static constexpr int      DATA_OFFSET  = 16;
static constexpr float    SCAN_DEG     = 270.0f;
static constexpr float    START_DEG    = -45.0f;
static constexpr int      NO_DETECT_MM = 7500;
static constexpr int      USB_TIMEOUT  = 2000;

static const uint8_t PKT_HEADER[4] = {0x0e, 0x00, 0x00, 0x00};
static const uint8_t PKT_ACK[4]    = {0x0c, 0x00, 0x00, 0x00};

static const uint8_t CMD1[64] = {
    0x70,0x00,0x00,0x00,0x00,0x02,0x00,0x02,0x12,0xfe,0xff,0xff,0xb3,0x43,0x37,0x00,
    0x66,0x00,0x30,0x00,0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00,0x35,0x00,0x63,0x00,0x61,0x00,0x65,0x00,
    0x34,0x00,0x36,0x00,0x32,0x00,0x63,0x00,0x2d,0x00,0x31,0x00,0x31,0x00,0x34,0x00
};
static const uint8_t CMD2[64] = {
    0x0e,0x00,0x00,0x00,0x00,0x02,0x00,0x02,0x10,0xe2,0xcd,0x08,0xb3,0x43,0x37,0x00,
    0x66,0x00,0x30,0x00,0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00,0x35,0x00,0x63,0x00,0x61,0x00,0x65,0x00,
    0x34,0x00,0x36,0x00,0x32,0x00,0x63,0x00,0x2d,0x00,0x31,0x00,0x31,0x00,0x34,0x00
};
static const uint8_t CMD3[64] = {
    0x0e,0x00,0x00,0x00,0x00,0x02,0x00,0x00,0xdf,0x40,0x30,0xaa,0xb3,0x43,0x37,0x00,
    0x66,0x00,0x30,0x00,0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00,0x35,0x00,0x63,0x00,0x61,0x00,0x65,0x00,
    0x34,0x00,0x36,0x00,0x32,0x00,0x63,0x00,0x2d,0x00,0x31,0x00,0x31,0x00,0x34,0x00
};
static const uint8_t CMD4[64] = {
    0x0e,0x00,0x00,0x00,0x00,0x08,0x00,0x03,0x00,0x22,0x66,0xa9,
    0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00,0x35,0x00,0x63,0x00,
    0x61,0x00,0x65,0x00,0x34,0x00,0x36,0x00,0x32,0x00,0x63,0x00,
    0x2d,0x00,0x31,0x00,0x31,0x00,0x34,0x00,0x33,0x00,0x00,0x33,
    0x80,0x65,0x00,0x00
};
static const uint8_t CMD5[64] = {
    0x0e,0x00,0x00,0x00,0x00,0x02,0x00,0x02,0x15,0x02,0xcf,0xd3,0xc0,0x00,0xa7,0x08,
    0x00,0x22,0x66,0xa9,
    0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00,0x35,0x00,0x63,0x00,
    0x61,0x00,0x65,0x00,0x34,0x00,0x36,0x00,0x32,0x00,0x63,0x00,
    0x2d,0x00,0x31,0x00,0x31,0x00,0x34,0x00
};
static const uint8_t CMD6[64] = {
    0x0e,0x00,0x00,0x00,0x00,0x02,0x00,0x01,0xdf,0x40,0x07,0x9a,0xc0,0x00,0xa7,0x08,
    0x00,0x22,0x66,0xa9,
    0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00,0x35,0x00,0x63,0x00,
    0x61,0x00,0x65,0x00,0x34,0x00,0x36,0x00,0x32,0x00,0x63,0x00,
    0x2d,0x00,0x31,0x00,0x31,0x00,0x34,0x00
};
static const uint8_t SCAN_CMD_0[64] = {
    0x0e,0x00,0x00,0x00,0x05,0xde,0x00,0x04,0x00,0x00,0x5e,0x7f,
    0x2e,0x30,0x34,0x00,0x3c,0x00,0x00,0x3c,0x8a,0x65,0x00,0x00,
    0x20,0x81,0xa7,0x08,0xc0,0x00,0xa7,0x08,0x15,0x02,0xcf,0xd3,
    0xc0,0x00,0xa7,0x08,0x00,0x22,0x66,0xa9,
    0x36,0x00,0x65,0x00,0x35,0x00,0x33,0x00,0x26,0x00,0x30,0x00,
    0x26,0x00,0x31,0x00,0x23,0x00,0x7b,0x00
};

struct Pkt { const uint8_t* data; int len; };
static const Pkt INIT_SEQ[] = {
    {PKT_HEADER, 4}, {CMD1, 64},
    {PKT_ACK,    4}, {CMD2, 64},
    {PKT_ACK,    4}, {CMD3, 64},
    {PKT_ACK,    4}, {CMD4, 64},
    {PKT_ACK,    4}, {CMD5, 64},
    {PKT_ACK,    4}, {CMD6, 64},
    {PKT_ACK,    4}, {CMD4, 64},
    {PKT_ACK,    4}, {CMD5, 64},
    {PKT_ACK,    4}, {SCAN_CMD_0, 64}
};
static constexpr int INIT_SEQ_LEN = static_cast<int>(sizeof(INIT_SEQ) / sizeof(INIT_SEQ[0]));

static uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0x0000;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (static_cast<uint16_t>(data[i]) << 8);
        for (int j = 0; j < 8; ++j) {
            crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
        }
    }
    return crc;
}

struct ScanFrame {
    uint16_t seq = 0;
    std::vector<uint16_t> dist;
    uint16_t status_word = 0;
};

static bool parse_scan_payload(const uint8_t* buf, int got, ScanFrame& out_frame) {
    if (got < DATA_OFFSET) return false;

    uint16_t data_len = (static_cast<uint16_t>(buf[8]) << 8) | buf[9];
    uint16_t seq_raw  = (static_cast<uint16_t>(buf[12]) << 8) | buf[13];
    bool is_reflectivity = (seq_raw & 0x8000) != 0;

    if (got == 2064 || data_len == 2048) {
        if (is_reflectivity) return false;

        const uint8_t* pld = buf + DATA_OFFSET;
        int num_words = (got - DATA_OFFSET) / 2;

        int sync_word_idx = -1;
        for (int i = 0; i < num_words - 3; ++i) {
            uint16_t w0 = (static_cast<uint16_t>(pld[i * 2])     << 8) | pld[i * 2 + 1];
            uint16_t w1 = (static_cast<uint16_t>(pld[i * 2 + 2]) << 8) | pld[i * 2 + 3];
            uint16_t w2 = (static_cast<uint16_t>(pld[i * 2 + 4]) << 8) | pld[i * 2 + 5];
            uint16_t w3 = (static_cast<uint16_t>(pld[i * 2 + 6]) << 8) | pld[i * 2 + 7];
            if (w0 == 0xaaaa && w1 == 0x5555 && w2 == 0xcccc && w3 == 0x3333) {
                sync_word_idx = i;
                break;
            }
        }

        int start_word_idx = (sync_word_idx != -1) ? (sync_word_idx + 16) : 112;

        int num_points = 750;
        if (num_words > 27) {
            uint16_t w27 = (static_cast<uint16_t>(pld[27 * 2]) << 8) | pld[27 * 2 + 1];
            if (w27 > 50 && w27 < 2000) {
                num_points = w27 * 2;
            }
        }

        if (start_word_idx + num_points > num_words) return false;

        out_frame.dist.resize(num_points);
        const uint8_t* payload = pld + start_word_idx * 2;
        for (int i = 0; i < num_points; ++i) {
            out_frame.dist[i] = (static_cast<uint16_t>(payload[i * 2]) << 8) | payload[i * 2 + 1];
        }
        out_frame.seq = seq_raw;
        out_frame.status_word = 0;
        return true;
    }

    return false;
}

class KeyenceSZ16V {
public:
    KeyenceSZ16V() = default;
    ~KeyenceSZ16V() { disconnect(); }

    bool connect(rclcpp::Logger logger) {
        int r = libusb_init(&ctx_);
        if (r < 0) {
            RCLCPP_ERROR(logger, "libusb_init: %s", libusb_error_name(r));
            return false;
        }

        handle_ = libusb_open_device_with_vid_pid(ctx_, VID, PID);
        if (!handle_) {
            RCLCPP_ERROR(logger, "Device 0x%04x:0x%04x not found", VID, PID);
            libusb_exit(ctx_);
            ctx_ = nullptr;
            return false;
        }

        if (libusb_kernel_driver_active(handle_, 0) == 1) {
            libusb_detach_kernel_driver(handle_, 0);
        }

        r = libusb_set_configuration(handle_, 1);
        if (r < 0 && r != LIBUSB_ERROR_BUSY) {
            RCLCPP_WARN(logger, "set_configuration: %s", libusb_error_name(r));
        }

        r = libusb_claim_interface(handle_, 0);
        if (r < 0) {
            RCLCPP_ERROR(logger, "claim_interface: %s", libusb_error_name(r));
            libusb_close(handle_);
            handle_ = nullptr;
            libusb_exit(ctx_);
            ctx_ = nullptr;
            return false;
        }
        return true;
    }

    void disconnect() {
        if (handle_) {
            libusb_release_interface(handle_, 0);
            libusb_close(handle_);
            handle_ = nullptr;
        }
        if (ctx_) {
            libusb_exit(ctx_);
            ctx_ = nullptr;
        }
    }

    bool initialize(rclcpp::Logger logger) {
        uint8_t drain[256];
        int got = 0;
        while (libusb_bulk_transfer(handle_, EP_IN, drain, sizeof(drain), &got, 50) == LIBUSB_SUCCESS && got > 0) {
            RCLCPP_DEBUG(logger, "Flushed %d stale bytes from EP_IN", got);
        }

        for (int i = 0; i < INIT_SEQ_LEN; ++i) {
            const Pkt& p = INIT_SEQ[i];
            const uint8_t* send_data = p.data;
            int send_len = p.len;
            uint8_t dyn_cmd[PACKET_SIZE] = {0};

            if (i == INIT_SEQ_LEN - 1) {
                dyn_cmd[0] = 0x0e;
                dyn_cmd[4] = 0x08;
                dyn_cmd[5] = 0x00;
                dyn_cmd[6] = 0x00;
                dyn_cmd[7] = rot_;
                uint16_t crc = crc16_ccitt(dyn_cmd, 10);
                dyn_cmd[10] = static_cast<uint8_t>((crc >> 8) & 0xFF);
                dyn_cmd[11] = static_cast<uint8_t>(crc & 0xFF);
                send_data = dyn_cmd;
                send_len = PACKET_SIZE;
            }

            if (!usb_write(send_data, send_len, logger)) {
                RCLCPP_ERROR(logger, "Init failed at packet %d", i);
                return false;
            }
            if (p.len == PACKET_SIZE) {
                uint8_t resp[SCAN_LEN] = {};
                int resp_got = 0;
                int r = 0;
                for (int retry = 0; retry < 8; ++retry) {
                    r = libusb_bulk_transfer(handle_, EP_IN, resp, sizeof(resp), &resp_got, 1000);
                    if (r < 0 || resp_got > 0) break;
                    usleep(10000);
                }
                if (i == INIT_SEQ_LEN - 1 && resp_got >= DATA_OFFSET) {
                    rot_ = resp[11];
                }
            }
            usleep(20000);
        }
        return true;
    }

    int read_scan(ScanFrame& frame, rclcpp::Logger logger) {
        if (!usb_write(PKT_ACK, 4, logger)) return -1;

        uint8_t req[PACKET_SIZE] = {0};
        req[0] = 0x0e;
        req[4] = 0x08;
        req[7] = rot_;
        uint16_t crc = crc16_ccitt(req, 10);
        req[10] = static_cast<uint8_t>((crc >> 8) & 0xFF);
        req[11] = static_cast<uint8_t>(crc & 0xFF);

        if (!usb_write(req, PACKET_SIZE, logger)) return -1;

        uint8_t buf[SCAN_LEN];
        int got = 0;
        int r = 0;
        for (int retry = 0; retry < 8; ++retry) {
            r = libusb_bulk_transfer(handle_, EP_IN, buf, SCAN_LEN, &got, USB_TIMEOUT);
            if (r < 0 || got > 0) break;
            usleep(10000);
        }
        if (r < 0) {
            RCLCPP_ERROR(logger, "read scan: %s", libusb_error_name(r));
            return -1;
        }
        if (got < 2064) {
            RCLCPP_WARN(logger, "Short scan response: %d bytes", got);
            return -1;
        }

        rot_ = buf[11];
        if (!parse_scan_payload(buf, got, frame)) {
            return -1;
        }

        if (!usb_write(PKT_ACK, 4, logger)) return -1;

        uint8_t req_status[PACKET_SIZE] = {0};
        req_status[0] = 0x0e;
        req_status[5] = 0x02;
        req_status[7] = 0x02;
        req_status[8] = 0x10;
        req_status[9] = 0xe8;
        uint16_t crc_status = crc16_ccitt(req_status, 10);
        req_status[10] = static_cast<uint8_t>((crc_status >> 8) & 0xFF);
        req_status[11] = static_cast<uint8_t>(crc_status & 0xFF);

        if (!usb_write(req_status, PACKET_SIZE, logger)) return -1;

        uint8_t buf_status[64];
        int got_status = 0;
        for (int retry = 0; retry < 8; ++retry) {
            r = libusb_bulk_transfer(handle_, EP_IN, buf_status, sizeof(buf_status), &got_status, USB_TIMEOUT);
            if (r < 0 || got_status > 0) break;
            usleep(10000);
        }
        if (r < 0) {
            RCLCPP_ERROR(logger, "read status: %s", libusb_error_name(r));
            return -1;
        }
        frame.status_word = (got_status >= 18)
            ? ((static_cast<uint16_t>(buf_status[14]) << 8) | buf_status[15])
            : 0;

        return 1;
    }

private:
    bool usb_write(const uint8_t* data, int len, rclcpp::Logger logger) {
        int sent = 0;
        int r = libusb_bulk_transfer(handle_, EP_OUT,
                                     const_cast<uint8_t*>(data), len, &sent, USB_TIMEOUT);
        if (r < 0) {
            RCLCPP_WARN(logger, "write(%d bytes): %s — retrying", len, libusb_error_name(r));
            libusb_clear_halt(handle_, EP_OUT);
            usleep(50000);
            sent = 0;
            r = libusb_bulk_transfer(handle_, EP_OUT,
                                     const_cast<uint8_t*>(data), len, &sent, USB_TIMEOUT);
            if (r < 0) {
                RCLCPP_ERROR(logger, "write retry: %s", libusb_error_name(r));
                return false;
            }
        }
        if (len % PACKET_SIZE == 0) {
            int z = 0;
            uint8_t zlp[1] = {};
            libusb_bulk_transfer(handle_, EP_OUT, zlp, 0, &z, USB_TIMEOUT);
        }
        return true;
    }

    libusb_context* ctx_ = nullptr;
    libusb_device_handle* handle_ = nullptr;
    uint8_t rot_ = 2;
};

static std::vector<std::vector<uint8_t>> load_pcap_scans(const std::string& path) {
    std::vector<std::vector<uint8_t>> frames;
    std::ifstream f(path, std::ios::binary);
    if (!f) return frames;

    uint8_t gh[24];
    if (!f.read(reinterpret_cast<char*>(gh), 24)) return frames;
    uint32_t magic = 0, linktype = 0;
    std::memcpy(&magic, gh, 4);
    std::memcpy(&linktype, gh + 20, 4);
    if (magic != 0xa1b2c3d4u || linktype != 249) return frames;

    while (f) {
        uint8_t rec[16];
        if (!f.read(reinterpret_cast<char*>(rec), 16)) break;
        uint32_t incl_len = 0;
        std::memcpy(&incl_len, rec + 8, 4);
        std::vector<uint8_t> pkt(incl_len);
        if (!f.read(reinterpret_cast<char*>(pkt.data()), incl_len)) break;

        if (incl_len < 27) continue;
        uint16_t hdr_len = 0;
        std::memcpy(&hdr_len, pkt.data(), 2);
        if (hdr_len != 27) continue;
        uint8_t endpoint = pkt[21];
        uint8_t xfer = pkt[22];
        uint32_t data_len = 0;
        std::memcpy(&data_len, pkt.data() + 23, 4);

        if (endpoint == EP_IN && xfer == 3 && (data_len == 2064 || data_len == 1518)) {
            frames.emplace_back(pkt.begin() + hdr_len, pkt.begin() + hdr_len + data_len);
        }
    }
    return frames;
}

}  // namespace keyence_sz16v

class KeyenceSZ16VNode : public rclcpp::Node {
public:
    KeyenceSZ16VNode() : Node("keyence_sz16v_node") {
        frame_id_           = declare_parameter<std::string>("frame_id", "laser");
        scan_topic_         = declare_parameter<std::string>("scan_topic", "/scan");
        pointcloud_topic_   = declare_parameter<std::string>("pointcloud_topic", "/pointcloud");
        publish_scan_       = declare_parameter<bool>("publish_scan", true);
        publish_pointcloud_ = declare_parameter<bool>("publish_pointcloud", true);
        replay_pcap_        = declare_parameter<std::string>("replay_pcap", "");
        replay_rate_hz_     = declare_parameter<double>("replay_rate_hz", 15.0);

        if (publish_scan_) {
            scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
                scan_topic_, rclcpp::SensorDataQoS());
        }
        if (publish_pointcloud_) {
            pc_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
                pointcloud_topic_, rclcpp::SensorDataQoS());
        }

        if (!replay_pcap_.empty()) {
            RCLCPP_INFO(get_logger(), "Replay mode: %s", replay_pcap_.c_str());
            replay_frames_ = keyence_sz16v::load_pcap_scans(replay_pcap_);
            if (replay_frames_.empty()) {
                RCLCPP_ERROR(get_logger(), "No scan frames loaded from %s", replay_pcap_.c_str());
                return;
            }
            auto period = std::chrono::duration<double>(1.0 / std::max(1.0, replay_rate_hz_));
            timer_ = create_wall_timer(
                std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                std::bind(&KeyenceSZ16VNode::on_replay_timer, this));
        } else {
            worker_ = std::thread(&KeyenceSZ16VNode::usb_loop, this);
        }
    }

    ~KeyenceSZ16VNode() override {
        running_ = false;
        if (worker_.joinable()) worker_.join();
    }

private:
    void publish_frame(const keyence_sz16v::ScanFrame& frame) {
        if (frame.dist.size() < 2) return;

        const auto stamp = now();
        const size_t n = frame.dist.size();
        const float deg_to_rad = static_cast<float>(M_PI) / 180.0f;
        const float angle_min = keyence_sz16v::START_DEG * deg_to_rad;
        const float angle_span = keyence_sz16v::SCAN_DEG * deg_to_rad;
        const float angle_inc = angle_span / static_cast<float>(n - 1);

        if (scan_pub_) {
            sensor_msgs::msg::LaserScan msg;
            msg.header.stamp = stamp;
            msg.header.frame_id = frame_id_;
            msg.angle_min = angle_min;
            msg.angle_max = angle_min + angle_span;
            msg.angle_increment = angle_inc;
            msg.range_min = 0.05f;
            msg.range_max = static_cast<float>(keyence_sz16v::NO_DETECT_MM) / 1000.0f;
            msg.ranges.resize(n);

            for (size_t i = 0; i < n; ++i) {
                uint16_t d = frame.dist[i];
                if (d == 0 || d > keyence_sz16v::NO_DETECT_MM) {
                    msg.ranges[i] = std::numeric_limits<float>::infinity();
                } else {
                    msg.ranges[i] = static_cast<float>(d) / 1000.0f;
                }
            }
            scan_pub_->publish(msg);
        }

        if (pc_pub_) {
            std::vector<float> xs, ys;
            xs.reserve(n);
            ys.reserve(n);
            for (size_t i = 0; i < n; ++i) {
                uint16_t d = frame.dist[i];
                if (d == 0 || d > keyence_sz16v::NO_DETECT_MM) continue;
                float ang = angle_min + static_cast<float>(i) * angle_inc;
                float r_m = static_cast<float>(d) / 1000.0f;
                xs.push_back(r_m * std::cos(ang));
                ys.push_back(r_m * std::sin(ang));
            }

            sensor_msgs::msg::PointCloud2 cloud;
            cloud.header.stamp = stamp;
            cloud.header.frame_id = frame_id_;
            cloud.height = 1;
            cloud.is_dense = true;

            sensor_msgs::PointCloud2Modifier modifier(cloud);
            modifier.setPointCloud2FieldsByString(1, "xyz");
            modifier.resize(xs.size());

            sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
            sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
            sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

            for (size_t i = 0; i < xs.size(); ++i, ++iter_x, ++iter_y, ++iter_z) {
                *iter_x = xs[i];
                *iter_y = ys[i];
                *iter_z = 0.0f;
            }
            pc_pub_->publish(cloud);
        }
    }

    void on_replay_timer() {
        if (replay_frames_.empty()) return;
        keyence_sz16v::ScanFrame frame;
        for (size_t attempts = 0; attempts < replay_frames_.size(); ++attempts) {
            const auto& pkt = replay_frames_[replay_idx_];
            replay_idx_ = (replay_idx_ + 1) % replay_frames_.size();
            if (keyence_sz16v::parse_scan_payload(pkt.data(), static_cast<int>(pkt.size()), frame)) {
                publish_frame(frame);
                return;
            }
        }
    }

    void usb_loop() {
        keyence_sz16v::KeyenceSZ16V scanner;
        if (!scanner.connect(get_logger())) return;
        if (!scanner.initialize(get_logger())) return;

        RCLCPP_INFO(get_logger(), "Keyence SZ-16V streaming started (frame_id=%s)", frame_id_.c_str());
        keyence_sz16v::ScanFrame frame;
        while (running_ && rclcpp::ok()) {
            if (scanner.read_scan(frame, get_logger()) == 1) {
                publish_frame(frame);
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        }
    }

    std::string frame_id_;
    std::string scan_topic_;
    std::string pointcloud_topic_;
    bool publish_scan_ = true;
    bool publish_pointcloud_ = true;
    std::string replay_pcap_;
    double replay_rate_hz_ = 15.0;

    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pc_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::vector<std::vector<uint8_t>> replay_frames_;
    size_t replay_idx_ = 0;
    std::atomic<bool> running_{true};
    std::thread worker_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<KeyenceSZ16VNode>());
    rclcpp::shutdown();
    return 0;
}
