// Keyence SZ-16V USB driver with live OpenCV point-cloud visualisation.
// Unofficial Linux USB driver for the Keyence SZ-16V 2D laser scanner.
//
// Build:  make  (or see Makefile)
// Run:    ./keyence_sz16v          (live plot, ESC or Ctrl-C to stop)
//         ./keyence_sz16v --text   (text output only)
//         ./keyence_sz16v --csv scan.csv   (save last frame on exit)

#include <libusb-1.0/libusb.h>
#include <opencv2/opencv.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>
#include <fstream>
#include <vector>

// ─────────────────────────── USB / protocol constants ───────────────────────

static constexpr uint16_t VID           = 0x0720;
static constexpr uint16_t PID           = 0x2006;
static constexpr uint8_t  EP_OUT        = 0x02;
static constexpr uint8_t  EP_IN         = 0x81;
static constexpr int      PACKET_SIZE   = 64;
static constexpr int      SCAN_LEN      = 4096;
static constexpr int      DATA_OFFSET   = 16;
static constexpr float    SCAN_DEG      = 270.0f;
static constexpr float    START_DEG     = -45.0f;
static constexpr int      NO_DETECT_MM  = 7500;   // SZ-16V max range ~7m
static constexpr int      USB_TIMEOUT   = 2000;   // ms
static constexpr uint16_t SEQ_STEP      = 0x05DE;

// ─────────────────────────── Initialisation sequence ────────────────────────
// Initialization packet sequence for the Keyence SZ-16V USB bulk protocol.

// 4-byte packets
static const uint8_t PKT_HEADER[4] = {0x0e,0x00,0x00,0x00}; // first ever packet
static const uint8_t PKT_ACK[4]    = {0x0c,0x00,0x00,0x00}; // ACK between commands

// 64-byte initialization command frames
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
// First scan request — seq = 0x0000 (primes the stream)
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
    {PKT_HEADER,  4}, {CMD1, 64},
    {PKT_ACK,     4}, {CMD2, 64},
    {PKT_ACK,     4}, {CMD3, 64},
    {PKT_ACK,     4}, {CMD4, 64},
    {PKT_ACK,     4}, {CMD5, 64},
    {PKT_ACK,     4}, {CMD6, 64},
    {PKT_ACK,     4}, {CMD4, 64},
    {PKT_ACK,     4}, {CMD5, 64},
    {PKT_ACK,     4}, {SCAN_CMD_0, 64}
};
static constexpr int INIT_SEQ_LEN = (int)(sizeof(INIT_SEQ)/sizeof(INIT_SEQ[0]));

// ─────────────────────────── Checksum helper ──────────────────────────────
static uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0x0000;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (static_cast<uint16_t>(data[i]) << 8);
        for (int j = 0; j < 8; ++j) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

struct ScanFrame {
    uint16_t seq = 0;
    std::vector<uint16_t> dist;
    uint16_t status_word = 0;

    void to_xy(std::vector<float>& xs, std::vector<float>& ys) const {
        xs.clear(); ys.clear();
        size_t n = dist.size();
        for (size_t i = 0; i < n; ++i) {
            if (dist[i] == 0 || dist[i] > NO_DETECT_MM) continue;
            float ang = (START_DEG + i * SCAN_DEG / (n - 1))
                        * static_cast<float>(M_PI) / 180.0f;
            xs.push_back(dist[i] * std::cos(ang));
            ys.push_back(dist[i] * std::sin(ang));
        }
    }
};

class ScanParser {
public:
    ScanParser() = default;

    bool process_packet(const uint8_t* buf, int got, ScanFrame& out_frame) {
        if (got < DATA_OFFSET) return false;

        uint16_t data_len = (static_cast<uint16_t>(buf[8]) << 8) | buf[9];
        uint16_t seq_raw = (static_cast<uint16_t>(buf[12]) << 8) | buf[13];
        bool is_reflectivity = (seq_raw & 0x8000) != 0;

        if (got == 2064 || data_len == 2048) {
            if (is_reflectivity) return false;

            const uint8_t* pld = buf + DATA_OFFSET;
            int num_words = (got - DATA_OFFSET) / 2;

            // Search for sync pattern 0xaaaa 0x5555 0xcccc 0x3333
            int sync_word_idx = -1;
            for (int i = 0; i < num_words - 3; ++i) {
                uint16_t w0 = (static_cast<uint16_t>(pld[i*2]) << 8) | pld[i*2+1];
                uint16_t w1 = (static_cast<uint16_t>(pld[i*2+2]) << 8) | pld[i*2+3];
                uint16_t w2 = (static_cast<uint16_t>(pld[i*2+4]) << 8) | pld[i*2+5];
                uint16_t w3 = (static_cast<uint16_t>(pld[i*2+6]) << 8) | pld[i*2+7];
                if (w0 == 0xaaaa && w1 == 0x5555 && w2 == 0xcccc && w3 == 0x3333) {
                    sync_word_idx = i;
                    break;
                }
            }

            int start_word_idx = (sync_word_idx != -1) ? (sync_word_idx + 16) : 112;

            int num_points = 750;
            if (num_words > 27) {
                uint16_t w27 = (static_cast<uint16_t>(pld[27*2]) << 8) | pld[27*2+1];
                if (w27 > 50 && w27 < 2000) {
                    num_points = w27 * 2;
                }
            }

            out_frame.dist.resize(num_points);
            const uint8_t* payload = pld + start_word_idx * 2;
            for (int i = 0; i < num_points; ++i) {
                out_frame.dist[i] = (static_cast<uint16_t>(payload[i*2]) << 8) | payload[i*2+1];
            }
            out_frame.seq = seq_raw;
            out_frame.status_word = 0;
            return true;
        }

        return false;
    }
};

// ─────────────────────────── Scanner class ──────────────────────────────────

class KeyenceSZ16V {
public:
    KeyenceSZ16V() = default;
    ~KeyenceSZ16V() { disconnect(); }

    bool connect() {
        int r = libusb_init(&ctx_);
        if (r < 0) { err("libusb_init", r); return false; }

        handle_ = libusb_open_device_with_vid_pid(ctx_, VID, PID);
        if (!handle_) {
            fprintf(stderr, "Device 0x%04x:0x%04x not found — is the scanner plugged in?\n",
                    VID, PID);
            libusb_exit(ctx_); ctx_ = nullptr;
            return false;
        }

        if (libusb_kernel_driver_active(handle_, 0) == 1)
            libusb_detach_kernel_driver(handle_, 0);

        r = libusb_set_configuration(handle_, 1);
        if (r < 0 && r != LIBUSB_ERROR_BUSY)
            fprintf(stderr, "Warning: set_configuration: %s\n", libusb_error_name(r));

        r = libusb_claim_interface(handle_, 0);
        if (r < 0) {
            err("claim_interface", r);
            libusb_close(handle_); handle_ = nullptr;
            libusb_exit(ctx_);     ctx_    = nullptr;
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
        if (ctx_) { libusb_exit(ctx_); ctx_ = nullptr; }
    }

    bool initialize() {
        // Drain any stale bytes left in EP_IN from a previous failed run.
        {
            uint8_t drain[256]; int got = 0;
            while (libusb_bulk_transfer(handle_, EP_IN, drain, sizeof(drain),
                                        &got, 50) == LIBUSB_SUCCESS && got > 0)
                fprintf(stderr, "  (flushed %d stale bytes from EP_IN)\n", got);
        }

        for (int i = 0; i < INIT_SEQ_LEN; ++i) {
            const Pkt& p = INIT_SEQ[i];
            const uint8_t* send_data = p.data;
            int send_len = p.len;
            uint8_t dyn_cmd[PACKET_SIZE] = {0};

            if (i == INIT_SEQ_LEN - 1) {
                // For the last packet, request a 2048-byte scan instead of SCAN_CMD_0
                dyn_cmd[0] = 0x0e;
                dyn_cmd[4] = 0x08; // 2048 bytes
                dyn_cmd[5] = 0x00;
                dyn_cmd[6] = 0x00;
                dyn_cmd[7] = rot_;
                dyn_cmd[8] = 0x00;
                dyn_cmd[9] = 0x00;
                uint16_t crc = crc16_ccitt(dyn_cmd, 10);
                dyn_cmd[10] = static_cast<uint8_t>((crc >> 8) & 0xFF);
                dyn_cmd[11] = static_cast<uint8_t>(crc & 0xFF);
                send_data = dyn_cmd;
                send_len = PACKET_SIZE;
            }

            if (!usb_write(send_data, send_len)) {
                fprintf(stderr, "Init failed at packet %d\n", i);
                return false;
            }
            if (p.len == PACKET_SIZE) {
                uint8_t resp[SCAN_LEN] = {};
                int got = 0, r;
                for (int retry = 0; retry < 8; ++retry) {
                    r = libusb_bulk_transfer(handle_, EP_IN, resp, sizeof(resp), &got, 1000);
                    if (r < 0 || got > 0) break;
                    usleep(10000);
                }
                fprintf(stderr, "  pkt %2d resp: r=%s got=%d  [", i,
                        r < 0 ? libusb_error_name(r) : "OK", got);
                for (int j = 0; j < got && j < 16; ++j) fprintf(stderr, "%02x ", resp[j]);
                fprintf(stderr, "]\n");

                // Parse startup counter from response of last init sequence packet
                if (i == INIT_SEQ_LEN - 1 && got >= DATA_OFFSET) {
                    rot_ = resp[11];
                }
            }
            usleep(20000);
        }
        return true;
    }

    // Returns:
    //  1: Complete frame read successfully
    // -1: Error
    int read_scan(ScanFrame& frame) {
        if (!usb_write(PKT_ACK, 4)) return -1;

        // Request scan data (2048 bytes)
        uint8_t req[PACKET_SIZE] = {0};
        req[0] = 0x0e;
        req[4] = 0x08; // 2048 bytes (0x0800) in big-endian
        req[5] = 0x00;
        req[6] = 0x00;
        req[7] = rot_;
        req[8] = 0x00;
        req[9] = 0x00;
        uint16_t crc = crc16_ccitt(req, 10);
        req[10] = static_cast<uint8_t>((crc >> 8) & 0xFF);
        req[11] = static_cast<uint8_t>(crc & 0xFF);

        if (!usb_write(req, PACKET_SIZE)) return -1;

        uint8_t buf[SCAN_LEN];
        int got = 0, r;
        for (int retry = 0; retry < 8; ++retry) {
            r = libusb_bulk_transfer(handle_, EP_IN, buf, SCAN_LEN, &got, USB_TIMEOUT);
            if (r < 0 || got > 0) break;
            usleep(10000);
        }
        if (r < 0) { err("read scan", r); return -1; }
        if (got < 2064) {
            fprintf(stderr, "Short scan response: %d bytes (expected 2064)\n", got);
            return -1;
        }

        uint16_t seq_resp = (static_cast<uint16_t>(buf[12]) << 8) | buf[13];
        uint8_t rot_resp = buf[11];
        rot_ = rot_resp;

        const uint8_t* pld = buf + DATA_OFFSET;
        int num_words = (got - DATA_OFFSET) / 2;

        // Search for sync pattern
        int sync_word_idx = -1;
        for (int i = 0; i < num_words - 3; ++i) {
            uint16_t w0 = (static_cast<uint16_t>(pld[i*2]) << 8) | pld[i*2+1];
            uint16_t w1 = (static_cast<uint16_t>(pld[i*2+2]) << 8) | pld[i*2+3];
            uint16_t w2 = (static_cast<uint16_t>(pld[i*2+4]) << 8) | pld[i*2+5];
            uint16_t w3 = (static_cast<uint16_t>(pld[i*2+6]) << 8) | pld[i*2+7];
            if (w0 == 0xaaaa && w1 == 0x5555 && w2 == 0xcccc && w3 == 0x3333) {
                sync_word_idx = i;
                break;
            }
        }

        int start_word_idx = (sync_word_idx != -1) ? (sync_word_idx + 16) : 112;

        int num_points = 750;
        if (num_words > 27) {
            uint16_t w27 = (static_cast<uint16_t>(pld[27*2]) << 8) | pld[27*2+1];
            if (w27 > 50 && w27 < 2000) {
                num_points = w27 * 2;
            }
        }

        frame.dist.resize(num_points);
        const uint8_t* payload = pld + start_word_idx * 2;
        for (int i = 0; i < num_points; ++i) {
            frame.dist[i] = (static_cast<uint16_t>(payload[i*2]) << 8) | payload[i*2+1];
        }
        frame.seq = seq_resp;

        // Request status
        if (!usb_write(PKT_ACK, 4)) return -1;

        uint8_t req_status[PACKET_SIZE] = {0};
        req_status[0] = 0x0e;
        req_status[4] = 0x00; // 2 bytes (0x0002) in big-endian
        req_status[5] = 0x02;
        req_status[6] = 0x00;
        req_status[7] = 0x02;
        req_status[8] = 0x10;
        req_status[9] = 0xe8;
        uint16_t crc_status = crc16_ccitt(req_status, 10);
        req_status[10] = static_cast<uint8_t>((crc_status >> 8) & 0xFF);
        req_status[11] = static_cast<uint8_t>(crc_status & 0xFF);

        if (!usb_write(req_status, PACKET_SIZE)) return -1;

        uint8_t buf_status[64];
        int got_status = 0;
        for (int retry = 0; retry < 8; ++retry) {
            r = libusb_bulk_transfer(handle_, EP_IN, buf_status, sizeof(buf_status), &got_status, USB_TIMEOUT);
            if (r < 0 || got_status > 0) break;
            usleep(10000);
        }
        if (r < 0) { err("read status", r); return -1; }
        if (got_status >= 18) {
            frame.status_word = (static_cast<uint16_t>(buf_status[14]) << 8) | buf_status[15];
        } else {
            frame.status_word = 0;
        }

        return 1;
    }

private:
    bool usb_write(const uint8_t* data, int len) {
        int sent = 0;
        int r = libusb_bulk_transfer(handle_, EP_OUT,
                                     const_cast<uint8_t*>(data), len, &sent, USB_TIMEOUT);
        if (r < 0) {
            fprintf(stderr, "write(%d bytes): %s — clearing halt, retrying\n",
                    len, libusb_error_name(r));
            libusb_clear_halt(handle_, EP_OUT);
            usleep(50000);
            sent = 0;
            r = libusb_bulk_transfer(handle_, EP_OUT,
                                     const_cast<uint8_t*>(data), len, &sent, USB_TIMEOUT);
            if (r < 0) { err("write retry", r); return false; }
        }
        if (len % PACKET_SIZE == 0) {
            int z = 0;
            uint8_t zlp[1] = {};
            libusb_bulk_transfer(handle_, EP_OUT, zlp, 0, &z, USB_TIMEOUT);
        }
        return true;
    }
    static void err(const char* op, int r) {
        fprintf(stderr, "%s: %s\n", op, libusb_error_name(r));
    }

    libusb_context*       ctx_    = nullptr;
    libusb_device_handle* handle_ = nullptr;
    uint8_t               rot_    = 2;
};

// ─────────────────────────── PCAP replay ────────────────────────────────────

static std::vector<std::vector<uint8_t>> load_pcap_scans(const std::string& path) {
    std::vector<std::vector<uint8_t>> frames;
    std::ifstream f(path, std::ios::binary);
    if (!f) { fprintf(stderr, "Cannot open: %s\n", path.c_str()); return frames; }

    uint8_t gh[24];
    if (!f.read(reinterpret_cast<char*>(gh), 24)) return frames;
    uint32_t magic, linktype;
    std::memcpy(&magic,    gh,      4);
    std::memcpy(&linktype, gh + 20, 4);
    if (magic != 0xa1b2c3d4u || linktype != 249) {
        fprintf(stderr, "Not a USBPcap file (magic=%08x link=%u)\n", magic, linktype);
        return frames;
    }

    while (f) {
        uint8_t rec[16];
        if (!f.read(reinterpret_cast<char*>(rec), 16)) break;
        uint32_t incl_len;
        std::memcpy(&incl_len, rec + 8, 4);
        std::vector<uint8_t> pkt(incl_len);
        if (!f.read(reinterpret_cast<char*>(pkt.data()), incl_len)) break;

        if (incl_len < 27) continue;
        uint16_t hdr_len;  std::memcpy(&hdr_len, pkt.data(), 2);
        if (hdr_len != 27) continue;
        uint8_t  endpoint = pkt[21];
        uint8_t  xfer     = pkt[22];
        uint32_t data_len; std::memcpy(&data_len, pkt.data() + 23, 4);

        if (endpoint == EP_IN && xfer == 3 && (data_len == 2064 || data_len == 1518))
            frames.emplace_back(pkt.begin() + hdr_len, pkt.begin() + hdr_len + data_len);
    }
    return frames;
}


// ─────────────────────────── Live visualisation ──────────────────────────────

static constexpr int   WIN  = 900;
static constexpr int   MRG  = 40;
static constexpr int   PR   = (WIN - 2*MRG) / 2;  // plot radius in px
static constexpr int   CX   = WIN / 2;
static constexpr int   CY   = WIN / 2;

static cv::Point2i to_px(float x, float y, float view_r) {
    return {
        static_cast<int>(CX + (x / view_r) * PR + 0.5f),
        static_cast<int>(CY - (y / view_r) * PR + 0.5f)
    };
}

static cv::Scalar dist_color(float d_mm, float view_r) {
    float t = std::min(d_mm / view_r, 1.0f);
    float r, g, b;
    if (t < 0.5f) { float u = t*2.f; r=0; g=u; b=1.f-u; }
    else           { float u=(t-.5f)*2.f; r=u; g=1.f-u; b=0; }
    return cv::Scalar(b*255, g*255, r*255);
}

// Compute the 90th-percentile valid distance in a frame (robust max).
static float frame_p90(const ScanFrame& f) {
    std::vector<float> ds;
    size_t n = f.dist.size();
    ds.reserve(n);
    for (size_t i = 0; i < n; ++i)
        if (f.dist[i] > 0 && f.dist[i] <= NO_DETECT_MM)
            ds.push_back(f.dist[i]);
    if (ds.empty()) return 0.f;
    std::nth_element(ds.begin(), ds.begin() + ds.size()*9/10, ds.end());
    return ds[ds.size()*9/10];
}

static void draw_frame(cv::Mat& img, const ScanFrame& f, double fps, float view_r) {
    img.setTo(cv::Scalar(15, 12, 20));

    // Adaptive range rings: 4 evenly-spaced rings up to view_r
    for (int k = 1; k <= 4; ++k) {
        float rm = view_r * k / 4.f;
        int   rp = static_cast<int>(rm / view_r * PR);
        cv::circle(img, {CX,CY}, rp, cv::Scalar(45,48,50), 1, cv::LINE_AA);
        char label[16];
        if (rm >= 1000.f) snprintf(label, sizeof(label), "%.1fm", rm/1000.f);
        else              snprintf(label, sizeof(label), "%.0fmm", rm);
        cv::putText(img, label, {CX+rp+2, CY-3},
                    cv::FONT_HERSHEY_PLAIN, 0.7, cv::Scalar(65,70,65), 1);
    }
    // Scan arc boundary lines
    for (float deg : {START_DEG, -START_DEG}) {
        float rad = deg * (float)M_PI / 180.0f;
        cv::line(img, {CX,CY},
                 to_px(view_r*std::cos(rad), view_r*std::sin(rad), view_r),
                 cv::Scalar(45,48,50), 1, cv::LINE_AA);
    }
    cv::line(img, {CX, CY-PR}, {CX, CY+PR}, cv::Scalar(30,32,34), 1);
    cv::line(img, {CX-PR, CY}, {CX+PR, CY}, cv::Scalar(30,32,34), 1);

    // Scan points
    std::vector<float> xs, ys;
    f.to_xy(xs, ys);
    for (size_t i = 0; i < xs.size(); ++i) {
        float d = std::sqrt(xs[i]*xs[i] + ys[i]*ys[i]);
        cv::circle(img, to_px(xs[i], ys[i], view_r), 3,
                   dist_color(d, view_r), -1, cv::LINE_AA);
    }
    cv::circle(img, {CX,CY}, 6, cv::Scalar(50, 230, 100), -1, cv::LINE_AA);

    int valid = (int)xs.size();
    float avg = 0;
    for (size_t i = 0; i < xs.size(); ++i)
        avg += std::sqrt(xs[i]*xs[i]+ys[i]*ys[i]);
    if (valid) avg /= valid;

    char buf[128];
    snprintf(buf, sizeof(buf),
             "SZ-16V  seq=0x%04x  status=0x%04x  pts=%d/%zu  avg=%.0fmm  view=%.0fmm  %.1f fps",
             f.seq, f.status_word, valid, f.dist.size(), avg, view_r, fps);
    cv::putText(img, buf, {8,24}, cv::FONT_HERSHEY_PLAIN, 1.1,
                cv::Scalar(200,200,200), 1, cv::LINE_AA);
    cv::putText(img, "ESC / Ctrl-C to quit", {8, WIN-10},
                cv::FONT_HERSHEY_PLAIN, 0.9, cv::Scalar(100,100,100), 1);
}

// ─────────────────────────── main ───────────────────────────────────────────

static volatile sig_atomic_t g_stop = 0;
static void on_signal(int) { g_stop = 1; }

int main(int argc, char** argv) {
    std::signal(SIGINT,  on_signal);
    std::signal(SIGTERM, on_signal);

    bool text_only = false;
    std::string csv_path;
    std::string replay_path;
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--text")  text_only = true;
        if (std::string(argv[i]) == "--csv"    && i+1 < argc) csv_path    = argv[++i];
        if (std::string(argv[i]) == "--replay" && i+1 < argc) replay_path = argv[++i];
    }

    // ── Replay mode ──────────────────────────────────────────────────────────
    if (!replay_path.empty()) {
        auto pcap_frames = load_pcap_scans(replay_path);
        if (pcap_frames.empty()) {
            fprintf(stderr, "No scan frames found in %s\n", replay_path.c_str());
            return 1;
        }
        printf("Loaded %zu scan frames from %s — replaying (loops)\n",
               pcap_frames.size(), replay_path.c_str());

        cv::Mat img(WIN, WIN, CV_8UC3);
        const char* WIN_NAME = "Keyence SZ-16V [replay]";
        if (!text_only) cv::namedWindow(WIN_NAME, cv::WINDOW_AUTOSIZE);

        ScanParser parser;
        ScanFrame frame, last_frame;
        auto t_prev = std::chrono::steady_clock::now();
        double fps = 0.0;
        int frame_n = 0;
        size_t fi = 0;
        float view_r = static_cast<float>(NO_DETECT_MM);

        while (!g_stop) {
            const auto& buf = pcap_frames[fi % pcap_frames.size()];
            ++fi;

            if (parser.process_packet(buf.data(), buf.size(), frame)) {
                ++frame_n;

                auto now = std::chrono::steady_clock::now();
                double dt = std::chrono::duration<double>(now - t_prev).count();
                fps = 0.9 * fps + 0.1 / std::max(dt, 1e-6);
                t_prev = now;

                float p90 = frame_p90(frame);
                if (p90 > 100.f) {
                    view_r = 0.85f * view_r + 0.15f * (p90 * 1.3f);
                    last_frame = frame;
                }

                if (text_only) {
                    std::vector<float> xs, ys;
                    frame.to_xy(xs, ys);
                    int v = (int)xs.size();
                    float avg = 0;
                    for (size_t k = 0; k < xs.size(); ++k)
                        avg += std::sqrt(xs[k]*xs[k] + ys[k]*ys[k]);
                    if (v) avg /= v;
                    printf("frame %4d  seq=0x%04x  status=0x%04x  pts=%d/%zu  avg=%.0fmm  %.1f fps\n",
                           frame_n, frame.seq, frame.status_word, v, frame.dist.size(), avg, fps);
                    fflush(stdout);
                } else {
                    draw_frame(img, last_frame, fps, view_r);
                    cv::imshow(WIN_NAME, img);
                    if (cv::waitKey(56) == 27) break;  // ~18 fps, ESC to quit
                }
            }
        }

        printf("\nStopped after %d frames.\n", frame_n);
        if (!csv_path.empty() && frame_n > 0) {
            std::vector<float> xs, ys;
            last_frame.to_xy(xs, ys);
            std::ofstream of(csv_path);
            of << "x_mm,y_mm\n";
            for (size_t i = 0; i < xs.size(); ++i)
                of << xs[i] << ',' << ys[i] << '\n';
            printf("Saved %zu points to %s\n", xs.size(), csv_path.c_str());
        }
        return 0;
    }

    // ── Live mode ────────────────────────────────────────────────────────────
    KeyenceSZ16V scanner;

    std::cout << "Connecting to Keyence SZ-16V (0x0720:0x2006)...\n";
    if (!scanner.connect()) return 1;
    std::cout << "Connected. Initializing...\n";
    if (!scanner.initialize()) { scanner.disconnect(); return 1; }
    std::cout << "Ready. Streaming scan data.\n";

    cv::Mat img(WIN, WIN, CV_8UC3);
    const char* WIN_NAME = "Keyence SZ-16V";
    if (!text_only) cv::namedWindow(WIN_NAME, cv::WINDOW_AUTOSIZE);

    ScanFrame frame, last_frame;
    auto t_prev = std::chrono::steady_clock::now();
    double fps = 0.0;
    int frame_n = 0;
    float view_r = static_cast<float>(NO_DETECT_MM); // adapts to actual data

    while (!g_stop) {
        int res = scanner.read_scan(frame);
        if (res < 0) break;
        if (res == 0) {
            usleep(5000); // Sleep briefly to avoid busy wait if a part was read
            continue;
        }
        ++frame_n;

        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - t_prev).count();
        fps = 0.9 * fps + 0.1 / std::max(dt, 1e-6);
        t_prev = now;

        // Adapt view scale to data; freeze display on empty (dead-zone) frames.
        float p90 = frame_p90(frame);
        if (p90 > 100.f) {
            view_r = 0.85f * view_r + 0.15f * (p90 * 1.3f);
            last_frame = frame;
        }

        if (text_only) {
            std::vector<float> xs, ys;
            frame.to_xy(xs, ys);
            int v = (int)xs.size();
            float avg = 0;
            for (size_t i = 0; i < xs.size(); ++i)
                avg += std::sqrt(xs[i]*xs[i]+ys[i]*ys[i]);
            if (v) avg /= v;
            printf("frame %4d  seq=0x%04x  status=0x%04x  pts=%d/%zu  avg=%.0fmm  %.1f fps\n",
                   frame_n, frame.seq, frame.status_word, v, frame.dist.size(), avg, fps);
            fflush(stdout);
        } else {
            draw_frame(img, last_frame, fps, view_r);
            cv::imshow(WIN_NAME, img);
                    cv::imwrite("debug_output.png", img);
            if (cv::waitKey(1) == 27) break;   // ESC
        }
    }

    std::cout << "\nStopped after " << frame_n << " frames.\n";
    scanner.disconnect();

    if (!csv_path.empty() && frame_n > 0) {
        std::vector<float> xs, ys;
        last_frame.to_xy(xs, ys);
        std::ofstream f(csv_path);
        f << "x_mm,y_mm\n";
        for (size_t i = 0; i < xs.size(); ++i)
            f << xs[i] << ',' << ys[i] << '\n';
        std::cout << "Saved " << xs.size() << " points to " << csv_path << '\n';
    }
    return 0;
}
