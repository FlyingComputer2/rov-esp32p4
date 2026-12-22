// stats_service: every 2 s, one thread reads winject-l3 (through its public
// API), the C6 radio (through l3's radio calls), the SDIO proxy and the
// system, and writes the numbers as csv-logger streams. A board adds its own
// streams with add_logger() / add_sampler(). Nothing is stored on the board:
// each line is one datagram handed to config::send.
//
// Shared by rov-esp32p4 and gnd-esp32p4 (keep the copies identical).
//
// Streams (columns in stats_service.cpp): l3_radio_stat, l3_radio_cfg,
// l3_upstream_<id>_stat / _cfg, c6_tx, c6_rx, c6_cfg, proxy_stat, sys_stat,
// logger_stat.
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "WinjectL3.h"
#include "csv_logger/csv_logger.hpp"

namespace stats_service
{

// The boot number: an NVS counter (namespace "csvlog", key "boot") incremented
// here. Call once after nvs_flash_init() and before the first logger; it also
// calls csv_logger::set_boot_number(). If NVS fails the number is random, so
// two boots still differ.
uint32_t next_boot_number();

struct config
{
    // "rov" or "gnd": the first part of every datagram prefix.
    std::string device;
    // One line per call. False: not accepted or the peer is not there. Must
    // not block.
    std::function<bool(const uint8_t*, size_t)> send;
    // Whether the peer is there (optional; polled every tick).
    std::function<bool()> ready;
    // Datagram limit: the smaller of l3's FEC limit (1438) and the transport's.
    size_t mtu = 1438;
    std::chrono::milliseconds period {2000};
    // The radio RX queue (proxy_stat radio_rx_depth / radio_rx_capacity); optional.
    std::function<void(size_t* depth, size_t* capacity)> radio_rx_queue;
    // The sampler thread: stack in PSRAM, low priority, on this core.
    size_t stack_bytes = 12 * 1024;
    int priority = 3;
    int core = 1;
};

class service
{
public:
    service();
    ~service();
    service(const service&) = delete;
    service& operator=(const service&) = delete;

    // The config before start(); a board's own streams are made after it.
    void configure(config cfg);
    // A board-specific stream. Valid after configure(); before start().
    csv_logger& add_logger(const std::string& name, std::vector<std::string> header,
                           csv_logger::mode_t mode = csv_logger::every_row);
    // Run on the sampler thread every tick, after the common streams.
    void add_sampler(std::function<void()> fn);
    // Starts the sampler thread (call from L3::run's `started`; it runs until
    // l3 stops). False if not configured.
    bool start(const winject::L3& l3);

private:
    struct impl;
    std::unique_ptr<impl> impl_;
};

}  // namespace stats_service
