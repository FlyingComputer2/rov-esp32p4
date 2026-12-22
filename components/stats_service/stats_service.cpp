#include "stats_service.hpp"

#include <algorithm>
#include <map>
#include <thread>

#include "csv_logger/datagram_helper.hpp"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_pthread.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "nvs.h"
#include "sdio_link_host.h"
#include "sys_applet/queries.hpp"
#include "winject_proxy.h"

namespace stats_service
{
namespace
{
const char* TAG = "stats";

using strings = std::vector<std::string>;
using metric_map = std::map<std::string, std::string>;

// Metric keys of l3's get_metrics (docs/mplane.md).
const strings k_radio_stat_keys = {"radio_tx_pkt",       "radio_tx_byt",       "radio_rx_pkt",  "radio_rx_byt",
                                   "radio_fcs_err_pkt",  "radio_fcs_unknown_pkt", "radio_tx_drops",
                                   "tx_send_fail_mpdu",  "tx_send_fail_byt",   "rx_drop_bus",   "rx_drop_domain"};
const strings k_radio_cfg_keys = {"tx_pacing_txtime_us", "tx_pacing_gap_us", "tx_pacing_interval_us",
                                  "radio_fcs_mode",      "radio_proto_ok",   "radio_version"};
const strings k_upstream_metric_suffix = {"tx_queue_drops", "rx_queue_evictions", "app_delivery_errors",
                                          "app_delivery_evictions"};

const strings k_l3_radio_stat = {"radio_tx_pkt", "radio_tx_byt", "radio_rx_pkt", "radio_rx_byt", "radio_fcs_err_pkt",
                                 "radio_fcs_unknown_pkt", "radio_tx_drops", "tx_send_fail_mpdu", "tx_send_fail_byt",
                                 "rx_drop_bus", "rx_drop_domain", "rssi_dbm"};
const strings k_l3_radio_cfg = {"state", "channel", "modulation", "tx_power", "cca", "domain",
                                "tx_pacing_txtime_us", "tx_pacing_gap_us", "tx_pacing_interval_us",
                                "radio_fcs_mode", "radio_proto_ok", "radio_version"};
const strings k_upstream_stat = {"tx_pkt", "tx_bytes", "tx_fec_pkt", "tx_fec_bytes", "tx_pending_pkt", "tx_expired_pkt",
                                 "tx_queue_drops", "rx_pkt", "rx_bytes", "air_gap", "fec_recovered", "fec_lost",
                                 "fec_gap", "push_drops", "fec_given_up", "fec_late", "fec_drops", "air_pkt",
                                 "air_bytes", "rx_queue_evictions", "app_delivery_errors", "app_delivery_evictions",
                                 "fec_spread_est_ms", "fec_jitter_est_ms"};
const strings k_upstream_cfg = {"transport", "bus_tx", "bus_rx", "fec_type", "fec_k", "fec_n", "fec_spread_ms",
                                "fec_timeout_ms", "quanta", "tx_max_age_ms", "tx_queue_capacity", "rx_queue_capacity"};
const strings k_c6_tx = {"ether_pkt", "air_pkt", "dropped_tx_queue", "dropped_wifi", "dropped_invalid_frame",
                         "tx_queue_sz", "in_flight"};
const strings k_c6_rx = {"air_pkt", "ether_pkt", "dropped_filter_mismatched", "dropped_rx_queue", "dropped_send_failed",
                         "dropped_no_peer", "rx_queue_sz", "rssi_dbm"};
const strings k_c6_cfg = {"channel", "tx_power_programmed", "tx_power_applied", "modulation", "cca", "fw_version"};
const strings k_proxy_stat = {"mreq", "mrep", "mdrop", "ddown", "ddown_drop", "dup", "dup_nopeer", "dup_fail",
                              "dup_evict", "link_rx_msgs", "link_rx_reads", "link_rx_bad", "link_rx_err",
                              "link_tx_msgs", "link_tx_err", "link_tx_credit_waits", "link_downs", "link_ups",
                              "radio_rx_depth", "radio_rx_capacity"};
const strings k_sys_stat = {"cpu_total_pct", "cpu_core0_pct", "cpu_core1_pct", "heap_internal_free",
                            "heap_internal_min", "heap_internal_largest", "heap_psram_free", "heap_psram_min",
                            "heap_psram_largest", "uptime_s"};
const strings k_logger_stat = {"loggers", "rows", "dropped_lines", "oversize_lines", "unfinished_batches",
                               "bad_columns", "sample_errors", "peer_ready", "connects", "ticks", "tick_us",
                               "tick_us_max"};

std::string hex_byte(unsigned v)
{
    static const char* d = "0123456789abcdef";
    std::string s = "0x";
    s.push_back(d[(v >> 4) & 15]);
    s.push_back(d[v & 15]);
    return s;
}

const char* state_name(winject::RadioState s)
{
    switch (s)
    {
    case winject::RadioState::stopped:
        return "stopped";
    case winject::RadioState::connecting:
        return "connecting";
    case winject::RadioState::up:
        return "up";
    case winject::RadioState::incompatible:
        return "incompatible";
    }
    return "?";
}

// "key=value" token in a reply text; empty when absent.
std::string token(const std::string& text, const std::string& key)
{
    const std::string needle = key + "=";
    size_t p = 0;
    while ((p = text.find(needle, p)) != std::string::npos)
    {
        if (p == 0 || text[p - 1] == ' ' || text[p - 1] == '\n')
        {
            const size_t b = p + needle.size();
            const size_t e = text.find_first_of(" \n", b);
            return text.substr(b, e == std::string::npos ? std::string::npos : e - b);
        }
        p += needle.size();
    }
    return "";
}

// "93.5" -> 935 (tenths); -1 when not a number.
int parse_tenths(const std::string& s)
{
    if (s.empty())
    {
        return -1;
    }
    int whole = 0, frac = 0;
    size_t i = 0;
    for (; i < s.size() && s[i] >= '0' && s[i] <= '9'; ++i)
    {
        whole = whole * 10 + (s[i] - '0');
    }
    if (i < s.size() && s[i] == '.' && i + 1 < s.size() && s[i + 1] >= '0' && s[i + 1] <= '9')
    {
        frac = s[i + 1] - '0';
    }
    return whole * 10 + frac;
}

// The IDLEn task's share in tenths of a percent from
// sys_applet::cpu_window::line() ("window_ms=N name:core:prio:pct ...").
int idle_tenths(const std::string& line, int core)
{
    const std::string key = " IDLE" + std::to_string(core) + ":";
    const size_t p = line.find(key);
    if (p == std::string::npos)
    {
        return -1;
    }
    size_t b = p + key.size();
    // skip "<core>:<prio>:"
    for (int colons = 0; colons < 2 && b < line.size(); ++b)
    {
        if (line[b] == ':')
        {
            ++colons;
        }
    }
    const size_t e = line.find(' ', b);
    return parse_tenths(line.substr(b, e == std::string::npos ? std::string::npos : e - b));
}

}  // namespace

uint32_t next_boot_number()
{
    uint32_t boot = 0;
    nvs_handle_t h;
    esp_err_t err = nvs_open("csvlog", NVS_READWRITE, &h);
    if (err == ESP_OK)
    {
        if (nvs_get_u32(h, "boot", &boot) != ESP_OK)
        {
            boot = 0;
        }
        ++boot;
        err = nvs_set_u32(h, "boot", boot);
        if (err == ESP_OK)
        {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    if (err != ESP_OK)
    {
        // No counter: still a number that differs between boots.
        boot = 0x80000000u | (esp_random() & 0x7fffffffu);
        ESP_LOGW(TAG, "no NVS boot counter (%s), using %u", esp_err_to_name(err), (unsigned)boot);
    }
    csv_logger::set_boot_number(boot);
    return boot;
}

struct service::impl
{
    config cfg;
    bool configured = false;
    std::vector<std::unique_ptr<csv_logger>> loggers;  // every logger, for logger_stat
    std::vector<std::function<void()>> samplers;
    csv_logger* l3_radio_stat = nullptr;
    csv_logger* l3_radio_cfg = nullptr;
    csv_logger* c6_tx = nullptr;
    csv_logger* c6_rx = nullptr;
    csv_logger* c6_cfg = nullptr;
    csv_logger* proxy_stat = nullptr;
    csv_logger* sys_stat = nullptr;
    csv_logger* logger_stat = nullptr;
    struct upstream_logs
    {
        csv_logger* stat = nullptr;
        csv_logger* cfg = nullptr;
    };
    std::map<uint8_t, upstream_logs> upstreams;
    sys_applet::cpu_window cpu;
    uint64_t sample_errors = 0;
    uint64_t ticks = 0;
    int64_t tick_us = 0;
    int64_t tick_us_max = 0;

    csv_logger& make(const std::string& name, strings header, csv_logger::mode_t mode)
    {
        auto l = std::make_unique<csv_logger>(
            datagram_helper(cfg.device, name, cfg.send, cfg.mtu, cfg.ready));
        l->set_header(std::move(header));
        l->set_mode(mode);
        loggers.push_back(std::move(l));
        return *loggers.back();
    }

    static void put(csv_logger& l, size_t idx, const std::string& v)
    {
        l.column(idx, std::string_view(v));
    }
    static const std::string& get(const metric_map& m, const std::string& k)
    {
        static const std::string empty;
        const auto it = m.find(k);
        return it == m.end() ? empty : it->second;
    }

    void create_common()
    {
        l3_radio_stat = &make("l3_radio_stat", k_l3_radio_stat, csv_logger::every_row);
        l3_radio_cfg = &make("l3_radio_cfg", k_l3_radio_cfg, csv_logger::on_change);
        c6_tx = &make("c6_tx", k_c6_tx, csv_logger::every_row);
        c6_rx = &make("c6_rx", k_c6_rx, csv_logger::every_row);
        c6_cfg = &make("c6_cfg", k_c6_cfg, csv_logger::on_change);
        proxy_stat = &make("proxy_stat", k_proxy_stat, csv_logger::every_row);
        sys_stat = &make("sys_stat", k_sys_stat, csv_logger::every_row);
        logger_stat = &make("logger_stat", k_logger_stat, csv_logger::every_row);
    }

    upstream_logs& upstream_log(uint8_t id)
    {
        auto it = upstreams.find(id);
        if (it == upstreams.end())
        {
            upstream_logs u;
            const std::string base = "l3_upstream_" + std::to_string(id);
            // Video (upstream 1) is the busy one: a row every tick. The others
            // are quiet most of the time: a row when a counter moves.
            u.stat = &make(base + "_stat", k_upstream_stat, id == 1 ? csv_logger::every_row : csv_logger::on_change);
            u.cfg = &make(base + "_cfg", k_upstream_cfg, csv_logger::on_change);
            it = upstreams.emplace(id, u).first;
        }
        return it->second;
    }

    // One blocking l3 call per tick for the counters of the radio, of every
    // upstream and the radio's config values.
    metric_map read_metrics(const winject::L3& l3, const std::vector<winject::Upstream>& ups, bool* ok)
    {
        strings keys = k_radio_stat_keys;
        keys.insert(keys.end(), k_radio_cfg_keys.begin(), k_radio_cfg_keys.end());
        for (const auto& up : ups)
        {
            for (const auto& s : k_upstream_metric_suffix)
            {
                keys.push_back("upstream_" + std::to_string(up.id()) + "_" + s);
            }
        }
        metric_map out;
        const auto r = l3.metrics(keys);
        *ok = r.ok();
        if (r.ok())
        {
            for (const auto& m : r.value)
            {
                out[m.key] = m.value;
            }
        }
        return out;
    }

    void sample_radio(const winject::L3& l3, const metric_map& metrics)
    {
        const auto radio = l3.radios().get();
        std::string rssi;
        winject::RadioInfo info;
        bool have_info = false;
        winject::Radio r;
        if (radio.ok())
        {
            r = radio.value;
            const auto i = r.info(std::chrono::milliseconds(300));
            if (i.ok())
            {
                info = i.value;
                have_info = true;
                if (info.rssi)
                {
                    rssi = std::to_string(int(*info.rssi));
                }
            }
            else
            {
                ++sample_errors;
            }
        }
        else
        {
            ++sample_errors;
        }

        l3_radio_stat->batch_begin();
        for (size_t i = 0; i + 1 < k_l3_radio_stat.size(); ++i)
        {
            put(*l3_radio_stat, i, get(metrics, k_l3_radio_stat[i]));
        }
        put(*l3_radio_stat, k_l3_radio_stat.size() - 1, rssi);
        l3_radio_stat->batch_end();

        // The desired PHY (what l3 re-applies) and the radio's own state.
        l3_radio_cfg->batch_begin();
        if (radio.ok())
        {
            const auto st = r.state();
            const auto phy = r.phy();
            const auto dom = r.domain();
            l3_radio_cfg->column(0, st.ok() ? state_name(st.value) : "");
            if (phy.ok())
            {
                l3_radio_cfg->column(1, int(phy.value.channel));
                l3_radio_cfg->column(2, phy.value.modulation);
                l3_radio_cfg->column(3, int(phy.value.power_dbm));
                l3_radio_cfg->column(4, phy.value.cca ? (*phy.value.cca ? "1" : "0") : "");
            }
            if (dom.ok())
            {
                l3_radio_cfg->column(5, int(dom.value));
            }
        }
        for (size_t i = 6; i < k_l3_radio_cfg.size(); ++i)
        {
            put(*l3_radio_cfg, i, get(metrics, k_l3_radio_cfg[i]));
        }
        l3_radio_cfg->batch_end();

        if (!radio.ok())
        {
            return;
        }
        // The C6's own counters (tx_info / rx_info over its m-plane).
        const auto stats = r.stats(std::chrono::milliseconds(300));
        if (stats.ok())
        {
            const auto& t = stats.value.tx;
            const auto& x = stats.value.rx;
            c6_tx->batch_begin();
            c6_tx->column(0, t.ether_packets);
            c6_tx->column(1, t.air_packets);
            c6_tx->column(2, t.dropped_queue);
            c6_tx->column(3, t.dropped_wifi);
            c6_tx->column(4, t.dropped_invalid_frame);
            c6_tx->column(5, t.queue_size);
            c6_tx->column(6, t.in_flight);
            c6_tx->batch_end();
            c6_rx->batch_begin();
            c6_rx->column(0, x.air_packets);
            c6_rx->column(1, x.ether_packets);
            c6_rx->column(2, x.dropped_filter_mismatched);
            c6_rx->column(3, x.dropped_queue);
            c6_rx->column(4, x.dropped_send_failed);
            c6_rx->column(5, x.dropped_no_peer);
            c6_rx->column(6, x.queue_size);
            put(*c6_rx, 7, rssi);
            c6_rx->batch_end();
        }
        else
        {
            ++sample_errors;
        }
        if (have_info)
        {
            c6_cfg->batch_begin();
            c6_cfg->column(0, int(info.phy.channel));
            c6_cfg->column(1, int(info.phy.power_dbm));
            put(*c6_cfg, 2, token(info.text, "tx_power_applied"));
            c6_cfg->column(3, info.phy.modulation);
            c6_cfg->column(4, info.phy.cca ? (*info.phy.cca ? "1" : "0") : "");
            if (info.version)
            {
                const std::string v = "v" + std::to_string(info.version->x) + "." + std::to_string(info.version->y) +
                                      "." + std::to_string(info.version->z);
                c6_cfg->column(5, v);
            }
            c6_cfg->batch_end();
        }
    }

    void sample_upstreams(const std::vector<winject::Upstream>& ups, const metric_map& metrics)
    {
        for (const auto& up : ups)
        {
            const uint8_t id = up.id();
            upstream_logs& u = upstream_log(id);
            const auto rx = up.rx_stats();
            const auto tx = up.tx_stats();
            const auto spec = up.spec();
            if (!rx.ok() || !tx.ok() || !spec.ok())
            {
                ++sample_errors;
                continue;
            }
            const std::string base = "upstream_" + std::to_string(id) + "_";
            const auto& r = rx.value;
            const auto& t = tx.value;
            csv_logger& s = *u.stat;
            s.batch_begin();
            s.column(0, t.packets);
            s.column(1, t.bytes);
            s.column(2, t.fec_packets);
            s.column(3, t.fec_bytes);
            s.column(4, t.pending_packets);
            s.column(5, t.expired_packets);
            put(s, 6, get(metrics, base + "tx_queue_drops"));
            s.column(7, r.packets);
            s.column(8, r.bytes);
            s.column(9, r.air_gap);
            s.column(10, r.fec_recovered);
            s.column(11, r.fec_lost);
            s.column(12, r.fec_gap);
            s.column(13, r.push_drops);
            s.column(14, r.fec_given_up);
            s.column(15, r.fec_late);
            s.column(16, r.fec_drops);
            s.column(17, r.air_packets);
            s.column(18, r.air_bytes);
            put(s, 19, get(metrics, base + "rx_queue_evictions"));
            put(s, 20, get(metrics, base + "app_delivery_errors"));
            put(s, 21, get(metrics, base + "app_delivery_evictions"));
            s.column(22, csv_logger::fixed {int64_t(r.fec_spread_est_ms * 1000.0 + (r.fec_spread_est_ms < 0 ? -0.5 : 0.5)), 3});
            s.column(23, csv_logger::fixed {int64_t(r.fec_jitter_est_ms * 1000.0 + (r.fec_jitter_est_ms < 0 ? -0.5 : 0.5)), 3});
            s.batch_end();

            const auto& p = spec.value;
            csv_logger& c = *u.cfg;
            c.batch_begin();
            c.column(0, p.transport == winject::Transport::queue ? "queue" : "udp");
            put(c, 1, hex_byte(p.bus_tx));
            put(c, 2, hex_byte(p.bus_rx));
            c.column(3, p.fec.type == winject::FecType::rs_block ? "rs_block" : "none");
            c.column(4, p.fec.k);
            c.column(5, p.fec.n);
            c.column(6, int64_t(p.fec.spread.count()));
            c.column(7, int64_t(p.fec.timeout.count()));
            c.column(8, p.quanta);
            c.column(9, int64_t(p.tx_max_age.count()));
            c.column(10, p.tx_queue_capacity);
            c.column(11, p.rx_queue_capacity);
            c.batch_end();
        }
    }

    void sample_proxy()
    {
        winject_proxy_stats_t ps;
        sdio_link_host_stats_t ls;
        winject_proxy_get_stats(&ps);
        sdio_link_host_get_stats(&ls);
        size_t depth = 0, capacity = 0;
        if (cfg.radio_rx_queue)
        {
            cfg.radio_rx_queue(&depth, &capacity);
        }
        csv_logger& l = *proxy_stat;
        l.batch_begin();
        const uint64_t v[] = {ps.mplane_requests, ps.mplane_replies, ps.mplane_dropped, ps.dplane_down,
                              ps.dplane_down_dropped, ps.dplane_up, ps.dplane_up_no_peer, ps.dplane_up_failed,
                              ps.dplane_up_evicted, ls.rx_msgs, ls.rx_reads, ls.rx_bad, ls.rx_errors, ls.tx_msgs,
                              ls.tx_errors, ls.tx_credit_waits, ls.link_downs, ls.link_ups, depth, capacity};
        for (size_t i = 0; i < sizeof(v) / sizeof(v[0]); ++i)
        {
            l.column(i, v[i]);
        }
        l.batch_end();
    }

    void sample_sys()
    {
        const std::string line = cpu.line();
        const int idle0 = idle_tenths(line, 0);
        const int idle1 = idle_tenths(line, 1);
        csv_logger& l = *sys_stat;
        l.batch_begin();
        // Busy share in tenths of a percent: 100 - idle. The first window
        // (since boot) and a window that could not be measured give empty cells.
        if (idle0 >= 0 && idle1 >= 0)
        {
            l.column(0, csv_logger::fixed {1000 - (idle0 + idle1) / 2, 1});
            l.column(1, csv_logger::fixed {1000 - idle0, 1});
            l.column(2, csv_logger::fixed {1000 - idle1, 1});
        }
        l.column(3, heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        l.column(4, heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
        l.column(5, heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        l.column(6, heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        l.column(7, heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM));
        l.column(8, heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
        l.column(9, uint64_t(esp_timer_get_time() / 1000000));
        l.batch_end();
    }

    void sample_logger_stat()
    {
        uint64_t rows = 0, dropped = 0, oversize = 0, unfinished = 0, bad = 0, connects = 0;
        bool ready = true;
        for (const auto& l : loggers)
        {
            if (l.get() == logger_stat)
            {
                continue;
            }
            const auto s = l->stats();
            rows += s.rows;
            dropped += s.dropped_lines;
            oversize += s.oversize_lines;
            unfinished += s.unfinished_batches;
            bad += s.bad_columns;
            connects += s.connects;
            ready = ready && s.peer_ready;
        }
        csv_logger& l = *logger_stat;
        l.batch_begin();
        l.column(0, loggers.size());
        l.column(1, rows);
        l.column(2, dropped);
        l.column(3, oversize);
        l.column(4, unfinished);
        l.column(5, bad);
        l.column(6, sample_errors);
        l.column(7, ready);
        l.column(8, connects);
        l.column(9, ticks);
        l.column(10, tick_us);
        l.column(11, tick_us_max);
        l.batch_end();
    }

    void tick(const winject::L3& l3)
    {
        const int64_t t0 = esp_timer_get_time();
        const auto ups = l3.upstreams().list();
        std::vector<winject::Upstream> list;
        if (ups.ok())
        {
            list = ups.value;
        }
        else
        {
            ++sample_errors;
        }
        bool metrics_ok = false;
        const metric_map metrics = read_metrics(l3, list, &metrics_ok);
        if (!metrics_ok)
        {
            ++sample_errors;
        }
        sample_radio(l3, metrics);
        sample_upstreams(list, metrics);
        sample_proxy();
        sample_sys();
        for (auto& fn : samplers)
        {
            fn();
        }
        ++ticks;
        sample_logger_stat();
        csv_logger::maintain();
        tick_us = esp_timer_get_time() - t0;
        tick_us_max = std::max(tick_us_max, tick_us);
    }

    void run(const winject::L3& l3)
    {
        // The first tick right away (the peer may be waiting), then every period.
        int64_t next = esp_timer_get_time();
        while (l3.running())
        {
            tick(l3);
            next += cfg.period.count() * 1000;
            const int64_t wait = next - esp_timer_get_time();
            if (wait > 0)
            {
                std::this_thread::sleep_for(std::chrono::microseconds(wait));
            }
            else
            {
                next = esp_timer_get_time();  // fell behind: do not burst
            }
        }
    }
};

service::service() : impl_(std::make_unique<impl>()) {}
service::~service() = default;

void service::configure(config cfg)
{
    impl_->cfg = std::move(cfg);
    impl_->configured = true;
    impl_->create_common();
}

csv_logger& service::add_logger(const std::string& name, std::vector<std::string> header, csv_logger::mode_t mode)
{
    return impl_->make(name, std::move(header), mode);
}

void service::add_sampler(std::function<void()> fn)
{
    impl_->samplers.push_back(std::move(fn));
}

bool service::start(const winject::L3& l3)
{
    if (!impl_->configured)
    {
        return false;
    }
    // Called on l3's thread: keep its pthread config for the threads it starts.
    esp_pthread_cfg_t prev {};
    const bool had_prev = esp_pthread_get_cfg(&prev) == ESP_OK;
    esp_pthread_cfg_t c = esp_pthread_get_default_config();
    c.thread_name = "stats";
    c.stack_size = impl_->cfg.stack_bytes;
    c.prio = impl_->cfg.priority;
    c.pin_to_core = impl_->cfg.core;
    c.inherit_cfg = false;
    c.stack_alloc_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    esp_pthread_set_cfg(&c);
    impl* p = impl_.get();
    std::thread([p, l3] { p->run(l3); }).detach();
    if (had_prev)
    {
        esp_pthread_set_cfg(&prev);
    }
    else
    {
        const esp_pthread_cfg_t def = esp_pthread_get_default_config();
        esp_pthread_set_cfg(&def);
    }
    return true;
}

}  // namespace stats_service
