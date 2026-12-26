// Rover remote on the Waveshare ESP32-P4-WIFI6-DEV-KIT: Ethernet (IP101,
// DHCP), the winject SDIO proxy (C6 radio, m-plane on UDP 22), winject-l3
// with its config on SPIFFS, and vstreamer live TX (MIPI-CSI camera ->
// hardware H.264 -> RTP -> stream_sender).
//
// The data paths stay in process, on bfc queues registered here and woken by
// one shared cv_reactor (k_dp_reactor):
//   winject-l3 --wifi_tx--> proxy -> SDIO -> C6     (radio.dplane_tx)
//   winject-l3 <--wifi_rx-- proxy <- SDIO <- C6     (radio.dplane_rx)
//   vstreamer --video_tx--> winject-l3 upstream 1   (upstream-1.rx)
//   vstreamer <--video_rx-- winject-l3 upstream 1   (upstream-1.tx)
// Upstream 0 is clock sync (krono SynchClient, UDP console 5110), 2 the
// bandwidth tester (app_bwtest, UDP console 5100) and 3 rover_sample (RC car:
// RC in, telemetry out, MSP v2; UDP console 5120). Upstreams 7 and 8 are the
// tester's and the clock-sync client's m-planes, served directly on their
// queues (request in, reply out; no socket). The applets' queues are named,
// registered here (L3's side on rover_dp) and run as applets on one shared
// reactor, "apps" (see start_applets). Upstream 10 is the system applet's
// m-plane (get sys cpu / heap / stack / ...; UDP console 5130). The radio m-plane
// stays on UDP loopback. App and C6 updates go over the SDIO proxy's udp_ota
// (UDP 3232), on Ethernet or over the air through upstream 9 (a static UDP
// upstream to 127.0.0.1:3232).

#include <inttypes.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "lwip/sockets.h"

#include <atomic>
#include <chrono>
#include <memory>
#include <future>
#include <string>
#include <thread>
#include <vector>

#include <bfc/cv_reactor.hpp>
#include <bfc/event_queue.hpp>
#include <bfc/shared_sized_buffer.hpp>

#include "WinjectL3.h"
#include "winject_fec/rs_kernel.hpp"
#include "winject_l3/Console.h"
#include "synch/SynchGpio.h"
#include "core/thread_spawn.hpp"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_eth.h"
#include "esp_idf_version.h"
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#include "esp_eth_phy_ip101.h"
#endif
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_heap_caps.h"
#include "esp_pthread.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"
#include "hal/wdt_hal.h"
#include "riscv/rv_utils.h"
#include "esp_spiffs.h"
#include "esp_timer.h"
#include "applets.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "board_pins.hpp"
#include "sd_card.hpp"
#include "rover_sample/rover_sample.hpp"
#include "stats_service/stats_service.hpp"
#include "sys_applet/applet.hpp"
#include "udpfs_idf/service.hpp"
#include "vstreamer_idf/live_tx.hpp"
#include "winject_proxy.h"

namespace
{

const char* TAG = "rover";

constexpr int k_eth_phy_addr = 1;
constexpr int k_eth_phy_reset_gpio = 51;
constexpr const char* k_config_path = "/winject/winject.conf";
constexpr size_t k_l3_stack_bytes = 16 * 1024;
/* Core for the winject-l3 thread; see start_l3(). */
constexpr int k_l3_cpu = 1;

/* The L3 upstream reactor handles queues and sockets on a PSRAM stack.
 * The L3 main thread reads its config from flash on an internal stack. */
constexpr size_t k_l3_child_stack_bytes = 6 * 1024;
constexpr int k_l3_child_prio = 12;

/* Thread policy. Stacks go to PSRAM unless a thread writes flash (a PSRAM
 * stack is unusable while the cache is off) or is timing-critical: internal
 * RAM is what live TX runs short of (~10-20 KB left once the 1080p encoder
 * holds its reference frame). */
/* Configure an unpinned pthread with a PSRAM stack. */
esp_pthread_cfg_t psram_thread_cfg(const char* name, size_t stack, int prio, bool inherit = false)
{
    esp_pthread_cfg_t cfg = esp_pthread_get_default_config();
    cfg.thread_name = name;
    cfg.stack_size = stack;
    cfg.prio = prio;
    cfg.inherit_cfg = inherit;
    cfg.stack_alloc_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    return cfg;
}

/* esp_pthread_set_cfg() applies to every thread the calling thread creates
 * next. Sets cfg for this scope, then restores the previous config, or the
 * default when there was none, so it cannot leak into the caller's later
 * threads. */
class scoped_pthread_cfg
{
public:
    explicit scoped_pthread_cfg(const esp_pthread_cfg_t& cfg)
        : had_prev(esp_pthread_get_cfg(&prev) == ESP_OK)
    {
        esp_pthread_set_cfg(&cfg);
    }
    ~scoped_pthread_cfg()
    {
        const esp_pthread_cfg_t restore = had_prev ? prev : esp_pthread_get_default_config();
        esp_pthread_set_cfg(&restore);
    }
    scoped_pthread_cfg(const scoped_pthread_cfg&) = delete;
    scoped_pthread_cfg& operator=(const scoped_pthread_cfg&) = delete;

private:
    esp_pthread_cfg_t prev {};
    bool had_prev;
};

/* Registry names; config/winject.conf names the same ones. */
constexpr const char* k_dp_reactor = "rover_dp";
constexpr const char* k_wifi_tx = "wifi_tx";
constexpr const char* k_wifi_rx = "wifi_rx";
constexpr const char* k_video_tx = "video_tx";
constexpr const char* k_video_rx = "video_rx";

/* Capacities in datagrams; a full queue drops its oldest. The radio queues
 * carry every MPDU (~600/s at 6 Mbit/s of 1.4 kB frames). video_tx takes the
 * sender's FEC-spread releases, video_rx only the GS's link reports. */
constexpr size_t k_wifi_queue_capacity = 256;
constexpr size_t k_video_tx_capacity = 256;
constexpr size_t k_video_rx_capacity = 16;

/* Runs winject-l3's radio RX demux and upstream 1 (video), and wakes the proxy's
 * d-plane task (which does the blocking SDIO writes). Pinned to core 1: left
 * unpinned it is woken by vs_send (core 1, same priority) and so preempts
 * vs_isp_tx (core 0, priority 13) instead of taking core 1's idle time, and
 * core 0 ran out of time above ~8 Mbit/s. */
constexpr vstreamer::thread_opts k_dp_reactor_thread {"rover_dp", 8 * 1024, 1, 14};

/* Video into winject-l3's upstream 1 (config/winject.conf: QUEUE_FORWARDING with
 * FEC 6/8, 4 ms spread; the GS delivers it to its receiver). vstreamer has no FEC
 * of its own: each RTP packet goes out once, with a 3-byte sequence header, and l3
 * protects it on the air. Datagrams must stay within l3's 1438-byte FEC limit,
 * which the payloader's 1400-byte mtu (live TX default) keeps them under. Bitrate
 * (src bitrate, kbit/s) can be changed at run time on the vstreamer m-plane (UDP
 * 5090), where `set tx pause 1` / `0` also pauses and resumes live TX; FEC is set
 * on the l3 console (`uu id=1 k= n= fec_spread=`). */
constexpr int k_video_mplane_port = 5090;

/* The applets' upstreams (config/winject.conf): QUEUE_FORWARDING on named
 * queues (`rx` = <name>_tx, the app's send side; `tx` = <name>_rx), L3's side
 * on reactor rover_dp. main.cpp registers them before winject-l3 starts; the
 * applets find them by name and are woken when L3 pushes.
 *   0 clock sync (krono client)        synch_tx / synch_rx
 *   2 bandwidth tester                 bwtest_tx / bwtest_rx
 *   3 rover_sample RC / telemetry      rc_tx / rc_rx
 *   7 tester m-plane                   bwtest_mp_tx / bwtest_mp_rx
 *   8 clock-sync m-plane               synch_mp_tx / synch_mp_rx
 *  10 system m-plane (sys_applet)      sys_mp_tx / sys_mp_rx
 *  11 remote files (udpfs)             udpfs_tx / udpfs_rx
 *  12 csv log lines (stats_service)    csv_tx / csv_rx (rover -> ground only)
 * 7 and 8 serve the same commands as the UDP consoles; the ground is a
 * udp_server on 5102 / 5112 (replies to the last sender, one operator at a
 * time). */
struct app_upstream
{
    applets::upstream_names names;
    size_t capacity;
};
const app_upstream k_synch_up {{"synch_tx", "synch_rx"}, 16};
const app_upstream k_bwtest_up {{"bwtest_tx", "bwtest_rx"}, 256};
const app_upstream k_rc_up {{"rc_tx", "rc_rx"}, 16};
const app_upstream k_bwtest_mplane_up {{"bwtest_mp_tx", "bwtest_mp_rx"}, 16};
const app_upstream k_synch_mplane_up {{"synch_mp_tx", "synch_mp_rx"}, 16};
const app_upstream k_sys_mplane_up {{"sys_mp_tx", "sys_mp_rx"}, 16};
/* A client keeps a window of requests in flight (8 by default) and resends;
 * room for several windows while a card write holds the udpfs thread. */
const app_upstream k_udpfs_up {{"udpfs_tx", "udpfs_rx"}, 64};
/* The stats service's csv-logger lines, one datagram each: a 2 s tick pushes up
 * to ~16 lines at once (about 64 with headers and snapshots), and l3 drains them
 * onto the air. Nothing arrives from the ground on this upstream. */
const app_upstream k_csv_up {{"csv_tx", "csv_rx"}, 128};

constexpr const char* k_bwtest_console = "0.0.0.0:5100";

/* The clock-sync client: the ground P4 is the server and its clock the
 * reference. Interrupt mode pulses GPIO20 (header pin 13, GND on pin 14),
 * open drain, active low, to the ground's GPIO20 (JP1 pin 17). */
constexpr const char* k_synch_console = "0.0.0.0:5110";
constexpr int k_synch_pulse_gpio = 20;

/* The system applet (get sys cpu / heap / stack / uptime / reset / version): UDP console
 * 5130; its m-plane is upstream 10 (over the air: ground UDP 5132). */
constexpr const char* k_sys_console = "0.0.0.0:5130";

/* udpfs (FlyingComputer2/udpfs): remote file access as root on every mounted
 * filesystem (/sdcard, /winject), over upstream 11 (from the ground: UDP 2440)
 * and on UDP 2440 here (Ethernet). Its own reactor and thread, on an internal
 * stack since /winject is SPIFFS (flash access turns the cache off). */
constexpr const char* k_udpfs_udp = "0.0.0.0:2440";

/* rover_sample: its sensors share the board I2C with the camera SCCB and the
 * codec: GPIO7 SDA / GPIO8 SCL (header pins 3 / 5, ESP_I2C_SDA / _SCL), board
 * pull-ups 2.2 k. This file creates the bus before video starts; the camera
 * source then uses it instead of creating (and on teardown deleting) its own. */
/* udp_ota (in the SDIO proxy): the proxy's tools/udp_ota.py <rover IP>:3232
 * on Ethernet; over the air the ground's UDP 2430 reaches it through upstream
 * 9 (config/winject.conf). It updates this app and the C6, and serves the
 * config partition's files. */
constexpr const char* k_ota_fs_dir = "/winject";
constexpr const char* k_rover_sample_console = "0.0.0.0:5120";
constexpr i2c_port_num_t k_board_i2c_port = I2C_NUM_0;
constexpr int k_board_i2c_sda = 7;
constexpr int k_board_i2c_scl = 8;

using dp_queue = bfc::reactive_circular_lossy_queue<bfc::shared_sized_buffer>;
using dp_queue_registry = bfc::cv_reactor_circular_lossy_queue_registry<bfc::shared_sized_buffer>;

bool register_queue(const char* name, size_t capacity)
{
    auto q = std::make_shared<dp_queue>();
    q->set_capacity(capacity);
    if (!dp_queue_registry::get_instance().add(name, q))
    {
        ESP_LOGE(TAG, "queue %s: already registered", name);
        return false;
    }
    return true;
}

bool register_app_upstream(const app_upstream& u)
{
    return register_queue(u.names.to_l3.c_str(), u.capacity) && register_queue(u.names.from_l3.c_str(), u.capacity);
}

/* Registers the d-plane queues and reactor and runs the reactor, before the
 * proxy, winject-l3 and vstreamer bind them. All of it lives as long as the
 * program; nothing is unregistered. */
bool start_dplane_queues()
{
    auto cv = std::make_shared<bfc::cv_reactor<>>();
    if (!bfc::cv_reactor_registry::get_instance().add(k_dp_reactor, cv) ||
        !register_queue(k_wifi_tx, k_wifi_queue_capacity) ||
        !register_queue(k_wifi_rx, k_wifi_queue_capacity) ||
        !register_queue(k_video_tx, k_video_tx_capacity) ||
        !register_queue(k_video_rx, k_video_rx_capacity) ||
        !register_app_upstream(k_synch_up) || !register_app_upstream(k_bwtest_up) ||
        !register_app_upstream(k_rc_up) || !register_app_upstream(k_bwtest_mplane_up) ||
        !register_app_upstream(k_synch_mplane_up) || !register_app_upstream(k_sys_mplane_up) ||
        !register_app_upstream(k_udpfs_up) || !register_queue(k_csv_up.names.to_l3.c_str(), 128) ||
        !register_queue(k_csv_up.names.from_l3.c_str(), 4))
    {
        return false;
    }
    /* l3's FEC (upstream 1) encodes on this reactor: check the PIE kernel against the table
     * path there first (its first use may bind the task to its core). A mismatch turns PIE
     * off for good. */
    cv->wake_up(
        []
        {
            for (int rows : {1, 2, 10})
            {
                int64_t   fast_us = 0, table_us = 0;
                const int bad = winject::fec::rs_encode_selftest(
                    21, rows, 1403, 2, [] { return int64_t(esp_timer_get_time()); }, &fast_us,
                    &table_us);
                printf("ROVER_RS_SELFTEST rows=%d mismatches=%d backend=%s fast_us=%lld "
                       "table_us=%lld\n",
                       rows, bad, winject::fec::rs_encode_scalar_impl(), (long long)fast_us,
                       (long long)table_us);
            }
        });
    vstreamer::spawn_thread(k_dp_reactor_thread, [cv] { cv->run(); }).detach();
    return true;
}

void on_got_ip(void*, esp_event_base_t, int32_t, void* data)
{
    const auto* ev = static_cast<const ip_event_got_ip_t*>(data);
    printf("ROVER_IP ip=" IPSTR "\n", IP2STR(&ev->ip_info.ip));
    fflush(stdout);
}

void on_eth(void*, esp_event_base_t, int32_t id, void*)
{
    if (id == ETHERNET_EVENT_CONNECTED)
    {
        ESP_LOGI(TAG, "Ethernet link up");
    }
    else if (id == ETHERNET_EVENT_DISCONNECTED)
    {
        ESP_LOGW(TAG, "Ethernet link down");
    }
}

esp_err_t start_ethernet()
{
    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t* netif = esp_netif_new(&netif_cfg);
    esp_netif_set_hostname(netif, "rover-remote");

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t emac_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr = k_eth_phy_addr;
    phy_cfg.reset_gpio_num = k_eth_phy_reset_gpio;
    esp_eth_mac_t* mac = esp_eth_mac_new_esp32(&emac_cfg, &mac_cfg);
    esp_eth_phy_t* phy = esp_eth_phy_new_ip101(&phy_cfg);
    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t eth = nullptr;
    esp_err_t err = esp_eth_driver_install(&eth_cfg, &eth);
    if (err != ESP_OK)
    {
        return err;
    }
    esp_netif_attach(netif, esp_eth_new_netif_glue(eth));
    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, on_eth, nullptr);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, on_got_ip, nullptr);
    return esp_eth_start(eth);
}

esp_err_t mount_config()
{
    esp_vfs_spiffs_conf_t conf = {};
    conf.base_path = "/winject";
    conf.partition_label = "storage";
    conf.max_files = 4;
    conf.format_if_mount_failed = false;
    return esp_vfs_spiffs_register(&conf);
}

/* Live TX pause (live_tx_config::pause): set over the vstreamer m-plane
 * (`set tx pause 1|0`, UDP 5090). Owned here so it survives a live TX
 * restart. */
std::atomic<bool> g_video_pause {false};

/* Local recording of the coded video to the TF card (live_tx_config::record):
 * `set rec on 1|0` on the vstreamer m-plane (from the ground, UDP 5092). Off at
 * boot; owned here like the pause. */
std::atomic<bool> g_video_record {false};

/* udp_ota's on_ota_active. Video pauses while an image comes in (it would
 * take most of the airtime) or the C6 is written (its radio stalls on every
 * flash write), and goes back to what it was afterwards. */
void on_ota_active(bool active, void*)
{
    static bool paused_before = false;
    if (active)
    {
        paused_before = g_video_pause.exchange(true);
    }
    else
    {
        g_video_pause.store(paused_before);
    }
}

/* The firmware's IO reactor, a bfc::default_reactor<> registered as "apps" in
 * bfc::default_reactor_registry: the applets attach to it by name, and
 * winject-l3 runs its reactor (radio m-plane, TX timers, UDP upstreams) and its
 * UDP console on it (L3::Reactors). Socket, queue and timer callbacks only (no
 * flash), so a PSRAM stack, 16 KB as l3's own reactor thread had; priority 12,
 * as l3's console and upstream threads had. Threads its callbacks create set
 * their own settings. */
constexpr const char* k_apps_reactor = "apps";
std::shared_ptr<bfc::default_reactor<>> g_apps;

void create_apps_reactor()
{
    g_apps = std::make_shared<bfc::default_reactor<>>();
    if (!bfc::default_reactor_registry::get_instance().add(k_apps_reactor, g_apps))
    {
        printf("ROVER_APPS_REACTOR_FAILED\n");
    }
}

/* After the applets registered their callbacks (registration is not
 * thread-safe), for the life of the program. Pinned to core 1: left unpinned,
 * the RISC-V port pins a task to the core it is on when it first uses the FPU
 * (rover_sample's callbacks do), and on core 0 vs_isp_tx (priority 13, ~95%
 * at 6 Mbit/s) starved it: the consoles went silent and RC telemetry stopped
 * (as winject-l3's thread, see start_l3). */
void run_apps_reactor()
{
    esp_pthread_cfg_t cfg = psram_thread_cfg("apps", k_l3_stack_bytes, k_l3_child_prio);
    cfg.pin_to_core = 1;
    const scoped_pthread_cfg scope(cfg);
    std::thread([r = g_apps] { r->run(); }).detach();
}

/* Configures and starts the applets on the app reactor and their named
 * upstream queues, before winject-l3 starts (it binds the same queues). They
 * live for the program. */
// rover_sample, for the radio RSSI poll (set before winject-l3 starts).
std::atomic<rover_sample::Applet*> g_car {nullptr};

/* Receive side of the ground -> rover air link, summed over all upstreams:
 * air bytes and frames (FEC wire on FEC upstreams) and frames missing from
 * the upstream sequences. False when l3 cannot list its upstreams. */
bool sum_link_rx(const winject::L3& l3, uint64_t* bytes, uint64_t* packets, uint64_t* lost)
{
    auto ups = l3.upstreams().list();
    if (!ups.ok())
    {
        return false;
    }
    *bytes = *packets = *lost = 0;
    for (const auto& up : ups.value)
    {
        const auto s = up.rx_stats();
        if (!s.ok())
        {
            continue;
        }
        /* Every slot from the air, plain and FEC, before recovery. */
        *bytes += s.value.air_bytes;
        *packets += s.value.air_packets;
        *lost += s.value.air_gap;
    }
    return true;
}

/* RSSI of the ground's frames at our C6 (radio_info `radio_rx rssi`) and the
 * link's receive counters, for rover_sample's telemetry (CRSF uplink RSSI and
 * the phone's GNDTX OSD line). Polls at 2 Hz with the blocking form, so it
 * runs on a thread of its own, never on l3's. */
void start_rssi_poll(const winject::L3& l3)
{
    // Called on l3's thread: keep its pthread config for the threads it starts.
    scoped_pthread_cfg scoped(psram_thread_cfg("rssi_poll", 4 * 1024, 3));
    std::thread(
        [l3]
        {
            while (l3.running())
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                rover_sample::Applet* car = g_car.load();
                if (!car)
                {
                    continue;
                }
                uint64_t bytes, packets, lost;
                if (sum_link_rx(l3, &bytes, &packets, &lost))
                {
                    car->set_link_rx(bytes, packets, lost);
                }
                auto radio = l3.radios().get();
                if (!radio.ok())
                {
                    continue;
                }
                const auto info = radio.value.info(std::chrono::milliseconds(300));
                if (info.ok() && info.value.rssi)
                {
                    car->set_link_rssi(*info.value.rssi);
                }
            }
        })
        .detach();
}

/* One line to this board's vstreamer m-plane (UDP 5090), for the RC switches
 * (CH9 photo, CH11 record). vstreamer handles the datagram on the shared apps
 * reactor after the caller returns; its reply goes nowhere. */
void send_video_command(const char* command)
{
    sockaddr_in dst = {};
    dst.sin_family = AF_INET;
    dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    dst.sin_port = htons(k_video_mplane_port);
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0 || sendto(fd, command, strlen(command), MSG_DONTWAIT,
                         reinterpret_cast<const sockaddr*>(&dst), sizeof(dst)) < 0)
    {
        ESP_LOGW(TAG, "could not send \"%s\" to vstreamer", command);
    }
    if (fd >= 0)
    {
        close(fd);
    }
}

void start_applets()
{
    static applets::BwtestApplet bwtest;
    applets::bwtest_config bw;
    bw.reactor = k_apps_reactor;
    bw.data = k_bwtest_up.names;
    /* test_send's sender: low priority so video wins. */
    bw.sender = psram_thread_cfg("bwtest", 6 * 1024, 5);
    bw.mplane = k_bwtest_mplane_up.names;
    bw.console = k_bwtest_console;
    if (!bwtest.configure(bw) || !bwtest.start())
    {
        printf("ROVER_BWTEST_EXIT rc=1\n");
    }

    /* rtt mode at first (`mode interrupt` on its console switches). */
    static applets::SynchClientApplet synch;
    applets::synch_client_config sc;
    sc.reactor = k_apps_reactor;
    sc.data = k_synch_up.names;
    /* Priority 12 so its timestamps are taken on time; it sleeps between 1 ms
     * polls, so it costs video little. */
    sc.worker = psram_thread_cfg("synch", 6 * 1024, 12);
    sc.mplane = k_synch_mplane_up.names;
    sc.console = k_synch_console;
    sc.options.pulse = krono::make_gpio_pulse(k_synch_pulse_gpio);
    if (!synch.configure(sc) || !synch.start())
    {
        printf("ROVER_SYNCH_EXIT rc=1\n");
    }

    /* The system queries (sys-applet-esp32p4): console 5130 and m-plane
     * upstream 10, both on the app reactor; no task of its own. */
    static sys_applet::Applet sys;
    sys_applet::config sy;
    sy.mplane_to_l3 = k_sys_mplane_up.names.to_l3;
    sy.mplane_from_l3 = k_sys_mplane_up.names.from_l3;
    sy.reactor = k_apps_reactor;
    sy.console = k_sys_console;
    /* `get sys sd`: TF card state (rover_sd::mount ran before the applets). */
    sys.add_query("sd", [] { return rover_sd::status_line(); });

    /* Started here, early: its internal-RAM stack is taken before video
     * fragments internal RAM. Priority 5 on core 1: below the applets (10),
     * L3 and video; a busy transfer only waits for them. */
    static udpfs_idf::service files;
    udpfs_idf::config fc;
    fc.to_l3 = k_udpfs_up.names.to_l3;
    fc.from_l3 = k_udpfs_up.names.from_l3;
    fc.udp = k_udpfs_udp;
    fc.core = 1;
    fc.prio = 5;
    if (!files.start(fc))
    {
        printf("ROVER_UDPFS_EXIT rc=1\n");
    }
    sys.add_query("udpfs", [] { return files.stats_line(); });

    /* `set sys sd_format erase`: formats the TF card FAT32 in place, losing
     * everything on it (`get sys sd_format` / `get sys sd` follow it). Refused
     * while a recording runs or udpfs has files open; the word "erase" is
     * the confirmation. */
    sys.add_query("sd_format", [] { return rover_sd::format_line(); });
    /* `set sys sd_test run`: the 1 MB write / read-back test (in /sdcard/sys);
     * a boot writes nothing to the card. Results in `get sys sd`. */
    sys.add_control("sd_test", [](const std::string& v) {
        return v == "run" ? rover_sd::run_test() : -EINVAL;
    });
    sys.add_control("sd_format", [](const std::string& v) {
        if (v != "erase")
        {
            return -EINVAL;
        }
        if (g_video_record.load() || files.open_handles() > 0)
        {
            return -EBUSY;
        }
        return rover_sd::format_card();
    });
    if (!sys.configure(sy) || !sys.start())
    {
        printf("ROVER_SYS_EXIT rc=1\n");
    }

    /* Its 250 Hz control task (core 1, priority 16, one 14-byte I2C read per
     * cycle) is its own; its RC link and console (UDP 5120) are on the app
     * reactor. Needs the board I2C bus. */
    static rover_sample::Applet car;
    g_car = &car;
    rover_sample::config rs;
    rs.reactor = k_apps_reactor;
    rs.link_to_l3 = k_rc_up.names.to_l3;
    rs.link_from_l3 = k_rc_up.names.from_l3;
    rs.console = k_rover_sample_console;
    rs.request_photo = [] { send_video_command("set photo take 1"); };
    rs.request_record = [](bool on) { send_video_command(on ? "set rec on 1" : "set rec on 0"); };
    rs.pin = rover_board::actuator_pins();
    rs.pin.i2c_port = k_board_i2c_port;
    if (!car.configure(rs) || !car.start())
    {
        printf("ROVER_SAMPLE_EXIT rc=1\n");
    }
    fflush(stdout);
}

/* The board I2C (camera SCCB, ES8311, rover_sample's GY-521 / GY-271). Kept
 * for the life of the program. */
esp_err_t start_board_i2c()
{
    i2c_master_bus_config_t cfg = {};
    cfg.i2c_port = k_board_i2c_port;
    cfg.sda_io_num = static_cast<gpio_num_t>(k_board_i2c_sda);
    cfg.scl_io_num = static_cast<gpio_num_t>(k_board_i2c_scl);
    cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    i2c_master_bus_handle_t bus = nullptr;
    esp_err_t err = i2c_new_master_bus(&cfg, &bus);
    if (err != ESP_OK)
    {
        return err;
    }
    /* A reset during a sensor read (rover_sample reads the IMU at 250 Hz) can
     * leave the slave holding SDA low; the driver clears the bus only once it
     * has seen it busy, so the camera's sensor probe failed. Clock it free
     * (9 SCL pulses and a STOP) before anyone uses the bus. */
    return i2c_master_bus_reset(bus);
}

/* csv-logger streams (components/stats_service): every 2 s one low-priority thread
 * reads l3, the C6, the proxy and the system and sends one datagram per line into
 * l3's upstream 12 (queue csv_tx); the ground forwards them to the phone. Nothing is
 * stored here. The queue is lossy (the oldest line goes when it is full), so send
 * never blocks, and the rover cannot know whether the phone is listening. */
stats_service::service g_stats;

void start_stats(const winject::L3& l3)
{
    auto to_l3 = dp_queue_registry::get_instance().get(k_csv_up.names.to_l3);
    auto wifi_rx = dp_queue_registry::get_instance().get(k_wifi_rx);
    if (!to_l3)
    {
        printf("ROVER_STATS no queue %s\n", k_csv_up.names.to_l3.c_str());
        return;
    }
    stats_service::config cfg;
    cfg.device = "rov";
    /* l3's FEC limit (1438); the phone's USB channel allows 1445. */
    cfg.mtu = 1438;
    cfg.send = [to_l3](const uint8_t* data, size_t len)
    {
        if (len == 0 || len > 1438)
        {
            return false;
        }
        to_l3->push(bfc::shared_sized_buffer::copy_from(data, len));
        return true;
    };
    cfg.radio_rx_queue = [wifi_rx](size_t* depth, size_t* capacity)
    {
        if (wifi_rx)
        {
            *depth = wifi_rx->size();
            *capacity = wifi_rx->capacity();
        }
    };
    g_stats.configure(std::move(cfg));
    if (!g_stats.start(l3))
    {
        printf("ROVER_STATS_FAILED\n");
    }
}

void* run_l3(void*)
{
    /* For the threads winject-l3 starts; the upstream callbacks below set
     * their own for their threads and restore this one. */
    const esp_pthread_cfg_t child =
        psram_thread_cfg("l3_up", k_l3_child_stack_bytes, k_l3_child_prio, true);
    esp_pthread_set_cfg(&child);
    winject::Config cfg;
    std::string err;
    if (!cfg.load(k_config_path, &err))
    {
        printf("ROVER_L3_CONFIG_FAILED %s\n", err.c_str());
        fflush(stdout);
        return nullptr;
    }
    // l3's UDP console, on the app reactor like l3 itself.
    winject::l3::console::Service console;
    auto started = [&](const winject::L3& l3)
    {
        start_rssi_poll(l3);
        start_stats(l3);
        if (!cfg.console_in.empty())
        {
            const winject::Status s =
                console.start(l3, cfg.console_in, k_apps_reactor);
            if (!s.ok())
            {
                printf("L3_CONSOLE_FAILED %s\n", s.error.c_str());
            }
        }
    };
    /* No threads of l3's own: its reactor runs on the app reactor (core 1, see
     * run_apps_reactor) and its upstream data path on the d-plane reactor
     * (rover_dp, core 1), next to the queues it serves. */
    const int rc = winject::L3::run(cfg, started, {},
                                    winject::L3::Reactors {k_apps_reactor, k_dp_reactor});
    console.stop();
    printf("ROVER_L3_EXIT rc=%d\n", rc);
    fflush(stdout);
    return nullptr;
}

/* winject-l3's console, UDP upstreams and timers run on this thread, at the
 * default pthread priority (5). It must be pinned to core 1: left unpinned,
 * the RISC-V port pins it to whichever core it is on the first time it uses
 * the FPU, which was core 0, where vs_isp_tx (priority 13) takes ~95% at
 * 6 Mbit/s. With video running the console and the m-plane upstreams 4-6 then
 * went seconds without an answer while core 1 sat ~58% idle. */
void start_l3()
{
    esp_pthread_cfg_t cfg = esp_pthread_get_default_config();
    cfg.pin_to_core = k_l3_cpu;
    const scoped_pthread_cfg scope(cfg);
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, k_l3_stack_bytes);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_t t;
    const int err = pthread_create(&t, &attr, run_l3, nullptr);
    pthread_attr_destroy(&attr);
    if (err != 0)
    {
        ESP_LOGE(TAG, "winject-l3 thread: %d", err);
    }
}

/* Free heap in bytes: internal RAM is what live TX runs short of (its
 * threads' stacks and the 1080p encoder's reference frame). */
void print_heap(const char* when)
{
    printf("ROVER_HEAP %s internal=%u internal_largest=%u psram=%u\n", when,
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    fflush(stdout);
}

void print_stats()
{
    winject_proxy_stats_t ps;
    sdio_link_host_stats_t ls;
    winject_proxy_get_stats(&ps);
    sdio_link_host_get_stats(&ls);
    printf("ROVER_PROXY_STATS mreq=%" PRIu32 " mrep=%" PRIu32 " mdrop=%" PRIu32
           " ddown=%" PRIu32 " ddown_drop=%" PRIu32 " dup=%" PRIu32 " dup_nopeer=%" PRIu32
           " dup_fail=%" PRIu32 " dup_evict=%" PRIu32 " link_rx_bad=%" PRIu32
           " link_rx_err=%" PRIu32 " link_tx_err=%" PRIu32 " link_downs=%" PRIu32
           " link_ups=%" PRIu32 "\n",
           ps.mplane_requests, ps.mplane_replies, ps.mplane_dropped, ps.dplane_down,
           ps.dplane_down_dropped, ps.dplane_up, ps.dplane_up_no_peer, ps.dplane_up_failed,
           ps.dplane_up_evicted, ls.rx_bad, ls.rx_errors, ls.tx_errors, ls.link_downs,
           ls.link_ups);
    fflush(stdout);
}

vstreamer::idf::live_tx_config video_config()
{
    vstreamer::idf::live_tx_config cfg;
    cfg.queue_tx = k_video_tx;
    cfg.queue_rx = k_video_rx;
    cfg.queue_reactor = k_dp_reactor;
    cfg.mplane_port = k_video_mplane_port;
    /* On the app reactor (core 1), not a vs_mplane thread of its own. */
    cfg.mplane_reactor = k_apps_reactor;
    cfg.src = {{"buffers", "3"}, {"fps", "30"},    {"bitrate", "6000"},
               {"gop", "30"},    {"qp_min", "20"}, {"qp_max", "51"}};
    /* No sender keys: FEC is l3's (upstream 1). */
    /* The encoder's AUs, teed to Matroska on the card: /sdcard/rec/rov_NNNN-NNN.mkv; and
     * one-shot JPEG photos (`set photo take 1`): /sdcard/photo/rov_NNNN.jpg. No card, no
     * recorder or photos (`set rec on` / `set photo take` answer ENODEV). */
    if (rover_sd::mounted())
    {
        cfg.rec_output = std::string(rover_sd::k_mount_point) + "/rec/rov.mkv";
        cfg.photo_output = std::string(rover_sd::k_mount_point) + "/photo/rov.jpg";
    }
    return cfg;
}

void run_video()
{
    vstreamer::idf::live_tx_config cfg = video_config();
    cfg.pause = &g_video_pause;
    cfg.record = &g_video_record;
    for (;;)
    {
        const int rc = vstreamer::idf::run_live_tx(cfg);
        printf("ROVER_VIDEO_EXIT rc=%d, restarting in 3 s\n", rc);
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

/* Indicator LED for the glass-to-glass check: lit for 100 ms every 1000 ms
 * (the first lit at 1 s after boot). GPIO22 is not the C6 boot strap on this
 * board (that is GPIO47, see app_main). Driven from esp_timer, not from the
 * L3 or video threads. */
constexpr gpio_num_t k_led_gpio = GPIO_NUM_22;
constexpr int64_t k_led_period_us = 1000 * 1000;
constexpr int64_t k_led_on_us = 100 * 1000;
esp_timer_handle_t g_led_off_timer = nullptr;

void led_off_cb(void*)
{
    gpio_set_level(k_led_gpio, 0);
}

void led_on_cb(void*)
{
    gpio_set_level(k_led_gpio, 1);
    esp_timer_start_once(g_led_off_timer, k_led_on_us);
}

esp_err_t start_led_blink()
{
    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << k_led_gpio;
    io.mode = GPIO_MODE_OUTPUT;
    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK)
    {
        return err;
    }
    gpio_set_level(k_led_gpio, 0);

    esp_timer_create_args_t off_args = {};
    off_args.callback = led_off_cb;
    off_args.name = "led_off";
    err = esp_timer_create(&off_args, &g_led_off_timer);
    if (err != ESP_OK)
    {
        return err;
    }

    esp_timer_create_args_t on_args = {};
    on_args.callback = led_on_cb;
    on_args.name = "led_on";
    esp_timer_handle_t on_timer = nullptr;
    err = esp_timer_create(&on_args, &on_timer);
    if (err != ESP_OK)
    {
        return err;
    }
    return esp_timer_start_periodic(on_timer, k_led_period_us);
}

/* vstreamer pipeline control needs a pthread, not app_main; run_live_tx blocks. */
void start_video()
{
    // The supervisor's stack is in PSRAM. Video workers choose their own stacks.
    const auto cfg = psram_thread_cfg("rover_video", 12 * 1024, CONFIG_PTHREAD_TASK_PRIO_DEFAULT);
    const scoped_pthread_cfg scope(cfg);
    std::thread(run_video).detach();
}

}  // namespace

/* Workaround for an ESP32-P4 boot hang (seen on rev v3.1, IDF v5.5.5): esp_restart_noos() resets
 * only the CPU cores (RESET_REASON_CPU_SW). After that, the next boot often hangs at its first
 * L2-cache write-back to PSRAM (in practice inside the PSRAM memtest, right after "cpu_start:
 * Multicore app") until the bootloader's 9 s RTC watchdog does a system reset. A freshly OTA'd
 * image is still pending then, so the bootloader rolls it back. Boots after a system reset never
 * hang. So every software restart (esp_restart(), panics, cpu_start and USB-console restarts,
 * which all call esp_restart_noos) is turned into an RTC watchdog system reset; main's
 * CMakeLists links with -Wl,--wrap=esp_restart_noos. Shutdown handlers still run first (inside
 * esp_restart()). */
extern "C" void __real_esp_restart_noos(void);

extern "C" void IRAM_ATTR __wrap_esp_restart_noos(void)
{
    rv_utils_intr_global_disable();
    wdt_hal_context_t rwdt;
    wdt_hal_init(&rwdt, WDT_RWDT, 0, false);
    wdt_hal_write_protect_disable(&rwdt);
    /* A few slow-clock ticks: well under 10 ms. */
    wdt_hal_config_stage(&rwdt, WDT_STAGE0, 100, WDT_STAGE_ACTION_RESET_SYSTEM);
    wdt_hal_config_stage(&rwdt, WDT_STAGE1, 100, WDT_STAGE_ACTION_RESET_RTC);
    wdt_hal_set_flashboot_en(&rwdt, true);
    wdt_hal_enable(&rwdt);
    wdt_hal_write_protect_enable(&rwdt);
    /* The watchdog should fire within milliseconds; if it does not, restart the IDF way. */
    esp_rom_delay_us(100 * 1000);
    __real_esp_restart_noos();
}

extern "C" void app_main(void)
{
    // Motor bridge off before anything else (see board_pins.hpp).
    rover_board::hold_bts_off();
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        nvs_flash_erase();
        nvs_flash_init();
    }
    /* The csv-logger boot number (an NVS counter), before any logger exists. */
    const uint32_t boot_number = stats_service::next_boot_number();
    printf("ROVER_BOOT number=%u\n", (unsigned)boot_number);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* Indicator LED on GPIO22, 100 ms in every 1000 ms. */
    if (start_led_blink() != ESP_OK)
    {
        printf("ROVER_LED_FAILED\n");
    }

    err = start_ethernet();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Ethernet: %s", esp_err_to_name(err));
    }

    /* Before the applets, which attach to it by name. */
    create_apps_reactor();

    /* Before the proxy, whose udp_ota serves its files (ota_fs_*), and
     * whatever the queues do: a broken winject.conf can then still be
     * replaced over Ethernet. */
    const esp_err_t config_err = mount_config();
    if (config_err != ESP_OK)
    {
        printf("ROVER_CONFIG_FAILED err=%s\n", esp_err_to_name(config_err));
    }

    /* Without the queues the proxy still starts (UDP d-plane) and udp_ota
     * can replace this image over Ethernet; winject-l3 and video stay off. */
    const bool queues = start_dplane_queues();
    if (!queues)
    {
        printf("ROVER_QUEUES_FAILED\n");
    }

    winject_proxy_config_t cfg = WINJECT_PROXY_CONFIG_DEFAULT();
    /* C6 GPIO9 (boot strap) is wired to P4 GPIO47. GPIO46/48 are reserved
     * for the C6 UART recovery bridge; all three need LDO_VO4 at 3.3 V. */
    cfg.link.boot_gpio = 47;
    cfg.link.boot_gpio_ldo = 4;
    /* udp_ota on its default port (3232) updates this app and the C6. */
    cfg.ota_fs_dir = config_err == ESP_OK ? k_ota_fs_dir : nullptr;
    cfg.on_ota_active = on_ota_active;
    if (queues)
    {
        cfg.dplane_tx_queue = k_wifi_tx;
        cfg.dplane_rx_queue = k_wifi_rx;
        cfg.dplane_reactor = k_dp_reactor;
    }
    err = winject_proxy_start(&cfg);
    if (err != ESP_OK)
    {
        printf("ROVER_PROXY_FAILED err=0x%x\n", err);
    }

    /* TF card at /sdcard (FAT, formatted if it does not mount). After the
     * proxy: it brings up the SDMMC host that slot 0 shares with the C6. */
    rover_sd::mount();

    /* Before video: the camera source adopts this bus. */
    err = start_board_i2c();
    if (err != ESP_OK)
    {
        printf("ROVER_I2C_FAILED err=%s\n", esp_err_to_name(err));
    }

    if (queues)
    {
        start_applets();
        run_apps_reactor();
        if (config_err == ESP_OK)
        {
            start_l3();
        }
        print_heap("before_video");
        start_video();
    }
    printf("ROVER_READY\n");
    fflush(stdout);

    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(10000));
        print_stats();
        print_heap("stats");
    }
}
