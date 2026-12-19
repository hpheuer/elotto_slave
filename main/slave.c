/* GCP measurement slave.
 *
 * An Ethernet node that answers the 'P'/'B'/'M'/'D'/'A' commands over UDP and
 * serves HTTP, so it can be updated over the wire like every other node.
 *
 * With rollback armed, an app that cannot be reached over the network is rolled
 * back by design on the next boot, so the slave must keep its webserver.
 *
 * The measurement primitive (gcp_zscore_raw) lives in
 * elotto/components/elotto_gcp, compiled into this firmware and the master's
 * from one definition, so the two cannot disagree about how a z is computed —
 * the combine assumes they agree. Only the abort poll is local, passed in as
 * gcp_yield_cb().
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_eth.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_app_desc.h"   /* this node's image identity, for the 'D' reply */
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "camera.h"
#include "gcp.h"
#include "elotto_link.h"
#include "elotto_ota.h"

static const char *TAG = "slave";

#define TLOG(fmt, ...) do { uint64_t _ms = esp_timer_get_time() / 1000; \
    printf("[%5llu.%03llu] " fmt, _ms / 1000, _ms % 1000, ##__VA_ARGS__); } while(0)

// Segments per run come FROM THE MASTER: 'B' and 'M' carry the count, so a
// duplicated constant on each side cannot let the nodes integrate different
// windows while every published number stays plausible.
//
// CAM_SEGMENTS remains only as the fallback for a master that sends no count.
// A fallback is not a second source of truth: if it is ever used the console
// says so. Only the bit count is a contract; the duration is informational and
// moves with the extraction rate.
#define CAM_SEGMENTS  8000
/* One definition, in the wire header both firmwares compile (elotto_link.h). */
#define SEG_MIN     EL_SEG_MIN
#define SEG_MAX     EL_SEG_MAX

/* Entropy is the readout noise of this node's own camera. Camera stall → E:<reason>. */
static volatile bool g_cam_fault = false;   // camera died during the current run

/* The calibration sweep's table (~1.2 KB). PSRAM and allocated once: the camera
 * already makes PSRAM mandatory, and a struct this size does not belong on the
 * link task's stack. NULL means the allocation failed, which the 'K' handler
 * reports rather than papering over. */
static camera_cal_t *s_cal;
/* camera_init() succeeded at boot. Without it the node answers discovery with
 * "E:no camera", so the master never takes it into a session. */
static bool s_cam_ok = false;

static double        g_baseline_mean = 0.0;
static volatile bool g_abort         = false;
static volatile bool g_measuring     = false;   // refuses OTA mid-measurement

/* ── The session latch  ──────────────────────────────────────────
 *
 * The node has no session state of its own, so it derives one from the only
 * evidence it has — the master's traffic:
 *   'M' or 'K'  a session is measuring or sweeping        -> latch, stamp
 *   'A'         the session ended (abort OR normal end)   -> release at once
 *   silence     no M/K for SESSION_IDLE_MS                -> release
 *
 * ⚠ 'P' deliberately does NOT latch. Discovery is also what the UI's node
 * button sends, and locking every slave because someone pressed "probe" would
 * be a worse failure than the one this fixes.
 * ⚠ The idle release is what makes a master reboot self-healing — the master
 * cannot send 'A' from inside a crash. */
#define SESSION_IDLE_MS  120000   /* ⚠ must exceed the master's post-sweep settle
                                    * pause (CAL_SETTLE_AFTER_MS 60 s) — no M or K
                                    * arrives during it */
static volatile bool     g_session      = false;
static volatile int64_t  g_session_t_us = 0;

static void session_mark(void)
{
    /* A latch going from released to held IS the session boundary as this node
     * can see it — no wire field needed, and it covers a master that rebooted
     * without ever sending 'A'. Only the transition bumps the log's session
     * ordinal; the ~3000 'M's that follow must not each open a new one. */
    if (!g_session) camera_winlog_new_session();
    g_session = true;
    g_session_t_us = esp_timer_get_time();
}
static void session_clear(void)  { g_session = false; }

/* True while a session owns this node's camera. Read by the HTTP handlers that
 * touch the sensor; the measurement path itself never consults it. */
static bool session_active(void)
{
    if (!g_session) return false;
    if (esp_timer_get_time() - g_session_t_us > SESSION_IDLE_MS * 1000LL) {
        g_session = false;      /* stale latch -- the master went away */
        return false;
    }
    return true;
}

/* ── Ethernet (Waveshare ESP32-P4-ETH, IP101GRI over RMII) ─────────────
 * Same pins and bring-up as the master's elotto.c and the updater's
 * ota_main.c — proven on this exact board, unlike examples/ethernet/basic. */
#define ETH_MDC_GPIO      31
#define ETH_MDIO_GPIO     52
#define ETH_PHY_RST_GPIO  51
#define ETH_PHY_ADDR       1
#define ETH_GOT_IP_BIT    BIT0

static EventGroupHandle_t s_eth_events;

static void on_ip_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (id == IP_EVENT_ETH_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "IP: " IPSTR, IP2STR(&ev->ip_info.ip));
        xEventGroupSetBits(s_eth_events, ETH_GOT_IP_BIT);
    }
}

static void ethernet_init(void)
{
    esp_netif_config_t ncfg  = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t       *netif = esp_netif_new(&ncfg);

    eth_mac_config_t        mac_cfg  = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t emac_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac_cfg.smi_gpio.mdc_num  = ETH_MDC_GPIO;
    emac_cfg.smi_gpio.mdio_num = ETH_MDIO_GPIO;
    emac_cfg.interface         = EMAC_DATA_INTERFACE_RMII;
    emac_cfg.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac_cfg, &mac_cfg);

    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr       = ETH_PHY_ADDR;
    phy_cfg.reset_gpio_num = ETH_PHY_RST_GPIO;
    esp_eth_phy_t *phy = esp_eth_phy_new_generic(&phy_cfg);

    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t eth_hdl = NULL;
    ESP_ERROR_CHECK(esp_eth_driver_install(&eth_cfg, &eth_hdl));
    esp_netif_attach(netif, esp_eth_new_netif_glue(eth_hdl));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_ETH_GOT_IP, on_ip_event, NULL, NULL));
    esp_eth_start(eth_hdl);
}

/* ── Camera health logging ────────────────────────────────────────────── */

// Dump camera health to the console. Called on the first fallback (so the
// reason a run stopped being camera-sourced is recorded at the moment it
// happens) and on demand via the 'D' command.
static void log_camera_stats(const char *why)
{
    camera_stats_t cs;
    camera_get_stats(&cs);
    // mean_pixel is the light-leak check (must sit at the black floor) and the
    // autocorrelations reveal flicker: a mains-frequency leak would put a global
    // frame-to-frame intensity swing into every diff, correlating pixels that
    // should be independent. Both are needed to tell a light leak apart from
    // sensor/ISP variation.
    TLOG("cam[%s] ready=%d pairs=%llu mbit_s=%.3f stalls=%lu waits=%lu drops=%lu "
         "stuck=%lu bias=%.6f sigma=%.4f mean_px=%.2f zero_diff=%.4f "
         "r1=%.4f r2=%.4f r3=%.4f r4=%.4f\n",
         why, (int)cs.ready, (unsigned long long)cs.frame_pairs, cs.mbit_per_sec,
         (unsigned long)cs.stalls, (unsigned long)cs.consumer_waits,
         (unsigned long)cs.ring_drops, (unsigned long)cs.stuck_frame_count,
         cs.bias, cs.sigma, cs.mean_pixel_level, cs.zero_diff_frac,
         cs.autocorr_lag[0], cs.autocorr_lag[1], cs.autocorr_lag[2], cs.autocorr_lag[3]);
}

/* ── UDP command link ─────────────────────────────────────────────────── */

static int s_sock = -1;

// One-entry reply cache. The master resends a timed-out command under the SAME
// sequence number, so a repeat of something already answered is served from
// here instead of re-measuring: a lost *reply* then costs a round trip, not a
// second 0.5 s run whose bits nobody asked for.
static uint32_t s_last_seq;
static bool     s_have_last = false;
static char     s_last_reply[ELOTTO_LINK_MAX];

/* The command being executed, and whether the master resent it meanwhile
 * (link_poll_abort() took the resend off the queue): its reply goes out twice. */
static uint32_t s_cur_seq;
static bool     s_cur_resent;

static void link_reply(const struct sockaddr_in *to, uint32_t seq, const char *payload)
{
    char msg[ELOTTO_LINK_MAX];
    int  n = elotto_link_pack(msg, sizeof(msg), seq, payload);
    if (n <= 0) return;
    int times = (seq == s_cur_seq && s_cur_resent) ? 2 : 1;
    for (int i = 0; i < times; i++)
        sendto(s_sock, msg, n, 0, (const struct sockaddr *)to, sizeof(*to));
    s_last_seq  = seq;
    s_have_last = true;
    snprintf(s_last_reply, sizeof(s_last_reply), "%s", payload);
}

/* Called from inside a run, where the command loop is not reading the socket.
 * Takes an 'A', and anything that would hide one behind it: a resend of the
 * command being executed (remembered, so its reply goes out twice) and foreign
 * datagrams. Any other command stays queued for the command loop.
 *
 * Nothing drains the queue before a run: datagrams keep their order, so an 'A'
 * still queued when an 'M' or 'K' has been read was sent AFTER it. */
static void link_poll_abort(void)
{
    char buf[ELOTTO_LINK_MAX];
    struct sockaddr_in from;
    for (;;) {
        socklen_t fl = sizeof(from);
        int n = recvfrom(s_sock, buf, sizeof(buf) - 1, MSG_PEEK | MSG_DONTWAIT,
                         (struct sockaddr *)&from, &fl);
        if (n < 0) return;
        buf[n] = '\0';

        uint32_t seq = 0;
        char    *payload = NULL;
        bool ours  = elotto_link_parse(buf, &seq, &payload);
        bool abort = ours && payload[0] == 'A';
        if (ours && !abort && seq != s_cur_seq) return;

        char drop[4];
        recvfrom(s_sock, drop, sizeof(drop), MSG_DONTWAIT, NULL, NULL);
        if (abort) {
            g_abort = true;
            link_reply(&from, seq, "OK");
            return;
        }
        if (ours) s_cur_resent = true;
    }
}

/* ── Measurement ─────────────────────────────────────────────────────── */

/* Segment count for this run: what the master asked for, or this node's own
 * default if the command carried none. `arg` points just past the command
 * letter (and past the ',' for 'B'). */
static int seg_from_cmd(const char *arg)
{
    int nseg = arg ? atoi(arg) : 0;
    if (nseg >= SEG_MIN && nseg <= SEG_MAX) return nseg;
    /* Refuse, do not substitute: a silent local default would put this node on
     * a different window length than its peers, invisible to everything
     * downstream. The caller turns the -1 into a V: void for this run. */
    TLOG("segment count %d off the wire out of [%d,%d] -- refusing the run\n",
         nseg, SEG_MIN, SEG_MAX);
    return -1;
}

/* Called at each of the ~4 yields per run: pick up an abort the master may have
 * sent mid-run. Returning false abandons the run. */
static bool gcp_yield_cb(void)
{
    link_poll_abort();
    return !g_abort;
}

/* One run, via the shared primitive in elotto/components/elotto_gcp — the same
 * object code the master runs, so this node cannot compute z differently from
 * the one it will be combined with.
 *
 * Returns false if the run produced no usable z, and sets g_cam_fault when the
 * reason was the camera rather than an abort (the caller turns that into an
 * "E:" reply). A short run is not a small run: its z would be normalised by a
 * √segments it never reached, so a void run yields nothing at all. */
static bool gcp_zscore_ok(int nseg, double *out)
{
    gcp_result_t r = gcp_zscore_raw(nseg, gcp_yield_cb, out);
    if (r == GCP_CAM_FAULT) g_cam_fault = true;
    return r == GCP_OK;
}

/* ── HTTP: own /diag, plus the shared update endpoints ────────────────── */

/* The predicate every sensor-touching handler passes down. It is deliberately
 * WIDER than g_measuring: it also covers the whole session (see the latch
 * above). OTA uses it too, so /update answers 409 for the whole session, like
 * the master's. "Abort, then flash" still works: A releases the latch. */
static bool slave_busy(void) { return g_measuring || session_active(); }

/* Drop the pre-window bits and wait for a fresh pair. false = did not settle,
 * in which case the RING WAS NOT DROPPED (the flush happens at a pair boundary)
 * and the caller must refuse rather than measure. */
#define SLAVE_FLUSH_MS  700   /* two pairs now: one discarded */
static bool ring_flush_ok(void)
{
    camera_ring_flush(1);
    int64_t limit = esp_timer_get_time() + SLAVE_FLUSH_MS * 1000LL;
    while (!camera_ring_flushed() && esp_timer_get_time() < limit)
        vTaskDelay(1);
    return camera_ring_flushed();
}

static esp_err_t diag_handler(httpd_req_t *req)
{
    camera_stats_t cs;
    camera_get_stats(&cs);
    uint32_t exp_now = 0, gain_now = 0;
    camera_get_exposure(&exp_now, &gain_now);
    char buf[1280];
    int  pos = snprintf(buf, sizeof(buf),
        "{\"role\":\"slave\",\"src\":\"camera-only\",\"cam_sensor\":\"%s\",\"cam_fault\":%s,"
        "\"measuring\":%s,\"baseline_mean\":%.4f,",
        camera_sensor_name(),
        g_cam_fault ? "true" : "false", g_measuring ? "true" : "false",
        g_baseline_mean);
    pos += elotto_ota_status_json(buf + pos, sizeof(buf) - pos);
    /* ⚠ JSON has no NaN: "%.2f" of NAN emits the bare token `nan` and makes the
     * whole document unparseable. null is the encoding for "not reported". */
    char dt_txt[16];
    if (isfinite(cs.die_temp_c)) snprintf(dt_txt, sizeof(dt_txt), "%.2f", (double)cs.die_temp_c);
    else                         snprintf(dt_txt, sizeof(dt_txt), "null");
    snprintf(buf + pos, sizeof(buf) - pos,
        ",\"cam\":{\"ready\":%s,\"frame_pairs\":%llu,\"bias\":%.6f,\"sigma\":%.4f,"
        "\"mean_pixel\":%.2f,\"mbit_s\":%.3f,\"consume_mbit_s\":%.3f,"
        "\"zero_diff\":%.4f,\"stuck_frames\":%lu,"
        /* Same bits as bias/sigma above. See cam_raw_t in extract.h. */
        "\"raw_bias\":%.6f,\"raw_sigma\":%.4f,\"raw_sigma_n\":%d,"
        "\"raw_runs_z\":%.2f,\"die_temp\":%s,"
        "\"drops\":%lu,\"waits\":%lu,\"stalls\":%lu,"
        /* Per-pair wall-time split, same fields the master publishes: ms_wait
         * is time blocked in DQBUF waiting for the sensor. */
        "\"ms_pair\":%.2f,\"ms_wait\":%.2f,\"ms_extract\":%.2f,\"ms_rest\":%.2f,"
        /* exposure/gain are the parameters actually being tuned, so a
         * diagnostics view without them cannot answer "what is this node
         * running on right now?". */
        "\"exposure\":%lu,\"gain\":%lu,"
        "\"autocorr\":[%.4f,%.4f,%.4f,%.4f]}}",
        cs.ready ? "true" : "false", (unsigned long long)cs.frame_pairs,
        cs.bias, cs.sigma, cs.mean_pixel_level, cs.mbit_per_sec,
        cs.consume_mbit_per_sec, cs.zero_diff_frac,
        (unsigned long)cs.stuck_frame_count,
        cs.raw_bias, cs.raw_sigma, cs.raw_sigma_samples, cs.raw_runs_z, dt_txt,
        (unsigned long)cs.ring_drops,
        (unsigned long)cs.consumer_waits, (unsigned long)cs.stalls,
        cs.ms_pair, cs.ms_wait, cs.ms_extract, cs.ms_rest,
        (unsigned long)exp_now, (unsigned long)gain_now,
        cs.autocorr_lag[0], cs.autocorr_lag[1], cs.autocorr_lag[2], cs.autocorr_lag[3]);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

/* CSRF guard of the sensor endpoints: see elotto_ota.h. */
static bool lan_ok(httpd_req_t *req)
{
    if (elotto_httpd_lan_origin(req)) return true;
    httpd_resp_set_status(req, "403 Forbidden");
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "cross-origin request refused");
    return false;
}

static esp_err_t root_handler(httpd_req_t *req)
{
    static const char page[] =
        "<!DOCTYPE html><meta charset=utf-8><title>elotto slave</title>"
        "<style>body{font-family:sans-serif;background:#0a2e0a;color:#eee;padding:24px}"
        "code{background:#00000055;padding:2px 6px;border-radius:4px}a{color:#90ee90}</style>"
        "<h2>elotto GCP slave</h2>"
        "<p>Measures on its own camera (OV5647 or IMX219); triggered by the master over UDP broadcast "
        "on port 5000 (docs/PLAN_NETWORK.md Phase C).</p>"
        "<ul>"
        "<li><a href='/diag'>/diag</a> &mdash; camera health, source, firmware</li>"
        "<li><a href='/camlog'>/camlog</a> &mdash; the last 512 measurement windows: "
        "per-window sigma, LSB sigma, mean_px, autocorr. Readable DURING a session, "
        "and the only place a disturbance can still be located in time</li>"
        "<li><a href='/calibrate'>/calibrate</a> &mdash; this node's whole last exposure sweep</li>"
        "<li><a href='/linearity'>/linearity?exp=32,64,128,256</a> &mdash; mean_px per "
        "exposure; a light leak makes it grow with the exposure. Restores the "
        "entry exposure. 409 for the whole session</li>"
        "<li><a href='/camtest'>/camtest</a> &mdash; word-wise extractor against the byte-wise "
        "reference, on this node's silicon. 409 for the whole session</li>"
        "<li><a href='/otainfo'>/otainfo</a> &mdash; image version / slot / state</li>"
        "<li><code>POST /expose?exp=&lt;lines&gt;&amp;gain=&lt;g&gt;</code> &mdash; set this "
        "camera's operating point; driven from the master's /diag page. 409 for the whole "
        "session, not merely during a window </li>"
        "<li><code>POST /update</code> &mdash; refused with 409 while measuring</li>"
        "</ul>";
    httpd_resp_set_type(req, "text/html");
    httpd_resp_sendstr(req, page);
    return ESP_OK;
}

/* GET /calibrate — this node's whole last exposure sweep, per candidate.
 *
 * Only the CHOSEN rung travels on the wire (`OK:<exp>,...`), by design, so the
 * master cannot answer "is this node's sensor worse, or is it just darker?" —
 * that needs the whole ladder from the node itself. Same payload shape as the
 * master's /calibrate, because the serialiser is shared.
 *
 * Empty until a 'K' has been answered: a node that has never calibrated has no
 * sweep to report, and says so rather than inventing one. */
static esp_err_t calibrate_handler(httpd_req_t *req)
{
    return camera_cal_send_json(req, s_cal);
}

/* POST /expose?exp=<lines>[&gain=<g>] — set this node's operating point by hand,
 * so the master's /diag page can try an operating point against a live
 * mean_px. Shared implementation (camera.h): the master
 * serves the same path for its own sensor, and four nodes must not disagree
 * about clamps or read-back. Refused while measuring, via the same predicate
 * that refuses OTA. */
static esp_err_t expose_handler(httpd_req_t *req)
{
    if (!lan_ok(req)) return ESP_OK;
    return camera_expose_handle(req, slave_busy());
}

/* GET /camlog — this node's per-window camera log. No busy predicate:
 * it only reads a ring, and the whole point is to be pullable DURING a session
 * while the disturbance is still in it. */
static esp_err_t camlog_handler(httpd_req_t *req)
{
    return camera_winlog_send_json(req);
}

/* GET /linearity — mean_px across an exposure ladder, in one request. Drives
 * the exposure registers, so it is refused for the whole session, not just
 * during a window. */
static esp_err_t linearity_handler(httpd_req_t *req)
{
    if (!lan_ok(req)) return ESP_OK;
    return camera_linearity_handle(req, slave_busy());
}

/* GET /camtest — the extraction self-test, on this node's own silicon. */
static esp_err_t camtest_handler(httpd_req_t *req)
{
    if (!lan_ok(req)) return ESP_OK;
    return camera_selftest_handle(req, slave_busy());
}

static httpd_handle_t start_webserver(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size        = 8192;
    /* ⚠ The registration return value is unchecked here exactly as on the
     * master, so an overflow shows up as a 404 and not as an error: 7 here +
     * 5 from elotto_ota = 12. Raise this BEFORE adding a thirteenth. */
    cfg.max_uri_handlers  = 14;   /* 7 here + 5 from elotto_ota = 12 */
    cfg.recv_wait_timeout = 20;   /* /update streams a multi-hundred-KB body */
    cfg.send_wait_timeout = 20;
    cfg.lru_purge_enable  = true;
    /* CONFIG_LWIP_MAX_SOCKETS 10 − 3 the server keeps for itself − 1 for the
     * command port. */
    cfg.max_open_sockets  = 6;

    httpd_handle_t srv = NULL;
    ESP_ERROR_CHECK(httpd_start(&srv, &cfg));
    static const httpd_uri_t root = {"/",     HTTP_GET, root_handler, NULL};
    static const httpd_uri_t diag = {"/diag", HTTP_GET, diag_handler, NULL};
    static const httpd_uri_t cal  = {"/calibrate", HTTP_GET, calibrate_handler, NULL};
    static const httpd_uri_t expo = {"/expose", HTTP_POST, expose_handler, NULL};
    static const httpd_uri_t clog = {"/camlog", HTTP_GET, camlog_handler, NULL};
    static const httpd_uri_t lin  = {"/linearity", HTTP_GET, linearity_handler, NULL};
    static const httpd_uri_t ctst = {"/camtest", HTTP_GET, camtest_handler, NULL};
    httpd_register_uri_handler(srv, &root);
    httpd_register_uri_handler(srv, &diag);
    httpd_register_uri_handler(srv, &cal);
    httpd_register_uri_handler(srv, &expo);
    httpd_register_uri_handler(srv, &clog);
    httpd_register_uri_handler(srv, &lin);
    httpd_register_uri_handler(srv, &ctst);
    return srv;
}

/* ── Command loop ─────────────────────────────────────────────────────────
 * Protocol (see components/elotto_link/include/elotto_link.h):
 *   P        → OK                  (discovery)
 *   K<ms>    → OK:exp,gain,bias,mbit_s,<G|U>        (calibrate the camera)
 *   B<n>,<s> → OK                  (baseline, n runs of s segments each)
 *   M<s>     → Z:<float>            (measure s segments)
 *              E:<reason>          (camera stopped -- no z exists for this run)
 *   D        → D:ready,bias,sigma,mbit_s,stalls,stuck
 *   A        → OK                  (abort)
 *   R        → OK, then reboot     (ordered after a camera fault)
 */

/* Abort poll for the calibration sweep. The sweep blocks this task for tens of
 * seconds, and it is the ONLY reader of the socket — without pumping it here an
 * 'A' would sit unread until the sweep finished, which is exactly the case the
 * abort exists for. Same peek-and-consume-only-'A' rule as inside a run, so the
 * master's resend of the 'K' being executed stays queued for the reply cache. */
static bool cal_abort_cb(void)
{
    link_poll_abort();
    return g_abort;
}
/* The command port. ⚠ Opened BEFORE the web server starts: open web connections
 * can use up every lwIP socket, and a node that does not get this one measures
 * nothing until it is rebooted, while its pages look healthy. */
static bool link_open(void)
{
    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_sock < 0) { ESP_LOGE(TAG, "socket() failed"); return false; }
    struct sockaddr_in me = {
        .sin_family      = AF_INET,
        .sin_port        = htons(ELOTTO_LINK_CMD_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),   /* also receives the broadcast */
    };
    if (bind(s_sock, (struct sockaddr *)&me, sizeof(me)) == 0) return true;
    ESP_LOGE(TAG, "bind(%d) failed", ELOTTO_LINK_CMD_PORT);
    close(s_sock);
    s_sock = -1;
    return false;
}

static void link_task(void *arg)
{
    // This task IS the entropy consumer. The camera extraction task is
    // CPU-hungry, so a consumer at or below its priority starves the producer
    // (see camera.h).
    TLOG("GCP-Slave ready  UDP port %d  source=camera-only  streaming=%s\n",
         ELOTTO_LINK_CMD_PORT, camera_is_ready() ? "yes" : "NO");

    char buf[ELOTTO_LINK_MAX];
    for (;;) {
        struct sockaddr_in from;
        socklen_t fl = sizeof(from);
        int n = recvfrom(s_sock, buf, sizeof(buf) - 1, 0, (struct sockaddr *)&from, &fl);
        if (n <= 0) continue;
        buf[n] = '\0';

        uint32_t seq;
        char    *cmd;
        if (!elotto_link_parse(buf, &seq, &cmd)) continue;   // foreign traffic

        // A repeat of the command we last answered: resend, do not re-execute.
        if (s_have_last && seq == s_last_seq) {
            link_reply(&from, seq, s_last_reply);
            continue;
        }
        s_cur_seq    = seq;
        s_cur_resent = false;

        /* An upload is running and ends in a reboot: take part in nothing. 'P'
         * is answered like a node without a camera, so discovery leaves this
         * one out; an 'M' of a session that did not see that is void. */
        if (elotto_ota_updating() && strchr("PMK", cmd[0])) {
            link_reply(&from, seq, cmd[0] == 'P' ? "E:firmware update running"
                                 : cmd[0] == 'M' ? "V:firmware update running"
                                                 : "OK:0,0,0.500000,0.000,U");
            continue;
        }

        if (cmd[0] == 'P') {
            /* ",cam=" names the bound chip for the master's camera-jump board.
             * Tagged and appended: the master tests only the leading 'O'. */
            char pr[32];
            snprintf(pr, sizeof(pr), "OK,cam=%s", camera_sensor_name());
            /* Discovery is the master's session start: the one moment the
             * record of the serial tests may be cleared. Not at the session
             * latch, which a long pause also re-arms. */
            camera_winlog_reset_record();
            link_reply(&from, seq, s_cam_ok ? pr : "E:no camera");
            TLOG("discovery from %s -> %s\n", inet_ntoa(from.sin_addr),
                 s_cam_ok ? pr : "no camera");

        } else if (cmd[0] == 'K') {
            /* Camera calibration. The sweep itself lives in the shared
             * elotto_camera component, so this node and the master run
             * byte-identical logic and cannot disagree about what a calibrated
             * camera is — the same reason the extraction pipeline is shared
             * rather than duplicated.
             *
             * This node picks its OWN setting and will not match the master's:
             * the cameras are physically different units. What must still be
             * shared is the segment count per run, and that travels on the
             * wire. */
            /* "K<budget_ms>[,<segments>]". The segment count scales the bias
             * gate (camera_cal_set_z_scale), so a node that guessed would apply
             * a different bar to its own camera than its peers do. If the count
             * is absent the fixed bar stays in force, which is logged loudly
             * here — tolerable ONLY because this decides an exposure rung and
             * never enters a combine, unlike the segment count on 'B'/'M'. */
            int budget = atoi(cmd + 1);
            if (budget < 2000)   budget = 2000;
            if (budget > 120000) budget = 120000;
            const char *segp = strchr(cmd + 1, ',');
            int cal_segs = segp ? atoi(segp + 1) : 0;
            if (cal_segs < EL_SEG_MIN || cal_segs > EL_SEG_MAX) {
                if (cal_segs != 0)
                    TLOG("cal: segment count %d out of [%d,%d] -- legacy bias bar\n",
                         cal_segs, EL_SEG_MIN, EL_SEG_MAX);
                else
                    TLOG("cal: no segment count on 'K' (old master) -- legacy bias bar\n");
                cal_segs = 0;
            }
            camera_cal_set_z_scale(gcp_z_per_bias(cal_segs));
            session_mark();     /* a sweep means a session owns this camera */
            g_abort = false;

            char r[96];
            if (!camera_is_ready() || !s_cal) {
                // Nothing to tune. Answered rather than ignored: silence here
                // would be counted as a missed reply and walk this node toward
                // being dropped for a reason that has nothing to do with it.
                snprintf(r, sizeof(r), "OK:0,0,0.500000,0.000,U");
                TLOG("cal: no camera (%s) -- nothing to calibrate\n",
                     s_cal ? "not streaming" : "no PSRAM for the table");
            } else {
                g_measuring = true;    // also refuses OTA while the sensor is
                                       // being reconfigured
                bool ok = camera_calibrate(budget, cal_abort_cb, s_cal);
                g_measuring = false;
                /* ,e0= is the exposure in force when the sweep began (step 0
                 * re-measures it unchanged): the master compares it with the
                 * choice to decide whether the settle pause is owed. */
                snprintf(r, sizeof(r), "OK:%lu,%lu,%.6f,%.3f,%c,e0=%lu",
                         (unsigned long)s_cal->exposure, (unsigned long)s_cal->gain,
                         s_cal->bias, s_cal->mbit_per_sec,
                         ok ? 'G' : 'U',
                         (unsigned long)(s_cal->nsteps > 0 ? s_cal->step[0].exposure : 0));
                session_mark();     /* restart the idle clock: the settle pause follows */
                TLOG("cal done: exposure=%lu gain=%lu %s (%lu ms, %d steps)\n",
                     (unsigned long)s_cal->exposure, (unsigned long)s_cal->gain,
                     ok ? "gated" : "NO gated setting -- kept previous",
                     (unsigned long)s_cal->elapsed_ms, s_cal->nsteps);
                log_camera_stats("after-calibration");
            }
            link_reply(&from, seq, r);

        } else if (cmd[0] == 'B') {
            /* No baseline phase: a master that still sends B is the wrong
             * image; refuse rather than measure. */
            link_reply(&from, seq, "E:no baseline");

        } else if (cmd[0] == 'M') {
            session_mark();
            /* A resend whose original never arrived (an answered one was served
             * from the cache above). The array's window is over: a run started
             * now would be combined with bits taken at another time. */
            if (strstr(cmd, EL_RESEND_TAG)) {
                link_reply(&from, seq, EL_VOID_MISSED);
                TLOG("Run VOID -- only the resend of this 'M' arrived\n");
                continue;
            }
            g_abort = false;
            g_cam_fault = false;
            g_measuring = true;
            /* Same per-item ring flush the master does. Nothing consumes the
             * ring between runs, so it is FULL when a window opens and the
             * first ~524288 bits of the run were captured before the item
             * existed. Statistics are untouched — this is camera_ring_flush(),
             * not camera_stats_reset(). g_measuring stays set from the flush
             * through the window; every exit below clears it. */
            if (!ring_flush_ok()) {
                g_measuring = false;
                /* ⚠ Answer with a refusal, never with a z. A timed-out flush
                 * never reached a pair boundary, so the ring was not even
                 * dropped and the run would consume precisely the stale bits
                 * the flush exists to remove. The master drops this node for
                 * this run and combines over √(k−1); one arm short of one run
                 * costs far less than a run of unknown provenance. */
                link_reply(&from, seq, EL_VOID_FLUSH);
                TLOG("Run REFUSED -- ring flush did not settle in %d ms\n",
                     SLAVE_FLUSH_MS);
                continue;
            }
            int    nseg = seg_from_cmd(cmd + 1);
            if (nseg < 0) {
                /* Out-of-range segment count on the wire. Void, not fault: the
                 * node is healthy, the command was wrong, so the master counts
                 * this run void and keeps the node rather than dropping it. */
                g_measuring = false;
                link_reply(&from, seq, "V:segment count out of range");
                continue;
            }
            double zraw = 0.0;
            bool   ok = gcp_zscore_ok(nseg, &zraw);
            g_measuring = false;
            char resp[ELOTTO_LINK_MAX - 20];   /* less the "EL1 <seq> " header */
            if (!ok && g_cam_fault) {
                snprintf(resp, sizeof(resp), "E:camera stalled mid-run");
                log_camera_stats("CAMERA-FAULT");
            } else if (!ok) {
                snprintf(resp, sizeof(resp), "V:aborted");
            } else {
                snprintf(resp, sizeof(resp), "Z:%.6f", zraw);
            }
            /* ,wsig= is the camera's per-mini-run sigma over THIS window
             * and nothing else  — the number that says whether the bits
             * this z was built from were disturbed while they were taken.
             * TAGGED and appended, like ,cons= and ,fw= on the D reply.
             * ⚠ Only on a Z. An E: is a fault and a V: is a void; neither has a
             * window to describe, and appending to them would put a number
             * behind a reason string that the parser reads as part of it. */
            if (resp[0] == 'Z') {
                camera_stats_t ws;
                camera_get_stats(&ws);
                if (ws.win_sigma_samples > 0) {
                    size_t l = strlen(resp);
                    snprintf(resp + l, sizeof(resp) - l, ",wsig=%.4f", ws.win_sigma);
                }
                /* ,mau= the Maurer universal-test z over the same bits
                 * (gcp_last_maurer()), absent when the window held no
                 * test block. */
                double mau = gcp_last_maurer();
                if (isfinite(mau)) {
                    size_t l = strlen(resp);
                    snprintf(resp + l, sizeof(resp) - l, ",mau=%.3f", mau);
                }
                /* ,ser= the serial z of the same bits: the Stouffer z of the
                 * lag-1..4 bit agreement (gcp_last_serial()), reduced here so
                 * the master only centres and combines. Absent when none. */
                double ser = gcp_last_serial();
                if (isfinite(ser)) {
                    size_t l = strlen(resp);
                    snprintf(resp + l, sizeof(resp) - l, ",ser=%.3f", ser);
                }
                /* ,byt= the byte-frequency z of the same bits
                 * (gcp_last_bytechi()). Absent when none. */
                double byt = gcp_last_bytechi();
                if (isfinite(byt)) {
                    size_t l = strlen(resp);
                    snprintf(resp + l, sizeof(resp) - l, ",byt=%.3f", byt);
                }
                /* ,sl= the same window as z per time slot, counted from the
                 * flush request that followed this 'M' (camera_win_slots()). */
                float sl[EL_SLOTS];
                camera_win_slots(el_slot_us(nseg), sl, EL_SLOTS);
                el_slots_fmt(resp, sizeof(resp), sl);
                /* Same instant, into this node's own ring. The wire
                 * carries wsig and mau and nothing else; raw_sigma, mean_px, autocorr
                 * and zero_diff stay here, and they are what says whether a
                 * disturbed window was a light leak, the sensor or neither.
                 * Tagged with the sequence of the 'M' being answered: the
                 * master can line its results[] up against this without the
                 * two needing a shared clock.
                 * ⚠ Inside the `resp[0] == 'Z'` branch on purpose — a faulted
                 * or voided run has no window worth recording. */
                camera_winlog_push(seq, mau, &ws);
            }
            link_reply(&from, seq, resp);

        } else if (cmd[0] == 'D') {
            // Camera diagnostics, so the master can surface slave-side health
            // rather than only learning of a problem when a run fails.
            camera_stats_t cs;
            camera_get_stats(&cs);
            /* ...plus this node's own image, tagged rather than positional so
             * the master's field-order parse cannot trip over it and an older
             * master simply never looks. The master shows it per node in
             * /diagjson?all=1: "all four nodes run the same code" is a policy,
             * not a fact. */
            const esp_app_desc_t *desc = esp_app_get_description();
            char sha[17] = {0};
            for (int i = 0; i < 8; i++)
                snprintf(sha + i * 2, 3, "%02x", desc->app_elf_sha256[i]);
            /*,raw= is the LSB pair. TAGGED and
             * appended for the same reason ,fw= is: a slave too old to send it
             * is simply absent rather than misread, and the positional parse
             * ahead of it cannot trip over it. */
            uint32_t dex = 0, dgn = 0;
            camera_get_exposure(&dex, &dgn);
            /*,px= is the mean raw pixel level. Tagged and appended like every
             * field after the positional six, so a master too old to look
             * simply never does. The master stamps it into LoopStat.cam_px at
             * each block close: it is the covariate that separates a light
             * leak from a sensor change. */
            char r[256];
            snprintf(r, sizeof(r),
                     "D:%d,%.6f,%.4f,%.3f,%lu,%lu,fw=%s,raw=%.6f,%.4f,exp=%lu,%lu,t=%.2f,px=%.2f"
                     /* TAGGED and appended, like every field after the sixth:
                      * a master too old to know it skips it, and the positional
                      * parse in front cannot trip over it. */
                     ",cons=%.3f",
                     (int)cs.ready, cs.bias, cs.sigma, cs.mbit_per_sec,
                     (unsigned long)cs.stalls, (unsigned long)cs.stuck_frame_count,
                     sha, cs.raw_bias, cs.raw_sigma,
                     (unsigned long)dex, (unsigned long)dgn, cs.die_temp_c,
                     cs.mean_pixel_level,
                     cs.consume_mbit_per_sec);
            link_reply(&from, seq, r);
            log_camera_stats("on-demand");

        } else if (cmd[0] == 'A') {
            /* 'A' is both "stop this run" and "the session is over": the master
             * broadcasts it on abort and again at finalize:, so releasing the
             * latch here is what makes /expose and /linearity reachable the
             * moment a session ends, without waiting out SESSION_IDLE_MS. */
            g_abort = true;
            session_clear();
            link_reply(&from, seq, "OK");

        } else if (cmd[0] == 'R') {
            /* Reboot, ordered by the master after this node reported a camera
             * fault. There is no substitute source to limp along on, so a node
             * that delivers no camera bits is not an instrument — restarting is the
             * one recovery software has, since the camera is brought up in
             * app_main. Answer FIRST so the master's socket does not sit on a
             * reply that the restart would eat, then give the datagram a moment
             * to leave the stack.
             *
             * Safe by construction: the running image is already marked valid,
             * so this comes back on the same firmware and rejoins the next
             * session through discovery. */
            TLOG("REBOOT ordered by master (camera fault)\n");
            log_camera_stats("before-reboot");
            link_reply(&from, seq, "OK");
            vTaskDelay(pdMS_TO_TICKS(200));
            esp_restart();

        } else {
            TLOG("Unknown command: '%c' (0x%02X)\n", cmd[0], (uint8_t)cmd[0]);
        }
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* First: crash-loop protection, before anything that can itself crash. */
    elotto_ota_boot_check();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_eth_events = xEventGroupCreate();
    ethernet_init();

    // Camera entropy (this node's own OV5647 — never shared with the master).
    // There is no second source: if this fails the node cannot measure at all
    // and will answer "E:" to every command until a reboot fixes it. It still
    // comes up on the network, deliberately — a node that cannot be reached
    // cannot be diagnosed, rebooted or reflashed.
    esp_err_t cam_ret = camera_init();
    if (cam_ret == ESP_OK) {
        s_cam_ok = true;
        s_cal = heap_caps_calloc(1, sizeof(camera_cal_t), MALLOC_CAP_SPIRAM);
        if (!s_cal) ESP_LOGE(TAG, "no PSRAM for the calibration table");
        // Wait briefly for the first frame pair so the ring has bits before the
        // master's first M command arrives.
        for (int i = 0; i < 100 && !camera_is_ready(); i++) vTaskDelay(pdMS_TO_TICKS(50));
    } else {
        ESP_LOGE(TAG, "camera_init: %s -- THIS NODE CANNOT MEASURE",
                 esp_err_to_name(cam_ret));
    }

    EventBits_t bits = xEventGroupWaitBits(s_eth_events, ETH_GOT_IP_BIT,
                                           pdFALSE, pdTRUE, pdMS_TO_TICKS(30000));
    if (!(bits & ETH_GOT_IP_BIT)) {
        /* Deliberately do NOT mark valid, and do not start the command loop: an
         * image that cannot be reached is exactly the image that must roll back
         * to the recovery updater on the next boot. */
        ESP_LOGE(TAG, "no IP after 30 s — not validating this image");
        return;
    }

    bool link_ok = link_open();
    httpd_handle_t srv = start_webserver();
    elotto_ota_register(srv, slave_busy);
    elotto_ota_mark_valid();

    if (camera_is_ready()) {
        vTaskDelay(pdMS_TO_TICKS(3000));   // let stats accumulate before reporting
        log_camera_stats("idle-boot");     // light-leak baseline, no measurement load
    }

    // Own task rather than app_main: the consumer's priority is load-bearing
    // (must outrank ELOTTO_CAM_TASK_PRIO) and its stack has to hold the socket
    // path plus float formatting, neither of which app_main's defaults promise.
    // PINNED off the extraction core for the same reason the master pins its
    // session task -- see ELOTTO_CAM_TASK_CORE in camera.h.
    if (!link_ok || xTaskCreatePinnedToCore(link_task, "link", 6144, NULL,
                                            ELOTTO_CAM_TASK_PRIO + 1, NULL,
                                            ELOTTO_CAM_CONSUMER_CORE) != pdPASS)
        ESP_LOGE(TAG, "NO COMMAND LINK -- the master cannot find this node");
}
