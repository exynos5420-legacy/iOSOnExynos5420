/*
 * n31_usbmux.c -- Apple USBMux v1 TCP loopback proxy for iPod nano 7G (N31).
 *
 * Bridges USB Bulk IN/OUT (05ac:1293, class FF/FE/02) to 127.0.0.1 TCP services
 * (lockdownd:62078, afcd, mobile_installation_proxy, syslog_relay, etc.) so
 * macOS Finder, iTunes, ideviceinfo, ideviceinstaller, and idevicesyslog work
 * natively like a real iPod touch!
 */
#if defined(BOARD_CONFIG_S5L8740_N31) && !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/kpi_socket.h>
#include <sys/uio.h>
#include <net/if.h>
#include <netinet/in.h>
#include <netinet/in_var.h>
#include <kern/clock.h>

extern int      n31_usb_mux_is_configured(void);
extern uint32_t n31_usb_mux_epoch(void);
extern uint32_t n31_usb_mux_rx_pop(uint8_t *dst, uint32_t max_len);
extern int      n31_usb_mux_tx_send(const uint8_t *src, uint32_t len);
extern void     n31_usb_mux_soft_reconnect(void);

#define MUX_MAX_PAYLOAD 16384u
#define MUX_MAX_FRAME   (MUX_MAX_PAYLOAD + 64u)
#define MUX_MAX_RXFRAME (65536u + 64u)
#define MUX_MAX_CONNS   16u
#define MUX_STREAM_CAP  (MUX_MAX_RXFRAME + 64u)

static volatile int gMuxBsdReady = 0;

static void mux_configure_lo0(void)
{
    socket_t s = NULL;
    if (sock_socket(PF_INET, SOCK_DGRAM, 0, NULL, NULL, &s) != 0 || !s)
        return;
    struct in_aliasreq ifra;
    bzero(&ifra, sizeof(ifra));
    strlcpy(ifra.ifra_name, "lo0", sizeof(ifra.ifra_name));
    ifra.ifra_addr.sin_len    = sizeof(struct sockaddr_in);
    ifra.ifra_addr.sin_family = AF_INET;
    ifra.ifra_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ifra.ifra_mask.sin_len    = sizeof(struct sockaddr_in);
    ifra.ifra_mask.sin_family = AF_INET;
    ifra.ifra_mask.sin_addr.s_addr = htonl(0xff000000u);
    int r1 = sock_ioctl(s, SIOCAIFADDR, &ifra);

    struct ifreq ifr;
    bzero(&ifr, sizeof(ifr));
    strlcpy(ifr.ifr_name, "lo0", sizeof(ifr.ifr_name));
    int r2 = sock_ioctl(s, SIOCGIFFLAGS, &ifr);
    if (r2 == 0) {
        ifr.ifr_flags |= IFF_UP;
        r2 = sock_ioctl(s, SIOCSIFFLAGS, &ifr);
    }
    sock_close(s);
    printf("N31USBMux: lo0 127.0.0.1 configured (addr=%d up=%d)\n", r1, r2);
}

void n31_usbmux_bsd_ready(void)
{
    mux_configure_lo0();
    gMuxBsdReady = 1;
    printf("N31USBMux: BSD socket proxy ready (05ac:1293)\n");
}

static inline uint16_t be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static inline uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
}

static inline void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xffu);
}

static inline void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v & 0xffu);
}

static uint64_t mux_now_ns(void)
{
    uint64_t abst = mach_absolute_time();
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(abst, &ns);
    return ns;
}

static inline int seq_between(uint32_t v, uint32_t start, uint32_t end)
{
    return (uint32_t)(v - start) <= (uint32_t)(end - start);
}

struct mux_conn {
    socket_t sock;
    uint16_t host_port;
    uint16_t dev_port;
    uint32_t tx_seq;
    uint32_t rx_seq;
    uint32_t acked;
    uint32_t window;
    uint8_t  state; /* 0=free, 1=connecting, 2=send_synack, 3=open, 4=fin_wait, 5=pending_fin */
    uint32_t pending;
    uint32_t offset;
    uint32_t trace;
    uint64_t deadline;
    uint8_t  data[MUX_MAX_FRAME];
};

static struct mux_conn gConns[MUX_MAX_CONNS];
static uint8_t         gMuxRxBuf[MUX_STREAM_CAP];
static uint32_t        gMuxRxLen = 0;
static uint8_t         gTxFrame[MUX_MAX_FRAME];
static uint32_t        gLastEpoch = 0;
static int             gNegotiated = 0;
static int             gFinderReenumDone = 0;
static socket_t        gProbeSock = NULL;
static uint64_t        gNextProbeNs = 0;
static void            mux_reset_all(void);

extern void n31_usb_set_serial_udid(const char *udid40);

static uint32_t        gUdidReqSent = 0;
static char            gUdidRspBuf[1024];
static size_t          gUdidRspLen = 0;
static uint64_t        gUdidDeadlineNs = 0;

static int mux_send_udid_req(socket_t s)
{
    /* Query lockdownd GetValue("UniqueDeviceID") over loopback TCP 62078 before Finder
     * soft-reconnect so the USB iSerialNumber matches lockdownd's UDID on every iOS 1-10. */
    static const char kReqXml[] =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
        "<plist version=\"1.0\"><dict>"
        "<key>Label</key><string>usbmux</string>"
        "<key>ProtocolVersion</key><string>2</string>"
        "<key>Request</key><string>GetValue</string>"
        "<key>Key</key><string>UniqueDeviceID</string>"
        "</dict></plist>";
    uint32_t xlen = (uint32_t)(sizeof(kReqXml) - 1);
    uint8_t pkt[512];
    if (xlen + 4u > sizeof(pkt)) return 0;
    pkt[0] = (uint8_t)((xlen >> 24) & 0xffu);
    pkt[1] = (uint8_t)((xlen >> 16) & 0xffu);
    pkt[2] = (uint8_t)((xlen >> 8) & 0xffu);
    pkt[3] = (uint8_t)(xlen & 0xffu);
    bcopy(kReqXml, pkt + 4, xlen);

    struct msghdr mh;
    struct iovec iov;
    size_t sent = 0;
    bzero(&mh, sizeof(mh));
    iov.iov_base = pkt;
    iov.iov_len  = xlen + 4u;
    mh.msg_iov = &iov;
    mh.msg_iovlen = 1;
    int src = sock_send(s, &mh, MSG_DONTWAIT, &sent);
    return (src == 0 && sent == xlen + 4u) ? 1 : 0;
}

/* Non-blocking poll for lockdownd's GetValue reply. Returns 1 if UDID parsed,
 * -1 on EOF/error, 0 if still waiting (e.g. launchd cold-starting lockdownd on iOS 5-10). */
static int mux_poll_udid_rsp(socket_t s)
{
    while (gUdidRspLen + 1 < sizeof(gUdidRspBuf)) {
        struct msghdr mh;
        struct iovec iov;
        size_t n = 0;
        bzero(&mh, sizeof(mh));
        iov.iov_base = gUdidRspBuf + gUdidRspLen;
        iov.iov_len  = sizeof(gUdidRspBuf) - 1 - gUdidRspLen;
        mh.msg_iov = &iov;
        mh.msg_iovlen = 1;
        int rc = sock_receive(s, &mh, MSG_DONTWAIT, &n);
        if (rc == EWOULDBLOCK || rc == EAGAIN)
            return 0;
        if (rc != 0 || n == 0)
            return -1;
        gUdidRspLen += n;
        gUdidRspBuf[gUdidRspLen] = '\0';
        if (gUdidRspLen > 64) {
            for (size_t i = 4; i + 48 < gUdidRspLen; i++) {
                if (gUdidRspBuf[i] == '<' && gUdidRspBuf[i+1] == 's' && gUdidRspBuf[i+2] == 't' &&
                    gUdidRspBuf[i+3] == 'r' && gUdidRspBuf[i+4] == 'i' && gUdidRspBuf[i+5] == 'n' &&
                    gUdidRspBuf[i+6] == 'g' && gUdidRspBuf[i+7] == '>') {
                    const char *cand = gUdidRspBuf + i + 8;
                    int ok = (cand[40] == '<');
                    for (int k = 0; ok && k < 40; k++) {
                        char c = cand[k];
                        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F')))
                            ok = 0;
                    }
                    if (ok) {
                        n31_usb_set_serial_udid(cand);
                        return 1;
                    }
                }
            }
        }
    }
    return -1;
}

static void mux_finish_finder_reenum(void)
{
    if (gProbeSock) {
        sock_close(gProbeSock);
        gProbeSock = NULL;
    }
    gUdidReqSent = 0;
    gUdidRspLen = 0;
    gFinderReenumDone = 1;
    printf("N31USBMux: lockdownd:62078 is LIVE -> triggering 250ms USB soft-reconnect for macOS Finder!\n");
    mux_reset_all();
    n31_usb_mux_soft_reconnect();
}

static void mux_probe_lockdownd_for_finder(void)
{
    if (gFinderReenumDone)
        return;
    uint64_t now = mux_now_ns();
    if (gProbeSock) {
        if (gUdidReqSent) {
            int pr = mux_poll_udid_rsp(gProbeSock);
            if (pr == 1) {
                mux_finish_finder_reenum();
                return;
            }
            if (pr < 0 || now >= gUdidDeadlineNs) {
                printf("N31USBMux: udid wait ended (pr=%d got=%u)\n", pr, (unsigned)gUdidRspLen);
                mux_finish_finder_reenum();
                return;
            }
            return;
        }
        int soerr = 0;
        int slen = (int)sizeof(soerr);
        int rc = sock_getsockopt(gProbeSock, SOL_SOCKET, SO_ERROR, &soerr, &slen);
        if (rc || soerr) {
            sock_close(gProbeSock);
            gProbeSock = NULL;
            gNextProbeNs = now + 500000000ULL;
            return;
        }
        struct sockaddr_in peer;
        int plen = (int)sizeof(peer);
        if (sock_getpeername(gProbeSock, (struct sockaddr *)&peer, plen) == 0) {
            if (mux_send_udid_req(gProbeSock)) {
                gUdidReqSent = 1;
                gUdidRspLen = 0;
                gUdidDeadlineNs = now + 4000000000ULL;
                return;
            }
            mux_finish_finder_reenum();
            return;
        }
        if (now >= gNextProbeNs) {
            sock_close(gProbeSock);
            gProbeSock = NULL;
            gNextProbeNs = now + 500000000ULL;
        }
        return;
    }
    if (now < gNextProbeNs)
        return;
    if (sock_socket(PF_INET, SOCK_STREAM, IPPROTO_TCP, NULL, NULL, &gProbeSock) != 0 || !gProbeSock) {
        gProbeSock = NULL;
        gNextProbeNs = now + 1000000000ULL;
        return;
    }
    struct sockaddr_in sa;
    bzero(&sa, sizeof(sa));
    sa.sin_len    = sizeof(sa);
    sa.sin_family = AF_INET;
    sa.sin_port   = htons(62078);
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    int err = sock_connect(gProbeSock, (const struct sockaddr *)&sa, MSG_DONTWAIT);
    if (err == 0) {
        if (mux_send_udid_req(gProbeSock)) {
            gUdidReqSent = 1;
            gUdidRspLen = 0;
            gUdidDeadlineNs = now + 4000000000ULL;
            return;
        }
        mux_finish_finder_reenum();
        return;
    }
    if (err != EINPROGRESS) {
        sock_close(gProbeSock);
        gProbeSock = NULL;
        gNextProbeNs = now + 500000000ULL;
        return;
    }
    gNextProbeNs = now + 2000000000ULL;
}

static void conn_close(struct mux_conn *c)
{
    if (c->sock) {
        sock_close(c->sock);
    }
    bzero(c, sizeof(*c));
}

static void mux_reset_all(void)
{
    for (uint32_t i = 0; i < MUX_MAX_CONNS; i++)
        conn_close(&gConns[i]);
    gMuxRxLen = 0;
    gNegotiated = 0;
}

static int mux_send_version(void)
{
    uint8_t buf[20];
    bzero(buf, sizeof(buf));
    put32(buf + 0, 0u);  /* protocol = version */
    put32(buf + 4, 20u); /* length */
    put32(buf + 8, 1u);  /* major = 1 */
    return n31_usb_mux_tx_send(buf, sizeof(buf));
}

static int mux_send_tcp(uint16_t src_port, uint16_t dst_port,
                        uint32_t seq, uint32_t ack, uint8_t flags,
                        const void *payload, uint32_t payload_len, uint32_t window)
{
    if (payload_len > MUX_MAX_FRAME - 28u)
        return -1;
    bzero(gTxFrame, 28u);
    put32(gTxFrame + 0, 6u); /* protocol = TCP */
    put32(gTxFrame + 4, payload_len + 28u);
    put16(gTxFrame + 8, src_port);
    put16(gTxFrame + 10, dst_port);
    put32(gTxFrame + 12, seq);
    put32(gTxFrame + 16, ack);
    gTxFrame[20] = 0x50u; /* 20-byte TCP header */
    gTxFrame[21] = flags;
    put16(gTxFrame + 22, (uint16_t)(window >> 8));
    if (payload_len && payload)
        bcopy(payload, gTxFrame + 28u, payload_len);
    int rc = n31_usb_mux_tx_send(gTxFrame, payload_len + 28u);
    if (rc == -1) {
        extern int n31_usb_ep0_busy(void);
        if (n31_usb_ep0_busy()) {
            /* EP0 host tool is actively reading FB/log chunks; do not tear down USB! */
            return rc;
        }
        /* Bulk IN timed out mid-frame -> soft-reconnect so host usbmuxd never desyncs forever! */
        printf("N31USBMux: Bulk IN TX timeout (len=%u), triggering USB soft-reconnect\n", payload_len + 28u);
        mux_reset_all();
        n31_usb_mux_soft_reconnect();
    }
    return rc;
}

static uint32_t gMuxSynLogs = 0;

static int conn_send(struct mux_conn *c, uint8_t flags, const void *data, uint32_t len)
{
    uint32_t win = c->pending ? 0u : MUX_MAX_PAYLOAD;
    int rc = mux_send_tcp(c->dev_port, c->host_port, c->tx_seq, c->rx_seq,
                          flags, data, len, win);
    if (rc != 0)
        return 0;
    if (((flags & 2u) || len) && c->trace < 2u && gMuxSynLogs <= 4u) {
        c->trace++;
        printf("N31USBMux: tx port=%u flags=0x%02x seq=%u ack=%u bytes=%u\n",
               (unsigned)c->dev_port, (unsigned)flags, c->tx_seq, c->rx_seq, len);
    }
    c->tx_seq += len + ((flags & 3u) ? 1u : 0u);
    c->deadline = mux_now_ns() + 600000000000ULL;
    return 1;
}

static void reset_peer(uint16_t src, uint16_t dst, uint32_t seq, uint32_t ack,
                       uint8_t flags, uint32_t payload_len)
{
    uint32_t rseq = (flags & 16u) ? ack : 0u;
    uint32_t rack = seq + payload_len + ((flags & 3u) ? 1u : 0u);
    uint8_t  rflg = (flags & 16u) ? 4u : 20u; /* RST or RST|ACK */
    (void)mux_send_tcp(dst, src, rseq, rack, rflg, NULL, 0u, MUX_MAX_PAYLOAD);
}

/* Returns: -1 fatal/bad frame, 0 need more bytes or busy, >0 bytes consumed */
static int mux_handle_one(void)
{
    if (gMuxRxLen < 8u)
        return 0;
    uint32_t proto = be32(gMuxRxBuf + 0);
    uint32_t len   = be32(gMuxRxBuf + 4);
    if (len < 8u || len > MUX_MAX_RXFRAME)
        return -1;
    if (gMuxRxLen < len)
        return 0;

    const uint8_t *payload = gMuxRxBuf + 8u;
    uint32_t plen = len - 8u;

    if (proto == 0u) {
        if (plen != 12u)
            return -1;
        uint32_t major = be32(payload);
        for (uint32_t i = 0; i < MUX_MAX_CONNS; i++)
            conn_close(&gConns[i]);
        if (major != 1u && major != 2u)
            return -1;
        if (mux_send_version() == 0) {
            gNegotiated = 1;
            printf("N31USBMux: version handshake OK (host major=%u)\n", major);
        }
        return (int)len;
    }

    if (proto != 6u || plen < 20u || !gNegotiated)
        return -1;

    uint32_t hlen = ((uint32_t)(payload[12] >> 4)) * 4u;
    if (hlen < 20u || hlen > plen)
        return -1;

    uint16_t src   = be16(payload + 0);
    uint16_t dst   = be16(payload + 2);
    uint32_t seq   = be32(payload + 4);
    uint32_t ack   = be32(payload + 8);
    uint8_t  flags = payload[13];
    uint32_t win   = ((uint32_t)be16(payload + 14)) << 8;
    const uint8_t *tdata = payload + hlen;
    uint32_t tlen  = plen - hlen;

    struct mux_conn *c = NULL, *vacant = NULL;
    for (uint32_t i = 0; i < MUX_MAX_CONNS; i++) {
        if (gConns[i].state && gConns[i].host_port == src && gConns[i].dev_port == dst)
            c = &gConns[i];
        else if (!gConns[i].state && !vacant)
            vacant = &gConns[i];
    }

    if (flags & 4u) { /* RST */
        if (c) conn_close(c);
        return (int)len;
    }

    if ((flags & 2u) && !c) { /* SYN */
        if (!vacant || !dst || tlen) {
            reset_peer(src, dst, seq, ack, flags, tlen);
            return (int)len;
        }
        c = vacant;
        bzero(c, sizeof(*c));
        c->host_port = src;
        c->dev_port  = dst;
        c->rx_seq    = seq + 1u;
        c->window    = win ? win : MUX_MAX_FRAME;
        c->state     = 1;
        c->deadline  = mux_now_ns() + 10000000000ULL;

        if (++gMuxSynLogs <= 4u)
            printf("N31USBMux: SYN -> 127.0.0.1:%u (host=%u)\n", (unsigned)dst, (unsigned)src);
        if (sock_socket(PF_INET, SOCK_STREAM, IPPROTO_TCP, NULL, NULL, &c->sock) != 0) {
            conn_close(c);
            reset_peer(src, dst, seq, ack, flags, tlen);
            return (int)len;
        }
        struct sockaddr_in sa;
        bzero(&sa, sizeof(sa));
        sa.sin_len    = sizeof(sa);
        sa.sin_family = AF_INET;
        sa.sin_port   = htons(dst);
        sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        int err = sock_connect(c->sock, (const struct sockaddr *)&sa, MSG_DONTWAIT);
        if (err && err != EINPROGRESS) {
            printf("N31USBMux: connect 127.0.0.1:%u err=%d\n", (unsigned)dst, err);
            conn_close(c);
            reset_peer(src, dst, seq, ack, flags, tlen);
            return (int)len;
        }
        c->state = err ? 1 : 2;
        return (int)len;
    }

    if (!c) {
        reset_peer(src, dst, seq, ack, flags, tlen);
        return (int)len;
    }

    if (c->state < 3)
        return (int)len;

    if ((flags & 16u) && seq_between(ack, c->acked, c->tx_seq))
        c->acked = ack;
    c->window = win;

    if (c->state == 4) {
        if (flags & 1u) {
            c->rx_seq++;
            (void)conn_send(c, 16u, NULL, 0u); /* ACK peer's FIN cleanly */
            conn_close(c);
        } else if (c->acked == c->tx_seq) {
            conn_close(c);
        }
        return (int)len;
    }

    if (c->pending) {
        /* Never head-of-line block other connections in gMuxRxBuf! Re-send window=0 ACK
         * with unchanged rx_seq so host pauses ONLY this connection until pending drains. */
        (void)conn_send(c, 16u, NULL, 0u);
        return (int)len;
    }

    if (seq != c->rx_seq) {
        (void)conn_send(c, 16u, NULL, 0u);
        return (int)len;
    }

    if (tlen) {
        if (c->trace < 2u && gMuxSynLogs <= 4u) {
            c->trace++;
            printf("N31USBMux: rx port=%u seq=%u bytes=%u\n", (unsigned)c->dev_port, seq, tlen);
        }
        /* Fast path: try immediate non-blocking sock_send so other connections never stall */
        struct iovec iov;
        struct msghdr msg;
        iov.iov_base = (void *)tdata;
        iov.iov_len  = tlen;
        bzero(&msg, sizeof(msg));
        msg.msg_iov    = &iov;
        msg.msg_iovlen = 1;
        size_t sent = 0;
        int err = sock_send(c->sock, &msg, MSG_DONTWAIT, &sent);
        if (sent > tlen || (err && err != EWOULDBLOCK)) {
            (void)conn_send(c, 4u, NULL, 0u);
            conn_close(c);
            return (int)len;
        }
        if (sent == tlen) {
            c->rx_seq += tlen;
            if (flags & 1u) {
                c->rx_seq++;
                (void)conn_send(c, 17u, NULL, 0u);
                c->state = 4;
                c->deadline = mux_now_ns() + 5000000000ULL;
                (void)sock_shutdown(c->sock, SHUT_WR);
            } else {
                (void)conn_send(c, 16u, NULL, 0u);
            }
            return (int)len;
        }
        uint32_t rem = tlen - (uint32_t)sent;
        c->rx_seq += (uint32_t)sent;
        if (rem <= sizeof(c->data)) {
            bcopy(tdata + sent, c->data, rem);
            c->pending = rem;
            c->offset  = 0;
            if (flags & 1u)
                c->state = 5;
        }
        /* Advertise window=0 immediately so host pauses this stream while pending drains */
        (void)conn_send(c, 16u, NULL, 0u);
        return (int)len;
    }

    if (flags & 1u) { /* FIN */
        c->rx_seq++;
        (void)conn_send(c, 17u, NULL, 0u); /* FIN|ACK */
        c->state = 4;
        c->deadline = mux_now_ns() + 5000000000ULL;
        (void)sock_shutdown(c->sock, SHUT_WR);
        return (int)len;
    }

    c->deadline = mux_now_ns() + 600000000000ULL;
    return (int)len;
}

int n31_usbmux_is_active(void)
{
    if (!gMuxBsdReady || !gNegotiated) return 0;
    for (uint32_t i = 0; i < MUX_MAX_CONNS; i++) {
        if (gConns[i].state != 0) return 1;
    }
    return 0;
}

int n31_usbmux_poll(void)
{
    int did_work = 0;
    if (!gMuxBsdReady)
        return 0;

    uint32_t ep = n31_usb_mux_epoch();
    if (ep != gLastEpoch) {
        gLastEpoch = ep;
        mux_reset_all();
    }
    if (!n31_usb_mux_is_configured())
        return 0;

    /* Once lockdownd:62078 is listening, trigger a one-shot 250ms USB soft-reconnect
     * so macOS AMPDeviceDiscoveryAgent (which gave up after ECONNREFUSED at t=2s)
     * re-discovers 05ac:1293 immediately and surfaces the iPod touch in Finder! */
    if (!gFinderReenumDone) {
        mux_probe_lockdownd_for_finder();
        if (!n31_usb_mux_is_configured())
            return 1;
    }

    /* 1. Pull newly received USB Bulk OUT bytes into stream reassembly buffer */
    if (gMuxRxLen < MUX_STREAM_CAP) {
        uint32_t got = n31_usb_mux_rx_pop(gMuxRxBuf + gMuxRxLen, MUX_STREAM_CAP - gMuxRxLen);
        if (got) {
            gMuxRxLen += got;
            did_work = 1;
        }
    }

    /* 2. Decode and dispatch complete USBMux frames */
    while (gMuxRxLen >= 8u) {
        uint32_t f_proto = be32(gMuxRxBuf + 0);
        uint32_t f_len   = be32(gMuxRxBuf + 4);
        int consumed = mux_handle_one();
        if (consumed < 0) {
            printf("N31USBMux: bad frame proto=%u flen=%u slen=%u neg=%d, soft-reconnecting!\n",
                   f_proto, f_len, gMuxRxLen, gNegotiated);
            mux_reset_all();
            n31_usb_mux_soft_reconnect();
            break;
        }
        if (consumed == 0)
            break;
        gMuxRxLen -= (uint32_t)consumed;
        if (gMuxRxLen > 0)
            memmove(gMuxRxBuf, gMuxRxBuf + consumed, gMuxRxLen);
    }

    /* 3. Service all active loopback TCP sockets */
    uint64_t now = mux_now_ns();
    for (uint32_t i = 0; i < MUX_MAX_CONNS; i++) {
        struct mux_conn *c = &gConns[i];
        if (!c->state)
            continue;
        if (now >= c->deadline) {
            printf("N31USBMux: timeout port=%u state=%u\n", (unsigned)c->dev_port, (unsigned)c->state);
            (void)conn_send(c, 4u, NULL, 0u);
            conn_close(c);
            continue;
        }
        if (c->state == 1) {
            int soerr = 0;
            int slen = (int)sizeof(soerr);
            int rc = sock_getsockopt(c->sock, SOL_SOCKET, SO_ERROR, &soerr, &slen);
            if (rc || soerr) {
                printf("N31USBMux: connect failed port=%u rc=%d err=%d\n", (unsigned)c->dev_port, rc, soerr);
                (void)conn_send(c, 20u, NULL, 0u); /* RST|ACK */
                conn_close(c);
                continue;
            }
            struct sockaddr_in peer;
            int plen = (int)sizeof(peer);
            if (sock_getpeername(c->sock, (struct sockaddr *)&peer, plen) != 0)
                continue;
            c->state = 2;
            if (gMuxSynLogs <= 4u)
                printf("N31USBMux: connected 127.0.0.1:%u\n", (unsigned)c->dev_port);
        }
        if (c->state == 2) {
            if (conn_send(c, 18u, NULL, 0u)) /* SYN|ACK */
                c->state = 3;
            continue;
        }
        if (c->pending) {
            struct iovec iov;
            struct msghdr msg;
            iov.iov_base = c->data + c->offset;
            iov.iov_len  = c->pending - c->offset;
            bzero(&msg, sizeof(msg));
            msg.msg_iov    = &iov;
            msg.msg_iovlen = 1;
            size_t sent = 0;
            int err = sock_send(c->sock, &msg, MSG_DONTWAIT, &sent);
            if (sent > iov.iov_len || (err && err != EWOULDBLOCK)) {
                (void)conn_send(c, 4u, NULL, 0u);
                conn_close(c);
                continue;
            }
            c->offset += (uint32_t)sent;
            if (c->offset == c->pending) {
                c->rx_seq += c->pending;
                c->pending = c->offset = 0;
                if (c->state == 5) {
                    c->rx_seq++;
                    (void)conn_send(c, 17u, NULL, 0u);
                    c->state = 4;
                    (void)sock_shutdown(c->sock, SHUT_WR);
                } else {
                    (void)conn_send(c, 16u, NULL, 0u); /* ACK */
                }
            }
            continue;
        }
        if (c->state != 3 || c->acked != c->tx_seq || !c->window)
            continue;

        uint32_t want = c->window;
        if (want > MUX_MAX_FRAME - 28u)
            want = MUX_MAX_FRAME - 28u;
        struct iovec iov;
        struct msghdr msg;
        iov.iov_base = c->data;
        iov.iov_len  = want;
        bzero(&msg, sizeof(msg));
        msg.msg_iov    = &iov;
        msg.msg_iovlen = 1;
        size_t actual = 0;
        int err = sock_receive(c->sock, &msg, MSG_DONTWAIT, &actual);
        if (actual > 0) {
            /* Apple usbmuxd expects plain ACK (0x10) for data, never PSH */
            (void)conn_send(c, 16u, c->data, (uint32_t)actual);
            did_work = 1;
        } else if (err == 0) {
            if (conn_send(c, 17u, NULL, 0u)) /* FIN|ACK */
                c->state = 4;
            did_work = 1;
        } else if (err != EWOULDBLOCK) {
            (void)conn_send(c, 4u, NULL, 0u);
            conn_close(c);
        }
    }
    return did_work;
}

#endif /* BOARD_CONFIG_S5L8740_N31 */
