/*
 * n31_user_ethernet.c -- Userspace Ethernet (IOUserEthernetResource + kern_control
 *                        "com.apple.userspace_ethernet") for iOS 4.2.1 Bluetooth PAN-U
 *                        Personal Hotspot tethering on iPod nano 7G (N31).
 *
 * Implements the iOS 4.2.1 userspace Ethernet control-socket ABI:
 *   - kern_control socket "com.apple.userspace_ethernet"
 *   - setsockopt(fd, SYSPROTO_CONTROL, opt=12, &cookie, 8) binds socket <-> ifnet
 *   - Raw 14-byte-header Ethernet frames over ctl_send (RX) / ctl_enqueuedata (TX)
 *   - Standard Ethernet ifnet (en0/en1, IFT_ETHER, IFNET_FAMILY_ETHERNET, BPF DLT_EN10MB)
 *   - SIOCGIFMEDIA + SIOCSIFFLAGS + KEV_DL_LINK_ON/OFF for configd IPConfiguration DHCP
 */
#if defined(BOARD_CONFIG_S5L8740_N31) && !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/ioctl.h>
#include <sys/kern_control.h>
#include <sys/mbuf.h>
#include <sys/sockio.h>
#include <sys/socket.h>
#include <kern/locks.h>
#include <net/bpf.h>
#include <net/dlil.h>
#include <net/if.h>
#include <net/if_dl.h>
#include <net/ethernet.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/if_types.h>
#include <net/kpi_interface.h>

#define UETH_KCTL_NAME     "com.apple.userspace_ethernet"
#define UETH_SO_SET_COOKIE 12
#define UETH_MAX_IFACES    4
#define UETH_MAX_FRAME     1600

typedef void (*n31_ueth_notify_fn)(void *ctx, int enabled);

struct n31_ueth_if {
    int                in_use;
    uint64_t           cookie;
    uint32_t           unit;
    uint8_t            mac[ETHER_ADDR_LEN];
    ifnet_t            ifp;
    int                link_up;
    int                enabled;
    int                kctl_bound;
    u_int32_t          kctl_unit;
    n31_ueth_notify_fn notify_fn;
    void              *notify_ctx;
    uint64_t           tx_pkts;
    uint64_t           rx_pkts;
};

static lck_grp_t        *gUethLckGrp = NULL;
static lck_mtx_t        *gUethMtx    = NULL;
static kern_ctl_ref      gUethKctlRef = NULL;
static struct n31_ueth_if gUethIfs[UETH_MAX_IFACES];
static uint64_t          gNextCookie = 0x4E31455400000001ULL; /* "N1ET" */

static const uint8_t kEtherBcast[ETHER_ADDR_LEN] = {
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff
};

static struct n31_ueth_if *ueth_find_by_cookie_locked(uint64_t cookie)
{
    for (int i = 0; i < UETH_MAX_IFACES; i++) {
        if (gUethIfs[i].in_use && gUethIfs[i].cookie == cookie)
            return &gUethIfs[i];
    }
    return NULL;
}

static errno_t n31_ueth_output(ifnet_t ifp, mbuf_t m)
{
    struct n31_ueth_if *sc = (struct n31_ueth_if *)ifnet_softc(ifp);
    if (!sc || !m) {
        if (m) mbuf_freem(m);
        return EINVAL;
    }

    bpf_tap_out(ifp, DLT_EN10MB, m, NULL, 0);

    size_t len = mbuf_pkthdr_len(m);
    if (len < ETHER_HDR_LEN || len > UETH_MAX_FRAME) {
        mbuf_freem(m);
        return EMSGSIZE;
    }

    uint8_t buf[UETH_MAX_FRAME];
    if (mbuf_copydata(m, 0, len, buf) != 0) {
        mbuf_freem(m);
        return EIO;
    }
    mbuf_freem(m);

    kern_ctl_ref ref = NULL;
    u_int32_t kunit = 0;
    lck_mtx_lock(gUethMtx);
    if (sc->in_use && sc->kctl_bound && gUethKctlRef) {
        ref = gUethKctlRef;
        kunit = sc->kctl_unit;
        sc->tx_pkts++;
    }
    lck_mtx_unlock(gUethMtx);

    if (!ref)
        return ENETDOWN;

    errno_t err = ctl_enqueuedata(ref, kunit, buf, len, 0);
    if (err == 0) {
        struct ifnet_stat_increment_param st;
        bzero(&st, sizeof(st));
        st.packets_out = 1;
        st.bytes_out = (u_int32_t)len;
        ifnet_stat_increment(ifp, &st);
    }
    return err;
}

static errno_t n31_ueth_ioctl(ifnet_t ifp, unsigned long cmd, void *data)
{
    struct n31_ueth_if *sc = (struct n31_ueth_if *)ifnet_softc(ifp);
    if (!sc) return EINVAL;

    switch (cmd) {
    case SIOCSIFADDR:
        ifnet_set_flags(ifp, IFF_UP | IFF_RUNNING, IFF_UP | IFF_RUNNING);
        {
            n31_ueth_notify_fn fn = NULL;
            void *ctx = NULL;
            int notify = 0;
            lck_mtx_lock(gUethMtx);
            if (!sc->enabled) {
                sc->enabled = 1;
                fn = sc->notify_fn;
                ctx = sc->notify_ctx;
                notify = 1;
            }
            lck_mtx_unlock(gUethMtx);
            if (notify && fn) fn(ctx, 1);
        }
        return 0;

    case SIOCSIFFLAGS: {
        u_int16_t flags = ifnet_flags(ifp);
        int want_en = (flags & IFF_UP) ? 1 : 0;
        if (want_en)
            ifnet_set_flags(ifp, IFF_RUNNING, IFF_RUNNING);
        else
            ifnet_set_flags(ifp, 0, IFF_RUNNING);

        n31_ueth_notify_fn fn = NULL;
        void *ctx = NULL;
        int notify = 0;
        lck_mtx_lock(gUethMtx);
        if (sc->enabled != want_en) {
            sc->enabled = want_en;
            fn = sc->notify_fn;
            ctx = sc->notify_ctx;
            notify = 1;
        }
        lck_mtx_unlock(gUethMtx);
        if (notify && fn) fn(ctx, want_en);
        return 0;
    }

    case SIOCGIFMEDIA:
    case SIOCGIFMEDIA64: {
        struct ifmediareq *ifmr = (struct ifmediareq *)data;
        int up = 0;
        lck_mtx_lock(gUethMtx);
        up = sc->link_up;
        lck_mtx_unlock(gUethMtx);
        ifmr->ifm_current = IFM_ETHER | IFM_100_TX | IFM_FDX;
        ifmr->ifm_active  = IFM_ETHER | IFM_100_TX | IFM_FDX;
        ifmr->ifm_status  = IFM_AVALID | (up ? IFM_ACTIVE : 0);
        ifmr->ifm_mask    = 0;
        if (ifmr->ifm_count >= 1) {
            int media = IFM_ETHER | IFM_100_TX | IFM_FDX;
            if (cmd == SIOCGIFMEDIA64) {
                struct ifmediareq64 *ifmr64 = (struct ifmediareq64 *)data;
                if (ifmr64->ifmu_ulist)
                    (void)copyout(&media, ifmr64->ifmu_ulist, sizeof(media));
            } else {
                struct ifmediareq32 *ifmr32 = (struct ifmediareq32 *)data;
                if (ifmr32->ifmu_ulist)
                    (void)copyout(&media, CAST_USER_ADDR_T(ifmr32->ifmu_ulist), sizeof(media));
            }
        }
        ifmr->ifm_count = 1;
        return 0;
    }

    case SIOCSIFMTU: {
        struct ifreq *ifr = (struct ifreq *)data;
        if (ifr->ifr_mtu < 68 || ifr->ifr_mtu > ETHERMTU)
            return EINVAL;
        ifnet_set_mtu(ifp, ifr->ifr_mtu);
        return 0;
    }

    case SIOCADDMULTI:
    case SIOCDELMULTI:
        return 0;

    default:
        printf("N31UEth: unsupported ioctl en%u cmd=0x%lx\n", (unsigned)sc->unit, cmd);
        return EOPNOTSUPP;
    }
}

static void n31_ueth_detached(ifnet_t ifp)
{
    ifnet_release(ifp);
}

/* ---------------- kern_control "com.apple.userspace_ethernet" ---------------- */

static errno_t ueth_ctl_connect(kern_ctl_ref kctlref __unused,
                                struct sockaddr_ctl *sac,
                                void **unitinfo)
{
    /* Slot bound later via setsockopt(..., opt=12, &cookie, 8) */
    *unitinfo = (void *)(uintptr_t)sac->sc_unit;
    printf("N31UEth: kctl connect unit=%u\n", (unsigned)sac->sc_unit);
    return 0;
}

static errno_t ueth_ctl_disconnect(kern_ctl_ref kctlref __unused,
                                   u_int32_t unit,
                                   void *unitinfo __unused)
{
    lck_mtx_lock(gUethMtx);
    for (int i = 0; i < UETH_MAX_IFACES; i++) {
        if (gUethIfs[i].in_use && gUethIfs[i].kctl_bound && gUethIfs[i].kctl_unit == unit) {
            gUethIfs[i].kctl_bound = 0;
            gUethIfs[i].kctl_unit = 0;
            printf("N31UEth: kctl disconnect unit=%u (en%u tx=%llu rx=%llu)\n",
                   (unsigned)unit, (unsigned)gUethIfs[i].unit,
                   (unsigned long long)gUethIfs[i].tx_pkts,
                   (unsigned long long)gUethIfs[i].rx_pkts);
        }
    }
    lck_mtx_unlock(gUethMtx);
    return 0;
}

static errno_t ueth_ctl_setopt(kern_ctl_ref kctlref __unused,
                               u_int32_t unit,
                               void *unitinfo __unused,
                               int opt,
                               void *data,
                               size_t len)
{
    if (opt == UETH_SO_SET_COOKIE) {
        if (!data || len < sizeof(uint64_t))
            return EINVAL;
        uint64_t cookie = 0;
        bcopy(data, &cookie, sizeof(cookie));
        lck_mtx_lock(gUethMtx);
        struct n31_ueth_if *sc = ueth_find_by_cookie_locked(cookie);
        if (!sc) {
            lck_mtx_unlock(gUethMtx);
            printf("N31UEth: kctl setopt cookie=0x%llx NOT FOUND\n", (unsigned long long)cookie);
            return ENOENT;
        }
        sc->kctl_bound = 1;
        sc->kctl_unit = unit;
        u_int32_t ifunit = sc->unit;
        lck_mtx_unlock(gUethMtx);
        printf("N31UEth: kctl unit=%u bound to en%u (cookie=0x%llx)\n",
               (unsigned)unit, (unsigned)ifunit, (unsigned long long)cookie);
        return 0;
    }
    return ENOPROTOOPT;
}

static errno_t ueth_ctl_send(kern_ctl_ref kctlref __unused,
                             u_int32_t unit,
                             void *unitinfo __unused,
                             mbuf_t m,
                             int flags __unused)
{
    ifnet_t ifp = NULL;
    lck_mtx_lock(gUethMtx);
    for (int i = 0; i < UETH_MAX_IFACES; i++) {
        if (gUethIfs[i].in_use && gUethIfs[i].kctl_bound && gUethIfs[i].kctl_unit == unit) {
            ifp = gUethIfs[i].ifp;
            gUethIfs[i].rx_pkts++;
            break;
        }
    }
    lck_mtx_unlock(gUethMtx);

    if (!ifp) {
        mbuf_freem(m);
        return ENOTCONN;
    }

    size_t total = mbuf_pkthdr_len(m);
    if (total < ETHER_HDR_LEN) {
        mbuf_freem(m);
        return EINVAL;
    }
    if (mbuf_pullup(&m, ETHER_HDR_LEN) != 0) {
        return ENOMEM;
    }

    struct ether_header eh;
    bcopy(mbuf_data(m), &eh, ETHER_HDR_LEN);
    mbuf_pkthdr_setheader(m, mbuf_data(m));
    mbuf_pkthdr_setrcvif(m, ifp);
    mbuf_adj(m, ETHER_HDR_LEN);

    bpf_tap_in(ifp, DLT_EN10MB, m, &eh, ETHER_HDR_LEN);

    struct ifnet_stat_increment_param st;
    bzero(&st, sizeof(st));
    st.packets_in = 1;
    st.bytes_in = (u_int32_t)total;
    errno_t err = ifnet_input(ifp, m, &st);
    if (err != 0) {
        mbuf_freem(m);
    }
    return 0;
}

/* ---------------- C API called by IOKit IOUserEthernetResource ---------------- */

int n31_ueth_create(const uint8_t mac[6],
                    n31_ueth_notify_fn notify_fn,
                    void *notify_ctx,
                    uint64_t *out_cookie,
                    uint32_t *out_unit)
{
    if (!gUethMtx) return ENXIO;
    lck_mtx_lock(gUethMtx);
    struct n31_ueth_if *sc = NULL;
    int slot = -1;
    for (int i = 0; i < UETH_MAX_IFACES; i++) {
        if (!gUethIfs[i].in_use) {
            sc = &gUethIfs[i];
            slot = i;
            break;
        }
    }
    if (!sc) {
        lck_mtx_unlock(gUethMtx);
        return ENOMEM;
    }
    bzero(sc, sizeof(*sc));
    sc->in_use = 1;
    sc->cookie = gNextCookie++;
    sc->unit = (uint32_t)slot;
    sc->link_up = 1; /* Avoid IPConfiguration 1.0s LinkInactiveWaitTimeSeconds teardown during BNEP setup */
    bcopy(mac, sc->mac, ETHER_ADDR_LEN);
    sc->notify_fn = notify_fn;
    sc->notify_ctx = notify_ctx;
    uint64_t cookie = sc->cookie;
    lck_mtx_unlock(gUethMtx);

    char uid[16];
    snprintf(uid, sizeof(uid), "n31en%u", (unsigned)slot);

    struct ifnet_init_params p;
    bzero(&p, sizeof(p));
    p.uniqueid       = uid;
    p.uniqueid_len   = (u_int32_t)strlen(uid);
    p.name           = "en";
    p.unit           = (u_int32_t)slot;
    p.family         = IFNET_FAMILY_ETHERNET;
    p.type           = IFT_ETHER;
    p.output         = n31_ueth_output;
    p.demux          = ether_demux;
    p.add_proto      = ether_add_proto;
    p.del_proto      = ether_del_proto;
    p.check_multi    = ether_check_multi;
    p.framer         = ether_frameout;
    p.softc          = sc;
    p.ioctl          = n31_ueth_ioctl;
    p.detach         = n31_ueth_detached;
    p.broadcast_addr = kEtherBcast;
    p.broadcast_len  = ETHER_ADDR_LEN;

    ifnet_t ifp = NULL;
    errno_t err = ifnet_allocate(&p, &ifp);
    if (err != 0) {
        lck_mtx_lock(gUethMtx);
        sc->in_use = 0;
        lck_mtx_unlock(gUethMtx);
        printf("N31UEth: ifnet_allocate failed err=%d\n", err);
        return err;
    }

    ifnet_set_mtu(ifp, ETHERMTU);
    ifnet_set_flags(ifp, IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST, 0xffff);
    ifnet_set_addrlen(ifp, ETHER_ADDR_LEN);
    ifnet_set_hdrlen(ifp, ETHER_HDR_LEN);
    ifnet_set_baudrate(ifp, 3000000u); /* 3 Mbps EDR */

    struct sockaddr_dl lladdr;
    bzero(&lladdr, sizeof(lladdr));
    lladdr.sdl_len    = sizeof(lladdr);
    lladdr.sdl_family = AF_LINK;
    lladdr.sdl_type   = IFT_ETHER;
    lladdr.sdl_alen   = ETHER_ADDR_LEN;
    bcopy(mac, LLADDR(&lladdr), ETHER_ADDR_LEN);

    err = ifnet_attach(ifp, &lladdr);
    if (err != 0) {
        ifnet_release(ifp);
        lck_mtx_lock(gUethMtx);
        sc->in_use = 0;
        lck_mtx_unlock(gUethMtx);
        printf("N31UEth: ifnet_attach failed err=%d\n", err);
        return err;
    }

    bpfattach(ifp, DLT_EN10MB, ETHER_HDR_LEN);

    lck_mtx_lock(gUethMtx);
    sc->ifp = ifp;
    lck_mtx_unlock(gUethMtx);

    if (out_cookie) *out_cookie = cookie;
    if (out_unit)   *out_unit   = (uint32_t)slot;

    printf("N31UEth: created en%u mac=%02x:%02x:%02x:%02x:%02x:%02x cookie=0x%llx\n",
           (unsigned)slot, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
           (unsigned long long)cookie);
    return 0;
}

int n31_ueth_set_link(uint64_t cookie, int up)
{
    if (!gUethMtx) return ENXIO;
    ifnet_t ifp = NULL;
    uint32_t unit = 0;
    lck_mtx_lock(gUethMtx);
    struct n31_ueth_if *sc = ueth_find_by_cookie_locked(cookie);
    if (sc && sc->ifp) {
        sc->link_up = up ? 1 : 0;
        ifp = sc->ifp;
        unit = sc->unit;
    }
    lck_mtx_unlock(gUethMtx);
    if (!ifp) return ENOENT;

    printf("N31UEth: en%u link %s\n", (unsigned)unit, up ? "UP" : "DOWN");
    if (up) {
        /* Force Link OFF -> ON edge so IPConfiguration immediately restarts DHCP once BNEP is forwarding */
        dlil_post_msg(ifp, KEV_DL_SUBCLASS, KEV_DL_LINK_OFF, NULL, 0);
        dlil_post_msg(ifp, KEV_DL_SUBCLASS, KEV_DL_LINK_ON, NULL, 0);
    } else {
        dlil_post_msg(ifp, KEV_DL_SUBCLASS, KEV_DL_LINK_OFF, NULL, 0);
    }
    return 0;
}

int n31_ueth_is_enabled(uint64_t cookie)
{
    if (!gUethMtx) return 0;
    int en = 0;
    lck_mtx_lock(gUethMtx);
    struct n31_ueth_if *sc = ueth_find_by_cookie_locked(cookie);
    if (sc) en = sc->enabled;
    lck_mtx_unlock(gUethMtx);
    return en;
}

void n31_ueth_destroy(uint64_t cookie)
{
    if (!gUethMtx) return;
    ifnet_t ifp = NULL;
    uint32_t unit = 0;
    lck_mtx_lock(gUethMtx);
    struct n31_ueth_if *sc = ueth_find_by_cookie_locked(cookie);
    if (sc) {
        ifp = sc->ifp;
        unit = sc->unit;
        sc->ifp = NULL;
        sc->in_use = 0;
        sc->kctl_bound = 0;
        sc->notify_fn = NULL;
        sc->notify_ctx = NULL;
    }
    lck_mtx_unlock(gUethMtx);
    if (ifp) {
        printf("N31UEth: destroying en%u\n", (unsigned)unit);
        (void)ifnet_detach(ifp);
    }
}

void n31_user_ethernet_init(void)
{
    gUethLckGrp = lck_grp_alloc_init("n31_ueth", LCK_GRP_ATTR_NULL);
    gUethMtx    = lck_mtx_alloc_init(gUethLckGrp, LCK_ATTR_NULL);

    struct kern_ctl_reg reg;
    bzero(&reg, sizeof(reg));
    strlcpy(reg.ctl_name, UETH_KCTL_NAME, sizeof(reg.ctl_name));
    reg.ctl_flags      = 0; /* BTServer runs as UserName=mobile (UID 501), NOT root! */
    reg.ctl_sendsize   = 65536;
    reg.ctl_recvsize   = 65536;
    reg.ctl_connect    = ueth_ctl_connect;
    reg.ctl_disconnect = ueth_ctl_disconnect;
    reg.ctl_send       = ueth_ctl_send;
    reg.ctl_setopt     = ueth_ctl_setopt;

    errno_t err = ctl_register(&reg, &gUethKctlRef);
    printf("N31UEth: registered kctl '%s' err=%d\n", UETH_KCTL_NAME, err);
}

#endif /* BOARD_CONFIG_S5L8740_N31 */
