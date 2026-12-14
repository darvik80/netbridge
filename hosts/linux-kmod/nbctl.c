// SPDX-License-Identifier: MIT
/**
 * @file nbctl.c
 * @brief Command line client of the netbridge kernel host.
 *
 * What the userspace daemon used to print, and accept on its own command line, is
 * reached here through the generic netlink family the module registers: one socket, no
 * control file, no shared state, and no path into the driver besides the commands the
 * family defines. Plain libc is all it links against, so the tool fits a small rootfs
 * and needs no netlink library.
 *
 * The Wi-Fi passphrase is never an argument. It is typed at the terminal with echo off,
 * or read from a file the caller owns, and the buffer that held it is cleared before the
 * request is even sent.
 */

#define _GNU_SOURCE

#include <errno.h>
#include <net/if.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <linux/genetlink.h>
#include <linux/if_ether.h>
#include <linux/netlink.h>
#include <sys/socket.h>
#include <sys/time.h>

#include "nb_uapi.h"
#include "net_link_wire.h"

#define NB_BUF_SIZE	8192u
#define NB_REPLY_S	20

/* The uapi headers define the attribute layout but none of the walking helpers, and
 * pulling in a netlink library for four macros would cost the rootfs more than it saves.
 */
#define NA_HDRLEN	((int)sizeof(struct nlattr))
#define NA_DATA(nla)	((char *)(nla) + NA_HDRLEN)
#define NA_LEN(nla)	((int)((nla)->nla_len - NA_HDRLEN))
#define NA_ALIGN(len)	(((len) + 3) & ~3)
#define GE_HDRLEN	NLMSG_ALIGN(sizeof(struct genlmsghdr))

struct nl {
	int fd;
	uint32_t seq;
	uint32_t family;
	uint32_t mcast;
};

struct request {
	char buf[NB_BUF_SIZE];
	struct nlmsghdr *nh;
	char *cur;
	size_t left;
};

/** @brief One received datagram, walked message by message. */
struct reply {
	char buf[NB_BUF_SIZE];
	ssize_t len;
	size_t off;
	int error;
};

struct attr_iter {
	struct nlattr *nla;
	size_t rem;
};

/* -------------------------------------------------------------------- diagnostics */

static void fail(const char *fmt, ...)
	__attribute__((format(printf, 1, 2), noreturn));

static void fail(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	fputs("nbctl: ", stderr);
	vfprintf(stderr, fmt, ap);
	fputc('\n', stderr);
	va_end(ap);
	exit(2);
}

/** @brief Report a transport failure and stop, with the errno the caller ran into. */
static void checked(int ret, const char *what)
{
	if (ret)
		fail("%s: %s", what, strerror(-ret));
}

/* ------------------------------------------------------------------- requests */

static void req_begin(struct nl *nl, struct request *rq, int type, uint8_t cmd)
{
	struct nlmsghdr *nh = (struct nlmsghdr *)rq->buf;
	struct genlmsghdr *gh = (struct genlmsghdr *)NLMSG_DATA(nh);

	memset(rq->buf, 0, sizeof(rq->buf));
	nh->nlmsg_len = NLMSG_HDRLEN + GE_HDRLEN;
	nh->nlmsg_type = type;
	nh->nlmsg_flags = NLM_F_REQUEST;
	nh->nlmsg_seq = nl->seq++;
	gh->cmd = cmd;
	gh->version = NB_GENL_VERSION;
	rq->nh = nh;
	rq->cur = rq->buf + nh->nlmsg_len;
	rq->left = sizeof(rq->buf) - nh->nlmsg_len;
}

static void nla_put(struct request *rq, int type, int len, const void *data)
{
	int total = NA_HDRLEN + NA_ALIGN(len);
	struct nlattr *nla;

	if ((size_t)total > rq->left)
		fail("the request does not fit the netlink buffer");
	nla = (struct nlattr *)rq->cur;
	nla->nla_type = type;
	nla->nla_len = NA_HDRLEN + len;
	if (len)
		memcpy(NA_DATA(nla), data, len);
	rq->cur += total;
	rq->left -= total;
	rq->nh->nlmsg_len += total;
}

static void nla_u8(struct request *rq, int type, uint8_t v)
{
	nla_put(rq, type, sizeof(v), &v);
}

static void nla_u32(struct request *rq, int type, uint32_t v)
{
	nla_put(rq, type, sizeof(v), &v);
}

static void nla_str(struct request *rq, int type, const char *s)
{
	nla_put(rq, type, (int)strlen(s) + 1, s);
}

/**
 * @brief Credential fields go out as the bytes themselves.
 *
 * The module reads them with their length, so a terminating NUL would reach the bridge
 * as part of the SSID or the passphrase.
 */
static void nla_bytes(struct request *rq, int type, const char *s)
{
	nla_put(rq, type, (int)strlen(s), s);
}

static int nl_talk(struct nl *nl, struct request *rq, struct reply *rp)
{
	struct sockaddr_nl dst = { .nl_family = AF_NETLINK };
	ssize_t n;

	if (sendto(nl->fd, rq->buf, rq->nh->nlmsg_len, 0, (struct sockaddr *)&dst,
		   sizeof(dst)) < 0)
		return -errno;

	n = recv(nl->fd, rp->buf, sizeof(rp->buf), 0);
	if (n < 0)
		return -errno;
	rp->len = n;
	rp->off = 0;
	rp->error = 0;

	return 0;
}

/* -------------------------------------------------------------------- replies */

/** @brief Next whole message of the datagram, or NULL once it is exhausted. */
static struct nlmsghdr *reply_msg(struct reply *rp)
{
	while (rp->off + NLMSG_HDRLEN <= (size_t)rp->len) {
		struct nlmsghdr *nh = (struct nlmsghdr *)(rp->buf + rp->off);
		size_t left = (size_t)rp->len - rp->off;

		if (nh->nlmsg_len < NLMSG_HDRLEN || (size_t)nh->nlmsg_len > left)
			break;
		rp->off += NLMSG_ALIGN(nh->nlmsg_len);
		if (nh->nlmsg_type == NLMSG_ERROR) {
			rp->error = ((struct nlmsgerr *)NLMSG_DATA(nh))->error;
			return NULL;
		}
		if (nh->nlmsg_type == NLMSG_DONE)
			return NULL;

		return nh;
	}

	return NULL;
}

static void iter_begin(struct attr_iter *it, const struct nlmsghdr *nh)
{
	it->nla = (struct nlattr *)((char *)NLMSG_DATA(nh) + GE_HDRLEN);
	it->rem = (size_t)nh->nlmsg_len - (size_t)(NLMSG_HDRLEN + GE_HDRLEN);
}

static void iter_nested(struct attr_iter *it, const struct nlattr *nla)
{
	it->nla = (struct nlattr *)NA_DATA(nla);
	it->rem = (size_t)NA_LEN(nla);
}

static struct nlattr *iter_next(struct attr_iter *it)
{
	struct nlattr *cur = it->nla;
	size_t step;

	if (it->rem < (size_t)NA_HDRLEN || cur->nla_len < NA_HDRLEN ||
	    (size_t)cur->nla_len > it->rem)
		return NULL;
	step = NA_ALIGN(cur->nla_len);
	it->nla = (struct nlattr *)((char *)cur + step);
	it->rem -= step;

	return cur;
}

/**
 * @brief Send @p rq and index the attributes of the reply it produces.
 *
 * The returned pointers live inside @p rp, which therefore belongs to the caller.
 * A command that repeats one attribute - the scan nests one record per network -
 * walks the message itself, because an index can hold only one entry per type.
 */
static int nb_call(struct nl *nl, struct request *rq, struct reply *rp,
		   struct nlattr **a)
{
	struct attr_iter it;
	struct nlmsghdr *nh;
	struct nlattr *nla;
	int ret;

	memset(a, 0, (NB_A_MAX + 1) * sizeof(*a));
	ret = nl_talk(nl, rq, rp);
	if (ret)
		return ret;

	nh = reply_msg(rp);
	if (!nh)
		return rp->error ? rp->error : -ENODATA;

	iter_begin(&it, nh);
	while ((nla = iter_next(&it))) {
		int type = nla->nla_type & NLA_TYPE_MASK;

		if (type >= 0 && type <= NB_A_MAX)
			a[type] = nla;
	}

	return 0;
}

static uint8_t get_u8(const struct nlattr *nla, uint8_t fallback)
{
	return nla && NA_LEN(nla) >= 1 ? (uint8_t)*NA_DATA(nla) : fallback;
}

static uint16_t get_u16(const struct nlattr *nla, uint16_t fallback)
{
	return nla && NA_LEN(nla) >= 2 ? *(uint16_t *)NA_DATA(nla) : fallback;
}

static uint32_t get_u32(const struct nlattr *nla, uint32_t fallback)
{
	return nla && NA_LEN(nla) >= 4 ? *(uint32_t *)NA_DATA(nla) : fallback;
}

static void get_str(const struct nlattr *nla, char *out, size_t cap)
{
	size_t n;

	out[0] = '\0';
	if (!nla || NA_LEN(nla) <= 0)
		return;
	n = (size_t)NA_LEN(nla);
	if (n > cap - 1u)
		n = cap - 1u;
	memcpy(out, NA_DATA(nla), n);
	out[n] = '\0';
}

static void put_mac(char *out, size_t cap, const struct nlattr *nla)
{
	const uint8_t *m;

	if (!nla || NA_LEN(nla) < ETH_ALEN) {
		snprintf(out, cap, "none");
		return;
	}
	m = (const uint8_t *)NA_DATA(nla);
	snprintf(out, cap, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3],
		 m[4], m[5]);
}

/* ------------------------------------------------------------------ discovery */

static int nl_open(struct nl *nl)
{
	struct sockaddr_nl sa = { .nl_family = AF_NETLINK, .nl_pid = getpid() };
	struct timeval tv = { .tv_sec = NB_REPLY_S };
	int ret;

	nl->fd = socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_GENERIC);
	if (nl->fd < 0)
		return -errno;
	if (bind(nl->fd, (struct sockaddr *)&sa, sizeof(sa))) {
		ret = -errno;
		close(nl->fd);
		return ret;
	}
	setsockopt(nl->fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	nl->seq = 1;
	nl->family = 0;
	nl->mcast = 0;

	return 0;
}

/** @brief Look the family id and the group id of "events" up in the control family. */
static void nl_resolve(struct nl *nl)
{
	struct request rq;
	struct reply rp;
	struct attr_iter it, grps, fields;
	struct nlmsghdr *nh;
	struct nlattr *nla;

	req_begin(nl, &rq, GENL_ID_CTRL, CTRL_CMD_GETFAMILY);
	nla_str(&rq, CTRL_ATTR_FAMILY_NAME, NB_GENL_FAMILY_NAME);
	if (nl_talk(nl, &rq, &rp) < 0)
		fail("cannot reach the netlink control socket: %s", strerror(errno));

	nh = reply_msg(&rp);
	if (!nh)
		fail("family \"%s\" is not registered; load the netbridge module",
		     NB_GENL_FAMILY_NAME);

	iter_begin(&it, nh);
	while ((nla = iter_next(&it))) {
		switch (nla->nla_type & NLA_TYPE_MASK) {
		case CTRL_ATTR_FAMILY_ID:
			nl->family = get_u32(nla, 0);
			break;
		case CTRL_ATTR_MCAST_GROUPS:
			iter_nested(&grps, nla);
			while ((nla = iter_next(&grps))) {
				uint32_t id = 0;
				int wanted = 0;
				char name[32];

				iter_nested(&fields, nla);
				while ((nla = iter_next(&fields))) {
					if ((nla->nla_type & NLA_TYPE_MASK) ==
					    CTRL_ATTR_MCAST_GRP_ID)
						id = get_u32(nla, 0);
					if ((nla->nla_type & NLA_TYPE_MASK) ==
					    CTRL_ATTR_MCAST_GRP_NAME) {
						get_str(nla, name, sizeof(name));
						wanted = !strcmp(name, NB_GENL_MCGROUP);
					}
				}
				if (wanted)
					nl->mcast = id;
			}
			break;
		default:
			break;
		}
	}

	if (!nl->family)
		fail("family \"%s\" has no id", NB_GENL_FAMILY_NAME);
}

/** @brief Accept either an interface name or the index `ip -o link` prints. */
static uint32_t ifindex_of(const char *arg)
{
	char *end;
	unsigned long v;

	if (!arg || !*arg)
		fail("an interface name or index is required");
	v = strtoul(arg, &end, 10);
	if (*end == '\0' && v != 0ul)
		return (uint32_t)v;
	v = if_nametoindex(arg);
	if (!v)
		fail("\"%s\" is not a network interface", arg);

	return (uint32_t)v;
}

/* ---------------------------------------------------------------------- printing */

static const char *wifi_state_name(uint8_t st)
{
	switch (st) {
	case NB_WIFI_UNCONFIGURED:
		return "unconfigured";
	case NB_WIFI_IDLE:
		return "idle";
	case NB_WIFI_CONNECTING:
		return "connecting";
	case NB_WIFI_CONNECTED:
		return "connected";
	default:
		return "unknown";
	}
}

static void print_features(uint16_t f)
{
	if (!f) {
		fputs(" none", stdout);
		return;
	}
	if (f & NB_FEATURE_BAUD)
		fputs(" baud", stdout);
	if (f & NB_FEATURE_LOG)
		fputs(" log", stdout);
	if (f & NB_FEATURE_STATS)
		fputs(" stats", stdout);
	if (f & NB_FEATURE_OTA)
		fputs(" ota", stdout);
	if (f & NB_FEATURE_SPI)
		fputs(" spi", stdout);
}

static void print_wifi(struct nlattr *const a[])
{
	char ssid[40] = "", ip[24] = "", bssid[24] = "";
	uint8_t st = get_u8(a[NB_A_WIFI_STATE], NB_WIFI_UNCONFIGURED);

	get_str(a[NB_A_SSID], ssid, sizeof(ssid));
	get_str(a[NB_A_IP], ip, sizeof(ip));
	put_mac(bssid, sizeof(bssid), a[NB_A_BSSID]);

	printf("  wifi   : %s", wifi_state_name(st));
	if (ssid[0])
		printf(" \"%s\"", ssid);
	if (st == NB_WIFI_CONNECTED)
		printf(" rssi %d ch %u ip %s bssid %s",
		       (int)(int8_t)get_u8(a[NB_A_RSSI], 0),
		       get_u8(a[NB_A_CHANNEL], 0), ip[0] ? ip : "-", bssid);
	else
		printf(" reason %u", get_u8(a[NB_A_WIFI_REASON], 0));
	putchar('\n');
}

/** @brief The picture the driver has of its own side of the link. */
static void print_status(struct nlattr *const a[])
{
	char ifname[IFNAMSIZ] = "", mac[24] = "", transport[8] = "", line[40] = "";
	uint32_t fw = get_u32(a[NB_A_PEER_FW], 0);
	uint32_t rate = get_u32(a[NB_A_BAUD], 0);
	int spi;

	get_str(a[NB_A_IFNAME], ifname, sizeof(ifname));
	get_str(a[NB_A_TRANSPORT], transport, sizeof(transport));
	put_mac(mac, sizeof(mac), a[NB_A_MAC]);
	/* An older driver does not name its line, and the only one there was is UART. */
	spi = transport[0] == 'S' || transport[0] == 's';
	if (!transport[0])
		strcpy(transport, "UART");

	/* The bridge clocks an SPI target, so the host reports the transfer clock it is
	 * sized for rather than a rate it could ever change. */
	snprintf(line, sizeof(line), spi ? "%s %u Hz (fixed)" : "%s %u baud",
		 transport, rate);

	printf("%s: %s\n", ifname[0] ? ifname : "?",
	       get_u8(a[NB_A_READY], 0) ? "link up" : "link down");
	printf("  line   : %s, peer fw %u.%u.%u, credit %u, features:", line,
	       (fw >> 16) & 0xFFu, (fw >> 8) & 0xFFu, fw & 0xFFu,
	       get_u16(a[NB_A_TX_CREDIT], 0));
	print_features(get_u16(a[NB_A_PEER_FEATURES], 0));
	putchar('\n');
	printf("  address: %s%s, auto baud %s\n", mac,
	       get_u8(a[NB_A_FIXED_MAC], 0) ? " (from device tree)" : "",
	       spi ? "n/a" : (get_u8(a[NB_A_AUTO_BAUD], 0) ? "on" : "off"));
	printf("  counts : rx %u tx %u pong %u crc %u over %u fifo %u log %u stalls %u restarts %u\n",
	       get_u32(a[NB_A_RX_FRAMES], 0), get_u32(a[NB_A_TX_FRAMES], 0),
	       get_u32(a[NB_A_PONGS], 0), get_u32(a[NB_A_CRC_ERRORS], 0),
	       get_u32(a[NB_A_OVERSIZE], 0), get_u32(a[NB_A_FIFO_DROPS], 0),
	       get_u32(a[NB_A_LOG_DROPS], 0), get_u32(a[NB_A_CREDIT_STALLS], 0),
	       get_u32(a[NB_A_RESTARTS], 0));
	if (get_u8(a[NB_A_NEEDS_PROVISION], 0))
		printf("  note   : the bridge holds no Wi-Fi credentials; run \"nbctl provision %s\"\n",
		       ifname);
	if (get_u8(a[NB_A_REQ_PENDING], 0))
		printf("  note   : a control request is waiting for its reply\n");
	print_wifi(a);
}

/** @brief The counters the bridge keeps, which the local ones cannot see. */
static void print_peer_stats(const struct nlattr *nla)
{
	struct nb_link_stats st;

	if (!nla || NA_LEN(nla) < (int)sizeof(st))
		fail("the reply carries no peer statistics");
	memcpy(&st, NA_DATA(nla), sizeof(st));

	printf("  peer   : frames %u crc %u over %u rx %u tx %u windows %u resets %u\n",
	       st.frames, st.crc_errors, st.oversize, st.rx_bytes, st.tx_bytes,
	       st.windows, st.resets);
	printf("           rtt %u us, uptime %u s, credit %u, heap %u free (min %u)\n",
	       st.rtt_us, st.uptime_s, st.tx_credit, st.heap_free, st.heap_min_free);
}

static void print_event(struct nlattr *const a[])
{
	static const char *const names[] = {
		[NB_GENL_EVENT_LINK_UP] = "link up",
		[NB_GENL_EVENT_LINK_DOWN] = "link down",
		[NB_GENL_EVENT_WIFI_UP] = "Wi-Fi up",
		[NB_GENL_EVENT_WIFI_DOWN] = "Wi-Fi down",
		[NB_GENL_EVENT_PROVISION] = "needs provisioning",
	};
	char ifname[IFNAMSIZ] = "";
	uint8_t event = get_u8(a[NB_A_EVENT], 0);

	get_str(a[NB_A_IFNAME], ifname, sizeof(ifname));
	printf("%s: %s\n", ifname[0] ? ifname : "?",
	       event < sizeof(names) / sizeof(names[0]) && names[event] ? names[event]
								       : "event");
	if (event == NB_GENL_EVENT_WIFI_UP || event == NB_GENL_EVENT_WIFI_DOWN)
		print_wifi(a);
	fflush(stdout);
}

/* ---------------------------------------------------------------------- commands */

static void cmd_status(struct nl *nl, const char *dev)
{
	struct request rq;
	struct reply rp;
	struct nlattr *a[NB_A_MAX + 1];
	int ret;

	req_begin(nl, &rq, nl->family, NB_GENL_CMD_STATUS);
	nla_u32(&rq, NB_A_IFINDEX, ifindex_of(dev));
	ret = nb_call(nl, &rq, &rp, a);
	checked(ret, "status");
	print_status(a);
}

/**
 * @brief Ask the bridge for its own counters, then show both ends.
 *
 * The local picture comes first from a status command, so a one-sided count - frames
 * the peer sent that never arrived, or credit the bridge is short of - is visible in
 * the same screen instead of two guesses made minutes apart.
 */
static void cmd_stats(struct nl *nl, const char *dev)
{
	struct request rq;
	struct reply rp;
	struct nlattr *a[NB_A_MAX + 1];
	uint32_t ifindex = ifindex_of(dev);
	int ret;

	req_begin(nl, &rq, nl->family, NB_GENL_CMD_STATUS);
	nla_u32(&rq, NB_A_IFINDEX, ifindex);
	ret = nb_call(nl, &rq, &rp, a);
	checked(ret, "status");
	print_status(a);

	req_begin(nl, &rq, nl->family, NB_GENL_CMD_STATS);
	nla_u32(&rq, NB_A_IFINDEX, ifindex);
	ret = nb_call(nl, &rq, &rp, a);
	checked(ret, "stats");
	print_peer_stats(a[NB_A_PEER_STATS]);
}

static void cmd_wifi(struct nl *nl, const char *dev, const char *op)
{
	struct request rq;
	struct reply rp;
	struct nlattr *a[NB_A_MAX + 1];
	char ifname[IFNAMSIZ] = "";
	static const char *const labels[] = {
		[NB_GENL_WIFI_CONNECT] = "connect requested",
		[NB_GENL_WIFI_DISCONNECT] = "disconnect requested",
		[NB_GENL_WIFI_STATUS] = "association",
	};
	uint8_t code = NB_GENL_WIFI_STATUS;
	int ret;

	if (op) {
		if (!strcmp(op, "connect"))
			code = NB_GENL_WIFI_CONNECT;
		else if (!strcmp(op, "disconnect"))
			code = NB_GENL_WIFI_DISCONNECT;
		else if (strcmp(op, "status"))
			fail("unknown wifi operation \"%s\"", op);
	}

	req_begin(nl, &rq, nl->family, NB_GENL_CMD_WIFI);
	nla_u32(&rq, NB_A_IFINDEX, ifindex_of(dev));
	nla_u8(&rq, NB_A_OP, code);
	ret = nb_call(nl, &rq, &rp, a);
	checked(ret, "wifi");

	/* A connect or disconnect is answered before the bridge has finished associating,
	 * so the association printed here is the last one the driver saw. "nbctl watch"
	 * reports the change as the bridge reports it.
	 */
	get_str(a[NB_A_IFNAME], ifname, sizeof(ifname));
	printf("%s: %s\n", ifname[0] ? ifname : dev, labels[code]);
	print_wifi(a);
}

/**
 * @brief Ask for a scan and print one line per access point.
 *
 * The reply nests a record per network under the same attribute type, and it does so
 * before the count and the name, so the records are collected in a bounded array and
 * printed once the header is known.
 */
static void cmd_scan(struct nl *nl, const char *dev)
{
	struct request rq;
	struct reply rp;
	struct attr_iter it, aps;
	struct nlmsghdr *nh;
	struct nlattr *nla;
	char ifname[IFNAMSIZ] = "";
	char ssid[NB_SCAN_MAX_AP][40];
	int8_t rssi[NB_SCAN_MAX_AP];
	unsigned int shown = 0;
	uint32_t reported = 0;
	unsigned int i;
	int ret;

	req_begin(nl, &rq, nl->family, NB_GENL_CMD_SCAN);
	nla_u32(&rq, NB_A_IFINDEX, ifindex_of(dev));
	ret = nl_talk(nl, &rq, &rp);
	checked(ret, "scan");

	nh = reply_msg(&rp);
	if (!nh)
		fail("scan: %s", rp.error ? strerror(rp.error) : "no reply");

	iter_begin(&it, nh);
	while ((nla = iter_next(&it))) {
		switch (nla->nla_type & NLA_TYPE_MASK) {
		case NB_A_IFNAME:
			get_str(nla, ifname, sizeof(ifname));
			break;
		case NB_A_SCAN_COUNT:
			reported = get_u32(nla, 0);
			break;
		case NB_A_SCAN_AP:
			if (shown == NB_SCAN_MAX_AP)
				break;
			rssi[shown] = -128;
			ssid[shown][0] = '\0';
			iter_nested(&aps, nla);
			while ((nla = iter_next(&aps))) {
				if ((nla->nla_type & NLA_TYPE_MASK) == NB_A_RSSI)
					rssi[shown] = (int8_t)get_u8(nla, 0);
				if ((nla->nla_type & NLA_TYPE_MASK) == NB_A_SSID)
					get_str(nla, ssid[shown], sizeof(ssid[0]));
			}
			++shown;
			break;
		default:
			break;
		}
	}

	printf("%s: access points\n", ifname[0] ? ifname : dev);
	for (i = 0; i < shown; ++i)
		printf("  %4d dBm  %s\n", rssi[i], ssid[i][0] ? ssid[i] : "(hidden)");
	if (!shown)
		printf("  none%s\n", reported ? " (the bridge reported more)" : "");
}

/**
 * @brief Read the passphrase without leaving it in an argument or in the echo.
 *
 * A file name means the credentials are already stored somewhere protected; otherwise
 * the terminal is asked quietly. An empty passphrase stays empty: open networks exist,
 * and the bridge accepts them.
 */
static void read_secret(const char *file, char *out, size_t cap)
{
	size_t n = 0;

	out[0] = '\0';
	if (file) {
		FILE *f = fopen(file, "r");

		if (!f)
			fail("%s: %s", file, strerror(errno));
		if (!fgets(out, (int)cap, f))
			fail("%s holds no passphrase", file);
		fclose(f);
	} else {
		struct termios saved, quiet;
		int tty = fileno(stdin);
		int quieted = 0;

		if (isatty(tty) && tcgetattr(tty, &saved) == 0) {
			quiet = saved;
			quiet.c_lflag &= ~(tcflag_t)ECHO;
			quieted = tcsetattr(tty, TCSANOW, &quiet) == 0;
		}
		fputs("Wi-Fi passphrase: ", stderr);
		fflush(stderr);
		if (!fgets(out, (int)cap, stdin))
			fail("no passphrase was typed");
		if (quieted) {
			tcsetattr(tty, TCSANOW, &saved);
			fputc('\n', stderr);
		}
	}

	n = strlen(out);
	while (n && (out[n - 1u] == '\n' || out[n - 1u] == '\r'))
		out[--n] = '\0';
	if (n > NB_PASS_MAX)
		fail("the passphrase is longer than %d bytes", NB_PASS_MAX);
}

static void cmd_provision(struct nl *nl, const char *dev, const char *ssid,
			  const char *passfile)
{
	struct request rq;
	struct reply rp;
	struct nlattr *a[NB_A_MAX + 1];
	char pass[NB_PASS_MAX + 2];
	int ret;

	if (strlen(ssid) > NB_SSID_MAX)
		fail("the SSID is longer than %d bytes", NB_SSID_MAX);

	read_secret(passfile, pass, sizeof(pass));
	req_begin(nl, &rq, nl->family, NB_GENL_CMD_PROVISION);
	nla_u32(&rq, NB_A_IFINDEX, ifindex_of(dev));
	nla_bytes(&rq, NB_A_SSID, ssid);
	nla_bytes(&rq, NB_A_PASS, pass);
	explicit_bzero(pass, sizeof(pass));
	ret = nb_call(nl, &rq, &rp, a);
	checked(ret, "provision");
	printf("%s: provisioning sent, the bridge reconnects on its own\n", dev);
	print_wifi(a);
}

static void cmd_baud(struct nl *nl, const char *dev, const char *rate)
{
	struct request rq;
	struct reply rp;
	struct nlattr *a[NB_A_MAX + 1];
	char *end;
	unsigned long v = strtoul(rate, &end, 10);
	int ret;

	if (*end != '\0' || !nb_is_link_baud((uint32_t)v))
		fail("%s is not a link rate of the ladder", rate);

	req_begin(nl, &rq, nl->family, NB_GENL_CMD_BAUD);
	nla_u32(&rq, NB_A_IFINDEX, ifindex_of(dev));
	nla_u32(&rq, NB_A_BAUD, (uint32_t)v);
	ret = nb_call(nl, &rq, &rp, a);
	checked(ret, "baud");
	printf("%s: line runs at %u baud\n", dev, get_u32(a[NB_A_BAUD], 0));
}

/**
 * @brief Print every notification the driver sends until the process is stopped.
 *
 * This is what a running daemon used to write to its console: association, loss and a
 * bridge that came up without credentials, each with the state that caused it.
 */
static void cmd_watch(struct nl *nl)
{
	struct timeval none = {};
	struct reply rp;
	uint32_t grp = nl->mcast;

	if (!grp)
		fail("the family exposes no \"%s\" group", NB_GENL_MCGROUP);
	if (setsockopt(nl->fd, SOL_NETLINK, NETLINK_ADD_MEMBERSHIP, &grp, sizeof(grp)))
		fail("cannot join the event group: %s", strerror(errno));
	setsockopt(nl->fd, SOL_SOCKET, SO_RCVTIMEO, &none, sizeof(none));

	fputs("watching netbridge events, interrupt to stop\n", stderr);
	for (;;) {
		struct attr_iter it;
		struct nlmsghdr *nh;
		struct nlattr *nla, *a[NB_A_MAX + 1];
		ssize_t n = recv(nl->fd, rp.buf, sizeof(rp.buf), 0);

		if (n < 0) {
			if (errno == EINTR)
				continue;
			fail("recv: %s", strerror(errno));
		}
		rp.len = n;
		rp.off = 0;
		rp.error = 0;

		while ((nh = reply_msg(&rp))) {
			memset(a, 0, sizeof(a));
			iter_begin(&it, nh);
			while ((nla = iter_next(&it))) {
				int type = nla->nla_type & NLA_TYPE_MASK;

				if (type >= 0 && type <= NB_A_MAX)
					a[type] = nla;
			}
			print_event(a);
		}
	}
}

/* --------------------------------------------------------------------------- main */

static void usage(void)
{
	printf("usage: nbctl COMMAND [DEVICE] [ARGS]\n"
	       "  status DEVICE              link state, counters and association\n"
	       "  stats DEVICE               the same plus the bridge's own counters\n"
	       "  wifi DEVICE [OP]           query, connect or disconnect (OP=status)\n"
	       "  scan DEVICE                access points the bridge can hear\n"
	       "  provision DEVICE SSID [FILE]\n"
	       "                             store credentials and connect; without FILE\n"
	       "                             the passphrase is typed, never shown\n"
	       "  baud DEVICE RATE           move the line to a ladder rate now\n"
	       "  watch                      print link and association events\n"
	       "\nDEVICE is an interface name such as nb0, or its index.\n");
	exit(1);
}

int main(int argc, char **argv)
{
	struct nl nlv;
	int ret;

	if (argc < 2)
		usage();

	ret = nl_open(&nlv);
	if (ret)
		fail("cannot open a netlink socket: %s", strerror(-ret));
	nl_resolve(&nlv);

	if (!strcmp(argv[1], "watch")) {
		if (argc != 2)
			usage();
		cmd_watch(&nlv);
	} else if (!strcmp(argv[1], "status")) {
		if (argc != 3)
			usage();
		cmd_status(&nlv, argv[2]);
	} else if (!strcmp(argv[1], "stats")) {
		if (argc != 3)
			usage();
		cmd_stats(&nlv, argv[2]);
	} else if (!strcmp(argv[1], "wifi")) {
		if (argc < 3 || argc > 4)
			usage();
		cmd_wifi(&nlv, argv[2], argc == 4 ? argv[3] : NULL);
	} else if (!strcmp(argv[1], "scan")) {
		if (argc != 3)
			usage();
		cmd_scan(&nlv, argv[2]);
	} else if (!strcmp(argv[1], "provision")) {
		if (argc < 4 || argc > 5)
			usage();
		cmd_provision(&nlv, argv[2], argv[3], argc == 5 ? argv[4] : NULL);
	} else if (!strcmp(argv[1], "baud")) {
		if (argc != 4)
			usage();
		cmd_baud(&nlv, argv[2], argv[3]);
	} else {
		usage();
	}

	close(nlv.fd);

	return 0;
}
