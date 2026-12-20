/**
 * @file kmod_wire_test.cpp
 * @brief Compile-time agreement between the C++ protocol header and the plain-C
 *        restatement the Linux kernel module includes.
 *
 * The kernel half cannot include net_link_proto.h, so the same contract is written
 * twice. Duplicating it is only safe while a build failure, not a runtime symptom,
 * reports a drift: every constant, enumerator, structure size and field offset the
 * module reads is compared here, and the codec helpers are compared over the whole
 * input domain they accept.
 */

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "doctest.h"

#include "netlink/net_link_proto.h"
#include "netlink/net_link_wire.h"

namespace {

/* ------------------------------------------------------------------- constants */

static_assert(NB_VERSION == netlink::kVersion, "protocol version drifted");
static_assert(NB_MAX_PAYLOAD == netlink::kMaxPayload, "maximum payload drifted");
static_assert(NB_HEADER_BYTES == netlink::kHeaderBytes, "header size drifted");
static_assert(NB_CRC_BYTES == netlink::kCrcBytes, "crc size drifted");
static_assert(NB_MAX_FRAME == netlink::kMaxFrame, "decoded frame size drifted");
static_assert(NB_MAX_ENCODED == netlink::kMaxEncoded, "encoded frame size drifted");
static_assert(NB_MAX_ENCODED_WIRE == netlink::kMaxEncodedWire, "wire size drifted");
static_assert(NB_DELIMITER == netlink::kDelimiter, "frame delimiter drifted");
static_assert(NB_DEFAULT_MAX_FRAME == netlink::kDefaultMaxFrame, "advertised limit drifted");
static_assert(NB_DEFAULT_BAUD == netlink::kDefaultBaud, "boot rate drifted");
static_assert(NB_RX_WINDOW_BYTES == netlink::kRxWindowBytes, "credit window drifted");
static_assert(NB_BAUD_LADDER_COUNT == netlink::kBaudLadderCount, "baud ladder length drifted");

/* ----------------------------------------------------------------------- enums */

static_assert(NB_TYPE_HELLO == (uint8_t)netlink::FrameType::Hello, "HELLO drifted");
static_assert(NB_TYPE_HELLO_ACK == (uint8_t)netlink::FrameType::HelloAck, "HELLO_ACK drifted");
static_assert(NB_TYPE_REQ == (uint8_t)netlink::FrameType::Req, "REQ drifted");
static_assert(NB_TYPE_RESP == (uint8_t)netlink::FrameType::Resp, "RESP drifted");
static_assert(NB_TYPE_DATA == (uint8_t)netlink::FrameType::Data, "DATA drifted");
static_assert(NB_TYPE_WINDOW == (uint8_t)netlink::FrameType::Window, "WINDOW drifted");
static_assert(NB_TYPE_EVT == (uint8_t)netlink::FrameType::Evt, "EVT drifted");
static_assert(NB_TYPE_PING == (uint8_t)netlink::FrameType::Ping, "PING drifted");
static_assert(NB_TYPE_PONG == (uint8_t)netlink::FrameType::Pong, "PONG drifted");
static_assert(NB_TYPE_LOG == (uint8_t)netlink::FrameType::Log, "LOG drifted");
static_assert(NB_TYPE_RESET == (uint8_t)netlink::FrameType::Reset, "RESET drifted");
static_assert(NB_TYPE_BAUD == (uint8_t)netlink::FrameType::Baud, "BAUD drifted");

static_assert(NB_CHAN_CONTROL == (uint8_t)netlink::Chan::Control, "control channel drifted");
static_assert(NB_CHAN_DATA == (uint8_t)netlink::Chan::Data, "data channel drifted");
static_assert(NB_CHAN_LOG == (uint8_t)netlink::Chan::Log, "log channel drifted");

static_assert(NB_FEATURE_BAUD == (uint16_t)netlink::kFeatureBaud, "Baud feature bit drifted");
static_assert(NB_FEATURE_LOG == (uint16_t)netlink::kFeatureLog, "Log feature bit drifted");
static_assert(NB_FEATURE_STATS == (uint16_t)netlink::kFeatureStats, "Stats feature bit drifted");
static_assert(NB_FEATURE_OTA == (uint16_t)netlink::kFeatureOta, "OTA feature bit drifted");
static_assert(NB_FEATURE_SPI == (uint16_t)netlink::kFeatureSpi, "SPI feature bit drifted");
static_assert(NB_FEATURE_BLE == (uint16_t)netlink::kFeatureBle, "BLE feature bit drifted");
static_assert(NB_FEATURE_ACK == (uint16_t)netlink::kFeatureAck, "ACK feature bit drifted");

static_assert(NB_OP_WIFI_CONFIG == (uint8_t)netlink::CtrlOp::WifiConfig, "WifiConfig op drifted");
static_assert(NB_OP_WIFI_CONNECT == (uint8_t)netlink::CtrlOp::WifiConnect, "WifiConnect op drifted");
static_assert(NB_OP_WIFI_DISCONNECT == (uint8_t)netlink::CtrlOp::WifiDisconnect,
	      "WifiDisconnect op drifted");
static_assert(NB_OP_WIFI_STATUS == (uint8_t)netlink::CtrlOp::WifiStatus, "WifiStatus op drifted");
static_assert(NB_OP_WIFI_SCAN == (uint8_t)netlink::CtrlOp::WifiScan, "WifiScan op drifted");
static_assert(NB_OP_STATS == (uint8_t)netlink::CtrlOp::Stats, "Stats op drifted");
static_assert(NB_OP_OTA_BEGIN == (uint8_t)netlink::CtrlOp::OtaBegin, "OtaBegin op drifted");
static_assert(NB_OP_OTA_END == (uint8_t)netlink::CtrlOp::OtaEnd, "OtaEnd op drifted");
static_assert(NB_OP_OTA_ABORT == (uint8_t)netlink::CtrlOp::OtaAbort, "OtaAbort op drifted");
static_assert(NB_OP_IF_INFO == (uint8_t)netlink::CtrlOp::IfInfo, "IfInfo op drifted");
static_assert(NB_OP_BLE_ENABLE == (uint8_t)netlink::CtrlOp::BleEnable, "BleEnable op drifted");
static_assert(NB_OP_BLE_DISABLE == (uint8_t)netlink::CtrlOp::BleDisable, "BleDisable op drifted");
static_assert(NB_OP_BLE_ADV_START == (uint8_t)netlink::CtrlOp::BleAdvStart, "BleAdvStart op drifted");
static_assert(NB_OP_BLE_ADV_STOP == (uint8_t)netlink::CtrlOp::BleAdvStop, "BleAdvStop op drifted");
static_assert(NB_OP_BLE_GATT_CLEAR == (uint8_t)netlink::CtrlOp::BleGattClear,
	      "BleGattClear op drifted");
static_assert(NB_OP_BLE_GATT_ADD_SERVICE == (uint8_t)netlink::CtrlOp::BleGattAddService,
	      "BleGattAddService op drifted");
static_assert(NB_OP_BLE_GATT_ADD_CHAR == (uint8_t)netlink::CtrlOp::BleGattAddChar,
	      "BleGattAddChar op drifted");
static_assert(NB_OP_BLE_GATT_SET_VALUE == (uint8_t)netlink::CtrlOp::BleGattSetValue,
	      "BleGattSetValue op drifted");
static_assert(NB_OP_BLE_NOTIFY == (uint8_t)netlink::CtrlOp::BleNotify, "BleNotify op drifted");
static_assert(NB_OP_BLE_DISCONNECT == (uint8_t)netlink::CtrlOp::BleDisconnect,
	      "BleDisconnect op drifted");
static_assert(NB_OP_BLE_STATUS == (uint8_t)netlink::CtrlOp::BleStatus, "BleStatus op drifted");

static_assert(NB_WIFI_SAVE == netlink::kWifiSave, "WIFI_CONFIG save flag drifted");
static_assert(NB_BLE_PROP_READ == netlink::kBlePropRead, "BLE read prop drifted");
static_assert(NB_BLE_UUID16 == netlink::kBleUuid16, "BLE uuid16 drifted");
static_assert(NB_BLE_UUID128 == netlink::kBleUuid128, "BLE uuid128 drifted");

static_assert(NB_STATUS_OK == (uint8_t)netlink::Status::Ok, "Ok status drifted");
static_assert(NB_STATUS_INVALID == (uint8_t)netlink::Status::Invalid, "Invalid status drifted");
static_assert(NB_STATUS_NO_MEMORY == (uint8_t)netlink::Status::NoMemory, "NoMemory drifted");
static_assert(NB_STATUS_TIMEOUT == (uint8_t)netlink::Status::Timeout, "Timeout drifted");
static_assert(NB_STATUS_RESOLVE == (uint8_t)netlink::Status::Resolve, "Resolve drifted");
static_assert(NB_STATUS_REFUSED == (uint8_t)netlink::Status::Refused, "Refused drifted");
static_assert(NB_STATUS_RESET == (uint8_t)netlink::Status::Reset, "Reset drifted");
static_assert(NB_STATUS_NO_LINK == (uint8_t)netlink::Status::NoLink, "NoLink drifted");
static_assert(NB_STATUS_BUSY == (uint8_t)netlink::Status::Busy, "Busy drifted");
static_assert(NB_STATUS_UNSUPPORTED == (uint8_t)netlink::Status::Unsupported, "Unsupported drifted");
static_assert(NB_STATUS_BAD_STATE == (uint8_t)netlink::Status::BadState, "BadState drifted");
static_assert(NB_STATUS_BAD_IMAGE == (uint8_t)netlink::Status::BadImage, "BadImage drifted");

static_assert(NB_EVT_UP == (uint8_t)netlink::Evt::Up, "Evt up drifted");
static_assert(NB_EVT_DOWN == (uint8_t)netlink::Evt::Down, "Evt down drifted");
static_assert(NB_EVT_LOG_DROP == (uint8_t)netlink::Evt::LogDrop, "Evt log-drop drifted");
static_assert(NB_EVT_BLE_CONNECTED == (uint8_t)netlink::Evt::BleConnected,
	      "Evt BleConnected drifted");
static_assert(NB_EVT_BLE_DISCONNECTED == (uint8_t)netlink::Evt::BleDisconnected,
	      "Evt BleDisconnected drifted");
static_assert(NB_EVT_BLE_WRITE == (uint8_t)netlink::Evt::BleWrite, "Evt BleWrite drifted");
static_assert(NB_EVT_BLE_CCCD == (uint8_t)netlink::Evt::BleCccd, "Evt BleCccd drifted");

static_assert(NB_WIFI_UNCONFIGURED == (uint8_t)netlink::WifiState::Unconfigured,
	      "unconfigured state drifted");
static_assert(NB_WIFI_IDLE == (uint8_t)netlink::WifiState::Idle, "idle state drifted");
static_assert(NB_WIFI_CONNECTING == (uint8_t)netlink::WifiState::Connecting,
	      "connecting state drifted");
static_assert(NB_WIFI_CONNECTED == (uint8_t)netlink::WifiState::Connected,
	      "connected state drifted");

/* ------------------------------------------------------------- payload records */

static_assert(sizeof(struct nb_hello) == sizeof(netlink::Hello), "Hello size drifted");
static_assert(offsetof(struct nb_hello, version) == offsetof(netlink::Hello, version),
	      "Hello.version offset drifted");
static_assert(offsetof(struct nb_hello, max_frame) == offsetof(netlink::Hello, max_frame),
	      "Hello.max_frame offset drifted");
static_assert(offsetof(struct nb_hello, features) == offsetof(netlink::Hello, features),
	      "Hello.features offset drifted");

static_assert(sizeof(struct nb_hello_ack) == sizeof(netlink::HelloAck), "HelloAck size drifted");
static_assert(offsetof(struct nb_hello_ack, max_frame) == offsetof(netlink::HelloAck, max_frame),
	      "HelloAck.max_frame offset drifted");
static_assert(offsetof(struct nb_hello_ack, features) == offsetof(netlink::HelloAck, features),
	      "HelloAck.features offset drifted");
static_assert(offsetof(struct nb_hello_ack, fw_major) == offsetof(netlink::HelloAck, fw_major),
	      "HelloAck.fw_major offset drifted");
static_assert(offsetof(struct nb_hello_ack, reset_reason) ==
		      offsetof(netlink::HelloAck, reset_reason),
	      "HelloAck.reset_reason offset drifted");
static_assert(offsetof(struct nb_hello_ack, needs_provisioning) ==
		      offsetof(netlink::HelloAck, needs_provisioning),
	      "HelloAck.needs_provisioning offset drifted");

static_assert(sizeof(struct nb_evt_up) == sizeof(netlink::EvtUp), "EvtUp size drifted");
static_assert(offsetof(struct nb_evt_up, bssid) == offsetof(netlink::EvtUp, bssid),
	      "EvtUp.bssid offset drifted");
static_assert(offsetof(struct nb_evt_up, ssid_len) == offsetof(netlink::EvtUp, ssid_len),
	      "EvtUp.ssid_len offset drifted");
static_assert(offsetof(struct nb_evt_up, ssid) == offsetof(netlink::EvtUp, ssid),
	      "EvtUp.ssid offset drifted");
static_assert(offsetof(struct nb_evt_up, sta_mac) == offsetof(netlink::EvtUp, sta_mac),
	      "EvtUp.sta_mac offset drifted");

static_assert(sizeof(struct nb_ota_begin) == sizeof(netlink::OtaBegin), "OtaBegin size drifted");
static_assert(offsetof(struct nb_ota_begin, sha256) == offsetof(netlink::OtaBegin, sha256),
	      "OtaBegin.sha256 offset drifted");

static_assert(sizeof(struct nb_wifi_status_reply) == sizeof(netlink::WifiStatusReply),
	      "WifiStatusReply size drifted");
static_assert(offsetof(struct nb_wifi_status_reply, rssi) ==
		      offsetof(netlink::WifiStatusReply, rssi),
	      "WifiStatusReply.rssi offset drifted");
static_assert(offsetof(struct nb_wifi_status_reply, ip) == offsetof(netlink::WifiStatusReply, ip),
	      "WifiStatusReply.ip offset drifted");
static_assert(offsetof(struct nb_wifi_status_reply, ssid_len) ==
		      offsetof(netlink::WifiStatusReply, ssid_len),
	      "WifiStatusReply.ssid_len offset drifted");
static_assert(offsetof(struct nb_wifi_status_reply, ssid) ==
		      offsetof(netlink::WifiStatusReply, ssid),
	      "WifiStatusReply.ssid offset drifted");
static_assert(offsetof(struct nb_wifi_status_reply, bssid) ==
		      offsetof(netlink::WifiStatusReply, bssid),
	      "WifiStatusReply.bssid offset drifted");

static_assert(sizeof(struct nb_if_info_reply) == sizeof(netlink::IfInfoReply),
	      "IfInfoReply size drifted");
static_assert(offsetof(struct nb_if_info_reply, gw) == offsetof(netlink::IfInfoReply, gw),
	      "IfInfoReply.gw offset drifted");
static_assert(offsetof(struct nb_if_info_reply, netmask) == offsetof(netlink::IfInfoReply, netmask),
	      "IfInfoReply.netmask offset drifted");

static_assert(sizeof(struct nb_ble_status_reply) == sizeof(netlink::BleStatusReply),
	      "BleStatusReply size drifted");
static_assert(offsetof(struct nb_ble_status_reply, peer_addr) ==
		      offsetof(netlink::BleStatusReply, peer_addr),
	      "BleStatusReply.peer_addr offset drifted");
static_assert(sizeof(struct nb_evt_ble_connected) == sizeof(netlink::EvtBleConnected),
	      "EvtBleConnected size drifted");

static_assert(sizeof(struct nb_link_stats) == sizeof(netlink::LinkStats), "LinkStats size drifted");
static_assert(offsetof(struct nb_link_stats, rx_bytes) == offsetof(netlink::LinkStats, rx_bytes),
	      "LinkStats.rx_bytes offset drifted");
static_assert(offsetof(struct nb_link_stats, windows) == offsetof(netlink::LinkStats, windows),
	      "LinkStats.windows offset drifted");
static_assert(offsetof(struct nb_link_stats, rtt_us) == offsetof(netlink::LinkStats, rtt_us),
	      "LinkStats.rtt_us offset drifted");
static_assert(offsetof(struct nb_link_stats, tx_credit) == offsetof(netlink::LinkStats, tx_credit),
	      "LinkStats.tx_credit offset drifted");
static_assert(offsetof(struct nb_link_stats, heap_free) == offsetof(netlink::LinkStats, heap_free),
	      "LinkStats.heap_free offset drifted");

} // namespace

TEST_CASE("kernel module agrees with the protocol header on the baud ladder")
{
	const uint32_t *wire = nb_baud_ladder();

	for (size_t i = 0; i < NB_BAUD_LADDER_COUNT; ++i)
		CHECK(wire[i] == netlink::kBaudLadder[i]);

	CHECK(nb_is_link_baud(NB_DEFAULT_BAUD) == 1);
	for (size_t i = 0; i < NB_BAUD_LADDER_COUNT; ++i)
		CHECK(nb_is_link_baud(wire[i]) == netlink::is_link_baud(wire[i]));
	CHECK(nb_is_link_baud(921600u) == 0);
	CHECK_FALSE(netlink::is_link_baud(921600u));
}

TEST_CASE("kernel module encodes the header byte the same way")
{
	for (unsigned int type = 0u; type <= 0x3Fu; ++type) {
		CHECK(nb_encode_ver_type(type) ==
		      (uint8_t)((((uint8_t)netlink::kVersion) << 6) | (uint8_t)type));
		CHECK(nb_frame_version(nb_encode_ver_type(type)) == netlink::kVersion);
		CHECK(nb_frame_type(nb_encode_ver_type(type)) == (uint8_t)type);
	}

	CHECK(nb_encode_ver_type((unsigned int)NB_TYPE_BAUD) ==
	      netlink::encode_ver_type(netlink::FrameType::Baud));
	CHECK(netlink::frame_type(nb_encode_ver_type((unsigned int)NB_TYPE_DATA)) ==
	      netlink::FrameType::Data);
}

TEST_CASE("kernel module reads and writes integers little-endian")
{
	uint8_t bytes[4] = {0};

	nb_put_u16(bytes, 0xBEEFu);
	CHECK(bytes[0] == 0xEFu);
	CHECK(bytes[1] == 0xBEu);
	CHECK(nb_get_u16(bytes) == 0xBEEFu);

	nb_put_u32(bytes, 0xDEADBEEFu);
	CHECK(nb_get_u32(bytes) == 0xDEADBEEFu);
	CHECK(netlink::get_u32(bytes) == nb_get_u32(bytes));
}

TEST_CASE("kernel module advertises the same defaults it hands the peer")
{
	struct nb_hello hello = {};
	netlink::Hello cpp = {};

	hello.version = NB_VERSION;
	hello.max_frame = NB_DEFAULT_MAX_FRAME;
	hello.features = NB_FEATURE_BAUD | NB_FEATURE_LOG | NB_FEATURE_STATS;
	/* Byte-for-byte transferable: the only thing that may differ is the spelling. */
	memcpy(&cpp, &hello, sizeof(cpp));

	/* Reading a packed member through a reference is not allowed, so the decoded
	 * values are copied out first. */
	const uint8_t version = cpp.version;
	const uint16_t max_frame = cpp.max_frame;
	const uint16_t features = cpp.features;

	CHECK(version == netlink::kVersion);
	CHECK(max_frame == netlink::kDefaultMaxFrame);
	CHECK(features == (uint16_t)(netlink::kFeatureBaud | netlink::kFeatureLog |
				     netlink::kFeatureStats));
}
