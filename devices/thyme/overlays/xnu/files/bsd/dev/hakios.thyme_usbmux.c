/* The initial usbmux exchange uses an 8-byte, big-endian header. */
#include "hakios.thyme_usbmux.h"
#ifdef KERNEL
#include <libkern/libkern.h>
#else
#include <string.h>
#endif

#define MUX_HEADER_SIZE 8u
#define MUX_VERSION_SIZE 20u
#define MUX_TCP_HEADER 20u
#define MUX_FRAME_MAX 512u

enum { MUX_VERSION = 0, MUX_TCP = 6 };
enum { TCP_FIN = 1, TCP_SYN = 2, TCP_RST = 4, TCP_PSH = 8, TCP_ACK = 16 };
enum {
	LOCKDOWN_HEADER = 4, TLS_HEADER = 5, TLS_MAX_PAYLOAD = 18432,
	TCP_FRAME_HEADER = MUX_HEADER_SIZE + MUX_TCP_HEADER,
};
/* End each high-speed transfer with a short packet. */
#define MUX_SEGMENT_MAX 480u
_Static_assert(TCP_FRAME_HEADER + MUX_SEGMENT_MAX < MUX_FRAME_MAX, "reply must fit in one short high-speed packet");
_Static_assert(THYME_LOCKDOWN_MESSAGE_MAX <= 65535u, "receive window is sixteen bits");

struct mux_connection {
	uint16_t peer_port, local_port;
	uint32_t response_offers, peer_next, device_next, id, transaction;
	unsigned request_length, response_length, response_offset;
	bool tls_stream, start_tls, new_service, abort_response, continue_response;
	uint8_t request[THYME_LOCKDOWN_MESSAGE_MAX];
	uint8_t response[THYME_LOCKDOWN_MESSAGE_MAX];
};

static struct mux_connection connections[THYME_USBMUX_STREAMS];
static struct mux_connection *pending;
static uint32_t closed[THYME_USBMUX_STREAMS];
static uint32_t next_transaction, next_connection;
static bool request_read, response_ready;
static uint32_t offered_services;
static uint8_t stream[2 * MUX_FRAME_MAX];
static unsigned used;
static bool negotiated, online;

static uint16_t
be16(const uint8_t *bytes)
{
	return (uint16_t)((bytes[0] << 8) | bytes[1]);
}

static void
put_be16(uint8_t *bytes, uint16_t value)
{
	bytes[0] = (uint8_t)(value >> 8);
	bytes[1] = (uint8_t)value;
}

static uint32_t
be32(const uint8_t *bytes)
{
	return ((uint32_t)bytes[0] << 24) | ((uint32_t)bytes[1] << 16) |
	    ((uint32_t)bytes[2] << 8) | bytes[3];
}

static void
put_be32(uint8_t *bytes, uint32_t value)
{
	bytes[0] = (uint8_t)(value >> 24);
	bytes[1] = (uint8_t)(value >> 16);
	bytes[2] = (uint8_t)(value >> 8);
	bytes[3] = (uint8_t)value;
}

static void
close_stream(struct mux_connection *connection)
{
	if (!connection->peer_port) return;
	unsigned slot = (unsigned)(connection - connections);
	if (!closed[slot]) closed[slot] = connection->id;
	connection->peer_port = connection->local_port = 0;
	connection->response_offers = 0;
	connection->request_length = connection->response_length = connection->response_offset = 0;
	connection->tls_stream = connection->start_tls = connection->new_service = connection->abort_response = false;
	connection->continue_response = false;
	if (pending == connection) {
		pending = NULL;
		request_read = response_ready = false;
	}
}

static void
close_all(void)
{
	for (unsigned i = 0; i < THYME_USBMUX_STREAMS; i++) {
		close_stream(&connections[i]);
	}
}

void
thyme_usbmux_reset(void)
{
	used = 0;
	negotiated = false;
	offered_services = 0;
	close_all();
}

void
thyme_usbmux_service(bool enabled)
{
	online = enabled;
	if (!online) {
		offered_services = 0;
		for (unsigned i = 0; i < THYME_USBMUX_STREAMS; i++) {
			if (&connections[i] != pending) close_stream(&connections[i]);
		}
	}
}

bool
thyme_usbmux_has_events(void)
{
	for (unsigned i = 0; i < THYME_USBMUX_STREAMS; i++) {
		if (closed[i]) return true;
	}
	return false;
}

int
thyme_usbmux_request(struct thyme_lockdown_message *message, unsigned capacity)
{
	for (unsigned i = 0; i < THYME_USBMUX_STREAMS; i++) {
		if (closed[i]) {
			message->transaction = THYME_LOCKDOWN_CLOSED;
			message->connection = closed[i];
			closed[i] = 0;
			return (int)THYME_LOCKDOWN_HEADER_SIZE;
		}
	}
	if (!pending || request_read) return 0;
	if (pending->request_length > capacity) return -1;
	message->transaction = pending->transaction;
	message->connection = pending->id;
	memcpy(message->data, pending->request, pending->request_length);
	request_read = true;
	return (int)(THYME_LOCKDOWN_HEADER_SIZE + pending->request_length);
}

bool
thyme_usbmux_submit(const struct thyme_lockdown_message *message, unsigned length)
{
	struct mux_connection *connection = pending;
	const uint32_t service_offers = THYME_LOCKDOWN_OFFER_DIAGNOSTICS | THYME_LOCKDOWN_OFFER_AFC |
	    THYME_LOCKDOWN_OFFER_INSTALLATION | THYME_LOCKDOWN_OFFER_SCREENSHOT | THYME_LOCKDOWN_OFFER_SYSLOG;
	const uint32_t controls = THYME_LOCKDOWN_START_TLS | service_offers | THYME_LOCKDOWN_ABORT | THYME_LOCKDOWN_MORE;
	uint32_t action = message->transaction & controls;
	if (!connection || !request_read || response_ready || length > sizeof(connection->response) ||
	    (message->transaction & ~controls) != connection->transaction || message->connection != connection->id) {
		return false;
	}
	if (action == THYME_LOCKDOWN_ABORT) {
		if (length != 0) return false;
		connection->abort_response = response_ready = true;
		return true;
	}
	if (connection->tls_stream) {
		if (action == THYME_LOCKDOWN_MORE) {
			if (!length) return false;
		} else if ((action && (!length || connection->local_port != THYME_LOCKDOWN_PORT ||
		    (action & ~service_offers))) || (!length && connection->local_port != THYME_SYSLOG_PORT &&
		    (connection->transaction & THYME_LOCKDOWN_CONTINUE))) {
			return false;
		}
	} else if ((action && action != THYME_LOCKDOWN_START_TLS) ||
	    length <= LOCKDOWN_HEADER || be32(message->data) != length - LOCKDOWN_HEADER) {
		return false;
	}
	memcpy(connection->response, message->data, length);
	connection->response_length = length;
	response_ready = true;
	connection->start_tls = action == THYME_LOCKDOWN_START_TLS;
	connection->continue_response = action == THYME_LOCKDOWN_MORE;
	connection->response_offers = action & service_offers;
	return true;
}

bool
thyme_usbmux_pending(void)
{
	return pending != NULL;
}

static int
tcp_reply(uint8_t *reply, uint16_t source, uint16_t dest, uint32_t seq,
    uint32_t ack, uint8_t flags, const uint8_t *data, unsigned size)
{
	unsigned length = TCP_FRAME_HEADER + size;
	memset(reply, 0, TCP_FRAME_HEADER);
	put_be32(reply, MUX_TCP);
	put_be32(reply + 4, length);
	uint8_t *tcp = reply + MUX_HEADER_SIZE;
	put_be16(tcp, source);
	put_be16(tcp + 2, dest);
	put_be32(tcp + 4, seq);
	put_be32(tcp + 8, ack);
	tcp[12] = (MUX_TCP_HEADER / 4) << 4;
	tcp[13] = flags;
	if ((flags & TCP_RST) == 0) {
		put_be16(tcp + 14, THYME_LOCKDOWN_MESSAGE_MAX);
	}
	if (size != 0) {
		memcpy(reply + TCP_FRAME_HEADER, data, size);
	}
	return (int)length;
}

static int
send_response_segment(struct mux_connection *connection, uint8_t *reply)
{
	unsigned remaining = connection->response_length - connection->response_offset;
	unsigned size = remaining > MUX_SEGMENT_MAX ? MUX_SEGMENT_MAX : remaining;
	bool last = size == remaining;
	int length = tcp_reply(reply, connection->local_port, connection->peer_port, connection->device_next,
	    connection->peer_next, last && !connection->continue_response ? TCP_ACK | TCP_PSH : TCP_ACK,
	    connection->response + connection->response_offset, size);
	connection->device_next += size;
	connection->response_offset += size;
	if (last) {
		connection->response_offset = connection->response_length = 0;
		offered_services |= connection->response_offers;
		connection->response_offers = 0;
		if (connection->start_tls) {
			connection->tls_stream = true;
			connection->start_tls = false;
		}
	}
	return length;
}

int
thyme_usbmux_complete(uint8_t *reply, bool timeout)
{
	struct mux_connection *connection = pending;
	if (!connection) return 0;
	if (timeout || !online || connection->abort_response) {
		int length = tcp_reply(reply, connection->local_port, connection->peer_port,
		    connection->device_next, connection->peer_next, TCP_RST | TCP_ACK, NULL, 0);
		close_stream(connection);
		return length;
	}
	if (!response_ready) return 0;
	pending = NULL;
	request_read = response_ready = false;
	connection->request_length = 0;
	if (!connection->response_length) {
		return tcp_reply(reply, connection->local_port, connection->peer_port,
		    connection->device_next, connection->peer_next, TCP_ACK, NULL, 0);
	}
	return send_response_segment(connection, reply);
}

static struct mux_connection *
find_connection(uint16_t source, uint16_t dest)
{
	for (unsigned i = 0; i < THYME_USBMUX_STREAMS; i++) {
		if (connections[i].peer_port == source && connections[i].local_port == dest) return &connections[i];
	}
	return NULL;
}

static uint32_t
offer_for_port(uint16_t port)
{
	switch (port) {
	case THYME_DIAGNOSTICS_PORT: return THYME_LOCKDOWN_OFFER_DIAGNOSTICS;
	case THYME_AFC_PORT: return THYME_LOCKDOWN_OFFER_AFC;
	case THYME_INSTALLATION_PORT: return THYME_LOCKDOWN_OFFER_INSTALLATION;
	case THYME_SCREENSHOT_PORT: return THYME_LOCKDOWN_OFFER_SCREENSHOT;
	case THYME_SYSLOG_PORT: return THYME_LOCKDOWN_OFFER_SYSLOG;
	default: return 0;
	}
}

static uint32_t
type_for_port(uint16_t port)
{
	switch (port) {
	case THYME_DIAGNOSTICS_PORT: return THYME_LOCKDOWN_DIAGNOSTICS;
	case THYME_AFC_PORT: return THYME_LOCKDOWN_AFC;
	case THYME_INSTALLATION_PORT: return THYME_LOCKDOWN_INSTALLATION;
	case THYME_SCREENSHOT_PORT: return THYME_LOCKDOWN_SCREENSHOT;
	case THYME_SYSLOG_PORT: return THYME_LOCKDOWN_SYSLOG;
	default: return 0;
	}
}

static int
open_stream(uint16_t source, uint16_t dest, uint32_t seq, uint8_t *reply)
{
	uint32_t offer = offer_for_port(dest);
	if (online && (dest == THYME_LOCKDOWN_PORT || (offered_services & offer)) && !find_connection(source, dest)) {
		for (unsigned i = 0; i < THYME_USBMUX_STREAMS; i++) {
			struct mux_connection *connection = &connections[i];
			if (connection->peer_port) continue;
			next_connection += THYME_USBMUX_SLOT_MASK + 1;
			if (!next_connection) next_connection = THYME_USBMUX_SLOT_MASK + 1;
			connection->id = next_connection | i;
			connection->peer_port = source;
			connection->local_port = dest;
			connection->peer_next = seq + 1;
			connection->device_next = 1;
			if (offer) {
				offered_services &= ~offer;
				connection->new_service = connection->tls_stream = true;
			}
			return tcp_reply(reply, dest, source, 0, seq + 1, TCP_SYN | TCP_ACK, NULL, 0);
		}
	}
	return tcp_reply(reply, dest, source, 0, seq + 1, TCP_RST | TCP_ACK, NULL, 0);
}

static void
request_daemon(struct mux_connection *connection, uint32_t flags)
{
	next_transaction = (next_transaction + 1) & (THYME_LOCKDOWN_OFFER_SYSLOG - 1);
	connection->transaction = next_transaction | flags | type_for_port(connection->local_port) |
	    (connection->tls_stream ? THYME_LOCKDOWN_TLS_RECORD : 0);
	pending = connection;
}

static int
tcp_input(const uint8_t *tcp, unsigned length, uint8_t *reply)
{
	unsigned header = (tcp[12] >> 4) * 4;
	uint16_t source = be16(tcp), dest = be16(tcp + 2);
	uint32_t seq = be32(tcp + 4), ack = be32(tcp + 8);
	uint8_t flags = tcp[13];
	if (header < MUX_TCP_HEADER || header > length || source == 0) return -1;
	unsigned size = length - header;
	if (flags == TCP_SYN && size == 0) return open_stream(source, dest, seq, reply);

	struct mux_connection *connection = find_connection(source, dest);
	if (!connection) {
		if (flags & TCP_RST) return 0;
		return tcp_reply(reply, dest, source, 0, seq + size, TCP_RST | TCP_ACK, NULL, 0);
	}
	if ((flags & TCP_RST) && seq == connection->peer_next) {
		close_stream(connection);
		return 0;
	}
	if (seq != connection->peer_next || ack != connection->device_next || pending) return -1;
	if (flags == (TCP_FIN | TCP_ACK) && size == 0) {
		close_stream(connection);
		return tcp_reply(reply, dest, source, ack, seq + 1, TCP_FIN | TCP_ACK, NULL, 0);
	}
	if (connection->response_length) {
		return flags == TCP_ACK && size == 0 ? send_response_segment(connection, reply) : -1;
	}
	if (connection->continue_response) {
		if (flags == TCP_ACK && size == 0) {
			request_daemon(connection, THYME_LOCKDOWN_CONTINUE);
			return 0;
		}
		int response = tcp_reply(reply, dest, source, connection->device_next, connection->peer_next,
		    TCP_RST | TCP_ACK, NULL, 0);
		close_stream(connection);
		return response;
	}
	if ((flags & ~TCP_PSH) != TCP_ACK) return -1;
	if (size == 0) {
		/* Ignore the final ACK of the TCP open until the first TLS record. */
		if (flags == TCP_ACK && connection->local_port == THYME_SYSLOG_PORT && !connection->new_service) {
			request_daemon(connection, THYME_LOCKDOWN_CONTINUE);
		}
		return 0;
	}
	connection->peer_next += size;
	if (size <= sizeof(connection->request) - connection->request_length) {
		memcpy(connection->request + connection->request_length, tcp + header, size);
		connection->request_length += size;
		unsigned framing = connection->tls_stream ? TLS_HEADER : LOCKDOWN_HEADER;
		if (connection->request_length < framing) {
			return tcp_reply(reply, dest, source, connection->device_next,
			    connection->peer_next, TCP_ACK, NULL, 0);
		}
		const uint8_t *request = connection->request;
		uint32_t expected = connection->tls_stream ? be16(request + 3) : be32(request);
		bool valid = connection->tls_stream ?
		    request[0] >= 20 && request[0] <= 23 && request[1] == 3 && request[2] <= 3 && expected <= TLS_MAX_PAYLOAD :
		    expected > 0 && expected <= sizeof(connection->request) - framing;
		if (valid && connection->request_length <= expected + framing) {
			if (connection->request_length < expected + framing) {
				return tcp_reply(reply, dest, source, connection->device_next,
				    connection->peer_next, TCP_ACK, NULL, 0);
			}
			request_daemon(connection, connection->new_service ? THYME_LOCKDOWN_NEW_SERVICE : 0);
			connection->new_service = false;
			return 0;
		}
	}
	int response = tcp_reply(reply, dest, source, connection->device_next,
	    connection->peer_next, TCP_RST | TCP_ACK, NULL, 0);
	close_stream(connection);
	return response;
}

static int
respond(const uint8_t *frame, unsigned length, uint8_t *reply)
{
	uint32_t protocol = be32(frame);
	if (protocol == MUX_VERSION && length == MUX_VERSION_SIZE) {
		uint32_t major = be32(frame + MUX_HEADER_SIZE);
		if ((major != 1 && major != 2) || be32(frame + 12) != 0) {
			return -1;
		}
		memset(reply, 0, MUX_VERSION_SIZE);
		put_be32(reply + 4, MUX_VERSION_SIZE);
		put_be32(reply + MUX_HEADER_SIZE, 1);
		offered_services = 0;
		close_all();
		negotiated = true;
		return MUX_VERSION_SIZE;
	}
	if (!negotiated || protocol != MUX_TCP || length < MUX_HEADER_SIZE + MUX_TCP_HEADER) {
		return -1;
	}
	return tcp_input(frame + MUX_HEADER_SIZE, length - MUX_HEADER_SIZE, reply);
}

/* One USB receive may cover a fragment or several small frames. Keep any remainder
 * while the reply is in flight. A zero-length call drains another buffered frame. */
int
thyme_usbmux_feed(const uint8_t *input, unsigned length, uint8_t *reply)
{
	if (length > MUX_FRAME_MAX || length > sizeof(stream) - used) {
		used = 0;
		return -1;
	}
	if (length != 0) {
		memcpy(stream + used, input, length);
		used += length;
	}
	while (used >= MUX_HEADER_SIZE && !pending) {
		uint32_t frame_size = be32(stream + 4);
		if (frame_size < MUX_HEADER_SIZE || frame_size > MUX_FRAME_MAX) {
			used = 0;
			return -1;
		}
		if (frame_size > used) {
			break;
		}
		int result = respond(stream, frame_size, reply);
		used -= frame_size;
		memmove(stream, stream + frame_size, used);
		if (result != 0) {
			return result;
		}
	}
	return 0;
}
