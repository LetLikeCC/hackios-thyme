#ifndef HAKIOS_THYME_USBMUX_H
#define HAKIOS_THYME_USBMUX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define THYME_LOCKDOWN_PORT 62078u
#define THYME_DIAGNOSTICS_PORT 62080u
#define THYME_AFC_PORT 62081u
#define THYME_INSTALLATION_PORT 62082u
#define THYME_SCREENSHOT_PORT 62083u
#define THYME_SYSLOG_PORT 62084u
#define THYME_USBMUX_STREAMS 6u
#define THYME_USBMUX_SLOT_MASK 0xffu
#define THYME_LOCKDOWN_MESSAGE_MAX 32768u
#define THYME_LOCKDOWN_NODE "/dev/hakios-lockdown"

#define THYME_LOCKDOWN_TLS_RECORD 0x80000000u
#define THYME_LOCKDOWN_START_TLS  0x40000000u
#define THYME_LOCKDOWN_DIAGNOSTICS 0x20000000u
#define THYME_LOCKDOWN_NEW_SERVICE 0x10000000u
#define THYME_LOCKDOWN_OFFER_DIAGNOSTICS 0x08000000u
#define THYME_LOCKDOWN_ABORT 0x04000000u
#define THYME_LOCKDOWN_AFC 0x02000000u
#define THYME_LOCKDOWN_OFFER_AFC 0x01000000u
#define THYME_LOCKDOWN_CLOSED 0x00800000u
#define THYME_LOCKDOWN_INSTALLATION 0x00400000u
#define THYME_LOCKDOWN_OFFER_INSTALLATION 0x00200000u
#define THYME_LOCKDOWN_MORE 0x00100000u
#define THYME_LOCKDOWN_CONTINUE 0x00080000u
#define THYME_LOCKDOWN_SCREENSHOT 0x00040000u
#define THYME_LOCKDOWN_OFFER_SCREENSHOT 0x00020000u
#define THYME_LOCKDOWN_SYSLOG 0x00010000u
#define THYME_LOCKDOWN_OFFER_SYSLOG 0x00008000u

/* The native-endian transaction ID precedes a framed plist or, when
 * TLS_RECORD is set, one TLS record. Echo the ID on write. A TLS write
 * can contain zero or more outbound TLS records. Set START_TLS on a
 * plist reply to upgrade this stream once the complete reply is sent.
 * The service bit identifies the stream, and NEW_SERVICE marks
 * its first record. An OFFER bit admits one connection to that
 * service after this TLS reply. ABORT resets the current stream.
 * MORE keeps a TLS response open. After the host acknowledges the
 * chunk, CONTINUE is a header-only request with a new transaction ID.
 * The log service also uses CONTINUE for idle polls, which may return no data.
 * Echo the connection ID on write. CLOSED is a header-only event. */
struct thyme_lockdown_message {
	uint32_t transaction;
	uint32_t connection;
	uint8_t data[THYME_LOCKDOWN_MESSAGE_MAX];
};

#define THYME_LOCKDOWN_HEADER_SIZE offsetof(struct thyme_lockdown_message, data)

void thyme_usbmux_reset(void);
void thyme_usbmux_service(bool online);
int thyme_usbmux_feed(const uint8_t *input, unsigned length, uint8_t *reply);
int thyme_usbmux_request(struct thyme_lockdown_message *message, unsigned capacity);
bool thyme_usbmux_submit(const struct thyme_lockdown_message *message, unsigned length);
bool thyme_usbmux_pending(void);
bool thyme_usbmux_has_events(void);
int thyme_usbmux_complete(uint8_t *reply, bool timeout);

#endif
