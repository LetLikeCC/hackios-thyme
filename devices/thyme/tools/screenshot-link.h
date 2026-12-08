#ifndef HAKIOS_SCREENSHOT_LINK_H
#define HAKIOS_SCREENSHOT_LINK_H

#include <CoreFoundation/CoreFoundation.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum screenshot_phase {
	SCREENSHOT_NEW,
	SCREENSHOT_VERSION_SENT,
	SCREENSHOT_READY,
};

bool screenshot_enabled(void);
CFDataRef screenshot_announce(enum screenshot_phase *);
CFDataRef screenshot_reply(enum screenshot_phase *, const uint8_t *, size_t, bool *);

#endif
