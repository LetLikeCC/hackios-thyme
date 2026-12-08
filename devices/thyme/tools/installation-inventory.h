#ifndef HAKIOS_INSTALLATION_INVENTORY_H
#define HAKIOS_INSTALLATION_INVENTORY_H

#include <CoreFoundation/CoreFoundation.h>
#include <stddef.h>
#include <stdint.h>

/* Serialize complete installation proxy reply frames into the TLS buffer. */
size_t installation_inventory_reply(CFDictionaryRef, uint8_t *, size_t);

#endif
