#ifndef HAKIOS_KMSG_H
#define HAKIOS_KMSG_H

#include <stdint.h>

#define HAKIOS_KMSG_SYSCTL "kern.hakios_hdb_kmsg"
#define HAKIOS_KMSG_BATCH 4096u
#define HAKIOS_KMSG_LIVE UINT64_MAX

/* The input is an absolute cursor. HAKIOS_KMSG_LIVE starts at the tail.
 * The returned first cursor can advance past the requested cursor after overwrite. */
struct hakios_kmsg_batch {
	uint64_t first;
	uint64_t next;
	char bytes[HAKIOS_KMSG_BATCH];
};

#endif
