#ifndef HAKIOS_SYSLOG_KMSG_H
#define HAKIOS_SYSLOG_KMSG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct syslog_kmsg {
	bool active;
	uint64_t cursor;
	size_t buffered;
	char line[4096];
};

bool syslog_kmsg_available(void);
bool syslog_kmsg_begin(struct syslog_kmsg *);
int syslog_kmsg_read(struct syslog_kmsg *, uint8_t *, size_t);

#endif
