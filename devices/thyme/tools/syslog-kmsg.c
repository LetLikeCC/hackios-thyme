/* Follow the root-only kernel ring without consuming the system log reader. */
#include "syslog-kmsg.h"
#include "hakios.kmsg.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <sys/sysctl.h>

static bool
read_batch(uint64_t cursor, struct hakios_kmsg_batch *batch)
{
	const size_t header = offsetof(struct hakios_kmsg_batch, bytes);
	size_t size = sizeof(*batch);
	return sysctlbyname(HAKIOS_KMSG_SYSCTL, batch, &size, &cursor, sizeof(cursor)) == 0 &&
	    size >= header && size <= sizeof(*batch) && batch->first <= batch->next &&
	    (cursor == HAKIOS_KMSG_LIVE || batch->first >= cursor) &&
	    batch->next - batch->first == size - header;
}

bool
syslog_kmsg_available(void)
{
	struct hakios_kmsg_batch batch;
	return read_batch(HAKIOS_KMSG_LIVE, &batch);
}

bool
syslog_kmsg_begin(struct syslog_kmsg *log)
{
	struct hakios_kmsg_batch batch;
	if (!read_batch(HAKIOS_KMSG_LIVE, &batch)) return false;
	log->active = true;
	log->cursor = batch.next;
	log->buffered = 0;
	return true;
}

static bool
append_line(uint8_t *output, size_t capacity, size_t *written, const char *line, size_t length)
{
	if (capacity - *written < length + 2) return false;
	memcpy(output + *written, line, length);
	output[*written + length] = '\n';
	output[*written + length + 1] = '\0';
	*written += length + 2;
	return true;
}

int
syslog_kmsg_read(struct syslog_kmsg *log, uint8_t *output, size_t capacity)
{
	struct hakios_kmsg_batch batch;
	if (!log->active || !read_batch(log->cursor, &batch)) return -1;

	size_t written = 0;
	if (batch.first != log->cursor) {
		char notice[128];
		int count = snprintf(notice, sizeof(notice), "HakiOS USB log relay lost %" PRIu64
		    " kernel bytes to ring overwrite", batch.first - log->cursor);
		if (count < 0 || (size_t)count >= sizeof(notice) ||
		    !append_line(output, capacity, &written, notice, (size_t)count)) return -1;
		log->buffered = 0;
	}

	size_t count = (size_t)(batch.next - batch.first);
	for (size_t i = 0; i < count; i++) {
		char ch = batch.bytes[i];
		if (!ch) continue;
		if (ch == '\n' || log->buffered == sizeof(log->line)) {
			if (!append_line(output, capacity, &written, log->line, log->buffered)) return -1;
			log->buffered = 0;
		}
		if (ch != '\n') log->line[log->buffered++] = ch;
	}
	log->cursor = batch.next;
	return (int)written;
}
