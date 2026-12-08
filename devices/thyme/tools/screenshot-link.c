#include "screenshot-link.h"

#include <CoreGraphics/CoreGraphics.h>
#include <ImageIO/ImageIO.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>

#define FRAMEBUFFER_SYSCTL "kern.hakios.hdb_framebuffer"
#define FRAME_PIXELS_MAX (16u * 1024u * 1024u)
#define PNG_MAX (FRAME_PIXELS_MAX + 65536u)

struct snapshot_header {
	char magic[4];
	uint32_t width, height, stride;
};

static bool
frame_size(size_t *size)
{
	return sysctlbyname(FRAMEBUFFER_SYSCTL, NULL, size, NULL, 0) == 0 &&
	    *size > sizeof(struct snapshot_header) && *size <= sizeof(struct snapshot_header) + FRAME_PIXELS_MAX;
}

bool
screenshot_enabled(void)
{
	size_t size = 0;
	return frame_size(&size);
}

static void
release_snapshot(void *storage, const void *bytes, size_t size)
{
	(void)bytes;
	(void)size;
	free(storage);
}

static CGImageRef
snapshot_image(void)
{
	size_t capacity = 0;
	if (!frame_size(&capacity)) return NULL;
	uint8_t *storage = malloc(capacity);
	if (!storage) return NULL;
	size_t size = capacity;
	if (sysctlbyname(FRAMEBUFFER_SYSCTL, storage, &size, NULL, 0) != 0 ||
	    size <= sizeof(struct snapshot_header) || size > capacity) {
		free(storage);
		return NULL;
	}
	struct snapshot_header header;
	memcpy(&header, storage, sizeof(header));
	size_t pixels = size - sizeof(header);
	if (memcmp(header.magic, "HKFB", sizeof(header.magic)) != 0 ||
	    !header.width || header.width > 4096 || !header.height || header.height > 4096 ||
	    header.stride < header.width * 4 || (uint64_t)header.stride * header.height != pixels) {
		free(storage);
		return NULL;
	}
	CGDataProviderRef provider = CGDataProviderCreateWithData(storage, storage + sizeof(header), pixels,
	    release_snapshot);
	if (!provider) {
		free(storage);
		return NULL;
	}
	CGColorSpaceRef color = CGColorSpaceCreateDeviceRGB();
	CGImageRef image = color ? CGImageCreate(header.width, header.height, 8, 32, header.stride,
	    color, kCGBitmapByteOrder32Little | kCGImageAlphaNoneSkipFirst, provider, NULL, false,
	    kCGRenderingIntentDefault) : NULL;
	if (color) CGColorSpaceRelease(color);
	CGDataProviderRelease(provider);
	return image;
}

static CFDataRef
screenshot_png(void)
{
	CGImageRef image = snapshot_image();
	if (!image) return NULL;
	CFMutableDataRef png = CFDataCreateMutable(kCFAllocatorDefault, 0);
	CGImageDestinationRef encoder = png ? CGImageDestinationCreateWithData(png, CFSTR("public.png"), 1, NULL) : NULL;
	bool complete = false;
	if (encoder) {
		CGImageDestinationAddImage(encoder, image, NULL);
		complete = CGImageDestinationFinalize(encoder) && CFDataGetLength(png) > 0 &&
		    CFDataGetLength(png) <= PNG_MAX;
		CFRelease(encoder);
	}
	CGImageRelease(image);
	if (!complete && png) CFRelease(png);
	return complete ? png : NULL;
}

static CFDataRef
serialize(const void **items, CFIndex count)
{
	CFArrayRef response = CFArrayCreate(kCFAllocatorDefault, items, count, &kCFTypeArrayCallBacks);
	if (!response) return NULL;
	CFDataRef data = CFPropertyListCreateData(kCFAllocatorDefault, response,
	    kCFPropertyListBinaryFormat_v1_0, 0, NULL);
	CFRelease(response);
	return data;
}

CFDataRef
screenshot_announce(enum screenshot_phase *phase)
{
	const int major = 300, minor = 0;
	CFNumberRef vmajor = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &major);
	CFNumberRef vminor = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &minor);
	const void *items[] = { CFSTR("DLMessageVersionExchange"), vmajor, vminor };
	CFDataRef data = vmajor && vminor ? serialize(items, 3) : NULL;
	if (vmajor) CFRelease(vmajor);
	if (vminor) CFRelease(vminor);
	if (data) *phase = SCREENSHOT_VERSION_SENT;
	return data;
}

static bool
is_string(CFTypeRef value, CFStringRef expected)
{
	return value && CFGetTypeID(value) == CFStringGetTypeID() && CFEqual(value, expected);
}

static CFDataRef
device_ready(enum screenshot_phase *phase, CFArrayRef request)
{
	if (CFArrayGetCount(request) != 3 ||
	    !is_string(CFArrayGetValueAtIndex(request, 0), CFSTR("DLMessageVersionExchange")) ||
	    !is_string(CFArrayGetValueAtIndex(request, 1), CFSTR("DLVersionsOk"))) return NULL;
	CFTypeRef version = CFArrayGetValueAtIndex(request, 2);
	int64_t major = 0;
	if (CFGetTypeID(version) != CFNumberGetTypeID() ||
	    !CFNumberGetValue(version, kCFNumberSInt64Type, &major) || major < 300) return NULL;
	const void *items[] = { CFSTR("DLMessageDeviceReady") };
	CFDataRef reply = serialize(items, 1);
	if (reply) *phase = SCREENSHOT_READY;
	return reply;
}

static CFDataRef
capture_request(CFArrayRef request)
{
	if (CFArrayGetCount(request) != 2 ||
	    !is_string(CFArrayGetValueAtIndex(request, 0), CFSTR("DLMessageProcessMessage"))) return NULL;
	CFTypeRef message = CFArrayGetValueAtIndex(request, 1);
	if (CFGetTypeID(message) != CFDictionaryGetTypeID() ||
	    !is_string(CFDictionaryGetValue(message, CFSTR("MessageType")), CFSTR("ScreenShotRequest"))) return NULL;

	CFDataRef png = screenshot_png();
	const void *keys[] = { CFSTR("MessageType"), png ? CFSTR("ScreenShotData") : CFSTR("Error") };
	const void *values[] = { png ? CFSTR("ScreenShotReply") : CFSTR("ScreenShotError"),
	    png ? (CFTypeRef)png : CFSTR("FrameUnavailable") };
	CFDictionaryRef response = CFDictionaryCreate(kCFAllocatorDefault, keys, values, 2,
	    &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	const void *items[] = { CFSTR("DLMessageProcessMessage"), response };
	CFDataRef reply = response ? serialize(items, 2) : NULL;
	if (response) CFRelease(response);
	if (png) CFRelease(png);
	return reply;
}

CFDataRef
screenshot_reply(enum screenshot_phase *phase, const uint8_t *bytes, size_t length, bool *stop)
{
	CFDataRef wire = CFDataCreateWithBytesNoCopy(kCFAllocatorDefault, bytes, length, kCFAllocatorNull);
	if (!wire) return NULL;
	CFPropertyListRef plist = CFPropertyListCreateWithData(kCFAllocatorDefault, wire, 0, NULL, NULL);
	CFRelease(wire);
	if (!plist) return NULL;
	CFDataRef response = NULL;
	if (CFGetTypeID(plist) == CFArrayGetTypeID()) {
		if (*phase == SCREENSHOT_VERSION_SENT) {
			response = device_ready(phase, plist);
		} else if (*phase == SCREENSHOT_READY) {
			*stop = CFArrayGetCount(plist) == 2 &&
			    is_string(CFArrayGetValueAtIndex(plist, 0), CFSTR("DLMessageDisconnect")) &&
			    CFGetTypeID(CFArrayGetValueAtIndex(plist, 1)) == CFStringGetTypeID();
			if (!*stop) response = capture_request(plist);
		}
	}
	CFRelease(plist);
	return response;
}
