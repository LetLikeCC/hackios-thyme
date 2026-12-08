/* The USB installation proxy reads the live LaunchServices registry. */
#import <Foundation/Foundation.h>

#include "installation-inventory.h"
#include <arpa/inet.h>
#include <string.h>

@interface LSApplicationWorkspace : NSObject
+ (instancetype)defaultWorkspace;
- (NSArray *)allInstalledApplications;
- (NSArray *)allApplications;
@end

@interface LSApplicationProxy : NSObject
@property(readonly) NSString *applicationIdentifier;
@property(readonly) NSString *applicationType;
@property(readonly) NSURL *bundleURL;
- (NSString *)localizedNameForContext:(id)context;
@end

static NSArray<LSApplicationProxy *> *
installed_applications(void)
{
	Class workspace_class = NSClassFromString(@"LSApplicationWorkspace");
	LSApplicationWorkspace *workspace = [workspace_class defaultWorkspace];
	// Include registered embedded apps, as uicache does.
	if ([workspace respondsToSelector:@selector(allApplications)]) {
		return [workspace allApplications];
	}
	if ([workspace respondsToSelector:@selector(allInstalledApplications)]) {
		return [workspace allInstalledApplications];
	}
	return nil;
}

static NSString *
bounded_string(id value, NSUInteger limit)
{
	return [value isKindOfClass:NSString.class] && [value length] > 0 && [value length] <= limit ? value : nil;
}

static NSDictionary *
app_record(LSApplicationProxy *app, NSString *identifier, NSString *type, NSArray *attributes)
{
	NSURL *url = [app bundleURL];
	NSString *path = url.isFileURL ? bounded_string(url.path, 1024) : nil;
	if (!path || ![path.pathExtension isEqualToString:@"app"]) return nil;

	NSDictionary *info = [[NSBundle bundleWithURL:url] infoDictionary];
	NSMutableDictionary *record = [NSMutableDictionary dictionaryWithObject:identifier forKey:@"CFBundleIdentifier"];
	for (NSString *key in @[@"CFBundleName", @"CFBundleDisplayName", @"CFBundleExecutable",
	    @"CFBundleVersion", @"CFBundleShortVersionString"]) {
		NSString *value = bounded_string(info[key], 256);
		if (value) record[key] = value;
	}
	if (!record[@"CFBundleDisplayName"] && [app respondsToSelector:@selector(localizedNameForContext:)]) {
		NSString *name = bounded_string([app localizedNameForContext:nil], 256);
		if (name) record[@"CFBundleDisplayName"] = name;
	}
	if (type) record[@"ApplicationType"] = type;
	record[@"Path"] = path;
	if (!attributes) return record;

	NSMutableDictionary *selected = [NSMutableDictionary dictionary];
	for (NSString *key in attributes) {
		id value = record[key];
		if (value) selected[key] = value;
	}
	return selected;
}

static BOOL
is_string_array(id value, NSUInteger limit)
{
	if (![value isKindOfClass:NSArray.class] || [value count] > limit) return NO;
	for (id item in value) {
		if (!bounded_string(item, 256)) return NO;
	}
	return YES;
}

static size_t
encode_frame(NSDictionary *response, uint8_t *output, size_t capacity)
{
	NSData *data = [NSPropertyListSerialization dataWithPropertyList:response
	    format:NSPropertyListBinaryFormat_v1_0 options:0 error:nil];
	if (!data || capacity < sizeof(uint32_t) || data.length > capacity - sizeof(uint32_t)) {
		return 0;
	}
	uint32_t wire = htonl((uint32_t)data.length);
	memcpy(output, &wire, sizeof(wire));
	memcpy(output + sizeof(wire), data.bytes, data.length);
	return sizeof(wire) + data.length;
}

static size_t
reply_error(NSString *error, uint8_t *output, size_t capacity)
{
	return encode_frame(@{@"Error": error}, output, capacity);
}

static size_t
inventory_reply(NSDictionary *request, uint8_t *output, size_t capacity)
{
	NSString *command = bounded_string(request[@"Command"], 32);
	BOOL browse = [command isEqualToString:@"Browse"];
	if (!browse && ![command isEqualToString:@"Lookup"]) {
		return reply_error(command ? @"PermissionDenied" : @"InvalidArgument", output, capacity);
	}
	id options = request[@"ClientOptions"];
	if (options && ![options isKindOfClass:NSDictionary.class]) {
		return reply_error(@"InvalidArgument", output, capacity);
	}
	NSString *type_filter = options[@"ApplicationType"];
	NSArray *attributes = options[@"ReturnAttributes"];
	NSArray *identifiers = options[@"BundleIDs"];
	if ((type_filter && !bounded_string(type_filter, 32)) ||
	    (attributes && !is_string_array(attributes, 128)) ||
	    (identifiers && !is_string_array(identifiers, 512))) {
		return reply_error(@"InvalidArgument", output, capacity);
	}

	NSArray<LSApplicationProxy *> *apps = installed_applications();
	if (![apps isKindOfClass:NSArray.class]) return reply_error(@"LookupFailed", output, capacity);

	NSMutableDictionary<NSString *, NSDictionary *> *records = [NSMutableDictionary dictionary];
	NSSet *wanted = identifiers ? [NSSet setWithArray:identifiers] : nil;
	for (LSApplicationProxy *app in apps) {
		NSString *identifier = bounded_string([app applicationIdentifier], 256);
		if (!identifier || (wanted && ![wanted containsObject:identifier])) continue;
		NSString *type = [app respondsToSelector:@selector(applicationType)] ?
		    bounded_string([app applicationType], 32) : nil;
		if (type_filter && ![type_filter isEqualToString:@"Any"] && ![type_filter isEqualToString:type]) continue;
		NSDictionary *record = app_record(app, identifier, type, attributes);
		if (record) records[identifier] = record;
	}
	if (!browse) {
		size_t length = encode_frame(@{@"Status": @"Complete", @"LookupResult": records}, output, capacity);
		return length ? length : reply_error(@"LookupFailed", output, capacity);
	}

	NSArray *keys = [[records allKeys] sortedArrayUsingSelector:@selector(compare:)];
	NSMutableArray *result = [NSMutableArray arrayWithCapacity:keys.count];
	for (NSString *key in keys) [result addObject:records[key]];
	size_t batch = encode_frame(@{@"Status": @"BrowsingApplications", @"Total": @(result.count),
	    @"CurrentIndex": @0, @"CurrentAmount": @(result.count), @"CurrentList": result}, output, capacity);
	if (batch) {
		size_t end = encode_frame(@{@"Status": @"Complete"}, output + batch, capacity - batch);
		if (end) return batch + end;
	}
	return reply_error(@"LookupFailed", output, capacity);
}

size_t
installation_inventory_reply(CFDictionaryRef request, uint8_t *output, size_t capacity)
{
	@autoreleasepool {
		@try {
			return inventory_reply((__bridge NSDictionary *)request, output, capacity);
		} @catch (NSException *exception) {
			(void)exception;
			return reply_error(@"LookupFailed", output, capacity);
		}
	}
}
