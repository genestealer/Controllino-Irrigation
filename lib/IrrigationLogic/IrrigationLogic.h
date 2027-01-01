// Pure, hardware-independent logic used by the irrigation firmware.
// Kept free of Arduino headers so it can be unit tested on the host
// (pio test -e native).
#pragma once

#include <stddef.h>
#include <stdint.h>

// Epochs below this (2001-09-09) mean NTP has not synced yet.
const uint32_t kMinValidEpoch = 1000000000UL;
const uint32_t kSecondsPerDay = 86400UL;
const int kWatchdogMaxMinutes = 120;

enum ValveCommand
{
  cmdNone = 0,
  cmdOpen = 1,
  cmdClose = 2,
};

inline bool isClockSynced(uint32_t epoch)
{
  return epoch >= kMinValidEpoch;
}

inline uint32_t epochDay(uint32_t epoch)
{
  return epoch / kSecondsPerDay;
}

// Uptime in seconds from the millis() rollover count and current millis().
// Each rollover spans 2^32 ms; the dropped 0.296 s per rollover is negligible.
inline uint32_t uptimeSeconds(uint32_t rolloverCount, uint32_t millisNow)
{
  return rolloverCount * 4294967UL + (millisNow / 1000UL);
}

// Convert a Unix epoch (UTC seconds) into "YYYY-MM-DDTHH:MM:SS+00:00".
// Done manually rather than using gmtime() because avr-libc's time functions
// use a 2000-01-01 epoch. out must be at least 26 bytes.
void epochToIso8601(uint32_t epoch, char *out, size_t outLen);

// Classify a (trimmed) valve command payload. Accepts the HA valve payloads
// (OPEN/CLOSE) plus legacy ON/OFF/CLOSED/1/0, case-insensitively.
ValveCommand parseValveCommand(const char *msg);

// Strictly parse a watchdog duration of 0..kWatchdogMaxMinutes. Only plain
// digits are accepted, so an empty payload (e.g. a cleared retained message)
// or stray text can never silently disable the valve-timeout failsafe.
bool parseWatchdogMinutes(const char *msg, int &minutes);

// Trim surrounding whitespace in place. Returns the new start of the string.
char *trimWhitespace(char *s);
