#include "IrrigationLogic.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

static bool isLeapYear(long year)
{
  return (year % 4 == 0 && year % 100 != 0) || (year % 400 == 0);
}

void epochToIso8601(uint32_t epoch, char *out, size_t outLen)
{
  uint32_t days = epoch / kSecondsPerDay;
  uint32_t rem = epoch % kSecondsPerDay;
  int hours = (int)(rem / 3600UL);
  int minutes = (int)((rem % 3600UL) / 60UL);
  int seconds = (int)(rem % 60UL);

  long year = 1970;
  while (true)
  {
    uint32_t daysInYear = isLeapYear(year) ? 366UL : 365UL;
    if (days < daysInYear)
      break;
    days -= daysInYear;
    year++;
  }

  static const uint8_t monthDays[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  const bool leap = isLeapYear(year);
  int month = 0;
  while (month < 12)
  {
    uint8_t dim = (month == 1 && leap) ? 29 : monthDays[month];
    if (days < dim)
      break;
    days -= dim;
    month++;
  }
  int day = (int)days + 1;

  snprintf(out, outLen, "%04ld-%02d-%02dT%02d:%02d:%02d+00:00", year, month + 1, day, hours, minutes, seconds);
}

// Portable case-insensitive compare (strcasecmp is not in the C standard).
static bool equalsIgnoreCase(const char *a, const char *b)
{
  while (*a != '\0' && *b != '\0')
  {
    if (tolower((unsigned char)*a) != tolower((unsigned char)*b))
      return false;
    a++;
    b++;
  }
  return *a == *b;
}

ValveCommand parseValveCommand(const char *msg)
{
  if (equalsIgnoreCase(msg, "OPEN") || equalsIgnoreCase(msg, "ON") || strcmp(msg, "1") == 0)
    return cmdOpen;
  if (equalsIgnoreCase(msg, "CLOSE") || equalsIgnoreCase(msg, "CLOSED") || equalsIgnoreCase(msg, "OFF") ||
      strcmp(msg, "0") == 0)
    return cmdClose;
  return cmdNone;
}

bool parseWatchdogMinutes(const char *msg, int &minutes)
{
  size_t len = strlen(msg);
  if (len == 0 || len > 3)
    return false;
  int value = 0;
  for (size_t i = 0; i < len; i++)
  {
    if (!isdigit((unsigned char)msg[i]))
      return false;
    value = value * 10 + (msg[i] - '0');
  }
  if (value > kWatchdogMaxMinutes)
    return false;
  minutes = value;
  return true;
}

char *trimWhitespace(char *s)
{
  while (*s != '\0' && isspace((unsigned char)*s))
    s++;
  char *end = s + strlen(s);
  while (end > s && isspace((unsigned char)end[-1]))
    *--end = '\0';
  return s;
}
