#include <IrrigationLogic.h>
#include <string.h>
#include <unity.h>

void setUp()
{
}
void tearDown()
{
}

static void assertIso(uint32_t epoch, const char *expected)
{
  char buf[26];
  epochToIso8601(epoch, buf, sizeof(buf));
  TEST_ASSERT_EQUAL_STRING(expected, buf);
}

void test_iso8601_unix_epoch_start()
{
  assertIso(0UL, "1970-01-01T00:00:00+00:00");
}

void test_iso8601_leap_day_and_year_boundary()
{
  assertIso(951782400UL, "2000-02-29T00:00:00+00:00");  // Century leap year
  assertIso(1709251199UL, "2024-02-29T23:59:59+00:00"); // Last second of a leap day
  assertIso(1735689599UL, "2024-12-31T23:59:59+00:00");
  assertIso(1735689600UL, "2025-01-01T00:00:00+00:00");
}

void test_iso8601_end_of_32bit_range()
{
  assertIso(4294967295UL, "2106-02-07T06:28:15+00:00"); // 2100 is not a leap year
}

void test_valve_command_open_variants()
{
  TEST_ASSERT_EQUAL(cmdOpen, parseValveCommand("OPEN"));
  TEST_ASSERT_EQUAL(cmdOpen, parseValveCommand("open"));
  TEST_ASSERT_EQUAL(cmdOpen, parseValveCommand("On"));
  TEST_ASSERT_EQUAL(cmdOpen, parseValveCommand("1"));
}

void test_valve_command_close_variants()
{
  TEST_ASSERT_EQUAL(cmdClose, parseValveCommand("CLOSE"));
  TEST_ASSERT_EQUAL(cmdClose, parseValveCommand("closed"));
  TEST_ASSERT_EQUAL(cmdClose, parseValveCommand("off"));
  TEST_ASSERT_EQUAL(cmdClose, parseValveCommand("0"));
}

void test_valve_command_rejects_unknown()
{
  TEST_ASSERT_EQUAL(cmdNone, parseValveCommand(""));
  TEST_ASSERT_EQUAL(cmdNone, parseValveCommand("OPENX"));
  TEST_ASSERT_EQUAL(cmdNone, parseValveCommand("OPE"));
  TEST_ASSERT_EQUAL(cmdNone, parseValveCommand("01"));
}

void test_watchdog_minutes_accepts_valid_range()
{
  int minutes = -1;
  TEST_ASSERT_TRUE(parseWatchdogMinutes("0", minutes));
  TEST_ASSERT_EQUAL(0, minutes);
  TEST_ASSERT_TRUE(parseWatchdogMinutes("120", minutes));
  TEST_ASSERT_EQUAL(120, minutes);
  TEST_ASSERT_TRUE(parseWatchdogMinutes("007", minutes));
  TEST_ASSERT_EQUAL(7, minutes);
}

void test_watchdog_minutes_rejects_invalid_without_changing_value()
{
  int minutes = 42;
  TEST_ASSERT_FALSE(parseWatchdogMinutes("", minutes));
  TEST_ASSERT_FALSE(parseWatchdogMinutes("121", minutes));
  TEST_ASSERT_FALSE(parseWatchdogMinutes("abc", minutes));
  TEST_ASSERT_FALSE(parseWatchdogMinutes("-1", minutes));
  TEST_ASSERT_FALSE(parseWatchdogMinutes("1000", minutes));
  TEST_ASSERT_EQUAL(42, minutes);
}

void test_trim_whitespace()
{
  char a[] = "  OPEN \r\n";
  TEST_ASSERT_EQUAL_STRING("OPEN", trimWhitespace(a));
  char b[] = " \t ";
  TEST_ASSERT_EQUAL_STRING("", trimWhitespace(b));
  char c[] = "a b";
  TEST_ASSERT_EQUAL_STRING("a b", trimWhitespace(c));
}

void test_clock_synced_threshold()
{
  TEST_ASSERT_FALSE(isClockSynced(0UL));
  TEST_ASSERT_FALSE(isClockSynced(kMinValidEpoch - 1));
  TEST_ASSERT_TRUE(isClockSynced(kMinValidEpoch));
}

void test_uptime_seconds_across_rollovers()
{
  TEST_ASSERT_EQUAL_UINT32(5UL, uptimeSeconds(0, 5999UL));
  TEST_ASSERT_EQUAL_UINT32(4294967UL + 10UL, uptimeSeconds(1, 10000UL));
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_iso8601_unix_epoch_start);
  RUN_TEST(test_iso8601_leap_day_and_year_boundary);
  RUN_TEST(test_iso8601_end_of_32bit_range);
  RUN_TEST(test_valve_command_open_variants);
  RUN_TEST(test_valve_command_close_variants);
  RUN_TEST(test_valve_command_rejects_unknown);
  RUN_TEST(test_watchdog_minutes_accepts_valid_range);
  RUN_TEST(test_watchdog_minutes_rejects_invalid_without_changing_value);
  RUN_TEST(test_trim_whitespace);
  RUN_TEST(test_clock_synced_threshold);
  RUN_TEST(test_uptime_seconds_across_rollovers);
  return UNITY_END();
}
