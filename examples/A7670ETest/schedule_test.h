// Schedule test (env T-A7670X-schedule-test), never released. Runs the real wake/sleep and report
// decision without modem, SIM or sensor. A day takes a few minutes: every deep sleep lasts
// TEST_SLEEP_MS, and the clock is then moved forward by the time the firmware asked for.
// The clock runs 2 % fast while "asleep", like the sauna board's does, and every report corrects it.
// The rules of version 16 run alongside, with their flag in an RTC bool as it was then.
#pragma once

#define TEST_SLEEP_MS 1000
#define TEST_MODEM_SEC 95            // A report with the modem took about this long on the sauna board
#define TEST_START 1797374400LL      // 2026-12-15 22:40 UTC = 23:40 Danish time
#define TEST_END (TEST_START + 23 * 3600 + 20 * 60)

RTC_DATA_ATTR int64_t test_true_ms = 0;     // What the time really is
RTC_DATA_ATTR int64_t test_clock = 0;       // What the clock should show after the sleep
RTC_DATA_ATTR uint32_t test_reports = 0, test_old_reports = 0, test_wakes = 0;
RTC_DATA_ATTR time_t test_old_time = 0;     // Version 16 state
RTC_DATA_ATTR float test_old_temp = NAN;
RTC_DATA_ATTR bool test_old_heating = false;

// Sauna readings 2026-12-16: minutes after midnight (Danish time) and degrees
static const int16_t testCurve[][2] = {
    {352, 27}, {421, 25}, {480, 25}, {504, 37}, {511, 51}, {518, 60}, {524, 69}, {531, 74}, {542, 82},
    {548, 91}, {611, 99}, {618, 107}, {629, 114}, {661, 111}, {692, 106}, {724, 101}, {831, 97}, {862, 90},
    {925, 87}, {957, 91}, {988, 93}, {1019, 90}, {1051, 87}, {1083, 90}, {1114, 92}, {1380, 60}};

static void testSetClock(time_t t)
{
    struct timeval tv = { .tv_sec = t, .tv_usec = 0 };
    settimeofday(&tv, NULL);
}

static const char *testTimeText(time_t t)
{
    static char text[2][16];
    static int n = 0;
    n ^= 1;
    struct tm tm;
    localtime_r(&t, &tm);
    strftime(text[n], sizeof(text[n]), "%H:%M:%S", &tm);
    return text[n];
}

// First thing after a boot: put the clock where a real sleep would have left it
void testWake()
{
    if (test_true_ms == 0) {
        test_true_ms = TEST_START * 1000;  // Cold start: the clock is not set
    } else if (test_clock != 0) {
        testSetClock(test_clock);
    }
    test_wakes++;
    if (test_true_ms / 1000 >= TEST_END) {
        Serial.printf("TEST DONE: %u wakes, %u reports (version 16 rules: %u)\n", test_wakes, test_reports, test_old_reports);
        Serial.flush();
        enterDeepSleep();  // No wake-up source: stays off until reset
    }
}

float testTemperature()
{
    int64_t t = test_true_ms / 1000;
    struct tm tm;
    time_t tt = t;
    localtime_r(&tt, &tm);
    float m = tm.tm_hour * 60 + tm.tm_min + tm.tm_sec / 60.0f;
    const int n = sizeof(testCurve) / sizeof(testCurve[0]);
    if (m <= testCurve[0][0]) return testCurve[0][1];
    for (int i = 1; i < n; i++) {
        if (m <= testCurve[i][0]) {
            float f = (m - testCurve[i - 1][0]) / (testCurve[i][0] - testCurve[i - 1][0]);
            return testCurve[i - 1][1] + f * (testCurve[i][1] - testCurve[i - 1][1]);
        }
    }
    return testCurve[n - 1][1];
}

void testSleep(uint32_t sec)
{
    test_clock = time(NULL) + sec + 1;                        // 1 s for the boot
    test_true_ms += (int64_t)sec * 100000 / 102 + 1000;       // 2 % less time has really passed
    Serial.flush();
    esp_sleep_enable_timer_wakeup(TEST_SLEEP_MS * 1000ULL);
    enterDeepSleep();
}

// The version 16 decision on the same samples. It shares the corrected clock, but not the corrected times
void testOldRules(float temp)
{
    time_t now = time(NULL);
    bool heating = !isnan(temp) && !isnan(test_old_temp) && temp >= test_old_temp + 5.0;
    uint32_t interval = (temp >= 50.0 || test_old_heating) ? 1800 : 3600;
    bool due = test_old_time == 0 || now < test_old_time || now - test_old_time + 60 >= (time_t)interval;
    if (due || (heating && !test_old_heating)) {
        test_old_reports++;
        Serial.printf("TEST v16 report %u at %s: %.0f C%s (flag was %u)\n", test_old_reports,
                      testTimeText(test_true_ms / 1000), temp, due ? "" : ", extra", (unsigned)test_old_heating);
        test_old_time = now;
        test_old_temp = temp;
        test_old_heating = heating;
    }
}

// Stands in for the modem: time passes, the "server" answers with its date, and the board sleeps.
// Between 12:30 and 13:20 nothing gets through
void testReport(bool extra)
{
    test_reports++;
    time_t start = test_true_ms / 1000;
    bool lost = start >= TEST_START + 12 * 3600 + 50 * 60 && start < TEST_START + 13 * 3600 + 40 * 60;
    Serial.printf("TEST new report %u at %s (clock %s): %.0f C%s%s\n", test_reports, testTimeText(start),
                  testTimeText(time(NULL)), last_report_temp, extra ? ", extra" : "", lost ? ", LOST" : "");
    test_true_ms += TEST_MODEM_SEC * 1000;
    testSetClock(time(NULL) + TEST_MODEM_SEC);
    if (!lost) {
        time_t t = test_true_ms / 1000;
        struct tm tm;
        gmtime_r(&t, &tm);
        char header[64];
        strftime(header, sizeof(header), "Date: %a, %d %b %Y %H:%M:%S GMT\r\n", &tm);
        syncTimeFromHTTP(String(header));
        failed_reports = 0;
        failed_code = 0;
    } else {
        program_step = STEP_REGISTRATION;
        noteReportFailed();
    }
    testSleep(SAMPLE_INTERVAL_SEC);
}
