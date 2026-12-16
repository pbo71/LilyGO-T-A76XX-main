// Decides when a report is due. No Arduino calls, so it can be tested on a PC
#pragma once
#include <math.h>
#include <stdint.h>
#include <time.h>

#define REPORT_INTERVAL_SEC (60 * 60)
#define REPORT_INTERVAL_HOT_SEC (30 * 60)
#define REPORT_SLACK_SEC 60              // A report due within this is sent now instead of a sample later
#define HOT_THRESHOLD_C 50.0f
#define HEATING_RISE_C 10.0f

struct ReportState {
    time_t last_time;   // Start of the last report attempt, 0 = none yet
    time_t last_extra;  // Last attempt made early because of a rise, 0 = none yet
    float last_temp;    // Temperature of the last attempt, NAN = unknown
    bool last_heating;  // The last attempt saw the temperature rising
};

struct ReportDecision {
    bool heating;       // Risen HEATING_RISE_C or more since the last attempt
    bool due;           // The normal interval has passed
    bool extra;         // Not due yet, but report now because of the rise
    uint32_t interval;
};

// A stored time in the future means the clock was set back: count it as passed
inline bool reportTimePassed(time_t since, time_t now, uint32_t interval)
{
    return since == 0 || now < since || now - since + REPORT_SLACK_SEC >= (time_t)interval;
}

inline ReportDecision decideReport(const ReportState &s, time_t now, float temp)
{
    ReportDecision d;
    d.heating = !isnan(temp) && !isnan(s.last_temp) && temp >= s.last_temp + HEATING_RISE_C;
    float ref = isnan(temp) ? s.last_temp : temp;
    bool hot = !isnan(ref) && ref >= HOT_THRESHOLD_C;
    d.interval = (hot || s.last_heating) ? REPORT_INTERVAL_HOT_SEC : REPORT_INTERVAL_SEC;
    d.due = reportTimePassed(s.last_time, now, d.interval);
    d.extra = !d.due && d.heating && !s.last_heating && reportTimePassed(s.last_extra, now, REPORT_INTERVAL_HOT_SEC);
    return d;
}
