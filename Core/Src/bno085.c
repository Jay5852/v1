#include "bno085.h"
#include "bno085_port.h"
#include "sh2.h"
#include "sh2_err.h"
#include "sh2_SensorValue.h"
#include <stdbool.h>
#include <stddef.h>

#define REPORT_INTERVAL_US 20000u
#define REPORT_TIMEOUT_US 1000000u

static sh2_Hal_t *port;
static bool reset_seen;
static bool fresh;
static uint32_t last_report_us;
static bno085_sample_t latest;

static void on_event(void *cookie, sh2_AsyncEvent_t *event)
{
    (void)cookie;
    if (event->eventId == SH2_RESET) {
        reset_seen = true;
        fresh = false;
    }
}

static void on_sensor(void *cookie, sh2_SensorEvent_t *event)
{
    sh2_SensorValue_t value;
    (void)cookie;
    if (reset_seen || event->reportId != SH2_ROTATION_VECTOR ||
        sh2_decodeSensorEvent(&value, event) != SH2_OK) {
        return;
    }
    latest.w = value.un.rotationVector.real;
    latest.x = value.un.rotationVector.i;
    latest.y = value.un.rotationVector.j;
    latest.z = value.un.rotationVector.k;
    latest.time_us = value.timestamp;
    latest.accuracy = value.status & 3u;
    last_report_us = port->getTimeUs(port);
    fresh = true;
}

static int close_with_error(int error)
{
    sh2_close();
    port = NULL;
    fresh = false;
    return error;
}

int bno085_read(bno085_sample_t *out)
{
    int rc;
    if (out == NULL) return SH2_ERR_BAD_PARAM;

    if (port == NULL) {
        reset_seen = false;
        port = bno085_port_hal();
        rc = sh2_open(port, on_event, NULL);
        if (bno085_port_error() < 0) rc = bno085_port_error();
        if (rc != SH2_OK) return close_with_error(rc);
        if (!reset_seen) return close_with_error(SH2_ERR_TIMEOUT);
        rc = sh2_setSensorCallback(on_sensor, NULL);
        if (rc != SH2_OK) return close_with_error(rc);
    }

    sh2_service();
    rc = bno085_port_error();
    if (rc < 0) return close_with_error(rc);
    if (reset_seen) {
        sh2_SensorConfig_t config = {0};
        config.reportInterval_us = REPORT_INTERVAL_US;
        reset_seen = false;
        fresh = false;
        rc = sh2_setSensorConfig(SH2_ROTATION_VECTOR, &config);
        if (rc != SH2_OK) return close_with_error(rc);
        last_report_us = port->getTimeUs(port);
    }
    if (!fresh) {
        if (port->getTimeUs(port) - last_report_us >= REPORT_TIMEOUT_US)
            return close_with_error(SH2_ERR_TIMEOUT);
        return 0;
    }
    *out = latest;
    fresh = false;
    return 1;
}
