/**
 * gps — GNSS receiver task.
 *
 * Reads NMEA off a UART-attached GNSS receiver (pins from CONFIG_GPS_*),
 * parses every fix it can, and republishes a full snapshot into ephemeral
 * gps.* every s.gps.interval seconds. Gated by s.gps.enable. See gps.cpp for
 * the wire/parse details.
 */
#pragma once
#include "service.h"

/** Switch the receiver's supply, for a board whose switch is not a GPIO and so
 *  cannot be stated as CONFIG_GPS_POWER_PIN — a rail behind a PMU register, say.
 *  Weak: undefined in most images, where the symbol is null and gps falls back
 *  to CONFIG_GPS_POWER_PIN, or to the chip's own standby if that is unset too.
 *  A board defines one or the other, never both. Returns false if it could not
 *  switch. */
extern "C" __attribute__((weak)) bool gpsBoardPower(bool on);

/** The GNSS receiver as a boot-registered Service: onInit spawns the GPS task
 *  (gated by s.gps.enable). Declared in gps straddle.yaml `services:`. */
class GpsService : public Service {
public:
    void onInit() override;
};
