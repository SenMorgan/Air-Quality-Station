#pragma once

// The station without its hardware: what the sensors, the inputs and the clock deliver comes in,
// MQTT goes out through the kit link. main.cpp is the glue, the host tests drive the same class.

#include <math.h>
#include <stdint.h>

#include <hakit/freshness_latch.h>
#include <hakit/mqtt_link.h>

#include "debouncer.h"
#include "def.h"
#include "pm25_parser.h"
#include "sensor_guard.h"
#include "station_state.h"

struct BsecReadings {
    float temperature, humidity, pressurePa, staticIaq, co2, voc;
    uint8_t staticIaqAccuracy;
};

struct StationConfig {
    bool digitalInputs;
    const char* restartReason;
    bool sensorRestartUsed;
    bool input1Level;
    bool input2Level;
};

template <class Link>
class StationApp {
public:
    StationApp(Link& link, const StationConfig& config)
        : link_(link), input1_(config.input1Level, DEBOUNCE_MS), input2_(config.input2Level, DEBOUNCE_MS),
          guard_(SENSOR_STABLE_MS), filter_(kMinChange) {
        guard_.begin(config.sensorRestartUsed);
        values_.restartReason = config.restartReason;
        values_.digitalInputs = config.digitalInputs;
        values_.input1 = config.input1Level;
        values_.input2 = config.input2Level;
        values_.rssi = 0;
        values_.uptimeS = 0;
        values_.pm25 = -1;
        values_.status = SensorStatus::NoData;
        withholdBme();
    }

    // False: the BME680 could not be initialised, its samples are ignored
    void setSensorUsable(bool usable) { usable_ = usable; }

    // True: the restart-on-error is allowed again, the caller clears its mark
    bool onBsecSample(const BsecReadings& readings, uint32_t now) {
        if (!usable_) return false;
        readings_ = readings;
        bmeLatch_.mark(now);
        lastSampleMs_ = now;
        return guard_.onSample(now);
    }

    // True: restart the device now
    bool onSensorError(SensorErrorSource source) { return guard_.onError(source); }

    void onPm25Byte(uint8_t byte, uint32_t now) {
        uint16_t reading = 0;
        if (!parser_.feed(byte, now, reading)) return;
        expirePm25(now);
        pmLatch_.mark(now);
        uint16_t average = 0;
        if (average_.add(reading, average)) values_.pm25 = average;
    }

    void onInputs(bool raw1, bool raw2, uint32_t now) {
        if (!values_.digitalInputs) return;
        const bool changed1 = input1_.update(raw1, now);
        const bool changed2 = input2_.update(raw2, now);
        if (changed1 || changed2) inputPending_ = true;
        values_.input1 = input1_.level();
        values_.input2 = input2_.level();
    }

    // Once per loop(): polls the link and publishes what is due
    void loop(uint32_t now, bool networkUp, int rssi, uint32_t uptimeS) {
        // The latches must be asked regularly: once stale they stay stale across a clock rollover
        const bool bmeFresh = bmeLatch_.isFresh(now);
        expirePm25(now);

        // A connect blocks for seconds. Right after a sample the 3 s BSEC schedule has the most
        // slack; without samples there is nothing to disturb
        const bool mayBlock = !bmeFresh || now - lastSampleMs_ < CONNECT_WINDOW_MS;
        switch (link_.poll(now, networkUp, mayBlock)) {
            case hakit::LinkEvent::Connected:
            case hakit::LinkEvent::Disconnected:
                announced_ = false;               // nothing until StatesDue
                break;
            case hakit::LinkEvent::StatesDue:
                announced_ = true;
                forced_ = true;                   // unconditionally
                break;
            case hakit::LinkEvent::Command:       // no command topics
            case hakit::LinkEvent::None:
                break;
        }

        const bool checkTime = now - lastCheckMs_ >= CHECK_INTERVAL_MS;
        if (checkTime) lastCheckMs_ = now;
        if (!link_.connected() || !announced_) return;
        if (!checkTime && !forced_ && !inputPending_) return;

        update(bmeFresh, rssi, uptimeS);
        float vector[kFilterValues];
        filterVector(values_, vector);
        if (!forced_ && !filter_.isDue(vector, now)) {
            inputPending_ = false;
            return;
        }
        if (!publishState()) return;             // tried again on the next loop or after a reconnect
        filter_.markPublished(vector, now);      // only after a successful publish, rule 7.6
        forced_ = false;
        inputPending_ = false;
    }

    // "offline" and a clean disconnect: before an OTA update and before a restart
    void shutdown() {
        announced_ = false;                      // after resume() nothing until StatesDue
        link_.goOffline();
    }

    // After an update that failed. Harmless without a shutdown(): a refused password ends up here too
    void resume() { link_.resume(); }

    const StationValues& values() const { return values_; }

private:
    void expirePm25(uint32_t now) {
        if (pmLatch_.isFresh(now)) return;
        average_.reset();
        values_.pm25 = -1;
    }

    void withholdBme() {
        values_.temperature = values_.humidity = values_.pressure = NAN;
        values_.iaq = values_.co2 = values_.voc = NAN;
        values_.iaqAccuracy = -1;
    }

    void update(bool bmeFresh, int rssi, uint32_t uptimeS) {
        values_.rssi = rssi;
        values_.uptimeS = uptimeS;
        values_.status = guard_.status(bmeFresh);
        withholdBme();
        if (!bmeFresh || guard_.hasError()) return;
        values_.temperature = readings_.temperature;
        values_.humidity = readings_.humidity;
        if (readings_.pressurePa > 0) values_.pressure = readings_.pressurePa / 100.0f;
        values_.iaqAccuracy = readings_.staticIaqAccuracy;
        // With accuracy 0 BSEC is still stabilising and reports defaults (IAQ 50, CO2 500 ppm)
        if (readings_.staticIaqAccuracy == 0) return;
        values_.iaq = readings_.staticIaq;
        values_.co2 = readings_.co2;
        values_.voc = readings_.voc;
    }

    bool publishState() {
        char buffer[STATE_JSON_SIZE];
        hakit::JsonState json(buffer, sizeof buffer);
        // Not link_.publishState(): the link takes the topic from LinkConfig when it is constructed,
        // which is empty if the configuration is filled in later
        return writeStateJson(values_, json) && link_.publish(HA_TOPIC_STATE, json.c_str());
    }

    Link& link_;
    Pm25Parser parser_;
    Pm25Average average_;
    Debouncer input1_;
    Debouncer input2_;
    SensorGuard guard_;
    hakit::StateFilter<kFilterValues> filter_;
    hakit::FreshnessLatch bmeLatch_{BME_STALE_MS};
    hakit::FreshnessLatch pmLatch_{PM25_STALE_MS};
    BsecReadings readings_ = {};
    StationValues values_ = {};
    uint32_t lastSampleMs_ = 0;
    uint32_t lastCheckMs_ = 0;
    bool usable_ = true;
    bool announced_ = false;
    bool forced_ = false;
    bool inputPending_ = false;
};
