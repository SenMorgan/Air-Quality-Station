#pragma once

// Moving the BSEC calibration state between the library and BsecStateStore. Needs the hardware,
// so it lives with the glue; when to save is decided by the store (lib/bsec_state).

#include <Arduino.h>
#include <bsec.h>

#include <hakit/esp/platform.h>

#include "bsec_state_store.h"

typedef BsecStateStore<BSEC_MAX_STATE_BLOB_SIZE> BsecStore;

inline void saveBsecState(Bsec& sensor, BsecStore& store) {
    uint8_t state[BSEC_MAX_STATE_BLOB_SIZE];
    sensor.getState(state);
    if (sensor.bsecStatus != BSEC_OK) {
        Serial.printf("Failed to get the BSEC state (code %d)\n", sensor.bsecStatus);
        sensor.bsecStatus = BSEC_OK;          // not fatal, retried on the next sample
        return;
    }
    Serial.println(store.save(state, millis()) ? "BSEC state saved" : "Failed to save the BSEC state");
}

inline void loadBsecState(Bsec& sensor, BsecStore& store) {
    alignas(4) uint8_t legacy[BSEC_MAX_STATE_BLOB_SIZE + 1] = {};
    ESP.flashRead(hakit::esp::eepromSector() * hakit::esp::kFlashSectorBytes, legacy, sizeof legacy);

    uint8_t state[BSEC_MAX_STATE_BLOB_SIZE];
    const auto loaded = store.load(state, millis(), legacy);
    if (loaded == BsecStore::Loaded::None) {
        Serial.println("No saved BSEC state, calibration starts from scratch");
        return;
    }
    sensor.setState(state);
    if (sensor.bsecStatus != BSEC_OK) {
        Serial.printf("The saved BSEC state is invalid (code %d), ignored\n", sensor.bsecStatus);
        store.rejected();
        sensor.bsecStatus = BSEC_OK;
        return;
    }
    Serial.println(loaded == BsecStore::Loaded::Legacy ? "BSEC state imported from the 1.x layout"
                                                                 : "BSEC state restored");
}
