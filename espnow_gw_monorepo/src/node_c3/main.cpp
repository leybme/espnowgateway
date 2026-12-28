/**
 * @file src/node_c3/main.cpp
 * @brief Thin entry point for all ESP32-C3 node roles.
 */

#include <Arduino.h>
#include "node_core.h"

void setup() {
    nodeCoreSetup();
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}
