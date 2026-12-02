#ifndef UART_MISSION_BRIDGE_H
#define UART_MISSION_BRIDGE_H

// include_uart_bridge - header string/stdio dan state bersama rover
#include <stdio.h>
#include <string.h>
#include "RoverDriveConfig.h"

// buffer_uart2 - penampung baris ascii non-blocking dari esp32 #2
static char   gUartRxBuf[160];
static size_t gUartRxLen = 0;

// kirim_perintah_uart - kirim baris perintah ascii ke esp32 #2 lewat serial2
static void sendUartCommand(const char *cmd) {
    if (cmd == nullptr) {
        return;
    }
    Serial2.println(cmd);
}

// proses_baris_uart - parse status kunci roda dan telemetri drone dari esp32 #2
static void processUartLine(const char *line) {
    if (line == nullptr || line[0] == '\0') {
        return;
    }

    // cek_status_kunci - tangani pesan STAT:LOCKED atau STAT:UNLOCKED
    if (strcmp(line, UART_STAT_LOCKED) == 0) {
        if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
            gState.wheelLocked = true;
            gState.activeMode  = DRIVE_LANDING_LOCK;
            xSemaphoreGive(xMissionMutex);
        }
        return;
    }

    if (strcmp(line, UART_STAT_UNLOCKED) == 0) {
        if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
            gState.wheelLocked = false;
            xSemaphoreGive(xMissionMutex);
        }
        return;
    }

    // parse_telemetri - ekstrak 9 field dari baris TEL:<state>,<vbat>,<alt>,<time>,<minv>,<ir>,<ex>,<ey>,<hex>
    if (strncmp(line, UART_TEL_PREFIX, strlen(UART_TEL_PREFIX)) == 0) {
        int           stateInt  = 0;
        unsigned      vbatMv    = 0;
        float         altCm     = 0.0f;
        unsigned long fltMs     = 0;
        unsigned      minVbatMv = 0;
        float         irSum     = 0.0f;
        float         irEx      = 0.0f;
        float         irEy      = 0.0f;
        unsigned      healthHex = 0;

        int parsed = sscanf(
            line + strlen(UART_TEL_PREFIX),
            "%d,%u,%f,%lu,%u,%f,%f,%f,%x",
            &stateInt,
            &vbatMv,
            &altCm,
            &fltMs,
            &minVbatMv,
            &irSum,
            &irEx,
            &irEy,
            &healthHex
        );

        if (parsed >= 5) {
            MissionState newState = (stateInt >= PRE_FLIGHT && stateInt <= EMERGENCY_LAND)
                                        ? static_cast<MissionState>(stateInt)
                                        : PRE_FLIGHT;

            if (xSemaphoreTake(xMissionMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
                gState.missionState = newState;
                gState.vbatMv       = static_cast<uint16_t>(vbatMv);
                gState.altCm        = altCm;
                gState.flightTimeMs = static_cast<uint32_t>(fltMs);
                gState.minVbatMv    = static_cast<uint16_t>(minVbatMv);
                if (parsed >= 9) {
                    gState.irSum       = irSum;
                    gState.irEx        = irEx;
                    gState.irEy        = irEy;
                    gState.healthFlags = static_cast<uint8_t>(healthHex & 0xFFU);
                }
                // kunci_otomatis - selama misi aktif di udara roda tetap terkunci, bebas lagi di PRE_FLIGHT/TOUCHDOWN
                if (newState != PRE_FLIGHT && newState != TOUCHDOWN) {
                    gState.wheelLocked = true;
                }
                xSemaphoreGive(xMissionMutex);
            }
        }
    }
}

// baca_uart2_nonblocking - kumpulkan karakter serial2 sampai ketemu newline lalu parse
static void pollUart2Incoming() {
    while (Serial2.available() > 0) {
        char c = static_cast<char>(Serial2.read());
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            gUartRxBuf[gUartRxLen] = '\0';
            processUartLine(gUartRxBuf);
            gUartRxLen = 0;
        } else if (gUartRxLen < (sizeof(gUartRxBuf) - 1)) {
            gUartRxBuf[gUartRxLen++] = c;
        } else {
            // reset_buffer - buang baris kepanjangan agar tidak overflow
            gUartRxLen = 0;
        }
    }
}

#endif // UART_MISSION_BRIDGE_H
