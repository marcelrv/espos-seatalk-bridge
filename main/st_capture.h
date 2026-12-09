/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * Bus capture (#56): record SeaTalk traffic in RAM from the web UI and
 * download it as a text file for a bug report.
 *
 *   GET  /api/v1/seatalk/capture         the recording as text (attachment)
 *   GET  /api/v1/seatalk/capture/status  state and size (JSON)
 *   POST /api/v1/seatalk/capture         {"action":"start"|"stop"|"clear"|"mark", ...}
 *
 * The bus task only copies bytes and a timestamp into the buffer (st_cap);
 * the text is made while the download streams.
 */
#pragma once

#include <stdbool.h>

#include "esp_err.h"

/* Register the endpoints; with the bus running, also the RX listener and
 * the TX tap (after st_core_start()). */
esp_err_t st_capture_register(bool bus_running);
