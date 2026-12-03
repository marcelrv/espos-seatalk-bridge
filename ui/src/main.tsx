// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// The device's web UI: espOS's own pages plus the SeaTalk overview, through
// espOS's entry point (espos/docs/ui.md, "Pages from a firmware").
import { registerPage, mount } from "../../espos/ui/src/mount";
import { startBusMonitor } from "./bus";
import { SeatalkPage } from "./seatalk";
import "./seatalk.css";

// Between SignalK (30) and Config (50), where its links lead.
registerPage({ path: "/seatalk", title: "SeaTalk", page: SeatalkPage, order: 45 });
startBusMonitor();
mount();
