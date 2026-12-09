// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// The device's web UI: espOS's own pages plus the SeaTalk overview, through
// espOS's entry point (espos/docs/ui.md, "Pages from a firmware").
import { registerPage, mount } from "../../espos/ui/src/mount";
import { startBusMonitor } from "./bus";
import { SeatalkPage } from "./seatalk";
import { StatusWithSeatalk } from "./status_card";
import "./seatalk.css";

// espOS's Status page with a SeaTalk card below it (status_card.tsx), at
// espOS's own path and place.
registerPage({ path: "/", title: "Status", page: StatusWithSeatalk, order: 10 });
// Between SignalK (30) and Config (50), where its links lead.
registerPage({ path: "/seatalk", title: "SeaTalk", page: SeatalkPage, order: 45 });
startBusMonitor();
mount();
