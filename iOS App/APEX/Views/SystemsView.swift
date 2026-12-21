import SwiftUI

@MainActor
struct SystemsView: View {
    var body: some View {
        ApexScreen("Systems") {
            SensorsCard()
            DiagnosticsCard()
            AvoidanceCard()
            TerrainCard()
            HealthCard()
            CurrentsCard()
            DebugCard()
        }
    }
}

/// Diagnostics from GET /api/state, matching the web dashboard's Diagnostics panel:
/// IMU, per-leg link / firmware / encoder errors / angles / tracking error, Pi
/// health, GPS precision, waypoint distance, vision time and the event log. Every
/// value is optional, so an older Pi that does not send them just shows "--".
@MainActor
struct DiagnosticsCard: View {
    @Environment(RobotStore.self) private var store

    var body: some View {
        let st = store.state
        ApexCard("Diagnostics", info: """
            IMU: live roll and pitch. Levelling expects roll + with the right side down and pitch + \
            with the nose up; check both on a stand before walking. Link: time since that leg's Pico \
            last sent anything (red over 1 s). Firmware: red if it is not the version the Pi expects, \
            "old" if too old to say. Enc err: encoder decode errors, should stay 0. Angles and error \
            are roll / pitch / knee in degrees; error is target minus measured. Events: the last 20 \
            STALL, CONTACT and ABORTED reports, newest first.
            """, chip: chipText(st), chipLive: chipIsLive(st)) {
            if let st {
                VStack(alignment: .leading, spacing: 14) {
                    imuGroup(st.imu)
                    legsGroup(st)
                    systemGroup(st)
                    eventsGroup(st.events)
                }
            } else {
                Text(store.isConnected ? "Waiting for data..." : "Not connected.")
                    .font(.system(size: 13))
                    .foregroundStyle(Color.apexMuted)
            }
        }
    }

    // MARK: Chip

    private func linkedCount(_ st: ApexState?) -> Int {
        let legs = st?.legs ?? []
        return legs.filter { isLinked($0) }.count
    }

    private func firmwareMismatch(_ st: ApexState?) -> Bool {
        let legs = st?.legs ?? []
        return legs.contains { isLinked($0) && $0.firmware_ok != true }
    }

    private func chipText(_ st: ApexState?) -> String {
        guard let st, st.legs?.first?.link_age_ms != nil || st.imu != nil else { return "--" }
        let base = "\(linkedCount(st))/4 LINKED"
        return firmwareMismatch(st) ? base + " · FW" : base
    }

    private func chipIsLive(_ st: ApexState?) -> Bool {
        linkedCount(st) == 4 && !firmwareMismatch(st)
    }

    // MARK: Groups

    private func imuGroup(_ imu: ApexState.IMU?) -> some View {
        let ok = imu?.valid == true
        return group("IMU") {
            row("Roll (+ right side down)", ok ? signed(imu?.roll_deg) : "--")
            row("Pitch (+ nose up)", ok ? signed(imu?.pitch_deg) : "--")
        }
    }

    private func legsGroup(_ st: ApexState) -> some View {
        let legs = st.legs ?? []
        return group("Legs") {
            if legs.isEmpty {
                note("No leg data.")
            } else {
                ForEach(legs.indices, id: \.self) { i in
                    legBlock(legs[i], fallbackName: "Leg \(i)")
                    if i < legs.count - 1 { Divider().overlay(Color.apexLine) }
                }
            }
        }
    }

    private func legBlock(_ l: ApexState.StateLeg, fallbackName: String) -> some View {
        VStack(alignment: .leading, spacing: 3) {
            HStack {
                Text(l.name ?? fallbackName)
                    .font(.system(size: 13, weight: .bold, design: .monospaced))
                    .foregroundStyle(Color.apexText)
                Spacer()
                Text(linkText(l))
                    .font(.system(size: 12, design: .monospaced))
                    .foregroundStyle(isLinked(l) ? Color.apexText : Color.apexBad)
            }
            row("firmware", firmwareText(l), color: firmwareColor(l))
            row("enc err", whole(l.encoder_errors),
                color: (l.encoder_errors ?? 0) > 0 ? Color.apexBad : Color.apexText)
            row("angles", triple(l.angles_deg))
            row("error", triple(l.tracking_error_deg), color: trackingColor(l.tracking_error_deg))
        }
    }

    private func systemGroup(_ st: ApexState) -> some View {
        group("System") {
            row("Pi CPU", temperatureText(st.pi?.cpu_temp_c), color: temperatureColor(st.pi?.cpu_temp_c))
            row("Throttling", throttleText(st.pi), color: throttleColor(st.pi))
            row("Vision", st.avoidance?.inference_ms.map { "\(Int($0.rounded())) ms" } ?? "--")
            row("GPS HDOP", st.gps?.hdop.map { String(format: "%.2f", $0) } ?? "--")
            row("Next waypoint", distanceText(st.navigation?.distance_to_waypoint_m))
        }
    }

    private func eventsGroup(_ events: [ApexState.LogEvent]?) -> some View {
        let list = events ?? []
        return group("Events (newest first)") {
            if list.isEmpty {
                note(events == nil ? "Not reported by this Pi." : "None.")
            } else {
                ForEach(list.indices, id: \.self) { i in
                    eventRow(list[i])
                }
            }
        }
    }

    private func eventRow(_ e: ApexState.LogEvent) -> some View {
        let kind = (e.kind ?? "?").uppercased()
        let bad = e.kind == "stall" || e.kind == "aborted" || e.kind == "runaway"
        return HStack(spacing: 8) {
            Text(eventTime(e.time_unix)).foregroundStyle(Color.apexMuted)
            Text(kind).foregroundStyle(bad ? Color.apexBad : Color.apexAmber)
            Spacer(minLength: 4)
            Text((e.leg ?? "--") + " " + (e.joint ?? "")).foregroundStyle(Color.apexText)
        }
        .font(.system(size: 12, design: .monospaced))
    }

    // MARK: Pieces (same look as SensorsCard)

    private func group<C: View>(_ title: String, @ViewBuilder _ content: () -> C) -> some View {
        VStack(alignment: .leading, spacing: 6) {
            Text(title.uppercased())
                .font(.system(size: 11, weight: .bold))
                .tracking(1)
                .foregroundStyle(Color.apexMuted)
            VStack(alignment: .leading, spacing: 6) { content() }
                .padding(10)
                .frame(maxWidth: .infinity, alignment: .leading)
                .background(Color.apexWell, in: RoundedRectangle(cornerRadius: 8))
                .overlay(RoundedRectangle(cornerRadius: 8).strokeBorder(Color.apexLine, lineWidth: 1))
        }
    }

    private func row(_ label: String, _ value: String, color: Color = Color.apexText) -> some View {
        HStack(alignment: .firstTextBaseline) {
            Text(label)
                .foregroundStyle(Color.apexMuted)
            Spacer(minLength: 12)
            Text(value)
                .foregroundStyle(value == "--" ? Color.apexMuted : color)
                .multilineTextAlignment(.trailing)
        }
        .font(.system(size: 13, design: .monospaced))
    }

    private func note(_ text: String) -> some View {
        Text(text)
            .font(.system(size: 12))
            .foregroundStyle(Color.apexMuted)
            .fixedSize(horizontal: false, vertical: true)
    }

    // MARK: Formatting

    private func isLinked(_ l: ApexState.StateLeg) -> Bool {
        guard let age = l.link_age_ms else { return false }
        return age <= 1000
    }

    private func linkText(_ l: ApexState.StateLeg) -> String {
        guard let age = l.link_age_ms else { return "never heard" }
        if age < 10000 { return "\(Int(age.rounded())) ms" }
        return "\(Int((age / 1000).rounded())) s ago"
    }

    private func firmwareText(_ l: ApexState.StateLeg) -> String {
        if let fw = l.firmware { return String(Int(fw.rounded())) }
        return isLinked(l) ? "old" : "--"
    }

    private func firmwareColor(_ l: ApexState.StateLeg) -> Color {
        guard isLinked(l) else { return Color.apexText }
        return l.firmware_ok == true ? Color.apexText : Color.apexBad
    }

    private func trackingColor(_ j: ApexState.Joints?) -> Color {
        guard let j else { return Color.apexText }
        let worst = max(abs(j.roll ?? 0), abs(j.pitch ?? 0), abs(j.knee ?? 0))
        return worst > 10 ? Color.apexBad : Color.apexText
    }

    private func signed(_ v: Double?) -> String {
        guard let v else { return "--" }
        return String(format: "%+.1f°", v)
    }

    private func whole(_ v: Double?) -> String {
        guard let v else { return "--" }
        return String(Int(v.rounded()))
    }

    private func triple(_ j: ApexState.Joints?) -> String {
        guard let j, let r = j.roll, let p = j.pitch, let k = j.knee else { return "--" }
        return String(format: "%.1f / %.1f / %.1f", r, p, k)
    }

    private func temperatureText(_ t: Double?) -> String {
        guard let t else { return "--" }
        return String(format: "%.1f °C", t)
    }

    private func temperatureColor(_ t: Double?) -> Color {
        guard let t else { return Color.apexText }
        if t >= 80 { return Color.apexBad }
        if t >= 70 { return Color.apexAmber }
        return Color.apexText
    }

    private func throttleText(_ p: ApexState.PiHealth?) -> String {
        guard let p, p.throttle_flags != nil else { return "--" }
        var now: [String] = []
        if p.under_voltage_now == true { now.append("under-voltage") }
        if p.freq_capped_now == true { now.append("freq capped") }
        if p.throttled_now == true { now.append("throttled") }
        if p.soft_temp_limit_now == true { now.append("temp limit") }
        if !now.isEmpty { return now.joined(separator: ", ") }
        var past: [String] = []
        if p.under_voltage_since_boot == true { past.append("under-voltage") }
        if p.throttled_since_boot == true { past.append("throttled") }
        if !past.isEmpty { return "earlier: " + past.joined(separator: ", ") }
        return "none"
    }

    private func throttleColor(_ p: ApexState.PiHealth?) -> Color {
        guard let p else { return Color.apexText }
        if p.under_voltage_now == true || p.freq_capped_now == true
            || p.throttled_now == true || p.soft_temp_limit_now == true {
            return Color.apexBad
        }
        if p.under_voltage_since_boot == true || p.throttled_since_boot == true {
            return Color.apexAmber
        }
        return Color.apexText
    }

    private func distanceText(_ m: Double?) -> String {
        guard let m else { return "--" }
        if m < 1000 { return String(format: "%.1f m", m) }
        return String(format: "%.2f km", m / 1000)
    }

    private func eventTime(_ t: Double?) -> String {
        guard let t else { return "--:--:--" }
        return Date(timeIntervalSince1970: t).formatted(date: .omitted, time: .standard)
    }
}

@MainActor
struct AvoidanceCard: View {
    @Environment(RobotStore.self) private var store

    var body: some View {
        let s = store.status
        ApexCard("Obstacle Avoidance", info: """
            Camera based. Works in manual and NAV mode: it takes whichever direction the robot wants \
            to travel and returns the nearest one that is actually clear. Fully blocked means stride \
            drops to zero and it marches in place, still standing (unlike STOP). While ON, the video \
            feed shows detection bins (red = blocked).
            """, chip: s.avoidIsAvailable ? (s.avoidIsOn ? "ON" : "OFF") : "NO MODEL", chipLive: s.avoidIsOn) {
            Button {
                store.toggleAvoid()
            } label: {
                Text(!s.avoidIsAvailable ? "Avoidance: no model" : (s.avoidIsOn ? "Avoidance: on" : "Avoidance: off"))
            }
            .apexButton(s.avoidIsOn ? .on : .off, tall: true)
            .disabled(!store.isConnected || !s.avoidIsAvailable)

            Group {
                if !s.avoidIsAvailable {
                    Text("Depth model not loaded. Run python3 vision_obstacle.py --download on the Pi.")
                        .foregroundStyle(Color.apexMuted)
                } else if s.avoidIsOn {
                    let st = AvoidStateInfo.from(s.avoidState)
                    VStack(alignment: .leading, spacing: 4) {
                        (Text(st.label).bold().foregroundStyle(st.color)
                            + Text("  \(st.detail)").foregroundStyle(Color.apexText))
                        Text("steer \(s.avoidSteer >= 0 ? "+" : "")\(s.avoidSteer)°  ·  stride \(s.avoidStride)%")
                            .foregroundStyle(Color(red: 111 / 255, green: 111 / 255, blue: 121 / 255))
                    }
                } else {
                    Text("Off. Steering is unmodified.")
                        .foregroundStyle(Color.apexMuted)
                }
            }
            .font(.system(size: 13, design: .monospaced))
            .fixedSize(horizontal: false, vertical: true)
            .frame(maxWidth: .infinity, alignment: .leading)
            .padding(10)
            .background(Color.apexWell, in: RoundedRectangle(cornerRadius: 8))
            .overlay(RoundedRectangle(cornerRadius: 8).strokeBorder(Color(white: 0.13), lineWidth: 1))
        }
    }
}

@MainActor
struct TerrainCard: View {
    @Environment(RobotStore.self) private var store
    /// Depth view toggle. Off by default; the stream runs only while it is shown.
    @State private var showDepth = false

    var body: some View {
        let s = store.status
        ApexCard("Terrain Check (ToF)", info: """
            Depth camera on the nose maps the ground ahead. Before each step it checks where every \
            foot will land (holes, drops, steps, edges, rubble) and shortens the stride so the feet \
            land short of a hazard. Nothing safe means it marches in place. Only ever slows the \
            robot. Each new walk starts a fresh map, at half stride until the ground under the \
            front feet has been seen.
            """, chip: s.terrainIsAvailable ? (s.terrainIsOn ? TerrainStateInfo.from(s.terrainState).label : "OFF") : "NO CAMERA",
            chipLive: s.terrainIsOn) {
            Button {
                store.toggleTerrain()
            } label: {
                Text(!s.terrainIsAvailable ? "Terrain: no camera" : (s.terrainIsOn ? "Terrain: on" : "Terrain: off"))
            }
            .apexButton(s.terrainIsOn ? .on : .off, tall: true)
            .disabled(!store.isConnected || !s.terrainIsAvailable)

            Group {
                if !s.terrainIsAvailable {
                    Text("ToF camera not running. Check its ribbon and 5 V lead, then run python3 tof_terrain.py --live on the Pi.")
                        .foregroundStyle(Color.apexMuted)
                } else if s.terrainIsOn {
                    let st = TerrainStateInfo.from(s.terrainState)
                    VStack(alignment: .leading, spacing: 4) {
                        (Text(st.label).bold().foregroundStyle(st.color)
                            + Text("  \(st.detail)").foregroundStyle(Color.apexText))
                        Text("stride \(s.terrainStride)%  ·  \(s.terrainFootholdText)")
                            .foregroundStyle(Color(red: 111 / 255, green: 111 / 255, blue: 121 / 255))
                    }
                } else {
                    Text("Off. Stride is unmodified.")
                        .foregroundStyle(Color.apexMuted)
                }
            }
            .font(.system(size: 13, design: .monospaced))
            .fixedSize(horizontal: false, vertical: true)
            .frame(maxWidth: .infinity, alignment: .leading)
            .padding(10)
            .background(Color.apexWell, in: RoundedRectangle(cornerRadius: 8))
            .overlay(RoundedRectangle(cornerRadius: 8).strokeBorder(Color(white: 0.13), lineWidth: 1))

            Button {
                showDepth.toggle()
            } label: {
                Text(showDepth ? "Depth view: on" : "Depth view: off")
            }
            .apexButton(showDepth ? .on : .off, tall: true)
            .disabled(!store.isConnected || !s.tofViewIsAvailable)

            if showDepth && s.tofViewIsAvailable {
                DepthView()
                Text("Red = near, then orange, green, blue, violet = 2 m. Black = no return. 5 frames/s, streamed only while shown.")
                    .font(.system(size: 11))
                    .foregroundStyle(Color.apexMuted)
                    .fixedSize(horizontal: false, vertical: true)
                    .frame(maxWidth: .infinity, alignment: .leading)
            }
        }
    }
}

/// The live depth view (/tof_feed), pixel-sharp at the sensor's 4:3. Registers
/// as a consumer of store.tofFeed, so it only downloads while on screen.
@MainActor
struct DepthView: View {
    @Environment(RobotStore.self) private var store

    var body: some View {
        let feed = store.tofFeed
        ZStack {
            Color.black
            if let img = feed.image {
                Image(uiImage: img)
                    .resizable()
                    .interpolation(.none)
                    .scaledToFit()
            }
            if feed.state != .streaming {
                Text(feed.state == .failed ? "No depth view. Retrying" : "Connecting to depth camera")
                    .font(.system(size: 12, weight: .semibold, design: .monospaced))
                    .foregroundStyle(Color.apexMuted)
            }
        }
        .aspectRatio(4.0 / 3.0, contentMode: .fit)
        .clipShape(RoundedRectangle(cornerRadius: 8, style: .continuous))
        .overlay(RoundedRectangle(cornerRadius: 8, style: .continuous).strokeBorder(Color.apexLine, lineWidth: 1))
        .onAppear { store.tofFeed.acquire() }
        .onDisappear { store.tofFeed.release() }
    }
}

@MainActor
struct HealthCard: View {
    @Environment(RobotStore.self) private var store

    var body: some View {
        let s = store.status
        let down = s.offlineSubsystems.count
        ApexCard("Subsystems", info: "Health bits reported by pi5_main.py. A subsystem can also drop out mid-run, for example if the compass stops reading.",
                 chip: store.isConnected ? (down == 0 ? "ALL UP" : "\(down) DOWN") : "--",
                 chipLive: store.isConnected && down == 0) {
            LazyVGrid(columns: [GridItem(.flexible(), spacing: 8), GridItem(.flexible(), spacing: 8)], spacing: 8) {
                ForEach(Subsystem.all.indices, id: \.self) { i in
                    let up = s.subsystemUp(i)
                    let optional = Subsystem.optional.contains(i)
                    let color: Color = !store.isConnected ? .apexMuted
                        : (up ? .apexGreen : (optional ? .apexMuted : .apexAmber))
                    HStack(spacing: 8) {
                        Image(systemName: Subsystem.icons[i])
                            .font(.system(size: 13))
                            .foregroundStyle(color)
                            .frame(width: 18)
                        Text(Subsystem.all[i])
                            .font(.system(size: 13, weight: .semibold))
                            .foregroundStyle(Color.apexText)
                            .lineLimit(1)
                            .minimumScaleFactor(0.8)
                        Spacer(minLength: 0)
                        Circle().fill(color).frame(width: 8, height: 8)
                            .shadow(color: color.opacity(0.8), radius: 3)
                    }
                    .padding(.horizontal, 10)
                    .frame(height: 40)
                    .background(Color.apexWell, in: RoundedRectangle(cornerRadius: 8))
                    .overlay(RoundedRectangle(cornerRadius: 8).strokeBorder(Color.apexLine, lineWidth: 1))
                    .accessibilityElement(children: .combine)
                    .accessibilityValue(optional ? (up ? "connected" : "not connected") : (up ? "online" : "offline"))
                }
            }
        }
    }
}

@MainActor
struct CurrentsCard: View {
    @Environment(RobotStore.self) private var store

    var body: some View {
        let s = store.status
        ApexCard("Motor Currents", info: """
            Live current per motor from each BTS7960's current-sense outputs, shown as right side / \
            left side of the driver (RPWM / LPWM). Only the side that is driving reports, so one value \
            is normally near zero. Updates about once a second. -- means that leg is not reporting or \
            its ADC reads as dead.
            """, chip: "\(s.legsReportingCurrent)/4 LEGS", chipLive: s.legsReportingCurrent == 4) {
            Grid(alignment: .trailing, horizontalSpacing: 6, verticalSpacing: 0) {
                GridRow {
                    Text("Leg").gridColumnAlignment(.leading)
                    ForEach(Joint.names, id: \.self) { Text("\($0) R/L") }
                }
                .font(.system(size: 11, weight: .semibold, design: .monospaced))
                .foregroundStyle(Color.apexMuted)
                .padding(.bottom, 6)

                ForEach(0..<4, id: \.self) { leg in
                    Divider().overlay(Color.apexLine)
                    GridRow {
                        Text(Leg.names[leg])
                            .foregroundStyle(Color.apexText)
                            .gridColumnAlignment(.leading)
                        ForEach(0..<3, id: \.self) { joint in
                            cell(s, leg: leg, joint: joint)
                        }
                    }
                    .font(.system(size: 12, design: .monospaced))
                    .padding(.vertical, 8)
                }
            }
            .frame(maxWidth: .infinity)
        }
    }

    @ViewBuilder
    private func cell(_ s: ApexStatus, leg: Int, joint: Int) -> some View {
        if let r = s.current(leg: leg, joint: joint, side: 0), let l = s.current(leg: leg, joint: joint, side: 1) {
            Text(amps(r) + "/" + amps(l))
                .foregroundStyle(color(forMilliamps: max(r, l)))
                .lineLimit(1)
                .minimumScaleFactor(0.7)
        } else {
            Text("--").foregroundStyle(Color.apexMuted)
        }
    }

    // Display-only highlight thresholds. Motor stall is about 9.1 A, so 8 A reads
    // as near stall. Tune these to taste; nothing on the robot uses them.
    private static let warnMilliamps = 5000
    private static let highMilliamps = 8000

    private func color(forMilliamps mA: Int) -> Color {
        if mA >= Self.highMilliamps { return .apexBad }
        if mA >= Self.warnMilliamps { return .apexAmber }
        return .apexText
    }

    private func amps(_ mA: Int) -> String {
        String(format: "%.2f", Double(mA) / 1000)
    }
}

@MainActor
struct DebugCard: View {
    @Environment(RobotStore.self) private var store

    var body: some View {
        let s = store.status
        ApexCard("Debug: Leg Deactivation", info: """
            Testing only. A deactivated leg is still fully computed every gait step, it just receives \
            no wire signal, so it holds its last position while the other three keep walking.
            """) {
            LazyVGrid(columns: [GridItem(.flexible(), spacing: 8), GridItem(.flexible(), spacing: 8)], spacing: 8) {
                ForEach(0..<4, id: \.self) { leg in
                    let off = s.isDeactivated(leg)
                    Button {
                        store.toggleLeg(leg)
                    } label: {
                        Text((off ? "Reactivate " : "Deactivate ") + Leg.names[leg])
                    }
                    .apexButton(off ? .degraded : .normal)
                    .disabled(!store.isConnected)
                }
            }
            // Re-identify legs: the Pi finds the four Picos again without a power
            // cycle (about 3 s). The Pi refuses it while walking.
            let reid = store.state?.robot?.reidentifying == true
            Button(reid ? "Re-identifying..." : "Re-identify legs") {
                store.reidentifyLegs()
            }
            .apexButton(.normal)
            .disabled(!store.isConnected || s.isWalking || reid)
        }
    }
}
