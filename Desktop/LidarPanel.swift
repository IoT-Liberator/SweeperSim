// SPDX-License-Identifier: Apache-2.0
import SwiftUI

struct LidarPanel: View {
  @ObservedObject var s: Session
  @State private var overhead = false
  @State private var follow = false
  @State private var labels = true
  @State private var quarter = 0
  @State private var zoom: Double = 1
  @State private var pan = CGSize.zero
  @GestureState private var drag = CGSize.zero
  @GestureState private var pinch: CGFloat = 1
  @State private var placing = false
  @State private var badPlace = false
  @State private var rays = true
  @State private var hits = true
  private let t = palette
  private var scan: ScanState? { s.snapshot?.lidar }

  var body: some View {
    VStack(spacing: 0) {
      HStack(spacing: 10) {
        Image(systemName: "cube.transparent").foregroundStyle(blue)
        Text(s.plan?.name ?? "House").fontWeight(.semibold)
        Text("·  \(s.status)").foregroundStyle(t.sub)
        Text(clockText(s.ticks)).foregroundStyle(t.sub).monospacedDigit()
        Spacer()
        Picker("Camera", selection: $overhead) {
          Text("Isometric").tag(false)
          Text("Top").tag(true)
        }.labelsHidden().pickerStyle(.segmented).frame(width: 164)
          .onChange(of: overhead) { pan = .zero }
        Button {
          placing.toggle()
          badPlace = false
        } label: {
          Label(placing ? "Cancel" : "Place", systemImage: "mappin.and.ellipse")
        }.disabled(!s.canStep).help("While paused, choose a starting point on the floor")
      }.padding(.horizontal, 15).frame(height: 43)
      Divider()
      if let plan = s.plan {
        GeometryReader { proxy in
          let pose = scan?.pose ?? plan.start
          let camera = MapCamera(
            plan: plan, size: proxy.size, pose: pose, quarter: quarter, overhead: overhead,
            zoom: adjusted(zoom * pinch),
            pan: CGSize(width: pan.width + drag.width, height: pan.height + drag.height),
            follow: follow)
          ZStack {
            HouseScene(
              plan: plan, camera: camera, pose: pose, history: s.recording.scan,
              emitted: scan?.total ?? 0, showRays: rays,
              showHits: hits, softReader: s.physicsReader
            )
            .frame(width: proxy.size.width, height: proxy.size.height)
            .allowsHitTesting(false)
            ContactOverlay(
              camera: camera, pose: pose, edge: plan.edge, sensors: s.snapshot?.sensors,
              dock: plan.dock
            )
            .allowsHitTesting(false)
            if labels {
              ForEach(plan.segments) { room in
                let screen = camera.project(room.x, room.y, 0.12)
                let bot = camera.project(pose[0], pose[1], 0.1)
                if hypot(screen.x - bot.x, screen.y - bot.y) > 46 {
                  Text(room.title).font(.system(size: 11, weight: .medium))
                    .foregroundStyle(.white).padding(.horizontal, 6).padding(.vertical, 3)
                    .background(ink(0x102234, 0.70), in: Capsule()).position(screen)
                }
              }
            }
            Color.clear.contentShape(Rectangle())
              .gesture(
                DragGesture(minimumDistance: 3).updating($drag) { v, cur, _ in
                  cur = v.translation
                }.onEnded { v in
                  pan.width += v.translation.width
                  pan.height += v.translation.height
                }
              )
              .simultaneousGesture(
                MagnificationGesture().updating($pinch) { v, cur, _ in cur = v }
                  .onEnded { zoom = adjusted(zoom * $0) }
              )
              .onTapGesture(coordinateSpace: .local) { pt in
                guard placing, s.canStep else { return }
                let at = camera.floorPoint(pt)
                // The grid is checked here; with a mesh the engine checks the
                // body against it and says why when it refuses.
                guard plan.mesh != nil || plan.fits(at: at) else {
                  badPlace = true
                  return
                }
                s.openLidar(at: [at.x, at.y, pose[2]])
                placing = false
                badPlace = false
              }
            sceneTools(camera)
          }.clipped()
        }
      }
      Divider()
      HStack(spacing: 8) {
        Text("Reset probes").foregroundStyle(t.sub)
        // The start poses the scene file carries.
        if s.plan?.wall != nil {
          Button("Wall") { approach(s.plan?.wall) }
        }
        if s.plan?.stairs != nil {
          Button("Stairs") { approach(s.plan?.stairs) }
        }
        if s.plan?.dockApproach != nil {
          Button("Dock") { approach(s.plan?.dockApproach) }
        }
        Spacer()
        if let m = s.snapshot?.motion {
          Text(String(format: "PWM  %.1f / %.1f %%", m.duty[0] * 100, m.duty[1] * 100))
            .monospacedDigit()
        }
      }.padding(.horizontal, 14).frame(height: 32).controlSize(.small).font(.system(size: 12))
      HStack(spacing: 14) {
        Toggle("Rays", isOn: $rays)
        Toggle("Returns", isOn: $hits)
        Toggle("Rooms", isOn: $labels)
        Spacer()
        if let m = s.snapshot?.motion {
          Text(String(format: "Wheels    %.0f / %.0f mm/s", m.wheels[0] * 1000, m.wheels[1] * 1000))
            .foregroundStyle(t.sub).monospacedDigit()
        }
      }.font(.system(size: 12)).controlSize(.small).padding(.horizontal, 14).frame(height: 35)
      Divider()
      DriveControls(s: s)
    }.onChange(of: s.phase) { if !s.canStep { placing = false } }
  }

  private func approach(_ at: [Double]?) {
    guard let at else { return }
    follow = true
    zoom = 2.6
    pan = .zero
    placing = false
    labels = false
    s.details = true
    s.reset(approach: at)
  }
  private func adjusted(_ z: Double) -> Double { min(6, max(0.65, z)) }
  private func sceneTools(_ cam: MapCamera) -> some View {
    VStack {
      HStack(alignment: .top) {
        VStack(alignment: .leading, spacing: 4) {
          Label(
            (scan?.total ?? 0) == 0
              ? "360° preview" : "Complete revolutions  ·  \((scan?.total ?? 0) / 360)",
            systemImage: "dot.radiowaves.left.and.right"
          )
          .fontWeight(.semibold).foregroundStyle(ink(0x68f9e3))
          if let issue = s.issue {
            Text(issue).foregroundStyle(.orange)
          } else if placing {
            Text(badPlace ? "Choose a clear area away from the wall." : "Choose a point on the floor.")
              .foregroundStyle(.yellow)
          } else if let io = s.snapshot?.sensors, io.cliff != 0 {
            Text("No floor beneath the sensor").foregroundStyle(.yellow)
          } else if s.snapshot?.contact == true {
            Text("Edge contact · wheels may slip").foregroundStyle(.yellow)
          } else if let plan = s.plan {
            Text(sceneSummary(plan))
          }
        }.font(.system(size: 12)).padding(10).background(
          ink(0x0b1628, 0.77), in: RoundedRectangle(cornerRadius: 10))
        Spacer()
        HStack(spacing: 3) {
          cameraButton("rotate.left", "Rotate left") {
            quarter = (quarter + 3) % 4
            overhead = false
            pan = .zero
          }
          cameraButton("rotate.right", "Rotate right") {
            quarter = (quarter + 1) % 4
            overhead = false
            pan = .zero
          }
          Divider().frame(height: 17)
          cameraButton("minus", "Zoom out") { zoom = adjusted(zoom / 1.3) }
          cameraButton("plus", "Zoom in") { zoom = adjusted(zoom * 1.3) }
          cameraButton("scope", "Follow robot", follow) {
            follow.toggle()
            zoom = 1
            pan = .zero
          }
          cameraButton("house", "Whole house") {
            follow = false
            zoom = 1
            pan = .zero
            quarter = 0
          }
        }.padding(4).background(ink(0x0b1628, 0.84), in: RoundedRectangle(cornerRadius: 10))
      }
      Spacer()
      HStack(alignment: .bottom) {
        HStack(spacing: 6) {
          Circle().fill(ink(0x55ffe9)).frame(width: 7, height: 7)
          Text("Beam")
          Circle().fill(ink(0xffbf55)).frame(width: 7, height: 7).padding(.leading, 6)
          Text("Echo")
          Image(systemName: "location.north.fill").foregroundStyle(ink(0xffbf55)).padding(
            .leading, 6)
          Text("Direction")
        }.padding(9).background(ink(0x0b1628, 0.76), in: RoundedRectangle(cornerRadius: 9))
        Spacer()
        let unit = cam.px > 135 ? 0.25 : 1.0
        VStack(spacing: 3) {
          Text(unit == 1 ? "1 m" : "25 cm")
          Rectangle().frame(width: unit * cam.px, height: 2)
        }.padding(7).background(ink(0x0b1628, 0.7), in: RoundedRectangle(cornerRadius: 7))
      }.font(.system(size: 11, weight: .medium))
    }.foregroundStyle(.white).padding(14)
  }
  private func cameraButton(
    _ symbol: String, _ title: String, _ active: Bool = false, doAction: @escaping () -> Void
  ) -> some View {
    Button(action: doAction) {
      Image(systemName: symbol).font(.system(size: 14, weight: .medium)).frame(
        width: 29, height: 27
      )
      .foregroundStyle(active ? ink(0x57f7dd) : .white).contentShape(Rectangle())
    }.buttonStyle(.plain).help(title).accessibilityLabel(title)
  }
}

// MARK: - Explore mode scene pane

/// Shows the V6 house scene with live robot position from LinuxRun POSE lines.
/// Used in explore (--mode explore --seconds 900) with 120 s simulated start delay.
struct ExploreScenePane: View {
  let plan: FloorPlan
  @ObservedObject var run: LinuxRun
  @ObservedObject var lens: SceneCamera
  /// Set by the window when the pane can take over the whole content area.
  var expanded: Binding<Bool>? = nil
  @GestureState private var drag = CGSize.zero
  @GestureState private var pinch: CGFloat = 1
  private let t = palette

  private var pose: [Double] {
    if let p = run.livePose { return [p.x, p.y, p.yaw] }
    return plan.start
  }

  var body: some View {
    VStack(spacing: 0) {
      HStack(spacing: 10) {
        Image(systemName: "figure.walk").foregroundStyle(Color(red: 0.43, green: 0.91, blue: 0.72))
        Text("Exploration · \(plan.name)").fontWeight(.semibold)
        Text("·  \(run.phase)").foregroundStyle(t.sub)
        if let p = run.livePose {
          Text(String(format: "X %.2f  Y %.2f  Yaw %.1f°  Rays %d",
                      p.x, p.y, p.yaw * 180 / .pi, p.rays))
            .font(.system(size: 12, design: .monospaced)).foregroundStyle(t.sub)
        }
        Spacer()
        Picker("Camera", selection: $lens.overhead) {
          Text("Isometric").tag(false)
          Text("Top").tag(true)
        }.labelsHidden().pickerStyle(.segmented).frame(width: 164)
          .onChange(of: lens.overhead) { lens.pan = .zero }
      }.padding(.horizontal, 15).frame(height: 43)
      Divider()
      GeometryReader { proxy in
        let camera = MapCamera(
          plan: plan, size: proxy.size, pose: pose, quarter: lens.quarter,
          overhead: lens.overhead, zoom: min(6, max(0.65, lens.zoom * pinch)), pan: CGSize(
            width: lens.pan.width + drag.width, height: lens.pan.height + drag.height),
          follow: lens.follow && run.livePose != nil)
        let history = trailHistory
        ZStack {
          HouseScene(
            plan: plan, camera: camera, pose: pose,
            history: history,
            emitted: history.last?.tick ?? 0,
            showRays: true, showHits: true, softReader: run.physicsReader)
            .frame(width: proxy.size.width, height: proxy.size.height)
            .allowsHitTesting(false)
          // Dock label if plan has dock
          if let dock = plan.dock {
            let dockScreen = camera.project(dock[0], dock[1], 0.1)
            VStack(spacing: 2) {
              Image(systemName: "bolt.fill").foregroundStyle(Color.yellow)
              Text("Dock").font(.system(size: 10, weight: .semibold))
            }.foregroundStyle(.white).padding(.horizontal, 5).padding(.vertical, 3)
              .background(ink(0x102234, 0.80), in: RoundedRectangle(cornerRadius: 6))
              .position(dockScreen)
              .allowsHitTesting(false)
          }
          Color.clear.contentShape(Rectangle())
            .gesture(
              DragGesture(minimumDistance: 3).updating($drag) { v, cur, _ in
                cur = v.translation
              }.onEnded { v in
                lens.pan.width += v.translation.width
                lens.pan.height += v.translation.height
              }
            )
            .simultaneousGesture(
              MagnificationGesture().updating($pinch) { v, cur, _ in cur = v }
                .onEnded { lens.zoom = min(6, max(0.65, lens.zoom * $0)) }
            )
          sceneTools(camera)
        }.clipped()
      }
    }
  }

  /// Build a ScanHistory whose trail matches poseTrail from LinuxRun.
  private var trailHistory: ScanHistory {
    let h = ScanHistory()
    h.setTrail(run.poseTrail)
    h.setBeams(run.scanBeams)
    return h
  }

  private func sceneTools(_ cam: MapCamera) -> some View {
    VStack {
      HStack(alignment: .top) {
        VStack(alignment: .leading, spacing: 4) {
          if run.livePose == nil {
            Label("No position data", systemImage: "clock")
              .foregroundStyle(Color.yellow)
          } else {
            Label("Trail  ·  \(run.poseTrail.count) points",
                  systemImage: "location.fill")
              .foregroundStyle(Color(red: 0.43, green: 0.91, blue: 0.72))
          }
          Text(sceneSummary(plan))
          switch run.scanner {
          case .turning(let rpm):
            Text(String(format: "LDS  ·  %.0f rpm", rpm))
              .foregroundStyle(Color(red: 0.43, green: 0.91, blue: 0.72))
          case .stopped:
            Text("LDS stopped").foregroundStyle(Color.yellow)
          case nil:
            EmptyView()
          }
        }.font(.system(size: 12)).fontWeight(.semibold).foregroundStyle(.white)
          .padding(10).background(ink(0x0b1628, 0.77), in: RoundedRectangle(cornerRadius: 10))
        Spacer()
        HStack(spacing: 3) {
          cameraButton("rotate.left", "Rotate left") {
            lens.quarter = (lens.quarter + 3) % 4; lens.overhead = false; lens.pan = .zero
          }
          cameraButton("rotate.right", "Rotate right") {
            lens.quarter = (lens.quarter + 1) % 4; lens.overhead = false; lens.pan = .zero
          }
          Divider().frame(height: 17)
          cameraButton("minus", "Zoom out") { lens.zoom = min(6, max(0.65, lens.zoom / 1.3)) }
          cameraButton("plus", "Zoom in") { lens.zoom = min(6, max(0.65, lens.zoom * 1.3)) }
          cameraButton("scope", "Follow robot", lens.follow) {
            lens.follow.toggle(); lens.zoom = 1; lens.pan = .zero
          }
          cameraButton("house", "Whole house") {
            lens.follow = false; lens.zoom = 1; lens.pan = .zero; lens.quarter = 0; lens.overhead = false
          }
          if let expanded {
            Divider().frame(height: 17)
            cameraButton(
              expanded.wrappedValue
                ? "arrow.down.right.and.arrow.up.left" : "arrow.up.left.and.arrow.down.right",
              expanded.wrappedValue ? "Back to panels" : "Expand panel to window"
            ) { expanded.wrappedValue.toggle() }
          }
        }.padding(4).background(ink(0x0b1628, 0.84), in: RoundedRectangle(cornerRadius: 10))
      }
      Spacer()
    }.foregroundStyle(.white).padding(14)
  }

  private func cameraButton(
    _ symbol: String, _ title: String, _ active: Bool = false, doAction: @escaping () -> Void
  ) -> some View {
    Button(action: doAction) {
      Image(systemName: symbol).font(.system(size: 14, weight: .medium))
        .frame(width: 29, height: 27)
        .foregroundStyle(active ? ink(0x57f7dd) : .white).contentShape(Rectangle())
    }.buttonStyle(.plain).help(title).accessibilityLabel(title)
  }
}

struct ScanInspector: View {
  @ObservedObject var s: Session
  var h: ScanHistory { s.recording.scan }
  private let t = palette
  var body: some View {
    VStack(spacing: 0) {
      HStack {
        Image(systemName: "sensor.fill").foregroundStyle(blue)
        Text("Sensors · V6").font(.system(size: 15, weight: .semibold))
        Spacer()
        Button {
          s.saveScan()
        } label: {
          Image(systemName: "square.and.arrow.up")
        }
        .help("Export the latest rays to CSV").disabled(h.beams.isEmpty).buttonStyle(.plain)
      }.padding(.horizontal, 15).frame(height: 43)
      Divider()
      ScrollView {
        VStack(alignment: .leading, spacing: 10) {
          if let scan = s.snapshot?.lidar {
            if let signals = s.snapshot?.sensors {
              ContactInspector(s: s, signals: signals)
              Divider()
            }
            let pose = scan.pose
            Text("Latest measurements").fontWeight(.semibold)
            Canvas { g, size in
              let c = CGPoint(x: size.width / 2, y: size.height / 2)
              let k = min(size.width, size.height) / 2 / scan.range
              for n in 1...3 {
                let r = k * Double(n) * 2
                g.stroke(
                  Path(ellipseIn: CGRect(x: c.x - r, y: c.y - r, width: 2 * r, height: 2 * r)),
                  with: .color(adaptive(0xb4c7df, 0x4a5d75)), lineWidth: 0.7)
              }
              g.seg([p(c.x, 0), p(c.x, size.height)], adaptive(0xb4c7df, 0x4a5d75), 0.7)
              g.seg(
                [p(c.x - size.height / 2, c.y), p(c.x + size.height / 2, c.y)], adaptive(0xb4c7df, 0x4a5d75), 0.7)
              let sn = sin(pose[2])
              let cs = cos(pose[2])
              for r in h.beams where r.distance > 0 {
                let x = r.x - pose[0]
                let y = r.y - pose[1]
                g.oval(
                  c.x + (x * sn - y * cs) * k, c.y - (x * cs + y * sn) * k, 1.55, 1.55,
                  adaptive(0x008f83, 0x4fe0ca))
              }
              g.poly([p(c.x, c.y - 7), p(c.x - 4, c.y + 4), p(c.x + 4, c.y + 4)], orange)
            }.frame(height: 164).padding(.vertical, 3)
            row("Echoes", "\(h.hits) / \(h.beams.count)")
            row("No echo", "\(h.beams.count-h.hits)")
            row("Minimum", metres(h.minimum))
            row("Maximum", metres(h.maximum))
            row("Rays emitted", "\(scan.total)")
            Divider().padding(.vertical, 2)
            Text("Robot · " + (s.plan?.room(at: pose)?.title ?? s.plan?.name ?? "")).fontWeight(.semibold)
            row("X / Y", String(format: "%.2f / %.2f m", pose[0], pose[1]))
            row(
              "Heading",
              String(format: "%.1f°", (pose[2] * 180 / .pi).truncatingRemainder(dividingBy: 360)))
            if let r = h.last {
              row("Index", String(r.bin))
              row("Last ray", r.distance > 0 ? metres(r.distance) : "no echo")
            }
            Divider().padding(.vertical, 2)
            Text("Virtual scanner").fontWeight(.semibold)
            row("Rotation", "\(scan.hz) Hz · \(scan.hz*60) rpm")
            row("Resolution", "\(scan.bins) / revolution")
            row("Range", metres(scan.range))
            Text("Independent planar scan. Wall heights are illustrative.").foregroundStyle(
              t.sub
            ).fixedSize(horizontal: false, vertical: true)
            Button("Step one revolution") { s.step(72_000_000 / UInt64(scan.hz)) }
              .disabled(!s.canStep)
          } else {
            Text(s.issue ?? "Loading scene…")
          }
        }.font(.system(size: 13)).padding(15)
      }
    }.frame(width: 238).background(t.side)
  }
  func metres(_ v: Double?) -> String { v.map { String(format: "%.3f m", $0) } ?? "—" }
  func row(_ k: String, _ value: String) -> some View {
    HStack {
      Text(k).foregroundStyle(t.sub)
      Spacer()
      Text(value).monospacedDigit()
    }
  }
}

/// "Default House · 6 zones · 5 cm cell · mesh": the scene's name, zones, grid cell,
/// and whether the engine simulates a mesh.
func sceneSummary(_ plan: FloorPlan) -> String {
  let cell = Int((plan.cell * 100).rounded())
  return "\(plan.name)  ·  \(plan.segments.count) zones  ·  \(cell) cm cell"
    + (plan.mesh != nil ? "  ·  mesh" : "")
}

private struct ContactOverlay: View {
  let camera: MapCamera
  let pose: [Double]
  /// The grid's step edge; none in a scene whose mesh has the real floor.
  let edge: [Double]?
  let sensors: SensorState?
  var dock: [Double]? = nil
  var body: some View {
    Canvas { g, _ in
      let red = ink(0xff5058)
      if let edge {
        let a = camera.project(edge[0], edge[1], 0.025)
        let b = camera.project(edge[2], edge[3], 0.025)
        g.seg([a, b], red, 3)
        if camera.px > 90 { g.label("Step", a.x, a.y - 15, 12, .white, .semibold, .center) }
      }
      // Dock marker overlay
      if let dock, dock.count >= 3 {
        let dp = camera.project(dock[0], dock[1], 0.025)
        let dockColor = Color(red: 1.0, green: 0.80, blue: 0.1)
        g.oval(dp.x, dp.y, 7, 7, dockColor)
        g.edge(dp.x, dp.y, 10, 10, dockColor, 1.5)
        if camera.px > 60 {
          g.label("Dock", dp.x, dp.y - 18, 11, .white, .semibold, .center)
        }
      }
      guard let io = sensors else { return }
      let c = cos(pose[2])
      let sn = sin(pose[2])
      func xy(_ x: Double, _ y: Double) -> CGPoint {
        camera.project(pose[0] + x * c - y * sn, pose[1] + x * sn + y * c, 0.082)
      }
      for i in 0..<4 {
        let q = xy(io.points[i][0], io.points[i][1])
        let missing = io.cliff & (1 << i) != 0
        if camera.px > 90 || missing {
          let r = missing ? 5.0 : 3.2
          g.oval(q.x, q.y, r + 1, r + 1, ink(0x102234))
          g.oval(q.x, q.y, r, r, missing ? red : ink(0x6efdd9))
        }
      }
      for i in 0..<2 where io.bumper & (1 << i) != 0 {
        let arc = (0...20).map { k -> CGPoint in
          let t = Double(k) * 0.073 * (i == 0 ? 1 : -1)
          return xy(0.1715 * cos(t), 0.1715 * sin(t))
        }
        g.seg(arc, red, 4)
      }
    }
  }
}

private struct ContactInspector: View {
  @ObservedObject var s: Session
  let signals: SensorState
  func pair(_ i: Int) -> String {
    signals.tlv[i]?.map { String(format: "%02X", $0) }.joined(separator: " ") ?? "—"
  }
  var body: some View {
    VStack(alignment: .leading, spacing: 7) {
      Text("Bumper · travel L / R").fontWeight(.semibold)
      Text(
        String(
          format: "%.2f / %.2f mm   PD8/10 %d %d", signals.mm[0], signals.mm[1], signals.bumper & 1,
          signals.bumper >> 1)
      )
      .monospaced().foregroundStyle(signals.bumper > 0 ? .red : palette.sub)
      HStack(spacing: 4) {
        ForEach(0..<4, id: \.self) { i in
          let lost = signals.cliff & (1 << i) != 0
          Text(["LF", "RF", "LB", "RB"][i]).fontWeight(.semibold)
            .frame(maxWidth: .infinity).padding(.vertical, 4)
            .foregroundStyle(lost ? .white : adaptive(0x14625c, 0x8ff0dd))
            .background(lost ? Color.red : adaptive(0xc9f0e8, 0x16403b), in: RoundedRectangle(cornerRadius: 5))
            .help(lost ? "No floor return" : "Floor present")
        }
      }
      Text("UART2 · TLV 0x21 / 0x23").fontWeight(.semibold)
      Text(pair(0) + "    /    " + pair(1)).monospaced().foregroundStyle(blue)
      Text("Average PWM · wheel speed").foregroundStyle(palette.sub)
      Canvas { g, size in
        let samples = s.recording.driveSamples
        let pivot = s.recording.sensorEvents.last(where: {
          $0.text.hasPrefix("PD8/10") || $0.text.hasPrefix("ADC ")
        })?.tick
        let t1 = min(Double(s.ticks), Double(pivot ?? s.ticks) + 72e6)
        func x(_ tick: UInt64) -> Double { size.width * (1 + (Double(tick) - t1) / 144e6) }
        let y = size.height * 0.68
        g.seg([p(0, y), p(size.width, y)], palette.line, 1)
        if let pivot { g.seg([p(x(pivot), 0), p(x(pivot), size.height)], .red, 1) }
        var a = [CGPoint]()
        var b = [CGPoint]()
        for sample in samples.reversed() {
          let u = x(sample.tick)
          if u < 0 { break }
          if u > size.width { continue }
          a.append(p(u, y - sample.duty * size.height))
          b.append(p(u, y - sample.speed * size.height / 0.55))
        }
        if a.count > 1 {
          g.seg(a, blue, 1.6)
          g.seg(b, orange, 1.4)
        }
      }.frame(height: 58).clipped().background(adaptive(0xf0f5fb, 0x1c242e), in: RoundedRectangle(cornerRadius: 6))
      HStack {
        Text("PWM").foregroundStyle(blue)
        Text("Wheels").foregroundStyle(orange)
        Spacer()
        Text("2 s").foregroundStyle(palette.sub)
      }
      Text("Events · virtual ms").fontWeight(.semibold)
      ScrollView {
        VStack(alignment: .leading, spacing: 5) {
          ForEach(Array(s.recording.sensorEvents.enumerated().reversed()), id: \.offset) { entry in
            let e = entry.element
            Text(String(format: "%.2f  ", Double(e.tick) / 72000) + e.text)
              .font(.system(size: 10, design: .monospaced)).frame(
                maxWidth: .infinity, alignment: .leading
              )
              .foregroundStyle(
                e.text.hasPrefix("TLV") ? blue : e.text.hasPrefix("MCU") ? palette.text : orange
              )
              .fixedSize(horizontal: false, vertical: true)
          }
        }
      }.frame(height: 150)
    }.font(.system(size: 12))
  }
}
