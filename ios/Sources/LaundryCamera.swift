import ARKit
import SceneKit
import SwiftUI

@MainActor
final class Tracker: ObservableObject {
    let session = ARSession()
    @Published var status = "Disconnected"
    @Published var visible = "Waiting for camera"
    @Published var connected = false
    private var socket: URLSessionWebSocketTask?
    private var worker: Task<Void, Never>?

    func start(host: String, token: String) {
        stop()
        guard ARWorldTrackingConfiguration.isSupported else {
            status = "World tracking requires a supported iPhone"
            return
        }
        var images = Set<ARReferenceImage>()
        for side in ["left", "right"] {
            guard let image = UIImage(named: side)?.cgImage else {
                status = "Missing marker image: " + side
                return
            }
            let reference = ARReferenceImage(image, orientation: .up, physicalWidth: 0.08)
            reference.name = side
            images.insert(reference)
        }
        guard let url = URL(string: "ws://" + host + "/phone"), url.host != nil,
              !token.isEmpty else { status = "Enter a station and pairing token"; return }
        let config = ARWorldTrackingConfiguration()
        config.detectionImages = images
        config.maximumNumberOfTrackedImages = 2
        session.run(config, options: [.resetTracking, .removeExistingAnchors])
        var request = URLRequest(url: url)
        request.setValue("Bearer " + token, forHTTPHeaderField: "Authorization")
        let connection = URLSession.shared.webSocketTask(with: request)
        socket = connection
        connection.resume()
        connected = true
        status = "Connecting"
        worker = Task {
            do {
                while !Task.isCancelled {
                    let packet = try await connection.receive()
                    guard case let .string(message) = packet else { throw URLError(.cannotParseResponse) }
                    let challenge = try JSONDecoder().decode([String:String].self, from: Data(message.utf8))
                    guard let nonce = challenge["sample"] else { throw URLError(.cannotParseResponse) }
                    let sample = self.sample(nonce)
                    let data = try JSONSerialization.data(withJSONObject: sample)
                    try await connection.send(.string(String(decoding: data, as: UTF8.self)))
                    if !Task.isCancelled { self.status = "Streaming to " + host }
                }
            } catch {
                if !Task.isCancelled {
                    self.stop()
                    self.status = error.localizedDescription
                }
            }
        }
    }

    private func sample(_ nonce: String) -> [String: Any] {
        var hands: [String: [Float]] = [:]
        let frame = session.currentFrame
        if let frame, case .normal = frame.camera.trackingState,
           ProcessInfo.processInfo.systemUptime - frame.timestamp < 0.2 {
            for case let marker as ARImageAnchor in frame.anchors where marker.isTracked {
                guard let name = marker.referenceImage.name else { continue }
                let m = marker.transform
                let q = simd_quatf(m).vector
                hands[name] = [m.columns.3.x, m.columns.3.y, m.columns.3.z, q.x, q.y, q.z, q.w]
            }
        }
        visible = hands.keys.sorted().joined(separator: " + ")
        if visible.isEmpty { visible = "No markers visible" }
        let payload: Any = hands.count == 2 ? hands as Any : NSNull()
        return ["sample": nonce, "cameraSeconds": frame?.timestamp ?? 0, "hands": payload]
    }

    func stop() {
        worker?.cancel()
        worker = nil
        socket?.cancel(with: .goingAway, reason: nil)
        socket = nil
        session.pause()
        connected = false
        status = "Disconnected"
        visible = "Waiting for camera"
    }
}

struct CameraView: UIViewRepresentable {
    let session: ARSession
    func makeUIView(context: Context) -> ARSCNView {
        let view = ARSCNView()
        view.session = session
        return view
    }
    func updateUIView(_ view: ARSCNView, context: Context) {}
}

@main
struct LaundryCameraApp: App {
    @StateObject var tracker = Tracker()
    @AppStorage("station") var host = ""
    @State var token = ""
    @Environment(\.scenePhase) var phase

    var body: some Scene {
        WindowGroup {
            VStack(alignment: .leading, spacing: 14) {
                Text("Demonstration camera").font(.title)
                CameraView(session: tracker.session).frame(maxHeight: 360)
                Text(tracker.visible)
                TextField("Laptop.local:8765", text: $host)
                    .textInputAutocapitalization(.never).autocorrectionDisabled()
                SecureField("Pairing token", text: $token)
                Button(tracker.connected ? "Disconnect" : "Connect") {
                    if tracker.connected { tracker.stop() } else { tracker.start(host: host, token: token) }
                }.buttonStyle(.borderedProminent)
                Text(tracker.status).font(.footnote)
            }.padding().onChange(of: phase) { _, value in
                if value != .active { tracker.stop() }
            }
        }
    }
}
