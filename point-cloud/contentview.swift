import SwiftUI
import ARKit
import CoreMotion
import Network
import Observation

// ── Configuration ──────────────────────────────────────────────────────────────
private let kDestinationHost: String = "172.23.27.18"  // change to receiver IP
private let kDestinationPort: UInt16 = 9000
private let kSendInterval: TimeInterval = 0.1             // 100 ms
private let kMaxPointsPerPacket: Int = 180                // keep UDP payloads small

// ── Top-level view ──────────────────────────────────────────────────────────────
struct ContentView: View {
    @State private var coordinator = ARCoordinator()

    var body: some View {
        ZStack(alignment: .bottom) {
            ARViewContainer(coordinator: coordinator)
                .ignoresSafeArea()

            // Status badge
            HStack(spacing: 6) {
                Circle()
                    .fill(coordinator.isRunning ? Color.green : Color.red)
                    .frame(width: 8, height: 8)
                Text("UDP :\(kDestinationPort) ok:\(coordinator.packetCount) fail:\(coordinator.sendFailures)")
                    .font(.system(size: 13, weight: .medium, design: .monospaced))
                    .foregroundColor(.white)
            }
            .padding(.horizontal, 12)
            .padding(.vertical, 6)
            .background(.black.opacity(0.55))
            .clipShape(Capsule())
            .padding(.bottom, 32)
        }
    }
}

// ── UIViewRepresentable wrapper ─────────────────────────────────────────────────
struct ARViewContainer: UIViewRepresentable {
    let coordinator: ARCoordinator

    func makeUIView(context: Context) -> ARSCNView {
        let view = ARSCNView(frame: .zero)
        view.autoenablesDefaultLighting = true
        view.session.delegate = coordinator
        coordinator.bind(session: view.session)
        return view
    }

    func updateUIView(_ uiView: ARSCNView, context: Context) {}
}

// ── Main coordinator ────────────────────────────────────────────────────────────
@Observable
final class ARCoordinator: NSObject, ARSessionDelegate {

    var packetCount: Int = 0
    var sendFailures: Int = 0
    var isRunning: Bool = false

    private var latestFrame: ARFrame?
    private let motion = CMMotionManager()
    private var udp: NWConnection?
    private var timer: Timer?

    // MARK: Setup

    override init() {
        super.init()
        setupUDP()
        setupMotion()
    }

    func bind(session: ARSession) {
        let config = ARWorldTrackingConfiguration()
        // Enable raw feature points (point cloud)
        config.frameSemantics = []
        session.run(config, options: [.resetTracking, .removeExistingAnchors])
        isRunning = true
        startTimer()
    }

    // MARK: UDP

    private func setupUDP() {
        let params = NWParameters.udp
        params.allowLocalEndpointReuse = true

        let host = NWEndpoint.Host(kDestinationHost)
        let port = NWEndpoint.Port(rawValue: kDestinationPort)!
        udp = NWConnection(host: host, port: port, using: params)
        udp?.stateUpdateHandler = { [weak self] state in
            switch state {
            case .ready:
                print("UDP ready -> \(kDestinationHost):\(kDestinationPort)")
            case .failed(let error):
                print("UDP failed: \(error)")
                DispatchQueue.main.async { self?.isRunning = false }
            case .waiting(let error):
                print("UDP waiting: \(error)")
            case .cancelled:
                print("UDP cancelled")
            default:
                break
            }
        }
        udp?.start(queue: .global(qos: .utility))
    }

    // MARK: Motion

    private func setupMotion() {
        guard motion.isDeviceMotionAvailable else { return }
        motion.deviceMotionUpdateInterval = kSendInterval
        motion.startDeviceMotionUpdates()
    }

    // MARK: Timer

    private func startTimer() {
        timer = Timer.scheduledTimer(withTimeInterval: kSendInterval, repeats: true) { [weak self] _ in
            self?.sendPacket()
        }
    }

    // MARK: ARSessionDelegate

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        latestFrame = frame
    }

    func session(_ session: ARSession, didFailWithError error: Error) {
        DispatchQueue.main.async { [weak self] in self?.isRunning = false }
    }

    // MARK: Packet

    private func sendPacket() {
        guard let frame = latestFrame else { return }

        // ── Camera world transform (column-major, 16 floats) ──────────────────
        let t = frame.camera.transform
        let matrix: [Float] = [
            t.columns.0.x, t.columns.0.y, t.columns.0.z, t.columns.0.w,
            t.columns.1.x, t.columns.1.y, t.columns.1.z, t.columns.1.w,
            t.columns.2.x, t.columns.2.y, t.columns.2.z, t.columns.2.w,
            t.columns.3.x, t.columns.3.y, t.columns.3.z, t.columns.3.w,
        ]

        // ── Point cloud with RGB ──────────────────────────────────────────────
        // capturedImage is always in landscape-right sensor orientation.
        // projectPoint with .landscapeRight gives pixel coords matching that buffer.
        var pointArray: [[Float]] = []
        if let cloud = frame.rawFeaturePoints {
            let pb = frame.capturedImage
            CVPixelBufferLockBaseAddress(pb, .readOnly)

            let imgW = CVPixelBufferGetWidth(pb)
            let imgH = CVPixelBufferGetHeight(pb)
            let vpSize = CGSize(width: imgW, height: imgH)

            let yBase    = CVPixelBufferGetBaseAddressOfPlane(pb, 0)!
            let cbcrBase = CVPixelBufferGetBaseAddressOfPlane(pb, 1)!
            let yStride    = CVPixelBufferGetBytesPerRowOfPlane(pb, 0)
            let cbcrStride = CVPixelBufferGetBytesPerRowOfPlane(pb, 1)

            let points = cloud.points
            let step = max(1, points.count / max(1, kMaxPointsPerPacket))

            for i in stride(from: 0, to: points.count, by: step) {
                let p = points[i]
                let sc = frame.camera.projectPoint(p, orientation: .landscapeRight, viewportSize: vpSize)
                let px = Int(sc.x), py = Int(sc.y)
                guard px >= 0, py >= 0, px < imgW, py < imgH else {
                    pointArray.append([p.x, p.y, p.z, 0.5, 0.5, 0.5])
                    if pointArray.count >= kMaxPointsPerPacket { break }
                    continue
                }
                // Sample Y (full-res) and CbCr (half-res, interleaved Cb then Cr)
                let y  = Float(yBase.load(fromByteOffset: py * yStride + px, as: UInt8.self))
                let cbcrOff = (py / 2) * cbcrStride + (px / 2) * 2
                let cb = Float(cbcrBase.load(fromByteOffset: cbcrOff,     as: UInt8.self)) - 128
                let cr = Float(cbcrBase.load(fromByteOffset: cbcrOff + 1, as: UInt8.self)) - 128
                // BT.601 full-range YCbCr → RGB, normalised 0-1
                let r = min(max((y + 1.402 * cr) / 255, 0), 1)
                let g = min(max((y - 0.344 * cb - 0.714 * cr) / 255, 0), 1)
                let b = min(max((y + 1.772 * cb) / 255, 0), 1)
                pointArray.append([p.x, p.y, p.z, r, g, b])
                if pointArray.count >= kMaxPointsPerPacket { break }
            }

            CVPixelBufferUnlockBaseAddress(pb, .readOnly)
        }

        // ── Device motion quaternion ──────────────────────────────────────────
        var quat: [Double] = [0.0, 0.0, 0.0, 1.0]
        if let dm = motion.deviceMotion {
            let q = dm.attitude.quaternion
            quat = [q.x, q.y, q.z, q.w]
        }

        // ── Assemble & send ───────────────────────────────────────────────────
        let payload: [String: Any] = [
            "ts":           frame.timestamp,
            "cameraMatrix": matrix,        // col-major 4×4
            "pointCloud":   pointArray,    // [[x,y,z,r,g,b], ...]
            "quatXYZW":     quat,
        ]

        guard let data = try? JSONSerialization.data(withJSONObject: payload) else { return }

        if data.count > 60_000 {
            print("UDP payload too large: \(data.count) bytes (points=\(pointArray.count))")
        }

        udp?.send(content: data, completion: .contentProcessed { [weak self] error in
            DispatchQueue.main.async {
                if let error {
                    self?.sendFailures += 1
                    print("UDP send error: \(error)")
                } else {
                    self?.packetCount += 1
                }
            }
        })
    }
}
