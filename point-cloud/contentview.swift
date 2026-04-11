import SwiftUI
import ARKit
import CoreMotion
import Observation

// ── Configuration ──────────────────────────────────────────────────────────────
private let kWSHosts: [String] = ["192.168.2.1", "172.23.27.18"]
private let kWSPort: Int    = 8765
private let kSendInterval: TimeInterval = 0.1 // 10 Hz

// ── Top-level view ──────────────────────────────────────────────────────────────
struct ContentView: View {
    @State private var coordinator = ARCoordinator()

    var body: some View {
        ZStack(alignment: .bottom) {
            ARViewContainer(coordinator: coordinator)
                .ignoresSafeArea()

            HStack(spacing: 6) {
                Circle()
                    .fill(coordinator.isConnected ? Color.green : Color.red)
                    .frame(width: 8, height: 8)
                Text("WS \(coordinator.currentHost):\(kWSPort)  pkts: \(coordinator.packetCount)")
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
final class ARCoordinator: NSObject, ARSessionDelegate, URLSessionWebSocketDelegate {

    var packetCount: Int = 0
    var isConnected: Bool = false
    var currentHost: String = kWSHosts[0]

    private var latestFrame: ARFrame?
    private let motion = CMMotionManager()
    private var timer: Timer?
    private var debugCounter: Int = 0

    private var urlSession: URLSession!
    private var wsTask: URLSessionWebSocketTask?
    private var inFlight: Int = 0   // main-thread only
    private var hostIndex: Int = 0

    // MARK: Setup

    override init() {
        super.init()
        let cfg = URLSessionConfiguration.default
        cfg.waitsForConnectivity = false       // fail fast so we get real errors + retry
        // No request timeout — WebSocket is a persistent connection; idle gaps are normal.
        urlSession = URLSession(configuration: cfg, delegate: self, delegateQueue: .main)
        setupMotion()
        connectWS()
    }

    func bind(session: ARSession) {
        let config = ARWorldTrackingConfiguration()
        // Scene mesh reconstruction (LiDAR). Gives ARMeshAnchor updates with real geometry.
        if ARWorldTrackingConfiguration.supportsSceneReconstruction(.mesh) {
            config.sceneReconstruction = .mesh
        }
        // Keep depth for any non-mesh fallback paths.
        if ARWorldTrackingConfiguration.supportsFrameSemantics(.smoothedSceneDepth) {
            config.frameSemantics.insert(.smoothedSceneDepth)
        } else if ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
            config.frameSemantics.insert(.sceneDepth)
        }
        session.run(config, options: [.resetTracking, .removeExistingAnchors])
        startTimer()
    }

    // MARK: WebSocket

    private func connectWS() {
        wsTask?.cancel(with: .goingAway, reason: nil)
        currentHost = kWSHosts[hostIndex % kWSHosts.count]
        guard let url = URL(string: "ws://\(currentHost):\(kWSPort)") else { return }
        print("[WS] connecting to \(url.absoluteString)")
        let task = urlSession.webSocketTask(with: url)
        wsTask = task
        inFlight = 0
        task.resume()
        listenLoop(task)
    }

    private func listenLoop(_ task: URLSessionWebSocketTask) {
        task.receive { [weak self, weak task] result in
            guard let self = self, let task = task, self.wsTask === task else { return }
            switch result {
            case .success:
                self.listenLoop(task)
            case .failure(let err):
                print("[WS] recv err: \(err.localizedDescription)")
                self.scheduleReconnect()
            }
        }
    }

    private func scheduleReconnect() {
        isConnected = false
        wsTask?.cancel(with: .goingAway, reason: nil)
        wsTask = nil
        hostIndex = (hostIndex + 1) % kWSHosts.count
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.5) { [weak self] in
            self?.connectWS()
        }
    }

    // URLSessionWebSocketDelegate
    func urlSession(_ session: URLSession,
                    webSocketTask: URLSessionWebSocketTask,
                    didOpenWithProtocol protocolName: String?) {
        print("[WS] connected")
        isConnected = true
    }

    func urlSession(_ session: URLSession,
                    webSocketTask: URLSessionWebSocketTask,
                    didCloseWith closeCode: URLSessionWebSocketTask.CloseCode,
                    reason: Data?) {
        print("[WS] closed code=\(closeCode.rawValue)")
        scheduleReconnect()
    }

    func urlSession(_ session: URLSession,
                    task: URLSessionTask,
                    didCompleteWithError error: Error?) {
        guard task == wsTask else { return }
        if let error {
            print("[WS] task error: \(error.localizedDescription) | \(error)")
            scheduleReconnect()
        }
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

    func session(_ session: ARSession, didFailWithError error: Error) {}

    func session(_ session: ARSession, didAdd anchors: [ARAnchor]) {
        for anchor in anchors.compactMap({ $0 as? ARMeshAnchor }) {
            buildAndSendMesh(anchor: anchor)
        }
    }

    func session(_ session: ARSession, didUpdate anchors: [ARAnchor]) {
        for anchor in anchors.compactMap({ $0 as? ARMeshAnchor }) {
            buildAndSendMesh(anchor: anchor)
        }
    }

    // MARK: Mesh

    private func buildAndSendMesh(anchor: ARMeshAnchor) {
        guard let task = wsTask else { return }
        let frame = buildMeshFrame(anchor: anchor)
        task.send(.data(frame)) { err in
            if let err = err {
                print("[WS mesh] \(err.localizedDescription)")
            }
        }
    }

    /// Binary mesh frame layout (little-endian):
    ///   u32   magic = 0x4d455348 ("MESH")
    ///   u8[16] anchorUUID
    ///   u32   vertexCount
    ///   u32   faceCount
    ///   f32[16] anchorTransform (col-major 4×4, local→world)
    ///   --- 92 B header ---
    ///   f32[vertexCount×3]  vertex positions (anchor local space)
    ///   f32[vertexCount×3]  vertex normals   (anchor local space)
    ///   u32[faceCount×3]    triangle indices
    ///   u8[vertexCount×3]   vertex colors rgb (sampled from camera; grey=not visible)
    private func buildMeshFrame(anchor: ARMeshAnchor) -> Data {
        let arFrame = latestFrame
        let vSrc = anchor.geometry.vertices
        let nSrc = anchor.geometry.normals
        let fSrc = anchor.geometry.faces

        let vertexCount = UInt32(vSrc.count)
        let faceCount   = UInt32(fSrc.count)

        // Lock camera image for color sampling
        var capturedImage: CVPixelBuffer? = nil
        var yPlane: UnsafeMutablePointer<UInt8>? = nil
        var cbcrPlane: UnsafeMutablePointer<UInt8>? = nil
        var yStride = 0, cbcrStride = 0, colorW = 0, colorH = 0
        var fxImg: Float = 0, fyImg: Float = 0, cxImg: Float = 0, cyImg: Float = 0
        var worldToCam = matrix_identity_float4x4

        if let f = arFrame {
            let pb = f.capturedImage
            CVPixelBufferLockBaseAddress(pb, .readOnly)
            capturedImage = pb
            yPlane     = CVPixelBufferGetBaseAddressOfPlane(pb, 0)!.assumingMemoryBound(to: UInt8.self)
            cbcrPlane  = CVPixelBufferGetBaseAddressOfPlane(pb, 1)!.assumingMemoryBound(to: UInt8.self)
            yStride    = CVPixelBufferGetBytesPerRowOfPlane(pb, 0)
            cbcrStride = CVPixelBufferGetBytesPerRowOfPlane(pb, 1)
            colorW     = CVPixelBufferGetWidthOfPlane(pb, 0)
            colorH     = CVPixelBufferGetHeightOfPlane(pb, 0)
            let K      = f.camera.intrinsics
            fxImg = K.columns.0.x; fyImg = K.columns.1.y
            cxImg = K.columns.2.x; cyImg = K.columns.2.y
            worldToCam = simd_inverse(f.camera.transform)
        }
        defer {
            if let pb = capturedImage { CVPixelBufferUnlockBaseAddress(pb, .readOnly) }
        }

        var data = Data()
        data.reserveCapacity(92 + Int(vertexCount) * 27 + Int(faceCount) * 12)

        // header
        var magic: UInt32 = 0x4d455348
        withUnsafeBytes(of: &magic) { data.append(contentsOf: $0) }
        withUnsafeBytes(of: anchor.identifier.uuid) { data.append(contentsOf: $0) }
        var vc = vertexCount, fc = faceCount
        withUnsafeBytes(of: &vc) { data.append(contentsOf: $0) }
        withUnsafeBytes(of: &fc) { data.append(contentsOf: $0) }
        let t = anchor.transform
        let tf: [Float32] = [
            t.columns.0.x, t.columns.0.y, t.columns.0.z, t.columns.0.w,
            t.columns.1.x, t.columns.1.y, t.columns.1.z, t.columns.1.w,
            t.columns.2.x, t.columns.2.y, t.columns.2.z, t.columns.2.w,
            t.columns.3.x, t.columns.3.y, t.columns.3.z, t.columns.3.w,
        ]
        tf.withUnsafeBytes { data.append(contentsOf: $0) }

        // vertices (stride may be 16 with padding float; read only xyz)
        let vPtr = vSrc.buffer.contents().advanced(by: vSrc.offset)
        for i in 0..<Int(vertexCount) {
            let p = vPtr.advanced(by: i * vSrc.stride).assumingMemoryBound(to: Float32.self)
            var x = p[0], y = p[1], z = p[2]
            withUnsafeBytes(of: &x) { data.append(contentsOf: $0) }
            withUnsafeBytes(of: &y) { data.append(contentsOf: $0) }
            withUnsafeBytes(of: &z) { data.append(contentsOf: $0) }
        }

        // normals
        let nPtr = nSrc.buffer.contents().advanced(by: nSrc.offset)
        for i in 0..<Int(vertexCount) {
            let p = nPtr.advanced(by: i * nSrc.stride).assumingMemoryBound(to: Float32.self)
            var nx = p[0], ny = p[1], nz = p[2]
            withUnsafeBytes(of: &nx) { data.append(contentsOf: $0) }
            withUnsafeBytes(of: &ny) { data.append(contentsOf: $0) }
            withUnsafeBytes(of: &nz) { data.append(contentsOf: $0) }
        }

        // face indices — always u32
        let fPtr = fSrc.buffer.contents()
        let totalIdx = Int(faceCount) * fSrc.indexCountPerPrimitive
        for i in 0..<totalIdx {
            var idx: UInt32
            if fSrc.bytesPerIndex == 2 {
                idx = UInt32(fPtr.advanced(by: i * 2).assumingMemoryBound(to: UInt16.self).pointee)
            } else {
                idx = fPtr.advanced(by: i * 4).assumingMemoryBound(to: UInt32.self).pointee
            }
            withUnsafeBytes(of: &idx) { data.append(contentsOf: $0) }
        }

        // vertex colors — project each vertex into the current camera frame
        let anchorTf = anchor.transform
        for i in 0..<Int(vertexCount) {
            let p = vPtr.advanced(by: i * vSrc.stride).assumingMemoryBound(to: Float32.self)
            var r: UInt8 = 160, g: UInt8 = 160, b: UInt8 = 160  // default mid-grey

            if capturedImage != nil {
                let worldPt = anchorTf * simd_float4(p[0], p[1], p[2], 1)
                let camPt   = worldToCam * worldPt
                if camPt.z < 0 {
                    let depth = -camPt.z
                    let u = fxImg * camPt.x / depth + cxImg
                    let v = -fyImg * camPt.y / depth + cyImg
                    let px = Int(u), py = Int(v)
                    if px >= 0, px < colorW, py >= 0, py < colorH {
                        let Y  = Int(yPlane![py * yStride + px])
                        let off = (py / 2) * cbcrStride + (px / 2) * 2
                        let Cb = Int(cbcrPlane![off])
                        let Cr = Int(cbcrPlane![off + 1])
                        r = UInt8(min(max(Int(Double(Y) + 1.402    * Double(Cr - 128)), 0), 255))
                        g = UInt8(min(max(Int(Double(Y) - 0.344136 * Double(Cb - 128)
                                                        - 0.714136 * Double(Cr - 128)), 0), 255))
                        b = UInt8(min(max(Int(Double(Y) + 1.772    * Double(Cb - 128)), 0), 255))
                    }
                }
            }
            data.append(r); data.append(g); data.append(b)
        }

        return data
    }

    // MARK: Color sampling (sparse fallback)

    private func sampleRGBLocked(
        worldPt: simd_float3,
        pixelBuffer: CVPixelBuffer,
        camera: ARCamera
    ) -> (UInt8, UInt8, UInt8)? {
        let worldToCam = simd_inverse(camera.transform)
        let pt4 = simd_float4(worldPt.x, worldPt.y, worldPt.z, 1)
        let camPt = worldToCam * pt4
        guard camPt.z < 0 else { return nil }
        let depth = -camPt.z

        let K  = camera.intrinsics
        let fx = K.columns.0.x
        let fy = K.columns.1.y
        let cx = K.columns.2.x
        let cy = K.columns.2.y

        let u =  fx * camPt.x / depth + cx
        let v = -fy * camPt.y / depth + cy

        let imageRes = camera.imageResolution
        let width  = Int(imageRes.width)
        let height = Int(imageRes.height)
        let px = Int(u)
        let py = Int(v)
        guard px >= 0, px < width, py >= 0, py < height else { return nil }

        let yPlane = CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, 0)!
            .assumingMemoryBound(to: UInt8.self)
        let yStride = CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, 0)
        let Y = Int(yPlane[py * yStride + px])

        let cbcrPlane = CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, 1)!
            .assumingMemoryBound(to: UInt8.self)
        let cbcrStride = CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, 1)
        let chromaOff = (py / 2) * cbcrStride + (px / 2) * 2
        let Cb = Int(cbcrPlane[chromaOff])
        let Cr = Int(cbcrPlane[chromaOff + 1])

        let R = min(max(Int(Double(Y) + 1.402   * Double(Cr - 128)), 0), 255)
        let G = min(max(Int(Double(Y) - 0.344136 * Double(Cb - 128)
                                      - 0.714136 * Double(Cr - 128)), 0), 255)
        let B = min(max(Int(Double(Y) + 1.772   * Double(Cb - 128)), 0), 255)
        return (UInt8(R), UInt8(G), UInt8(B))
    }

    // MARK: LiDAR dense cloud → binary blob
    // Each point is 15 B: f32 x, f32 y, f32 z, u8 r, u8 g, u8 b (little-endian).

    private func buildDenseCloudBinary(frame: ARFrame, depthData: ARDepthData) -> (UInt32, Data) {
        let depthMap = depthData.depthMap
        let colorBuf = frame.capturedImage
        let confMap  = depthData.confidenceMap

        CVPixelBufferLockBaseAddress(depthMap, .readOnly)
        CVPixelBufferLockBaseAddress(colorBuf, .readOnly)
        if let cm = confMap { CVPixelBufferLockBaseAddress(cm, .readOnly) }
        defer {
            CVPixelBufferUnlockBaseAddress(depthMap, .readOnly)
            CVPixelBufferUnlockBaseAddress(colorBuf, .readOnly)
            if let cm = confMap { CVPixelBufferUnlockBaseAddress(cm, .readOnly) }
        }

        let dw = CVPixelBufferGetWidth(depthMap)
        let dh = CVPixelBufferGetHeight(depthMap)
        let dStrideElems =
            CVPixelBufferGetBytesPerRow(depthMap) / MemoryLayout<Float32>.stride
        let dPtr = CVPixelBufferGetBaseAddress(depthMap)!
            .assumingMemoryBound(to: Float32.self)

        var confPtr: UnsafeMutablePointer<UInt8>? = nil
        var confStride = 0
        if let cm = confMap {
            confPtr = CVPixelBufferGetBaseAddress(cm)!
                .assumingMemoryBound(to: UInt8.self)
            confStride = CVPixelBufferGetBytesPerRow(cm)
        }

        let colorW     = CVPixelBufferGetWidthOfPlane(colorBuf, 0)
        let colorH     = CVPixelBufferGetHeightOfPlane(colorBuf, 0)
        let yStride    = CVPixelBufferGetBytesPerRowOfPlane(colorBuf, 0)
        let cbcrStride = CVPixelBufferGetBytesPerRowOfPlane(colorBuf, 1)
        let yPlane = CVPixelBufferGetBaseAddressOfPlane(colorBuf, 0)!
            .assumingMemoryBound(to: UInt8.self)
        let cbcrPlane = CVPixelBufferGetBaseAddressOfPlane(colorBuf, 1)!
            .assumingMemoryBound(to: UInt8.self)

        let imgRes = frame.camera.imageResolution
        let K  = frame.camera.intrinsics
        let sx = Float(dw) / Float(imgRes.width)
        let sy = Float(dh) / Float(imgRes.height)
        let fxd = K.columns.0.x * sx
        let fyd = K.columns.1.y * sy
        let cxd = K.columns.2.x * sx
        let cyd = K.columns.2.y * sy

        let colorScaleX = Float(colorW) / Float(dw)
        let colorScaleY = Float(colorH) / Float(dh)

        let camT = frame.camera.transform

        // Stride 4 on the 256×192 depth map → ~3000 candidates, ~1500–2000 kept
        // after confidence/range filtering. At 15 B/pt that's ~25–30 KB per
        // binary WS frame — comfortable over local TCP.
        let strideX = 4
        let strideY = 4

        var data = Data()
        data.reserveCapacity((dw / strideX) * (dh / strideY) * 15)
        var count: UInt32 = 0

        var v = 0
        while v < dh {
            var u = 0
            while u < dw {
                defer { u += strideX }

                if let cp = confPtr {
                    let conf = cp[v * confStride + u]
                    if conf == 0 { continue }
                }

                let d = dPtr[v * dStrideElems + u]
                if !d.isFinite || d <= 0.05 || d > 5.0 { continue }

                let xCam =  (Float(u) - cxd) * d / fxd
                let yCam = -(Float(v) - cyd) * d / fyd
                let zCam = -d

                let wp = camT * simd_float4(xCam, yCam, zCam, 1)

                let cx = Int(Float(u) * colorScaleX)
                let cy = Int(Float(v) * colorScaleY)
                if cx < 0 || cx >= colorW || cy < 0 || cy >= colorH { continue }

                let Y  = Int(yPlane[cy * yStride + cx])
                let off = (cy / 2) * cbcrStride + (cx / 2) * 2
                let Cb = Int(cbcrPlane[off])
                let Cr = Int(cbcrPlane[off + 1])

                let R = UInt8(min(max(Int(Double(Y) + 1.402    * Double(Cr - 128)), 0), 255))
                let G = UInt8(min(max(Int(Double(Y) - 0.344136 * Double(Cb - 128)
                                                    - 0.714136 * Double(Cr - 128)), 0), 255))
                let B = UInt8(min(max(Int(Double(Y) + 1.772    * Double(Cb - 128)), 0), 255))

                var fx32 = wp.x
                var fy32 = wp.y
                var fz32 = wp.z
                withUnsafeBytes(of: &fx32) { data.append(contentsOf: $0) }
                withUnsafeBytes(of: &fy32) { data.append(contentsOf: $0) }
                withUnsafeBytes(of: &fz32) { data.append(contentsOf: $0) }
                data.append(R)
                data.append(G)
                data.append(B)
                count += 1
            }
            v += strideY
        }

        return (count, data)
    }

    // MARK: Packet
    //
    // Binary layout (little-endian):
    //   u32  magic  = 0x41524b54 ("ARKT")
    //   f64  timestamp
    //   f32  cameraMatrix[16]  (col-major)
    //   f32  quatXYZW[4]
    //   u32  pointCount
    //   repeated pointCount × { f32 x, f32 y, f32 z, u8 r, u8 g, u8 b }

    private func sendPacket() {
        guard let frame = latestFrame else { return }
        guard isConnected, let task = wsTask else { return }
        guard inFlight < 3 else { return }   // drop frame if WS is backlogged

        var pointBlob = Data()
        var numPoints: UInt32 = 0
        var mode = "none"

        // When mesh reconstruction is active (LiDAR), ARMeshAnchor callbacks handle
        // the geometry — we just send a camera-pose frame with 0 points here.
        // Fall back to sparse feature points on non-LiDAR devices.
        let hasMesh = ARWorldTrackingConfiguration.supportsSceneReconstruction(.mesh)
        if !hasMesh, let cloud = frame.rawFeaturePoints {
            let pixelBuffer = frame.capturedImage
            CVPixelBufferLockBaseAddress(pixelBuffer, .readOnly)
            pointBlob.reserveCapacity(cloud.points.count * 15)
            for p in cloud.points {
                guard let (r, g, b) = sampleRGBLocked(
                    worldPt: p, pixelBuffer: pixelBuffer, camera: frame.camera
                ) else { continue }
                var x: Float32 = p.x
                var y: Float32 = p.y
                var z: Float32 = p.z
                withUnsafeBytes(of: &x) { pointBlob.append(contentsOf: $0) }
                withUnsafeBytes(of: &y) { pointBlob.append(contentsOf: $0) }
                withUnsafeBytes(of: &z) { pointBlob.append(contentsOf: $0) }
                pointBlob.append(r)
                pointBlob.append(g)
                pointBlob.append(b)
                numPoints += 1
            }
            CVPixelBufferUnlockBaseAddress(pixelBuffer, .readOnly)
            mode = "sparse"
        }

        var header = Data()
        header.reserveCapacity(96)

        var magic: UInt32 = 0x41524b54
        withUnsafeBytes(of: &magic) { header.append(contentsOf: $0) }

        var ts: Float64 = frame.timestamp
        withUnsafeBytes(of: &ts) { header.append(contentsOf: $0) }

        let t = frame.camera.transform
        let matrixFloats: [Float32] = [
            t.columns.0.x, t.columns.0.y, t.columns.0.z, t.columns.0.w,
            t.columns.1.x, t.columns.1.y, t.columns.1.z, t.columns.1.w,
            t.columns.2.x, t.columns.2.y, t.columns.2.z, t.columns.2.w,
            t.columns.3.x, t.columns.3.y, t.columns.3.z, t.columns.3.w,
        ]
        matrixFloats.withUnsafeBytes { header.append(contentsOf: $0) }

        var quat: [Float32] = [0, 0, 0, 1]
        if let dm = motion.deviceMotion {
            let q = dm.attitude.quaternion
            quat = [Float32(q.x), Float32(q.y), Float32(q.z), Float32(q.w)]
        }
        quat.withUnsafeBytes { header.append(contentsOf: $0) }

        var count = numPoints
        withUnsafeBytes(of: &count) { header.append(contentsOf: $0) }

        var full = header
        full.append(pointBlob)

        inFlight += 1
        task.send(.data(full)) { [weak self] err in
            self?.inFlight -= 1
            if let err = err {
                print("[WS] send err: \(err.localizedDescription)")
                self?.scheduleReconnect()
            }
        }

        packetCount += 1

        debugCounter += 1
        if debugCounter % 20 == 0 {
            print("[DBG] mode=\(mode) pts=\(numPoints) bytes=\(full.count)")
        }
    }
}
