import SwiftUI
import AVFoundation

/// Picture-in-Picture live camera feed with overlaid 2D detection bounding boxes.
struct CameraPreviewPiP: View {
    let session: AVCaptureSession
    let detections: [CameraDetection]

    var body: some View {
        ZStack {
            AVPreviewRepresentable(session: session)
            GeometryReader { geo in
                ForEach(Array(detections.enumerated()), id: \.offset) { _, det in
                    let r = det.normalizedTopLeftBox
                    let boxRect = CGRect(
                        x: r.minX * geo.size.width,
                        y: r.minY * geo.size.height,
                        width: r.width * geo.size.width,
                        height: r.height * geo.size.height
                    )
                    ZStack(alignment: .topLeading) {
                        RoundedRectangle(cornerRadius: 4)
                            .stroke(color(for: det.kind), lineWidth: 1.8)
                        Text(det.kind.label)
                            .font(.system(size: 9, weight: .bold))
                            .foregroundColor(.black)
                            .padding(.horizontal, 4)
                            .padding(.vertical, 1)
                            .background(color(for: det.kind))
                            .cornerRadius(3)
                            .offset(y: -14)
                    }
                    .frame(width: max(12, boxRect.width), height: max(12, boxRect.height))
                    .position(x: boxRect.midX, y: boxRect.midY)
                }
            }
        }
        .frame(width: 170, height: 105)
        .background(Color.black.opacity(0.75))
        .clipShape(RoundedRectangle(cornerRadius: 14, style: .continuous))
        .overlay(
            RoundedRectangle(cornerRadius: 14, style: .continuous)
                .stroke(Color.white.opacity(0.22), lineWidth: 1)
        )
        .shadow(color: .black.opacity(0.5), radius: 8, y: 4)
    }

    private func color(for kind: ActorKind) -> Color {
        switch kind {
        case .person: return .yellow
        case .bicycle, .motorcycle: return .cyan
        case .car, .bus, .truck: return .green
        case .speedLimit, .stopSign, .trafficLight: return .red
        }
    }
}

private struct AVPreviewRepresentable: UIViewRepresentable {
    let session: AVCaptureSession

    func makeUIView(context: Context) -> PreviewView {
        let v = PreviewView()
        v.videoPreviewLayer.session = session
        v.videoPreviewLayer.videoGravity = .resizeAspectFill
        return v
    }

    func updateUIView(_ uiView: PreviewView, context: Context) {
        uiView.videoPreviewLayer.session = session
    }

    final class PreviewView: UIView {
        override class var layerClass: AnyClass { AVCaptureVideoPreviewLayer.self }
        var videoPreviewLayer: AVCaptureVideoPreviewLayer { layer as! AVCaptureVideoPreviewLayer }
    }
}
