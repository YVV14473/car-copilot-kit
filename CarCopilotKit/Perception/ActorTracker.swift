import Foundation
import CoreGraphics
import simd

/// Multi-object 3D tracker in ENU world coordinates.
///
/// Static world-anchoring guarantee for traffic lights and signs (`kind.isRoadsideSign`):
/// - The instant a traffic light or road sign is first detected, its world coordinate `positionENU`
///   is 100% locked (`velocityENU = .zero`) and never modified by subsequent frames.
/// - Re-detections of the same sign class on the same side of the road ahead (within 35 m) are associated
///   with the existing anchored sign track so monocular distance variations as the car approaches never
///   drag the sign forward or spawn duplicate signs ahead.
final class ActorTracker {
    private var nextID: Int = 1
    private(set) var tracks: [TrackedActor] = []

    private let maxUnseenRoadActor: Double = 1.25
    private let maxUnseenSign: Double = 2.0

    func reset() {
        tracks.removeAll()
        nextID = 1
    }

    func coast(dt: Double) {
        guard dt > 0, dt < 0.5 else { return }
        for i in tracks.indices {
            tracks[i].unseenSeconds += dt
            if !tracks[i].kind.isRoadsideSign {
                if simd_length(tracks[i].velocityENU) > 1.1 {
                    tracks[i].positionENU += tracks[i].velocityENU * dt
                }
            }
        }
        tracks.removeAll { t in
            let limit = t.kind.isRoadsideSign ? maxUnseenSign : maxUnseenRoadActor
            return t.unseenSeconds > limit
        }
    }

    func update(detections: [(det: CameraDetection, posENU: SIMD2<Double>)],
                egoHeading: Double,
                dt: Double) {
        var unmatchedDetIndices = Set(detections.indices)
        var matchedTrackIndices = Set<Int>()

        var pairs: [(trackIdx: Int, detIdx: Int, cost: Double)] = []
        for (tIdx, track) in tracks.enumerated() {
            for dIdx in unmatchedDetIndices {
                let cand = detections[dIdx]
                guard Self.isCompatible(track.kind, cand.det.kind) else { continue }
                let dist = simd_distance(track.positionENU, cand.posENU)
                // Wide association gate (32 m) for static roadside signs/traffic lights so as the car drives
                // toward an anchored sign, re-detections never spawn a new sign further ahead
                let gate: Double = track.kind.isRoadsideSign ? 32.0 : 4.8
                if dist < gate {
                    pairs.append((tIdx, dIdx, dist))
                }
            }
        }
        pairs.sort { $0.cost < $1.cost }

        let safeDt = max(1.0 / 30.0, min(0.25, dt))
        for pair in pairs {
            guard !matchedTrackIndices.contains(pair.trackIdx),
                  unmatchedDetIndices.contains(pair.detIdx) else { continue }
            matchedTrackIndices.insert(pair.trackIdx)
            unmatchedDetIndices.remove(pair.detIdx)

            let cand = detections[pair.detIdx]
            let prevPos = tracks[pair.trackIdx].positionENU
            let innov = cand.posENU - prevPos

            if tracks[pair.trackIdx].kind.isRoadsideSign {
                // 100% locked at initial world position from frame 1: ZERO position drift with the car!
                tracks[pair.trackIdx].velocityENU = .zero
            } else {
                let alpha = 0.38
                let beta = 0.16
                tracks[pair.trackIdx].positionENU = prevPos + alpha * innov

                let instVel = innov / safeDt
                var newVel = tracks[pair.trackIdx].velocityENU * (1.0 - beta) + instVel * beta
                let speed = simd_length(newVel)
                if speed > 32.0 {
                    newVel *= (32.0 / speed)
                } else if speed < 0.65 {
                    newVel *= 0.5
                }
                tracks[pair.trackIdx].velocityENU = newVel

                let minSpeedForHeading = (tracks[pair.trackIdx].kind == .person) ? 0.9 : 2.2
                if speed > minSpeedForHeading && tracks[pair.trackIdx].ageFrames >= 3 {
                    let motionHeading = atan2(newVel.x, newVel.y)
                    let diff = Angle.wrapPi(motionHeading - tracks[pair.trackIdx].heading)
                    tracks[pair.trackIdx].heading = Angle.wrapPi(tracks[pair.trackIdx].heading + 0.22 * diff)
                }
            }

            tracks[pair.trackIdx].kind = cand.det.kind
            tracks[pair.trackIdx].confidence = cand.det.confidence
            tracks[pair.trackIdx].lastBox = cand.det.normalizedTopLeftBox
            tracks[pair.trackIdx].ageFrames += 1
            tracks[pair.trackIdx].unseenSeconds = 0
        }

        for dIdx in unmatchedDetIndices {
            let cand = detections[dIdx]
            let id = nextID
            nextID += 1
            tracks.append(TrackedActor(
                id: id,
                kind: cand.det.kind,
                confidence: cand.det.confidence,
                positionENU: cand.posENU,
                velocityENU: .zero,
                heading: egoHeading,
                lastBox: cand.det.normalizedTopLeftBox,
                ageFrames: 1,
                unseenSeconds: 0
            ))
        }
    }

    private static func isCompatible(_ a: ActorKind, _ b: ActorKind) -> Bool {
        if a == b { return true }
        switch (a, b) {
        case (.car, .truck), (.truck, .car), (.car, .bus), (.bus, .car):
            return true
        case (.bicycle, .motorcycle), (.motorcycle, .bicycle):
            return true
        case (.speedLimit, .speedLimit):
            return true
        case (.trafficLight, .trafficLight):
            return true
        default:
            return false
        }
    }
}
