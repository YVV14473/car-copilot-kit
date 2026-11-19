import Foundation
import CoreGraphics
import simd

/// Multi-object 3D tracker in ENU world coordinates with velocity deadband and heading stabilization
/// so camera rotation jitter never causes tracked vehicles to slide or spin sideways.
final class ActorTracker {
    private var nextID: Int = 1
    private(set) var tracks: [TrackedActor] = []

    private let maxUnseenRoadActor: Double = 1.25
    private let maxUnseenSign: Double = 4.5

    func reset() {
        tracks.removeAll()
        nextID = 1
    }

    /// Propagates all tracks forward by `dt` seconds (called at 60 Hz between camera frames).
    func coast(dt: Double) {
        guard dt > 0, dt < 0.5 else { return }
        for i in tracks.indices {
            tracks[i].unseenSeconds += dt
            if !tracks[i].kind.isRoadsideSign {
                // Only coast actors that have confirmed sustained motion (> 1.1 m/s)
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

    /// Associates a batch of 3D detections in ENU world coordinates with existing tracks.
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
                let gate: Double = track.kind.isRoadsideSign ? 5.5 : 4.8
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

            let alpha = tracks[pair.trackIdx].kind.isRoadsideSign ? 0.30 : 0.38
            let beta = tracks[pair.trackIdx].kind.isRoadsideSign ? 0.0 : 0.16
            tracks[pair.trackIdx].positionENU = prevPos + alpha * innov

            if !tracks[pair.trackIdx].kind.isRoadsideSign {
                let instVel = innov / safeDt
                var newVel = tracks[pair.trackIdx].velocityENU * (1.0 - beta) + instVel * beta
                let speed = simd_length(newVel)
                if speed > 32.0 {
                    newVel *= (32.0 / speed)
                } else if speed < 0.65 {
                    newVel *= 0.5
                }
                tracks[pair.trackIdx].velocityENU = newVel

                // Only update vehicle/pedestrian orientation when moving steadily (> 2.0 m/s),
                // preventing parked or slow vehicles from spinning when the ego car turns.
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
