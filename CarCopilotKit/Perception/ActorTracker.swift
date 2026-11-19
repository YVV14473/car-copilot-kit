import Foundation
import CoreGraphics
import simd

/// Multi-object 3D tracker in ENU world coordinates.
///
/// Key static-anchoring guarantee for traffic lights and signs (`kind.isRoadsideSign`):
/// - Traffic lights and road signs are physical fixtures bolted to the ground (`velocity = 0`).
/// - In monocular camera perception, a distant sign's 2D bounding-box height changes very slowly over
///   several metres of driving; if the tracker blended new `posENU` measurements (`egoENU + fwd * distSize`)
///   on every frame, the sign would be dragged forward along with the car!
/// - Therefore, once a roadside sign or traffic light is anchored in world ENU coordinates (after its
///   initial 2 frames), its `positionENU` is 100% LOCKED in world space: re-detections keep it alive
///   and update its state (e.g. traffic light colour) without ever dragging its position with the car.
final class ActorTracker {
    private var nextID: Int = 1
    private(set) var tracks: [TrackedActor] = []

    private let maxUnseenRoadActor: Double = 1.25
    private let maxUnseenSign: Double = 3.5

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
                // Larger association gate for static roadside signs so monocular depth variation
                // as the car approaches still matches the anchored world sign instead of spawning a new one
                let gate: Double = track.kind.isRoadsideSign ? 14.0 : 4.8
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
                // Static world object (traffic light / sign):
                // Lock its world position completely once anchored (`ageFrames >= 2`),
                // so it never moves forward with the car!
                if tracks[pair.trackIdx].ageFrames < 2 && simd_length(innov) < 2.0 {
                    tracks[pair.trackIdx].positionENU = prevPos + 0.25 * innov
                }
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
