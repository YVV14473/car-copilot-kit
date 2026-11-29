# CarCopilotKit

An open-source, on-device **Tesla-style 3D driving visualization and monocular ADAS toolkit** for iOS. Built entirely on native Apple frameworks—combining **Apple Maps 3D**, **SceneKit**, **Core ML (YOLO11n on the Neural Engine)**, **Apple Vision**, and **60 Hz IMU sensor fusion**—with zero OBD-II/CAN bus hardware or paid cloud APIs required.

> **Reference Vehicle Profile:** Ships out of the box with a configurable vehicle profile using a **2017 Peugeot 3008** (`Peugeot_3008.usdz`, `4.447 × 1.841 × 1.624 m`, wheelbase `2.675 m`), designed to be swapped with any custom `.usdz` model and dimensions.

---

## Key Features

### 1. Sub-Pixel Synced 3D Map & SceneKit Overlay
* Renders realistic 3D roads, trees, and buildings via `MKMapView` (`MKStandardMapConfiguration` with `.realistic` elevation and `.muted` dark emphasis).
* Synchronizes a transparent `SCNView` layer at 60 fps using `MKMapView.convert(_:toPointTo:)` so 3D geometry matches map scale, heading, and perspective.
* Displays a real-world scaled 3D ego vehicle with ground contact shadows.

### 2. IMU-Based Predictive Trajectory (No CAN Bus Required)
* Estimates yaw angular velocity independently of phone mount orientation using `dot(omega, gravity)` from 60 Hz gyroscope + accelerometer data and GPS.
* Applies a **bicycle kinematic model** using the configured vehicle wheelbase to project a luminous 3D driving corridor onto the road.
* Dynamically shifts the corridor to amber when a detected vehicle or pedestrian enters the predicted path.

### 3. Real-Time On-Device Camera Perception
* **Object Detection:** Runs **YOLO11n** on the Apple Neural Engine (`CopilotDetector.mlmodelc`, compiled automatically via GitHub Actions) to detect cars, trucks, motorcycles, bicycles, pedestrians, and traffic lights.
* **Traffic Sign Recognition:** Uses `VNRecognizeTextRequest` to detect speed limits (`20–130`) and `STOP` signs, placing 3D signs along the road edge and updating the HUD.
* **Monocular 3D Positioning:** Fuses camera ray–ground plane intersection (using configurable mount height and live accelerometer pitch) with class-based physical size priors.
* **Animated 3D Pedestrians:** Renders walking animations scaled to estimated real-world speed.

### 4. Built-In 3D Demo Mode
* Test the full 3D visualization indoors before mounting the device in a car, with preset routes (**Madrid Castellana**, **Paris**, and **San Francisco**).
* Uses live iPhone gyroscope input to bend the predicted trajectory as you tilt or rotate the device.

---

## Architecture & Tech Stack

| Layer | Technology |
| :--- | :--- |
| **3D Map & Projection** | `MapKit` (`MKMapView`) + `SceneKit` (`SCNView`) |
| **Object Detection** | `Core ML` + `YOLO11n` (Apple Neural Engine) |
| **Sign OCR** | `Vision` (`VNRecognizeTextRequest`) |
| **Sensor Fusion** | `CoreMotion` (60 Hz IMU) + `CoreLocation` (GPS) |
| **Project Generation & CI** | `XcodeGen` (`project.yml`) + GitHub Actions |

---

## Installation (iPhone — No Paid Developer Account Required)

Every push triggers GitHub Actions to compile the Core ML model and build an unsigned `.ipa` artifact (**`CarCopilotKit-unsigned-ipa`**).

1. Go to the **Actions** tab (or **Releases**) and download **`CarCopilotKit-unsigned-ipa`** from the latest green **Build iOS App & IPA** run.
2. Unzip the archive to extract `CarCopilotKit-unsigned.ipa`.
3. Install using **[Sideloadly](https://sideloadly.io/)** (macOS/Windows) or **AltStore**:
   * Connect your iPhone via USB and drag `CarCopilotKit-unsigned.ipa` into Sideloadly.
   * Sign in with a free Apple ID to sign the app with a 7-day certificate.
   * On your iPhone, go to **Settings → General → VPN & Device Management** and trust your Apple ID.

### Building from Source
1. Install [XcodeGen](https://github.com/yonaskolb/XcodeGen).
2. Run `xcodegen generate` in the repository root to generate the `.xcodeproj`.
3. Open the generated project in Xcode, select your signing team, and build to a physical iPhone (recommended: iPhone 14 Pro or newer for optimal Neural Engine throughput).

---

## Roadmap

* [ ] Decouple vehicle geometry, wheelbase, and `.usdz` assets into a configurable JSON/Swift profile system.
* [ ] Add Kalman / complementary filtering for smoother monocular 3D object tracking.
* [ ] Expand unit tests in `CarCopilotKitTests` for coordinate projection, kinematic math, and sign OCR parsing.
* [ ] Add interactive camera-to-ground mount calibration wizard.

---

## Contributing

Contributions, issues, and feature requests are welcome. Feel free to open an issue or submit a pull request—you can test UI and trajectory changes directly in **Demo Mode** without needing a car mount.

## License

This project is licensed under the **MIT License** — see the [LICENSE](LICENSE) file for details.
