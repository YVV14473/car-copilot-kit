import SwiftUI

struct ContentView: View {
    @StateObject private var vm = CopilotViewModel()

    var body: some View {
        ZStack {
            // Full-screen synchronized 3D Apple Maps + SceneKit overlay (Peugeot 3008 + actors + ribbon)
            TeslaMapSceneView(viewModel: vm)
                .ignoresSafeArea()

            // Top & bottom Tesla-style HUD
            VStack(spacing: 12) {
                topHUD
                if vm.mode == .realSensors && !vm.hasRealGPSFix {
                    gpsWaitingBanner
                }
                if let warnDist = vm.obstacleWarningMeters, warnDist < 22 {
                    obstacleBanner(distance: warnDist)
                }
                Spacer()
                bottomControls
            }
            .padding(.horizontal, 16)
            .padding(.top, 14)
            .padding(.bottom, 20)
        }
        .preferredColorScheme(.dark)
        .onAppear { vm.start() }
    }

    // MARK: - Top HUD (Speedometer, EU Speed Limit Sign, Steering Gyro Angle, Camera PiP)

    private var topHUD: some View {
        HStack(alignment: .top, spacing: 14) {
            HStack(spacing: 14) {
                VStack(alignment: .leading, spacing: 0) {
                    Text("\(vm.speedKMH)")
                        .font(.system(size: 54, weight: .bold, design: .rounded))
                        .monospacedDigit()
                        .foregroundColor(vm.speedKMH > vm.activeSpeedLimitKMH + 3 ? .red : .white)
                    Text("KM/H")
                        .font(.system(size: 11, weight: .semibold))
                        .foregroundColor(.white.opacity(0.62))
                }

                SpeedLimitBadge(limit: vm.activeSpeedLimitKMH)

                VStack(spacing: 3) {
                    Image(systemName: "steeringwheel")
                        .font(.system(size: 24, weight: .semibold))
                        .foregroundColor(.cyan)
                        .rotationEffect(.degrees(vm.steeringWheelDegrees))
                    Text(String(format: "%+.0f°", vm.steeringWheelDegrees))
                        .font(.system(size: 11, weight: .bold, design: .monospaced))
                        .foregroundColor(.white.opacity(0.85))
                }
                .padding(.leading, 4)
            }
            .padding(.horizontal, 16)
            .padding(.vertical, 10)
            .background(.ultraThinMaterial)
            .clipShape(RoundedRectangle(cornerRadius: 18, style: .continuous))
            .overlay(
                RoundedRectangle(cornerRadius: 18, style: .continuous)
                    .stroke(Color.white.opacity(0.16), lineWidth: 1)
            )

            Spacer()

            // Live Camera PiP + GPS/YOLO status pill
            VStack(alignment: .trailing, spacing: 8) {
                if vm.showCameraPiP {
                    CameraPreviewPiP(session: vm.cameraService.session,
                                     detections: vm.latestCameraDetections)
                }

                HStack(spacing: 6) {
                    Circle()
                        .fill(vm.mode == .realSensors
                              ? (vm.hasRealGPSFix ? Color.green : Color.yellow)
                              : Color.cyan)
                        .frame(width: 8, height: 8)
                    Text(vm.mode == .realSensors
                         ? (vm.hasRealGPSFix ? "GPS ±\(vm.gpsAccuracyMeters)m · \(vm.hudObjectCount) obj" : "GPS...")
                         : "Demo · \(vm.hudObjectCount) obj")
                        .font(.system(size: 11, weight: .semibold))
                        .foregroundColor(.white.opacity(0.92))
                }
                .padding(.horizontal, 10)
                .padding(.vertical, 5)
                .background(.ultraThinMaterial)
                .clipShape(Capsule())
            }
        }
    }

    private var gpsWaitingBanner: some View {
        HStack(spacing: 8) {
            ProgressView()
                .tint(.white)
            Text("Obteniendo ubicación GPS real del iPhone…")
                .font(.system(size: 13, weight: .semibold))
                .foregroundColor(.white)
        }
        .padding(.horizontal, 14)
        .padding(.vertical, 8)
        .background(.ultraThinMaterial)
        .clipShape(Capsule())
    }

    private func obstacleBanner(distance: Double) -> some View {
        HStack(spacing: 10) {
            Image(systemName: "exclamationmark.triangle.fill")
                .foregroundColor(.black)
            Text(String(format: "Obstáculo en trayectoria a %.0f m", distance))
                .font(.system(size: 14, weight: .bold))
                .foregroundColor(.black)
        }
        .padding(.horizontal, 16)
        .padding(.vertical, 8)
        .background(Color.orange)
        .clipShape(Capsule())
        .shadow(radius: 8)
    }

    // MARK: - Bottom Bar (Mode switch, Demo City, Camera Zoom, 3D Buildings, Mount Calibration)

    private var bottomControls: some View {
        VStack(spacing: 10) {
            if vm.mode == .demo3D {
                HStack(spacing: 8) {
                    Image(systemName: "globe.europe.africa.fill")
                        .foregroundColor(.cyan)
                    Picker("Ciudad 3D", selection: $vm.demoCity) {
                        ForEach(DemoDriveSimulator.PresetCity.allCases) { city in
                            Text(city.rawValue).tag(city)
                        }
                    }
                    .pickerStyle(.segmented)
                }
                .padding(8)
                .background(.ultraThinMaterial)
                .clipShape(RoundedRectangle(cornerRadius: 14, style: .continuous))
            }

            HStack(spacing: 8) {
                Picker("Modo", selection: $vm.mode) {
                    ForEach(CopilotViewModel.DriveMode.allCases, id: \.self) { m in
                        Text(m.rawValue).tag(m)
                    }
                }
                .pickerStyle(.segmented)
                .frame(maxWidth: 195)

                Menu {
                    ForEach(CopilotViewModel.CameraZoomPreset.allCases, id: \.self) { preset in
                        Button {
                            vm.zoomPreset = preset
                        } label: {
                            HStack {
                                Text(preset.rawValue)
                                if vm.zoomPreset == preset {
                                    Image(systemName: "checkmark")
                                }
                            }
                        }
                    }
                } label: {
                    Label(vm.zoomPreset.rawValue, systemImage: "view.3d")
                        .font(.system(size: 12, weight: .semibold))
                        .padding(.horizontal, 10)
                        .padding(.vertical, 8)
                        .background(Color.white.opacity(0.14))
                        .clipShape(Capsule())
                }

                // Toggle 3D Building blocks on/off
                Button {
                    vm.show3DBuildings.toggle()
                } label: {
                    Image(systemName: vm.show3DBuildings ? "building.2.fill" : "building.2")
                        .font(.system(size: 13, weight: .semibold))
                        .foregroundColor(vm.show3DBuildings ? .cyan : .white.opacity(0.75))
                        .padding(9)
                        .background(Color.white.opacity(0.14))
                        .clipShape(Circle())
                }

                Button {
                    vm.calibrateMount()
                } label: {
                    Label("Calibrar", systemImage: vm.isMountCalibrated ? "gyroscope" : "scope")
                        .font(.system(size: 12, weight: .semibold))
                        .padding(.horizontal, 10)
                        .padding(.vertical, 8)
                        .background(Color.cyan.opacity(0.24))
                        .clipShape(Capsule())
                }

                Button {
                    vm.showCameraPiP.toggle()
                } label: {
                    Image(systemName: vm.showCameraPiP ? "video.fill" : "video.slash.fill")
                        .font(.system(size: 13, weight: .semibold))
                        .padding(9)
                        .background(Color.white.opacity(0.14))
                        .clipShape(Circle())
                }
            }
            .foregroundColor(.white)
            .padding(.horizontal, 10)
            .padding(.vertical, 10)
            .background(.ultraThinMaterial)
            .clipShape(RoundedRectangle(cornerRadius: 18, style: .continuous))
            .overlay(
                RoundedRectangle(cornerRadius: 18, style: .continuous)
                    .stroke(Color.white.opacity(0.15), lineWidth: 1)
            )
        }
    }
}

struct SpeedLimitBadge: View {
    let limit: Int

    var body: some View {
        ZStack {
            Circle()
                .fill(Color.white)
                .frame(width: 48, height: 48)
            Circle()
                .stroke(Color(red: 0.88, green: 0.11, blue: 0.14), lineWidth: 5.5)
                .frame(width: 42, height: 42)
            Text("\(limit)")
                .font(.system(size: limit >= 100 ? 15 : 18, weight: .black, design: .rounded))
                .foregroundColor(.black)
        }
    }
}
