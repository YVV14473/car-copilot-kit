# Car Copilot Kit — Vista 3D estilo Tesla para Peugeot 3008 (2017)

Aplicación iOS para **iPhone 14 Pro** que combina la vista 3D realista de **Apple Maps** con tu modelo 3D (`Peugeot_3008.usdz`), la cámara trasera (con **YOLO11n en Core ML / Neural Engine** + **OCR de señales con Apple Vision**) y los sensores del iPhone (**giroscopio + acelerómetro a 60 Hz + GPS**).

## Qué incluye

1. **Mapa 3D realista + capa 3D SceneKit sincronizada sub-píxel**:
   - `MKMapView` con `MKStandardMapConfiguration(elevationStyle: .realistic, emphasisStyle: .muted)` en modo oscuro (muestra líneas de carretera, árboles y edificios 3D).
   - Capa `SCNView` transparente sincronizada a 60 fps mediante `MKMapView.convert(_:toPointTo:)` para que el suelo 3D coincida exactamente en escala, rumbo y perspectiva con el mapa.
   - Tu **Peugeot 3008** (`Peugeot_3008.usdz`) escalado a sus dimensiones reales (`4,447 × 1,841 × 1,624 m`) con sombra de contacto.
2. **Trayectoria prevista por giroscopio (estilo Tesla)**:
   - Sin acceso al volante del coche, calcula la velocidad angular de guiñada independientemente de cómo esté colocado el soporte (`dot(omega, gravity)`) y aplica el modelo cinemático de bicicleta con la batalla del Peugeot 3008 (`2,675 m`).
   - Dibuja la alfombra 3D luminosa sobre la carretera por donde va a pasar el coche y cambia a color ámbar si un vehículo o peatón entra en el corredor.
3. **Detección en tiempo real con la cámara (personas, coches, bicis, motos, camiones, semáforos y señales)**:
   - **YOLO11n Core ML** ejecutado en el Neural Engine del iPhone 14 Pro (compilado automáticamente en GitHub Actions en `CopilotDetector.mlmodelc`).
   - **Reconocimiento de señales de tráfico** (límites de velocidad `20..130` y `STOP`) con `VNRecognizeTextRequest` y pintado de la señal en 3D en el borde de la carretera + indicador en el HUD.
   - **Posicionamiento 3D monocular**: fusiona la intersección del rayo con el plano de la carretera (usando la altura del soporte `1,32 m` y la inclinación instantánea medida por el acelerómetro) con el tamaño físico típico de cada clase.
   - **Peatones 3D con animación de caminar** según su velocidad real.
4. **Modo Demo 3D incluido**:
   - Permite probar la vista 3D (Madrid Castellana, París o San Francisco) en casa antes de bajar al coche, usando además el giroscopio real del iPhone para girar la trayectoria al mover el teléfono.

---

## Cómo instalar el `.ipa` en tu iPhone 14 Pro (sin cuenta de desarrollador de pago)

Cada push en GitHub Actions compila y publica el artefacto **`CarCopilotKit-unsigned-ipa`** (`CarCopilotKit-unsigned.ipa`):

1. Entra en la pestaña **Actions** de este repositorio en GitHub, abre la última ejecución en verde de **Build iOS App & IPA** y descarga **`CarCopilotKit-unsigned-ipa`**.
2. Descomprime el `.zip` descargado para obtener `CarCopilotKit-unsigned.ipa`.
3. Abre **[Sideloadly](https://sideloadly.io/)** (en Windows o Mac) o **AltStore**:
   - Conecta tu **iPhone 14 Pro** por cable.
   - Arrastra `CarCopilotKit-unsigned.ipa` a Sideloadly.
   - Introduce tu Apple ID gratuito (Sideloadly firma el IPA automáticamente con tu certificado gratuito de 7 días).
   - En el iPhone: *Ajustes → Privacidad y seguridad → Modo de aislamiento / Gestión de dispositivos → Confiar en tu Apple ID*.
