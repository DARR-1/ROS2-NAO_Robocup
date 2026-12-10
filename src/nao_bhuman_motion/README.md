# nao_bhuman_motion

El hilo **Motion** de B-Human (code release 2025, NAO) compilado como librería
para usarlo desde ROS 2: caminata (`WalkingEngine`), odometría
(`OdometryDataPreviewProvider` + `MotionEngine`), detección de caídas
(`FallDownStateProvider`), protección al caer (`FallEngine`) y levantarse
(`KeyframeMotionEngine`).

## Estado

| Fase | Qué | Estado |
|---|---|---|
| 1 | Librería `bhuman_motion` + verificación del grafo de módulos | **hecho** |
| 2 | Leer sensores de `/sensors/*` y publicar `/motion/fall_state` | **hecho** (probado en Humble y en Webots; falta robot real) |
| 3 | `stand` / `playDead` escribiendo `/effectors/*` | **hecho** (probado en Humble y en Webots; falta robot real) |
| 4 | Caminata (`/motion/cmd_vel`) y odometría (`/motion/odom`, TF) | **hecho** (probado en Webots contra la posición real; falta robot real) |
| 5 | Caída y getup | **hecho** (viene con `STAND`; probado en Webots empujando al robot; falta robot real) |

## Estructura

```
nao_bhuman_motion/
├── third_party/bhuman/        código de B-Human copiado (no editar a mano)
│   ├── Src/...                solo los ~400 archivos que usa el hilo Motion
│   ├── Util/GameController/   un header que usa GameState
│   ├── Config/                parámetros de B-Human (~110 .cfg, se instalan)
│   ├── License.md             licencia de B-Human (hay que conservarla)
│   └── VERSION                de qué release se copió
├── cmake/bhuman_sources.cmake lista de .cpp (generada)
├── tools/vendor_bhuman.py     genera las dos cosas de arriba
├── src/bhuman_glue/           lo que este paquete pone en lugar de B-Human
│   ├── Runtime.cpp            ejecuta el hilo Motion frame a frame (sin ROS)
│   ├── Platform.cpp           SystemCall::getMode(), Assert::logAdd()
│   └── JointAnglePredictorStub.cpp
├── src/bhuman_motion_node.cpp nodo ROS 2
├── src/bhuman_motion_selftest.cpp  prueba del runtime con sensores sintéticos
├── src/bhuman_motion_check.cpp
├── include/nao_bhuman_motion/ API propia del paquete (runtime.hpp)
├── launch/bhuman_motion.launch.py
└── config/motion_threads.cfg  qué módulo provee cada representación
```

## Compilar

Dependencias: Eigen 3.4 (`sudo apt install libeigen3-dev`, o `rosdep install`),
`nao_lola_sensor_msgs` y `nao_interfaces` (que ahora tiene `msg/FallState.msg`).

```bash
cd ~/ros2_ws
colcon build --packages-up-to nao_bhuman_motion --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Siempre en **Release** (es el valor por defecto si no se pasa nada). Sin
`NDEBUG`, el código de debug de B-Human espera una cola de mensajes que este
paquete no crea.

También compila con CMake solo, sin ROS (útil para probar en otra máquina):

```bash
cmake -S src/nao_bhuman_motion -B build/nbm -DCMAKE_BUILD_TYPE=Release
cmake --build build/nbm -j
```

## Verificar (fase 1)

```bash
ros2 run nao_bhuman_motion bhuman_motion_check \
  $(ros2 pkg prefix nao_bhuman_motion)/share/nao_bhuman_motion/config/motion_threads.cfg
```

Carga `motion_threads.cfg` y pide a `ModuleGraphCreator` de B-Human que arme el
grafo con los módulos enlazados. Si imprime `Module graph is valid` y el orden
de ejecución (70 representaciones), todos los módulos se compilaron, se
registraron y cada `REQUIRES` tiene proveedor. Todavía no ejecuta ningún módulo.
Con `colcon test` corre lo mismo como test.

## Correr

```bash
ros2 launch nao_bhuman_motion bhuman_motion.launch.py            # NAO real, con nao_lola
ros2 topic pub -r 20 /motion/command nao_interfaces/msg/MotionCommand "{motion: 1}"  # STAND
ros2 topic pub -r 20 /motion/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"     # caminar
ros2 topic echo /motion/odom
ros2 topic echo /motion/status
ros2 topic echo /motion/fall_state
```

El nodo `bhuman_motion` se suscribe a `/sensors/*` (QoS best effort, acepta
publicadores reliable y best effort) y a `/motion/command`, ejecuta **un frame
de B-Human por cada mensaje de `/sensors/joint_positions`** y en cada frame
publica:

| Topic | Tipo | Qué |
|---|---|---|
| `/effectors/joint_positions` | `nao_lola_command_msgs/JointPositions` | las 25 articulaciones |
| `/effectors/joint_stiffnesses` | `nao_lola_command_msgs/JointStiffnesses` | las 25 articulaciones, 0..1 |
| `/motion/status` | `nao_interfaces/MotionStatus` | fase de `MotionEngine` (`PLAY_DEAD`, `STAND`, `FALL`, `GET_UP`, `KEYFRAME_MOTION`...), si es estable, si venció el latido |
| `/motion/fall_state` | `nao_interfaces/FallState` | `state`, `direction`, `ground_contact`, `torso_roll`, `torso_pitch` |
| `/motion/odom` | `nav_msgs/Odometry` | odometría de B-Human: pose del torso (`base_link`) en `odom` y velocidad de caminata |
| `/tf` (con `publish_tf:=true`) | | `odom → base_link`, la misma pose |

`/motion/command` (`nao_interfaces/MotionCommand`) acepta `PLAY_DEAD`, `STAND`
(`stand_high` para rodillas estiradas) y `WALK` con `velocity` (un `Twist`).
`/motion/cmd_vel` (`geometry_msgs/Twist`) es lo mismo en formato estándar de
ROS (para Nav2 o teleop): velocidad distinta de cero → `WALK`, cero → `STAND`.
Ambos cuentan como latido; gana el último mensaje. Si `cmd_vel` deja de llegar
por `cmd_vel_timeout` (0.5 s), el robot se para, pero eso no es latido: tu
behavior tiene que seguir mandando `/motion/command` (p. ej. `STAND`) o, a los
4 s, B-Human lo sienta.

Velocidades en el marco del robot (x adelante, y izquierda), m/s y rad/s.
B-Human las recorta a su máximo (`walkingEngine.cfg`: 0.23 m/s adelante,
0.15 atrás, 0.19 de lado, 90°/s) y acelera de forma gradual.

**Odometría.** La traslación es cinemática (pie de apoyo vs. pie en el aire,
con los ángulos medidos) y la rotación sale del yaw de la IMU; mientras el
robot cae o está caído, la rotación se congela. El origen de B-Human está en el
suelo bajo el torso; la pose publicada es la del torso (`base_link`) usando la
`TorsoMatrix` de B-Human (altura e inclinación). Las covarianzas van en cero.
`nao_localization/nao_odometry` también publica `/odom` y el TF
`odom → base_link`: con `publish_tf:=true` hay que apagar el TF del otro nodo
(su parámetro `publish_tf: false`), porque un frame no puede tener dos padres.

Las posiciones
salen como las manda `NaoProvider` de B-Human: articulación sin rigidez →
ángulo medido y rigidez 0; si no, ángulo pedido + calibración
(`Config/Robots/<nombre>/jointCalibration.cfg`).

**El nodo es dueño de `/effectors/joint_*`.** No lo corras a la vez que las
skills de `nao_actions` que publican ahí (`stand`, `unstiff`, `keys`...): se
pelearían por los motores. Para usarlo solo como sensor, `publish_effectors:=false`.

**Latido.** Publica `/motion/command` continuamente (≥ 2 Hz; 10–20 Hz está
bien), aunque no cambie. En el robot real, si no llega ninguno en 4 s, B-Human
sienta al robot (keyframe `sitDown`) y lo deja sin rigidez salvo las caderas,
que mantiene para que no se vuelque sentado; así queda hasta el siguiente
comando. Es la protección de B-Human por si el behavior se cuelga. En
simulación no aplica (B-Human tampoco la aplica en su simulador). Al arrancar
el nodo está en `PLAY_DEAD` (sin rigidez), y B-Human no se para hasta terminar
su chequeo del giroscopio, que necesita unos segundos con el robot quieto.

Comportamientos de B-Human que vienen gratis con `STAND` (o `WALK`):
- si empieza a caer, `FallEngine` lo protege (`FALL`) y, ya en el suelo, se
  levanta solo (`GET_UP`); si falla, reintenta;
- **desde `PLAY_DEAD` no se levanta solo**: si el robot quedó tirado estando
  sin rigidez, B-Human espera a que alguien le ponga el torso derecho ("Please
  hold my upper body upright"). Es a propósito: en el robot real, sin rigidez
  lo maneja una persona.

### Webots

Con `nao_webots` (el mundo `nao_demo.wbt` ya trae lo que hace falta):

```bash
ros2 launch nao_webots webots.launch.py
ros2 launch nao_bhuman_motion bhuman_motion.launch.py sim:=true
ros2 topic pub -r 10 /motion/command nao_interfaces/msg/MotionCommand "{motion: 1}"  # STAND
ros2 topic pub -r 10 /motion/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"   # caminar
```

**Manda `STAND` desde antes de arrancar `bhuman_motion`.** B-Human arranca en
`PLAY_DEAD` (rigidez 0): en Webots el robot se desploma en el primer segundo y,
por lo de arriba, ya no se levanta solo. Con `STAND` llegando desde el primer
frame pasa directo a pararse.

Para que B-Human vea en Webots lo mismo que en el NAO, `nao_driver` imita a LoLA:
- acelerómetro con el signo de LoLA (por eso `sim:=true` usa los mismos signos
  que el robot real);
- `/sensors/angle` y el giroscopio salen de una IMU alineada con el torso que el
  mundo agrega en el `bodySlot` del NAO (`torso inertial unit`, `torso gyro`):
  la `inertial unit` del modelo está montada girada y su `gyro` no mide el eje z;
- el ángulo es el vector de rotación de la inclinación (igual a roll/pitch para
  ángulos chicos): los ángulos de Euler saltan 180° al caer de espaldas y
  B-Human, en simulación, lo toma como que movieron al robot y reinicia su
  estimación a "de pie";
- FSR en kg, repartiendo la fuerza 3D de cada pie en los 4 sensores (coeficientes
  del controlador de ejemplo de Webots);
- la rigidez limita el torque del motor (0 = suelto) y `RHipYawPitch` sigue a
  `LHipYawPitch` (en el NAO real son un solo motor);
- `sim/ground_truth_pose` (`geometry_msgs/PoseStamped`, GPS + IMU del torso): dónde
  está de verdad el torso, para comparar con la odometría.

El mundo usa `basicTimeStep 12`: un paso de Webots = un frame de LoLA. En
simulación el reloj de B-Human avanza 12 ms por frame, así que da igual si
Webots va más lento o más rápido que el tiempo real. Las corrientes de los
motores se marcan como "no medidas", como hace el simulador de B-Human; con 0,
B-Human cree que los motores fallan ("Motor malfunction") y el getup se rinde.

Parámetros:

| Parámetro | Defecto | Para qué |
|---|---|---|
| `simulated` | `false` | `true` en Webots |
| `accelerometer_sign` | `[-1,-1,-1]` | LoLA da z ≈ −9.8 de pie, B-Human espera +9.8. `nao_webots` publica el IMU igual que LoLA, así que también va `[-1,-1,-1]`. Si está mal, el nodo avisa en el log |
| `gyroscope_sign`, `angle_sign` | todos `1` | por si el simulador usa otros ejes |
| `fsr_scale` | `1.0` | B-Human espera kg por sensor; si el simulador publica N, usa `0.102` |
| `head_name`, `body_name` | `Default` | busca calibraciones en `Config/Robots/<nombre>/` |
| `publish_effectors` | `true` | `false`: no mueve el robot, solo publica estado |
| `require_heartbeat` | `true` | `false`: el robot sigue el último comando aunque no lleguen más (solo para pruebas) |
| `cmd_vel_timeout` | `0.5` | s sin `/motion/cmd_vel` hasta que el robot se para |
| `publish_tf` | `false` | publicar `odom → base_link` |
| `odom_frame`, `base_frame` | `odom`, `base_link` | frames de `/motion/odom` y del TF |
| `bhuman_dir`, `threads_file` | los instalados | |

Para probar el runtime sin ROS (de pie → levantado → cae de frente →
`stand` con un robot falso que sigue los motores → camina, gira y se recorta
la velocidad → sin latido se sienta):

```bash
P=$(ros2 pkg prefix nao_bhuman_motion)
$P/lib/nao_bhuman_motion/bhuman_motion_selftest $P/share/nao_bhuman_motion/bhuman   $P/share/nao_bhuman_motion/config/motion_threads.cfg
```

Tiene que terminar en `ALL CHECKS PASSED`. También corre con `colcon test`.

Probado en un contenedor `ros:humble` (g++ 11.4, CMake 3.22) con
`nao_lola_sensor_msgs` de la rama `rolling` de ros-sports/nao_lola y un
publicador falso de `/sensors/*` a 83 Hz: el nodo publica un `fall_state` por
frame y pasa por `upright → pickedUp → upright → staggering → falling (front)
→ fallen (front)`.

En simulación (`sim:=true`) **B-Human nunca reporta `pickedUp`**: lo desactiva a
propósito (`FallDownStateDetector`, `disablePickUp`). Un signo de
acelerómetro equivocado se ve como un robot que oscila entre `upright` y
`staggering` estando quieto; el nodo lo avisa en el log si dura más de 1 s.

Fase 3, mismo contenedor, robot falso que sigue `/effectors/*` (servo perfecto)
y comandos a 20 Hz: `PLAY_DEAD` (todo sin rigidez) → `STAND` (piernas al 100 %,
la rodilla pasa de 80° a la postura de B-Human, 48°) → se dejan de mandar
comandos → 4 s después `KEYFRAME_MOTION` (se sienta, rodilla 121°) y
`behavior_timed_out`. Un mensaje de efectores por frame de sensores.

Fase 4, mismo contenedor, el robot falso además carga el peso en la pierna
más estirada (el pie de apoyo, para que los FSR muestren los cambios de pie) y
su giroscopio oscila al caminar y gira a la velocidad pedida: `STAND` →
`cmd_vel` 0.15 m/s 5 s (fase `walk`, velocidad 0.150 m/s, odometría +0.23 m;
B-Human acelera de a poco) → giro 0.5 rad/s 3 s (yaw +86°, lo esperado) →
`cmd_vel` deja de llegar → 0.45 s después `stand`. TF `odom → base_link` con el
torso a 0.23 m. **La precisión de la odometría no se puede medir con un robot
falso**: depende de cuándo aterriza cada pie. Hay que compararla en Webots con
la posición real del robot.
Un frame tarda ~0.6 ms en un PC; en el Atom del NAO serán varias veces más,
dentro de los 12 ms del ciclo.

En **Webots R2025a** (mismo contenedor, sin pantalla, `nao_demo.wbt` con
cámaras chicas porque el render era por software), comparando con
`sim/ground_truth_pose`:

| Prueba (3 corridas) | Real | Odometría de B-Human |
|---|---|---|
| `cmd_vel` 0.15 m/s, 10 s | +0.60 m | +0.75 a +0.78 m (sobreestima ~25 %: los pies resbalan en Webots) |
| giro 0.5 rad/s, 6 s | +82° a +90° | igual, ±1° |
| lateral 0.1 m/s, 6 s | +0.19 a +0.26 m | +0.22 a +0.28 m (~10 % más) |

Caídas (un supervisor empuja el torso 120 ms con 100 N, `STAND` a 10 Hz):
`staggering → FALL → fallen → GET_UP → stand`. Cae de frente: de pie otra vez
en 6–9 s; de espaldas: 9–10 s; de costado: 29–42 s, tras varios intentos (el
getup de B-Human es para caer de frente o de espaldas; de costado primero se
acomoda). Al arrancar con `STAND`: `PLAY_DEAD → STAND` en el primer frame.

### Cómo funciona el runtime

`nao_bhuman_motion::Runtime` (`include/nao_bhuman_motion/runtime.hpp`) no
depende de ROS ni expone tipos de B-Human. Reemplaza el `ThreadFrame` de
B-Human: registra sus tipos (`FunctionList::execute()`), carga `Settings` y la
ruta de búsqueda de `Config/`, instala los globales por hilo y la
`Blackboard`, arma el grafo con `ModuleGraphCreator` y lo ejecuta con
`ModuleGraphRunner`. En cada `step()` convierte los datos de LoLA igual que
`NaoProvider` (orden de articulaciones, corrientes en mA, `rHipYawPitch =
lHipYawPitch`, signo del acelerómetro).

Cosas a saber:

- **Cambia el directorio de trabajo del proceso** a `bhuman_dir`: B-Human busca
  `Config/` relativo a él (`KickEngine`, por ejemplo).
- **Reloj:** en el robot real, el de pared; en simulación, 12 ms por `step()`,
  así los tiempos de B-Human (filtros, "lleva X ms caído") siguen a la
  simulación aunque no vaya en tiempo real.
- `CognitionFrameInfo` y compañía (lo que `MotionEngine` vigila para saber si
  los otros hilos de B-Human siguen vivos) llevan la hora del último
  `setCommand()`: así funciona el latido.
- Una sola instancia por proceso, y todas las llamadas desde el mismo hilo (el
  nodo usa el executor de un hilo).

## Decisiones

- **Copia en vez de submódulo.** El repo de B-Human pesa unos 580 MB y
  `uploadFiles.sh` hace `rsync` de todo `src/` al robot. Aquí van 3 MB.
  Para cambiar de versión de B-Human:
  ```bash
  git clone --depth 1 --branch coderelease2025 https://github.com/bhuman/BHumanCodeRelease.git /tmp/bhuman
  python3 tools/vendor_bhuman.py /tmp/bhuman
  ```
  El script también aplica dos parches para que compile con g++ 11 (el de
  Humble; B-Human usa clang): quita `constexpr` de dos especializaciones en
  `Math/Range.h` y saca dos structs locales de `FieldDimensions::read()`. Si
  una versión nueva de B-Human cambia ese código, el script se detiene en vez
  de copiar algo sin parchear. `third_party/bhuman/VERSION` lista los parches.
  El script parte de los proveedores del hilo Motion en el `threads.cfg` de
  B-Human y sigue los `#include`. Con `--dry-run` muestra qué copiaría y con
  `--why <archivo>` por qué se incluye un archivo.
- **Sin `NaoProvider`.** LoLA la maneja `nao_lola` (o `nao_webots` en
  simulación). Lo que producía `NaoProvider` (`JointSensorData`,
  `RawInertialSensorData`, `FsrSensorData`, `KeyStates`, `SystemSensorData`,
  `FrameInfo`) lo escribirá el nodo ROS desde `/sensors/*`.
- **Sin `JointAnglePredictor`.** Necesita onnxruntime y HDF5 (más de 120 MB).
  `JointAnglePredictorStub` publica `JointAnglePred.isValid = false`;
  `WalkingEngine` y `JointPlayTranslationProvider` ya contemplan ese caso y usan
  los ángulos medidos. Se pierde la compensación por red neuronal del juego de
  las articulaciones.
- **Compilado como en el robot de B-Human:** `TARGET_ROBOT` + `NDEBUG` + C++20,
  con `-march=silvermont` (la CPU del NAO v6). Ese código también corre en
  cualquier PC x86-64, así que el mismo build sirve para Webots. Para otro
  objetivo: `-DNAO_BHUMAN_ARCH_FLAGS=""`.
- **Los módulos se registran con constructores estáticos** (`MAKE_MODULE`),
  así que hay que enlazar la librería completa: usa el target
  `bhuman_motion_whole`, no `bhuman_motion` directo.
- **`IMUCalibration` y `CameraCalibration`** se leen de sus `.cfg` con
  `ConfigurationDataProvider`; en B-Human los calcula Cognition.

## Lo que el nodo ROS escribe en B-Human

Son los `defaultRepresentations` de `config/motion_threads.cfg`. Los
importantes:

- **Sensores** cada ciclo de 12 ms (hecho en la fase 2): `JointSensorData`,
  `RawInertialSensorData`, `FsrSensorData`, `KeyStates`, `SystemSensorData`,
  `FrameInfo`.
- **Comandos:** `MotionRequest` (`playDead`, `stand`, `walkAtAbsoluteSpeed`).
  `HeadMotionRequest`, `ArmMotionRequest` y `GameState` quedan en
  sus valores por defecto.
- **`CognitionFrameInfo`, `UpperFrameInfo`, `LowerFrameInfo`:** si sus
  timestamps dejan de avanzar, `MotionEngine` sienta al robot
  (`MotionEngine.cpp`, `emergencySitDownDelay`). Llevan la hora del último
  `/motion/command`.
- El modelo del mundo para fútbol (`FieldBall`, `RobotPose`, `ObstacleModel`...)
  queda vacío por ahora; solo lo usan los generadores de caminata hacia la pelota.

## Licencia

El código de este paquete es BSD-3-Clause. `third_party/bhuman` es de B-Human y
se distribuye bajo su licencia (`third_party/bhuman/License.md`), que exige
conservar su copyright y poner en la documentación:
"This product includes software developed by B-Human (http://www.b-human.de)."
