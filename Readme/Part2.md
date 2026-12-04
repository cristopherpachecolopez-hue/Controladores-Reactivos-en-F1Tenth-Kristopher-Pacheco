# Controlador Reactivo Follow the Gap (Parte 2) - Circuito Zandvoort

**Autor:** Kristopher Andrés Pacheco López  
**Curso:** Vehículos Autónomos (II PAO 2026)  
**Entorno:** F1Tenth Gym ROS (ROS 2 Humble)  
**Pista asignada:** Zandvoort (Grupo 4)

---

## 1. Descripción del proyecto

Implementación de un controlador reactivo **Follow the Gap (FTG)** con extensor de disparidades en Python sobre **ROS 2 Humble**, adaptado para superar las dos pruebas de la Segunda Parte del proyecto en el circuito de Zandvoort:

1. **Prueba 1 (Obstáculos estáticos):** Navegar el mapa modificado con **5 obstáculos estáticos** distribuidos a lo largo de la pista y completar **10 vueltas consecutivas sin colisión**.
2. **Prueba 2 (Obstáculo dinámico y rebase):** Incorporar un **segundo vehículo 5 metros adelante** del robot principal utilizando el mismo controlador base, lograr **rebasarlo** durante la carrera y completar **10 vueltas consecutivas sin colisión**.

Adicionalmente, el nodo integra contador automático de vueltas, cronómetro en tiempo real, cálculo de distancia recorrida por vuelta y visualización en **RViz** del HUD 3D y de la trayectoria reiniciada en cada vuelta.

---

## 2. Enfoque técnico

El controlador (`ftg_node.py`) funciona de forma parametrizada para operar tanto en el vehículo principal (`ego_racecar`) como en el vehículo oponente (`opp_racecar`), aplicando las siguientes etapas en cada lectura del LiDAR:

* **Recorte de campo de visión y extensor de disparidades:** Se filtra el barrido frontal del LiDAR a un campo de visión de $\pm 74^\circ$ (lo suficientemente amplio para ver las salidas de curvas sin mirar hacia atrás y evitar giros en U). Tras aplicar un filtro de media móvil de ventana 3, cada salto de profundidad mayor a `0.24 m` proyecta un margen lateral de `0.21 m` sobre la lectura más cercana para rodear esquinas internas, bloques estáticos y el chasis del vehículo rival.
* **Burbuja de seguridad compacta y selección de carril:** Cuando existe un obstáculo a menos de `1.9 m`, se aplica una burbuja de seguridad de radio `0.26 m` alrededor del punto más cercano. Sobre los espacios libres restantes se selecciona el hueco con mejor relación entre profundidad y ancho ($\text{profundidad} \cdot \sqrt{\text{ancho}}$) para identificar el carril de rebase más viable.
* **Dirección PD suavizada y guarda lateral anti-corte:** El ángulo de dirección se calcula con un controlador PD adaptativo y un limitador de cambio máximo por ciclo (`±0.095 rad`) para evitar volantazos bruscos. Si los rayos laterales ($32^\circ$ a $72^\circ$) detectan al vehículo emparejado a menos de `0.48 m`, se restringe el giro hacia ese costado hasta completar el adelantamiento.
* **Perfil de velocidad con modo rebase en recta:** El vehículo utiliza un corredor longitudinal frontal (`±0.26 m`) para frenar antes de entrar en horquillas o ante obstáculos cercanos. Cuando detecta al rival bloqueando el frente en una recta con un carril lateral despejado (`> 5.5 m`), activa el modo de rebase reduciendo la penalización de velocidad por giro para mantener impulso y adelantarlo limpiamente.
* **Telemetría y trayectoria por vuelta en RViz:** Mediante `/ego_racecar/odom`, el nodo detecta cruces por la línea de meta con histéresis espacial (`2.0 m`) y tiempo mínimo antirrebote (`6.5 s`), integra la distancia euclidiana recorrida por vuelta y publica la trayectoria en `/ftg_trajectory_marker` y `/ftg_path`. Al iniciar cada nueva vuelta, el trazo se reinicia y cambia de color sincronizado con el texto del HUD (`/ftg_hud_marker`).

---

## 3. Estructura del proyecto

```text
ftg_zandvoort/
├── ftg_zandvoort/
│   ├── __init__.py
│   └── ftg_node.py           # Controlador FTG multi-agente, telemetría y marcadores RViz
├── maps/
│   ├── Zandvoort_map.png     # Mapa original de Zandvoort (Prueba 2)
│   ├── Zandvoort_map.yaml    # Metadatos del mapa original (0.05109 m/px)
│   ├── Zandvoort_obs.png     # Mapa modificado con 5 obstáculos estáticos (Prueba 1)
│   └── Zandvoort_obs.yaml    # Metadatos del mapa con obstáculos
├── resource/
│   └── ftg_zandvoort
├── package.xml
├── setup.cfg
├── setup.py
└── README.md
```

### Bloques principales en `ftg_node.py`
* **Percepción y control (`apply_disparity_extender`, `apply_safety_bubble`, `find_max_gap`, `find_best_point`, `scan_callback`):** Procesan `/scan` (o `/opp_scan`) y publican los comandos Ackermann en `/drive` (o `/opp_drive`).
* **Parámetros ROS 2 (`is_opponent`, `v_max`, `v_min`, `center_bias`, `lane_bias`):** Permiten reutilizar el mismo nodo para ambos vehículos desde consola ajustando velocidad y comportamiento de carril sin duplicar scripts.
* **Telemetría y visualización (`odom_callback`, `reset_lap_trajectory`, `append_trajectory_point`, `publish_hud_marker`, `publish_target_marker`, `print_dashboard`):** Gestionan el conteo de vueltas, cronómetro, distancia por vuelta y marcadores en RViz.

---

## 4. Mapa con obstáculos estáticos y configuración de 2 agentes

* **5 obstáculos estáticos (`Zandvoort_obs.png`):** Se generó una copia del mapa oficial de Zandvoort (`resolución: 0.05109 m/px`, `origen: [-19.7047, -57.9025, 0.0]`) colocando 5 bloques sólidos negros (`#000000`) de `10x10` píxeles (`~0.51 m x 0.51 m`) distribuidos en distintos tramos de la pista con margen transitable a un costado.
* **Posición del segundo vehículo (5 m adelante):** Con el vehículo principal en `(sx: 0.0, sy: 0.0, stheta: 1.22 rad)`, la posición del oponente 5 metros adelante sobre la recta principal resulta en:
  * `sx1 = 5 * cos(1.22) = 1.72`
  * `sy1 = 5 * sin(1.22) = 4.70`
  * `stheta1 = 1.22`

---

## 5. Instrucciones de instalación y ejecución

### Paso 1: Copiar los mapas y compilar el paquete
```bash
cp maps/Zandvoort_* ~/ros2_ws/src/f1tenth_gym_ros/maps/
cd ~/ros2_ws
colcon build --packages-select f1tenth_gym_ros ftg_zandvoort --symlink-install
source install/setup.bash
```

### Paso 2: Ejecutar Prueba 1 (5 obstáculos estáticos — 10 vueltas)
Editar `~/ros2_ws/src/f1tenth_gym_ros/config/sim.yaml`:
```yaml
map_path: '/home/kristopher/ros2_ws/src/f1tenth_gym_ros/maps/Zandvoort_obs'
map_img_ext: '.png'
num_agent: 1
sx: 0.0
sy: 0.0
stheta: 1.22
```

* **Terminal 1 (Simulador y RViz):**
  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 launch f1tenth_gym_ros gym_bridge_launch.py
  ```
* **Terminal 2 (Controlador principal):**
  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 run ftg_zandvoort ftg_node
  ```
  ## Parte 2: Simulación Multi-Agente (4 Vehículos + 5 Obstáculos Estáticos)

Escenario sobre el circuito `Zandvoort_obs` con **5 obstáculos estáticos** y **4 vehículos autónomos simultáneos** ejecutando el controlador reactivo **Follow the Gap (`ftg_node.py`)**:
* **Vehículo Principal (`ego` — Azul intenso):** `v_max = 6.5 m/s`, realiza adelantamientos sobre los clones.
* **3 Vehículos Clones (`opp`, `opp2`, `opp3` — Negro intenso):** parten escalonados a `5.0 m`, `8.5 m` y `12.0 m` con velocidades progresivas (`3.8`, `4.1` y `4.4 m/s`).

---

### 1. Compilación y ajuste de ruta del mapa

Antes de compilar, verifica que la ruta `map_path` dentro de `src/f1tenth_gym_ros/config/sim.yaml` apunte a la ubicación real del mapa en tu equipo:

```yaml
map_path: '/home/<TU_USUARIO>/ros2_ws/src/f1tenth_gym_ros/maps/Zandvoort_obs'
```

Luego compila ambos paquetes desde la raíz del workspace:

```bash
cd ~/ros2_ws
colcon build --packages-select f1tenth_gym_ros ftg_zandvoort --symlink-install
source ~/ros2_ws/install/setup.bash
```

---

### 2. Ejecución paso a paso (4 terminales)

#### Terminal 1 — Simulador y RViz
Inicia el entorno con los 4 modelos URDF y el mapa `Zandvoort_obs`:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

> **Displays activos en RViz:**
> * `RobotModel` para cada agente (`/ego_robot_description`, `/opp_robot_description`, `/opp2_robot_description`, `/opp3_robot_description`).
> * `LaserScan` en `/scan`.
> * `Marker` en `/ftg_hud_marker` (4 paneles HUD fijos en las esquinas), `/ftg_trajectory_marker` (trayectoria por vuelta) y `/ftg_target_marker` (punto objetivo).

#### Terminal 2 — Grabación de telemetría con `ros2 bag` (iniciar antes de mover los carros)
```bash
rm -rf ~/ros2_ws/bags/bag_zandvoort_4robots && mkdir -p ~/ros2_ws/bags && cd ~/ros2_ws/bags
source ~/ros2_ws/install/setup.bash
ros2 bag record --max-cache-size 104857600 -o bag_zandvoort_4robots /scan /ego_racecar/odom /drive
```

#### Terminal 3 — Lanzar los 3 vehículos clones
Arranca los 3 agentes simultáneamente (al presionar `Ctrl + C` se detienen los tres):

```bash
(
  trap 'kill 0' INT TERM EXIT
  source ~/ros2_ws/install/setup.bash
  ros2 run ftg_zandvoort ftg_node --ros-args -r __node:=ftg_opp  -p agent_name:=opp  -p v_max:=3.8 -p v_min:=1.4 -p center_bias:=0.65 -p lane_bias:=0.05 &
  ros2 run ftg_zandvoort ftg_node --ros-args -r __node:=ftg_opp2 -p agent_name:=opp2 -p v_max:=4.1 -p v_min:=1.4 -p center_bias:=0.65 -p lane_bias:=0.05 &
  ros2 run ftg_zandvoort ftg_node --ros-args -r __node:=ftg_opp3 -p agent_name:=opp3 -p v_max:=4.4 -p v_min:=1.4 -p center_bias:=0.65 -p lane_bias:=0.05 &
  wait
)
```

#### Terminal 4 — Lanzar el vehículo principal (`ego`)
```bash
source ~/ros2_ws/install/setup.bash
ros2 run ftg_zandvoort ftg_node --ros-args -p agent_name:=ego -p v_max:=6.5 -p v_min:=1.4 -p center_bias:=0.35
```

---

### 3. Parámetros por vehículo

| Agente | Color | Posición inicial `(x, y, θ)` | `v_max` | `v_min` | `center_bias` | `lane_bias` |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: |
| `ego` (Principal) | Azul intenso | `(0.00, 0.00, 1.22)` | `6.5 m/s` | `1.4 m/s` | `0.35` | `0.00` |
| `opp` (Clon 1) | Negro intenso | `(1.72, 4.70, 1.22)` | `3.8 m/s` | `1.4 m/s` | `0.65` | `0.05` |
| `opp2` (Clon 2) | Negro intenso | `(2.92, 7.98, 1.22)` | `4.1 m/s` | `1.4 m/s` | `0.65` | `0.05` |
| `opp3` (Clon 3) | Negro intenso | `(4.12, 11.27, 1.22)` | `4.4 m/s` | `1.4 m/s` | `0.65` | `0.05` |

---

### 4. Exportación de `.rosbag` a `.csv` unificado

Al completar las 10 vueltas, detén primero la **Terminal 2** (`Ctrl + C`) y ejecuta el script de sincronización:

```bash
python3 ~/ros2_ws/src/ftg_zandvoort/scripts/bag_to_csv.py \
  ~/ros2_ws/bags/bag_zandvoort_4robots \
  ~/ros2_ws/bags/zandvoort_4robots.csv
```

> **Limpieza rápida (si quedan procesos residuales al cerrar):**
> ```bash
> pkill -9 -f "ftg_node|gym_bridge|rviz2|map_server|robot_state_publisher|ros2 bag"
> ```

### Paso 3: Ejecutar Prueba 2 (2 robots a 5 m y rebase — 10 vueltas)
Editar `~/ros2_ws/src/f1tenth_gym_ros/config/sim.yaml`:
```yaml
map_path: '/home/kristopher/ros2_ws/src/f1tenth_gym_ros/maps/Zandvoort_map'
map_img_ext: '.png'
num_agent: 2
sx: 0.0
sy: 0.0
stheta: 1.22
sx1: 1.72
sy1: 4.70
stheta1: 1.22
```

* **Terminal 1 (Simulador y RViz con 2 agentes):**
  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 launch f1tenth_gym_ros gym_bridge_launch.py
  ```
* **Terminal 2 (Robot oponente — obstáculo dinámico):**
  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 run ftg_zandvoort ftg_node --ros-args -r __node:=ftg_opp -p is_opponent:=true -p v_max:=5.4 -p v_min:=2.0 -p center_bias:=0.70 -p lane_bias:=0.08
  ```
* **Terminal 3 (Vehículo principal — rebase y telemetría):**
  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 run ftg_zandvoort ftg_node --ros-args -p is_opponent:=false -p v_max:=8.2 -p v_min:=2.1 -p center_bias:=0.26
  ```

### Visualización en RViz
En el panel **Displays** agregar mediante **Add -> By topic**:
* `/ftg_hud_marker` (`Marker`): Contador de vueltas, cronómetro, distancia y velocidad sobre el vehículo.
* `/ftg_target_marker` (`Marker`): Esfera del punto objetivo seleccionado.
* `/ftg_trajectory_marker` (`Marker`): Línea de trayectoria reiniciada con cambio de color en cada vuelta (o activar `Path` en `/ftg_path`).

---
## Datos Grabados Rosbags y Datos de Telemetría (CSV Unificado)

Los tópicos `/scan`, `/ego_racecar/odom` y `/drive` fueron grabados con `ros2 bag record` y sincronizados en un único archivo `.csv` mediante `scripts/bag_to_csv.py`, incluyendo tiempo, posición (`x, y, z, yaw`), velocidad lineal y angular, comandos de control (`speed, steering_angle`) y mediciones del LiDAR.


* **Parte 2  — Rebase Dinámico (Rosbag + CSV):** `[https://drive.google.com/drive/folders/1MrLcm5uAASRtvruis7SON_57OCH7VVrE?usp=sharing]`

### ViDEO

https://youtu.be/8XdmpbzEmYE      -   VIDEO ANTERIOR
https://youtu.be/RhOwcxJKHNE      -   ACTUALIZADO 4 ROBOTS
