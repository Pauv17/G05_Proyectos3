# Proyecto RII 3: Robots Inteligentes - Grupo 05

Workspace de ROS 2 con los paquetes de los Sprints 1, 2 y 3.

## Requisitos

* Ubuntu 22.04 + ROS 2 Humble
* Paquetes de ROS necesarios:

```bash
sudo apt install ros-humble-turtlesim ros-humble-turtlebot3* ros-humble-navigation2 \
                 ros-humble-nav2-bringup ros-humble-cartographer-ros ros-humble-gazebo-ros-pkgs \
                 python3-opencv
```

## Instalación y compilación

El repositorio es el workspace completo (contiene la carpeta `src`):

```bash
git clone https://github.com/Pauv17/G05_Proyectos3.git ~/proyectos3
cd ~/proyectos3
colcon build
source install/setup.bash
```

Hay que hacer `source install/setup.bash` en cada terminal nueva.

## Paquetes

| Paquete | Sprint | Contenido |
|---------|--------|-----------|
| `g05_prii3_turtlesim` | 1 | Dibujo con turtlesim |
| `g05_prii3_move_turtlebot` | 2 | Dibujo del número y evitación de colisiones (Turtlebot simulado) |
| `g05_prii3_move_jetbot` | 2 | Lo mismo para el Jetbot real |
| `g05_prii3_aruco` | 3 | Detección de ArUcos con la cámara cenital (PBI 3.1) |
| `f1l3_gazebo` | 3 | Mundo de Gazebo del laboratorio F1L3 con los ArUcos 5, 6 y 17 |
| `g05_prii3_nav_turtlebot` | 3 | SLAM y navegación en simulación (PBI 3.2, 3.3, 3.4) |
| `g05_prii3_nav_jetbot` | 3 | Navegación con el Jetbot real |

---

## Sprint 1: turtlesim

```bash
ros2 launch g05_prii3_turtlesim dibujo.launch.py
```

Servicios (en otra terminal):

```bash
ros2 service call /pausar_dibujo std_srvs/srv/SetBool "{data: true}"    # pausar
ros2 service call /pausar_dibujo std_srvs/srv/SetBool "{data: false}"   # reanudar
ros2 service call /reiniciar_dibujo std_srvs/srv/Trigger                # reiniciar
```

## Sprint 2: Turtlebot y Jetbot

```bash
ros2 launch g05_prii3_move_turtlebot draw_number.launch.py   # simulación
ros2 launch g05_prii3_move_turtlebot collision.launch.py     # simulación, evitación de colisiones
ros2 launch g05_prii3_move_jetbot jetbot.launch.py           # Jetbot real
```

---

## Sprint 3

### PBI 3.1: ArUcos con la cámara cenital

Con la cámara cenital conectada por USB:

```bash
ros2 launch g05_prii3_aruco aruco_cenital.launch.py
ros2 topic echo /g05/arucos_coordenadas      # otra terminal: id y coordenadas de cada ArUco
```

Diccionario `DICT_4X4_100` (Eurobot 2027).

### PBI 3.2 - 3.4: simulación en el laboratorio F1L3

Todas las demos salen de un único launch, `f1l3.launch.py`:

| Demo | Comando |
|------|---------|
| SLAM, hacer el mapa (3.2) | `ros2 launch g05_prii3_nav_turtlebot f1l3.launch.py mapear:=true` |
| Navegación guiada desde RViz (3.2) | `ros2 launch g05_prii3_nav_turtlebot f1l3.launch.py` |
| Navegación predefinida (3.3) | `ros2 launch g05_prii3_nav_turtlebot f1l3.launch.py predefinida:=true` |
| Navegación autónoma con ArUcos (3.4) | `ros2 launch g05_prii3_nav_turtlebot f1l3.launch.py autonoma:=true` |

Con cualquiera de ellos se puede añadir `gui:=false` para no abrir la ventana de Gazebo.

**SLAM.** Se abren Gazebo, Cartographer y RViz. Para mover el robot y guardar el mapa:

```bash
ros2 run turtlebot3_teleop teleop_keyboard
ros2 run nav2_map_server map_saver_cli -f ~/proyectos3/src/g05_prii3_nav_turtlebot/maps/mapa_f1l3
```

Después de guardar el mapa hay que volver a hacer `colcon build`.

**Navegación guiada.** En RViz, *2D Pose Estimate* en el pasillo, donde arranca el robot, y después
*Nav2 Goal* en el punto al que se quiere ir.

**Navegación predefinida** (nodo `predefined_navigation`). El robot va solo desde el pasillo hasta el
final del laboratorio.

**Navegación autónoma** (nodos `aruco_detector` + `autonomous_navigation`):

1. El robot sale del pasillo y va a la puerta del laboratorio.
2. Lee el ArUco de la puerta con su cámara (se abre una ventana con la imagen).
3. Va a la pose que corresponde a ese ArUco:

| ArUco | Destino |
|-------|---------|
| 5  | Junto a la entrada del laboratorio |
| 6  | Zona delantera del laboratorio |
| 17 | Fondo del laboratorio |

En el mundo, el ArUco que está en la puerta es el 5. Para probar los otros, en Gazebo se arrastra el ArUco
6 o el 17 delante de la puerta antes de lanzar la demo.

Los ArUcos de Gazebo son del diccionario `DICT_5X5_100` (los del laboratorio real son `DICT_4X4_100`).
El detector publica:

* `/g05/arucos` (texto con id y coordenadas): `ros2 topic echo /g05/arucos`
* `/g05/aruco_id` (id detectado), que lo usa `autonomous_navigation`

Las coordenadas de los puntos están escritas al principio de `predefined_navigation.py` y
`autonomous_navigation.py`. El (0, 0) del mapa es el punto del pasillo donde arranca el robot.

### PBI 3.2 - 3.4: Jetbot real (paquete `g05_prii3_nav_jetbot`)

Con el Jetbot encendido (lidar en `/scan`, odometría en `/odom` y cámara) y el PC en la misma red y con el
mismo `ROS_DOMAIN_ID`:

| Demo | Comando |
|------|---------|
| SLAM, hacer el mapa (3.2) | `ros2 launch g05_prii3_nav_jetbot jetbot_nav.launch.py mapear:=true` |
| Navegación guiada desde RViz (3.2) | `ros2 launch g05_prii3_nav_jetbot jetbot_nav.launch.py` |
| Navegación predefinida (3.3) | `ros2 launch g05_prii3_nav_jetbot jetbot_nav.launch.py predefinida:=true` |
| Navegación autónoma con ArUcos (3.4) | `ros2 launch g05_prii3_nav_jetbot jetbot_nav.launch.py autonoma:=true` |

El mapa se guarda con
`ros2 run nav2_map_server map_saver_cli -f ~/proyectos3/src/g05_prii3_nav_jetbot/maps/mapa_clase`
y después hay que hacer `colcon build`. Los ArUcos reales son `DICT_4X4_100`. Las coordenadas de los
puntos y los ids de los ArUcos están al principio de `predefined_navigation.py` y `autonomous_navigation.py`.
