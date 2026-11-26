# Mapa del laboratorio F1L3 (robot real)

Aquí van `mapa_clase.yaml` y `mapa_clase.pgm`. Se generan en clase con:

    ros2 launch g05_prii3_nav_jetbot jetbot_nav.launch.py mapear:=true
    ros2 run nav2_map_server map_saver_cli -f ~/proyectos3/src/g05_prii3_nav_jetbot/maps/mapa_clase

y después `colcon build`.
