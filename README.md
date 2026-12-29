# FOSSBot Control Interface

Projekt końcowy z przedmiotu Wstęp do Robotyki (ROS 2 Jazzy + FOSSBotEduSim).

## Aktualny stan (Commit 5 - dashboard telemetryczny na żywo)
- Węzeł `click_control_node` z parametrami ROS 2 i bezpiecznym zatrzymaniem robota.
- Węzeł `dashboard_node` (Python + OpenCV + NumPy) wyświetlający w czasie rzeczywistym 3 sygnały:
  - prędkości liniową i kątową (`/cmd_vel`),
  - minimalną odległość do przeszkody z LiDAR-a (`/scan`) z filtrowaniem `inf` i linią ostrzegawczą,
  - trajektorię 2D i orientację robota (`/odom`).
- Plik `launch/interface.launch.py` uruchamiający oba węzły z możliwością konfiguracji parametrów.

## Budowanie i uruchomienie (wewnątrz kontenera)

    cd /fossbot_ros2/ws_fossbot
    colcon build --symlink-install --packages-select fossbot_control_interface
    source install/setup.bash
    ros2 launch fossbot_control_interface interface.launch.py

## Przykład uruchomienia bez dashboardu lub z innym progiem ostrzegawczym

    ros2 launch fossbot_control_interface interface.launch.py obstacle_warn_m:=0.8 history_sec:=20.0
    ros2 launch fossbot_control_interface interface.launch.py enable_dashboard:=false
