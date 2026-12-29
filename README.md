# FOSSBot Control Interface

Projekt końcowy z przedmiotu Wstęp do Robotyki (ROS 2 Jazzy + FOSSBotEduSim).

## Aktualny stan (Commit 4 - parametryzacja i plik launch)
- Węzeł `click_control_node` z parametrami ROS 2 (`cmd_vel_topic`, `linear_speed`, `deadzone_px`, `window_width`, `window_height`, `publish_rate_hz`).
- Plik `launch/interface.launch.py` uruchamiający węzły projektu i ustawiający ich parametry.

## Budowanie i uruchomienie (wewnątrz kontenera)

    cd /fossbot_ros2/ws_fossbot
    colcon build --symlink-install --packages-select fossbot_control_interface
    source install/setup.bash
    ros2 launch fossbot_control_interface interface.launch.py

## Przykład nadpisania parametrów

    ros2 launch fossbot_control_interface interface.launch.py linear_speed:=0.3 deadzone_px:=70 window_width:=800
