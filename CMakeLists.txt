cmake_minimum_required(VERSION 3.8)
project(SEM_ROBOT)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Install Python node scripts as executables.
install(
    PROGRAMS
        src/prb.py
        src/bt_navigate.py
        src/bt_inspect.py
        src/bt_act.py
        src/energy_manager.py
        src/occupancy_simulator.py
    DESTINATION lib/${PROJECT_NAME}
)

# Install shared resources. behaviour_trees_xml is required by the
# assignment submission layout - keep it even if empty (placeholder
# .gitkeep ensures the directory exists at install time).
install(
    DIRECTORY
        launch
        config
        pddl
        behaviour_trees_xml
        Maps
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
