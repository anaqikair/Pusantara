# pusantara_navigation_interface

ROS 2 Humble Tkinter control centre. See the bundle root README for install and map workflow.

Map handling validates the selected YAML and its image file, passes the selected YAML into the Nav2 launch command, and uses a packaged RViz config with a transient-local `/map` display.

Edit the installed/source `config/interface.yaml` to adapt workspace paths and launch commands to the robot.
