cd ~/codigosSensores/ros2_ws

source /opt/ros/jazzy/setup.bash
source src/sensores_ros/.venv/bin/activate

export PYTHONPATH="$VIRTUAL_ENV/lib/python3.12/site-packages:$PYTHONPATH"

source install/setup.bash
