#!/usr/bin/env bash
echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc \
    && echo 'source /home/catkin_ws/devel/setup.bash' >> /root/.bashrc \
    && echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc \
    && echo 'source /home/livox_ws/devel/setup.bash' >> /root/.bashrc \
    && echo 'eval "$(pyenv init -)"' >> /root/.bashrc \
    && echo 'eval "$(pyenv virtualenv-init -)"'


export PYENV_ROOT="$HOME/.pyenv"
[[ -d $PYENV_ROOT/bin ]] && export PATH="$PYENV_ROOT/bin:$PATH"
eval "$(pyenv init -)"

echo 'export PYENV_ROOT="$HOME/.pyenv"' >> /root/.bashrc 


# Activate Python 3.12 venv
if ! pyenv versions | grep -q "py312venv"; then
    pyenv virtualenv 3.12.3 py312venv
fi

pyenv activate py312venv

pip install --upgrade pip
pip install --no-cache-dir matplotlib pyyaml scipy pandas pytest bagpy empy==3.3.4 pyproj opencv-python-headless

if python -c "import pykalibr"; then
    echo "pykalibr installed already"
fi

# if ! python -c "import pykalibr" &> /dev/null; then
if [ -d "/home/pykalibr/pykalibr" ]; then
    pip install -e /home/pykalibr/pykalibr
fi

if python -c "import navlie"; then
    echo "navlie installed already"
fi

if [ -d "/home/navlie/navlie" ]; then
    pip install -e /home/navlie/
fi

if [ -d "/home/catkin_ws/src/gril-calib/python/pygril" ]; then
    pip install -e /home/catkin_ws/src/gril-calib/python/pygril
fi




exec bash
