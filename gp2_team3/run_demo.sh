#~bashrc

source install/setup.bash
mkdir -p src/GP/gp2_team3/evidence
timeout -s INT 130 ros2 launch gp2_patrol gp2_launch.py 2>&1 | tee src/GP/gp2_team3/evidence/demo.log