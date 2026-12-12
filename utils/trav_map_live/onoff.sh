r(){ docker exec -i app_nav_relay_container bash -c "source /opt/ros/humble/setup.bash; python3 - $1 35" < /mnt/ssd/pdavid/nav_trav_build/poselog.py 2>&1 | grep -E "Hz|Error"; }
for i in 1 2 3; do docker stop -t 3 app_trav_map_container >/dev/null; sleep 3; r off; docker start app_trav_map_container >/dev/null; sleep 5; r on; done
