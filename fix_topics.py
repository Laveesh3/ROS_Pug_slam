import subprocess
import sys
import time

SSH_KEY = '/home/laveesh/.ssh/id_rsa_robot'
SSH_HOST = 'hiwonder@192.168.149.1'
SSH_OPTS = ['-i', SSH_KEY, '-o', 'StrictHostKeyChecking=no', '-o', 'BatchMode=yes']

# Start topic relays on robot
print("Starting topic relays on robot...")
relay_cmd = (
    'source /opt/ros/melodic/setup.bash; '
    'rosnode list 2>/dev/null | grep relay | xargs -r rosnode kill >/dev/null 2>&1; '
    'sleep 1; '
    'nohup rosrun topic_tools relay /scan_raw /rt/scan_raw >/dev/null 2>&1 & '
    'nohup rosrun topic_tools relay /imu_corrected /rt/imu_corrected >/dev/null 2>&1 & '
    'nohup rosrun topic_tools relay /tf /rt/tf >/dev/null 2>&1 & '
    'nohup rosrun topic_tools relay /tf_static /rt/tf_static >/dev/null 2>&1 & '
    'nohup rosrun topic_tools relay /odom /rt/odom >/dev/null 2>&1 & '
    'sleep 2; echo RELAYS_STARTED'
)
result = subprocess.run(
    ['ssh'] + SSH_OPTS + [SSH_HOST, f'bash -c \'{relay_cmd}\''],
    capture_output=True, text=True, timeout=30
)
if 'RELAYS_STARTED' in result.stdout:
    print("Topic relays started successfully on robot.")
else:
    print("WARNING: relay_cmd stdout:", result.stdout)
    print("relay_cmd stderr:", result.stderr)

print("Relay setup complete!")
