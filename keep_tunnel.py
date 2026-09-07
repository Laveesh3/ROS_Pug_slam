import subprocess
import time
import sys
import os

SSH_KEY = '/home/laveesh/.ssh/id_rsa_robot'

def start_tunnel():
    print("Starting SSH tunnel...")
    cmd = [
        'ssh', '-N', '-L', '11312:127.0.0.1:11311',
        '-i', SSH_KEY,
        '-o', 'StrictHostKeyChecking=no',
        '-o', 'BatchMode=yes',
        '-o', 'ServerAliveInterval=5',
        '-o', 'ServerAliveCountMax=3',
        'hiwonder@192.168.149.1'
    ]
    return subprocess.Popen(cmd)

if __name__ == '__main__':
    # Kill any existing tunnels
    os.system('pkill -f "11312:127.0.0.1:11311"')
    time.sleep(1)
    
    proc = start_tunnel()
    with open('/tmp/ros_ssh_tunnel.pid', 'w') as f:
        f.write(str(os.getpid()))
        
    while True:
        if proc.poll() is not None:
            print("Tunnel died. Restarting...")
            proc = start_tunnel()
        time.sleep(2)
