import pexpect
import sys

child = pexpect.spawn('ssh hiwonder@192.168.149.1 "source /opt/ros/melodic/setup.bash && rostopic info /scan_raw"', encoding='utf-8')
child.expect('password:')
child.sendline('hiwonder')
child.expect(pexpect.EOF)
print(child.before)
