import os
import threading
import time
from unittest.mock import patch

from bridge import Bridge, Twist, rclpy


def test_bridge():
    master, slave = os.openpty()
    commands = []
    replies = {'b': '115200', 's': 'hiwonder=OK', 'e': '448 -448',
               'd': '1 2 3 0.4 -0.5 0.6'}

    def emulate():
        buf = b''
        while True:
            try:
                ch = os.read(master, 1)
                if ch != b'\r':
                    buf += ch
                    continue
                cmd = buf.decode()
                commands.append(cmd)
                if commands == ['b']:
                    buf = b''
                    continue  # Simulate a board still booting.
                os.write(master, (replies.get(cmd, 'OK') + '\r\n').encode())
                buf = b''
            except OSError:
                return

    threading.Thread(target=emulate, daemon=True).start()
    rclpy.init(args=['--ros-args', '-p', 'port:=' + os.ttyname(slave),
                     '-p', 'enable_drive:=true'])
    node = Bridge()
    try:
        with patch('bridge.time.sleep'):
            node.connect()
        assert commands[:4] == ['b', 'b', 's', 'd']
        msg = Twist()
        msg.linear.x = .1
        node.command(msg)
        node.poll()
        assert commands[-3:] == ['m 7 7', 'e', 'd']
        time.sleep(.32)
        node.poll()
        assert commands[-3:] == ['m 0 0', 'e', 'd']
    finally:
        if node.link:
            node.link.close()
        node.destroy_node()
        rclpy.try_shutdown()
        os.close(slave)
        os.close(master)


if __name__ == '__main__':
    test_bridge()
