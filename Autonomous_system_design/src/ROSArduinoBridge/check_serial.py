"""Query the ESP32 bridge without ROS or motor commands."""
import sys
import time

import serial


def check(port):
    with serial.Serial(port, 115200, timeout=1.0, write_timeout=.5, exclusive=True) as link:
        time.sleep(2)
        boot = link.read_all()
        if boot:
            print('Startup bytes:', repr(boot[-400:]))
        for attempt in range(12):
            link.write(b'b\r')
            reply = link.readline()
            if reply.strip() == b'115200':
                print('b -> 115200')
                break
            if reply:
                print('Unexpected reply:', repr(reply))
            time.sleep(.25)
        else:
            raise RuntimeError('No valid handshake. Check port ownership, UART connector and firmware.')
        for command, count in [('s', None), ('e', 2), ('d', 6)]:
            link.write((command + '\r').encode())
            line = link.readline()
            print(command, '->', repr(line))
            if not line.endswith(b'\n') or line.startswith(b'ERR'):
                raise RuntimeError('Missing or failed response to ' + command)
            if command == 's':
                if b'hiwonder=OK' not in line.split():
                    raise RuntimeError('Serial connected but Hiwonder is not ready')
            else:
                fields = line.split()
                if len(fields) != count:
                    raise RuntimeError('Unexpected field count for ' + command)
                list(map(int if command == 'e' else float, fields))


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit('Usage: python3 check_serial.py PORT')
    try:
        check(sys.argv[1])
    except (OSError, RuntimeError, ValueError) as exc:
        sys.exit(str(exc))
