"""Feed a real key to the official TurtleBot3 teleop executable in a PTY."""
import os
import pty
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix


def main():
    executable = get_package_prefix('turtlebot3_teleop') + '/lib/turtlebot3_teleop/teleop_keyboard'
    master, slave = pty.openpty()
    with subprocess.Popen([executable], stdin=slave, stdout=slave, stderr=slave) as process:
        os.close(slave)
        try:
            time.sleep(3)
            for _ in range(6):
                os.write(master, b'w')
                time.sleep(.15)
            time.sleep(2)
            os.write(master, b' ')
            time.sleep(.5)
        finally:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=5)
            os.set_blocking(master, False)
            try:
                print(os.read(master, 8192).decode(errors='replace'))
            except OSError:
                pass
            os.close(master)


if __name__ == '__main__':
    main()
