"""Follow the locked PTP port until the first Orin system-clock correction."""
import re
import subprocess


def initial_sync(command):
    # Use line-buffered linuxptp output so the steady-state follower takes over
    # immediately after lock. The unit bounds the wait if Thor is unavailable.
    with subprocess.Popen(command, stdout=subprocess.PIPE, text=True) as follower:
        try:
            for line in follower.stdout:
                print(line, end='', flush=True)
                if re.search(r'\bCLOCK_REALTIME phc offset\s+-?\d+ s2\b', line):
                    return
            raise RuntimeError('phc2sys exited before system clock lock')
        finally:
            follower.terminate()


if __name__ == '__main__':
    initial_sync(['/usr/bin/stdbuf', '-oL', '/usr/sbin/phc2sys', '-n', '91',
                  '-a', '-r', '-F', '0.05', '-S', '0', '-m', '-q'])
