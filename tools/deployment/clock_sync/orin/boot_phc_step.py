"""Align Orin's clocks once before handing PTP over to the steady-state service."""

import re
import subprocess
import time


OFFSET_LIMIT_NS = 250_000
SAMPLE_GAP_S = 2.5
PTP_OFFSET = re.compile(r'\bmaster offset\s+(-?\d+)\s+s(\d)\b')
SYSTEM_OFFSET = re.compile(r'\bCLOCK_REALTIME phc offset\s+(-?\d+)\s+s(\d)\b')


def wait_for_alignment(process, pattern, sample_count):
    consecutive = 0
    previous_sample = float('-inf')
    for line in process.stdout:
        print(line, end='', flush=True)
        match = pattern.search(line)
        if match is None:
            continue
        now = time.monotonic()
        if now - previous_sample > SAMPLE_GAP_S:
            consecutive = 0
        previous_sample = now
        offset, state = map(int, match.groups())
        if state in (2, 3) and abs(offset) <= OFFSET_LIMIT_NS:
            consecutive += 1
            if consecutive == sample_count:
                return
        else:
            consecutive = 0
    raise RuntimeError(f'{process.args[0]} exited before clock alignment')


def stop_process(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()


def initial_sync(ptp_command, system_command):
    # The boot unit is ordered before the steady service, so only one ptp4l
    # process owns the interface and PHC at a time.
    with subprocess.Popen(ptp_command, stdout=subprocess.PIPE, text=True) as ptp:
        try:
            wait_for_alignment(ptp, PTP_OFFSET, 5)
            print('Orin PHC aligned to Thor; calibrating the Orin system clock', flush=True)
            with subprocess.Popen(system_command, stdout=subprocess.PIPE, text=True) as follower:
                try:
                    wait_for_alignment(follower, SYSTEM_OFFSET, 2)
                finally:
                    stop_process(follower)
            if ptp.poll() is not None:
                raise RuntimeError('Boot ptp4l exited during system clock calibration')
        finally:
            stop_process(ptp)
    print('Orin boot clocks aligned; handing off to steady PTP', flush=True)


if __name__ == '__main__':
    initial_sync(
        ['/usr/bin/stdbuf', '-oL', '/usr/sbin/ptp4l', '-f', '/etc/linuxptp/snowbot.conf',
         '-i', 'enP5p6s0', '-s', '--max_frequency=0', '--first_step_threshold=0.00002',
         '-m', '-q'],
        ['/usr/bin/stdbuf', '-oL', '/usr/sbin/phc2sys', '-n', '91', '-a', '-r',
         '-F', str(OFFSET_LIMIT_NS / 1e9), '-S', '0', '-m', '-q'],
    )
