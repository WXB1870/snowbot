"""Wait for the Snowbot wired clock source before starting its dependent daemon."""

import argparse
import os
from pathlib import Path
import socket
import struct
import subprocess
import time


THOR_PHC_MAX_ERROR_NS = 500_000
THOR_STABLE_SAMPLES = 5
THOR_CLOCK_STRATUM = 10
NTP_UNIX_EPOCH_SECONDS = 2_208_988_800


def phc_error_bound_ns(fd):
    phc_clock = ((~fd) << 3) | 3  # Linux FD_TO_CLOCKID
    before = time.clock_gettime_ns(time.CLOCK_TAI)
    hardware = time.clock_gettime_ns(phc_clock)
    after = time.clock_gettime_ns(time.CLOCK_TAI)
    return max(abs(hardware - before), abs(hardware - after))


def wait_for_thor_clock(interface):
    # Use the host Chrony instance, not the read-only NTP responder.
    print('Waiting for the Thor system clock to synchronize', flush=True)
    subprocess.run(['/usr/bin/chronyc', 'waitsync', '0', '0', '0', '1'],
                   stdout=subprocess.DEVNULL, check=True)
    phc_directory = Path('/sys/class/net') / interface / 'device' / 'ptp'
    phc, = phc_directory.glob('ptp[0-9]*')
    fd = os.open('/dev/' + phc.name, os.O_RDONLY)
    try:
        print(f'Waiting for {interface} PHC to settle against CLOCK_TAI', flush=True)
        consecutive = 0
        while True:
            error_bound = phc_error_bound_ns(fd)
            if error_bound <= THOR_PHC_MAX_ERROR_NS:
                consecutive += 1
                if consecutive == THOR_STABLE_SAMPLES:
                    print(f'Thor clock ready: PHC error bound {error_bound} ns', flush=True)
                    return
            else:
                consecutive = 0
            time.sleep(1)
    finally:
        os.close(fd)


def ntp_ready_reply(request, reply):
    return (len(reply) >= 48 and reply[0] >> 6 != 3 and (reply[0] & 7) == 4
            and reply[1] == THOR_CLOCK_STRATUM and reply[24:32] == request[40:48])


def probe_thor_clock(source, peer):
    request = bytearray(48)
    request[0] = 0x23  # NTPv4 client
    seconds, nanoseconds = divmod(time.time_ns(), 10**9)
    struct.pack_into('!II', request, 40, (seconds + NTP_UNIX_EPOCH_SECONDS) & 0xffffffff,
                     (nanoseconds << 32) // 10**9)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.settimeout(0.5)
        probe.bind((source, 0))
        probe.connect((peer, 123))
        probe.send(request)
        return ntp_ready_reply(request, probe.recv(512))


def wait_for_thor_responder(source, peer):
    last_reason = None
    while True:
        try:
            if probe_thor_clock(source, peer):
                print(f'Thor clock responder ready at {peer}', flush=True)
                return
            reason = 'invalid or unsynchronized response'
        except OSError as error:
            reason = str(error)
        if last_reason != reason:
            print(f'Waiting for Thor clock responder at {peer}: {reason}', flush=True)
            last_reason = reason
        time.sleep(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    roles = parser.add_subparsers(dest='role', required=True)
    thor = roles.add_parser('thor')
    thor.add_argument('interface')
    thor.add_argument('daemon', nargs=argparse.REMAINDER)
    orin = roles.add_parser('orin')
    orin.add_argument('source')
    orin.add_argument('peer')
    orin.add_argument('daemon', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if not args.daemon:
        parser.error('the daemon path and arguments are required')
    if args.role == 'thor':
        wait_for_thor_clock(args.interface)
    else:
        wait_for_thor_responder(args.source, args.peer)
    os.execv(args.daemon[0], args.daemon)


if __name__ == '__main__':
    main()
