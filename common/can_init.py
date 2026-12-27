"""Initialize SocketCAN at launch, without changing boot configuration."""
import os
import re
import subprocess
import shutil

from config.home import BITRATE, RESTART_MS

def initialize_can(interface='can0'):
    if not re.fullmatch(r'can[0-9]+', interface):
        raise ValueError('Expected physical CAN interface, e.g. can0')
    ip = shutil.which('ip') or '/usr/sbin/ip'
    def inspect():
        return subprocess.check_output([ip, '-details', 'link', 'show', interface], text=True, timeout=5)
    def configured(text):
        flags = re.search(r'<([^>]+)>', text)
        return (flags is not None and 'UP' in flags.group(1).split(',')
                and bool(re.search(r'can state\s+ERROR-ACTIVE\b', text))
                and bool(re.search(r'\bbitrate\s+500000\b', text))
                and bool(re.search(r'\brestart-ms\s+100\b', text))
                and 'LOOPBACK' not in text and 'LISTEN-ONLY' not in text)
    if not configured(inspect()):
        prefix = [] if os.geteuid() == 0 else ['sudo']
        print(f'Configuring {interface}: 500 kbit/s (sudo may request password)', flush=True)
        for args in [('down',), ('type','can','bitrate',str(BITRATE),'loopback','off','listen-only','off','restart-ms',str(RESTART_MS)), ('up',)]:
            subprocess.run(prefix+[ip,'link','set',interface,*args], check=True)
    if not configured(inspect()):
        raise RuntimeError(f'{interface} not ERROR-ACTIVE at 500 kbit/s / restart-ms 100')
    print(f'{interface} ready: 500000 bit/s, ERROR-ACTIVE, restart-ms 100', flush=True)
