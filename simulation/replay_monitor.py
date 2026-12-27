#!/usr/bin/env python3
"""Offline replay of a CAN frame CSV; never initializes CAN or controls hardware."""
import argparse, csv
from collections import Counter
from common.can_protocol import pack_frame
from node1.communication.live_monitor import Receiver

def replay(path):
    receiver=Receiver(); counts=Counter(); last_time=None; starts=stops=0; last_target=None
    with open(path,newline='') as f:
        for entry in csv.DictReader(f):
            if entry['direction']!='RX': continue
            t=float(entry['elapsed_s']); last_time=t
            row=receiver.feed(pack_frame(int(entry['can_id'],16),bytes.fromhex(entry['payload_hex'])),t)
            if row is not None:
                counts[row['speed_quality']]+=1
                target=row['active_target_rpm']
                if last_target is not None:
                    if target and not last_target: starts+=1
                    if not target and last_target: stops+=1
                last_target=target
    print('Complete groups:',sum(counts.values()),'Sequence gaps:',receiver.groups.gaps,'Bad frames:',receiver.bad)
    print('Speed display quality:',dict(counts),'Starts:',starts,'Stops:',stops)
    return receiver,last_time

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__); parser.add_argument('frames_csv'); replay(parser.parse_args().frames_csv)
