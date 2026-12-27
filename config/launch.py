"""Reject noncommissioned hardware before opening a socket or importing GPIO."""
import argparse
import sys

def home_only():
    p=argparse.ArgumentParser(add_help=False,allow_abbrev=False)
    p.add_argument('--hardware-profile',choices=('home','university'),default='home')
    args,remaining=p.parse_known_args()
    if args.hardware_profile!='home':
        p.error('University profile is not commissioned. See config/university.json; no hardware started.')
    sys.argv[1:]=remaining
