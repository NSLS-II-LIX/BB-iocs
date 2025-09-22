#!/bin/bash
#stdbuf -oL python server.py > CRL.log 2>&1 &
export EPICS_CA_AUTO_ADDR_LIST=NO
export EPICS_CA_ADDR_LIST=10.16.0.255
./setup-pins.sh
python CRL-CA-v1.py
