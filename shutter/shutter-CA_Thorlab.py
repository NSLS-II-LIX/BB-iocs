#
# revised 2021 Nov 05, adedd function to timestamp trigger pulses; cleaned up old solenoid stuff
# revised 2024 Jan 16, added delay before opening shutter
#

import threading
import re
import pickle,copy
import socket, time, os
import numpy as np

from pcaspy import Driver, SimpleServer
from Adafruit_BBIO import GPIO as gpio
from Adafruit_BBIO import PWM as pwm
import serial

pin_trigger = "P9_27"

shutter_states = ['closed', 'open']
prefix = 'XF:16IDB-BI'
queue_len = 8192

pvdb = {
    '{shutter:1}sts': {'type' : 'enum',    'enums' :  shutter_states },
    '{shutter}busy': {'type': 'short', 'scan': 0.5 },
    '{shutter}delay': {'type': 'float', 'value': 0, 'unit': 'sec'},
    '{trigger}Acquire': {'type': 'enum', 'enums': ['stop', 'start'] },
    '{trigger}timestamps': {'counts': queue_len},
}

prefix1 = 'XF:16IDC-ES:'
EMconfigs = ['solution', 'multi', 'scanning', 'muscle', 'unknown', 'invac']
pvdb1 = {
        'EMready': {'type': 'short', 'scan': 0.5},
        'EMconfig': {'type': 'enum', 'enums': EMconfigs},
}

### trigger
# update the queue if Acquire is set to start, also clears the queue
# set the timestamps PV when acquire is set to stop

class myDriver(Driver):
    def __init__(self):
        super(self.__class__, self).__init__()
        self.lock = threading.Lock()
        self.ts_lock = threading.Lock()
        self.ts_list = []
        self.busy = False
        self.acquiring_ts = False

        # set up in udev
        ## debian@xf16idc-bb-shutter:~$ cat /etc/udev/rules.d/99-usb-serial.rules
        ## SUBSYSTEM=="tty", ATTRS{idVendor}=="1313", ATTRS{idProduct}=="1004", SYMLINK+="thorlab"
        # then run
        ##  sudo udevadm control --reload
        ##  sudo udevadm trigger
        self.ser = serial.Serial("/dev/thorlab", 115200, timeout=0.2)

        gpio.setup(pin_trigger, gpio.IN)
        threading.Thread(target=self.watch_for_triggers, args=()).start()

    def watch_for_triggers(self):
        while True:
            print("waiting for trigger ...")
            gpio.wait_for_edge(pin_trigger, gpio.RISING)
            ts = time.time()
            print("triggered at ", ts)
            self.ts_lock.acquire()
            if self.acquiring_ts:
                self.ts_list.append(ts)
            self.ts_lock.release()

    def move_shutter(self, blade, state):
        self.lock.acquire()
        self.busy = True

        dt = self.getParam('{shutter}delay')
        # only accept blade = '1'
        # state should be either 0 or 1
        if blade!='1':
            print("invalid blade #%c, will move #1 instead" % blade)
        if state>0:
            msg = "xvoltage=75\r"
            if dt>1e-3:
                print(f"delay for {dt:.4f} sec before opening the shutter ...")
                time.sleep(dt)
        else:
            msg = "xvoltage=0\r"
        self.ser.write(msg.encode())
        time.sleep(0.1)
        print(self.ser.readall().decode().replace("\r", "\n"))

        self.busy = False
        self.lock.release()

    def read(self, reason):
        #print(reason)
        if reason == '{shutter}busy':
            if self.busy:
                time.sleep(0.5)
            return self.busy
        return self.getParam(reason)

    def write(self, reason, value):
        if reason in ['EMready','{shutter}delay'] or reason=='EMconfig' and value<len(EMconfigs):
            self.setParam(reason, value)
            self.updatePVs()
        elif re.compile("\{shutter:+[1-2]+\}sts").match(reason):
            print("writing state for shutter #%s to %d" % (reason[9],value))
            if value!=0:
                value = 1
            # queue the requested operation, if the state of the shutter
            print(value, self.getParam(reason))
#            if value!= self.getParam(reason):
            if True:
                th = threading.Thread(target=self.move_shutter, args=(reason[9], value, ) )
                th.start()
            self.setParam(reason, value)
        elif reason=='{trigger}Acquire':
            self.ts_lock.acquire()
            if value:
                self.acquiring_ts = True
                self.ts_list = []
            else:
                self.acquiring_ts = False
                if len(self.ts_list)>queue_len:
                    self.ts_list = self.ts_list[:queue_len]
                self.setParam("{trigger}timestamps", np.asarray(self.ts_list).flatten())
            self.ts_lock.release()
            self.setParam(reason, value)
            self.updatePVs()
        else:
            print("not responding to: ", reason, value)
            return False

        return True

if __name__ == '__main__':
    server = SimpleServer()
    server.createPV(prefix, pvdb)
    server.createPV(prefix1, pvdb1)
    driver = myDriver()

    # process CA transactions
    while True:
        server.process(0.5)
