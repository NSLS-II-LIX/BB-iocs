#!/opt/conda/bin/python3
import threading
import numpy as np
import re
import socket, time

from pcaspy import Driver, SimpleServer
from Adafruit_BBIO import GPIO as gpio
from Adafruit_BBIO import PWM as pwm

prefix = 'XF:16IDC-OP'

pvdb = {
    '{CRL:1}sts':   {'type': 'short'}, 
    '{CRL:1}config':   {'type': 'string', 'value': '1 x 0.5mm' }, 
    '{CRL:2}sts':   {'type': 'short'}, 
    '{CRL:2}config':   {'type': 'string', 'value': '1 x 0.5mm' }, 
    '{CRL:3}sts':   {'type': 'short'}, 
    '{CRL:3}config':   {'type': 'string', 'value': '2 x 0.5mm' }, 
    '{CRL:4}sts':   {'type': 'short'}, 
    '{CRL:4}config':   {'type': 'string', 'value': '1 x 0.1mm' }, 
    '{CRL:5}sts':   {'type': 'short'}, 
    '{CRL:5}config':   {'type': 'string', 'value': '2 x 0.1mm' }, 
    '{CRL:6}sts':   {'type': 'short'}, 
    '{CRL:6}config':   {'type': 'string', 'value': '4 x 0.1mm' }, 
    '{CRL:7}sts':   {'type': 'short'}, 
    '{CRL:7}config':   {'type': 'string', 'value': '8 x 0.1mm' }, 
    '{CRL:8}sts':   {'type': 'short'}, 
    '{CRL:8}config':   {'type': 'string', 'value': '16 x 0.1mm' }, 
    '{CRL:9}sts':   {'type': 'short'},
    '{CRL:9}config':   {'type': 'string', 'value': '18 x 0.1mm' }, 
    '{CRL}busy':  {'type': 'short'}
}

# up_setting and downsetting should be a list of [pwm, time] pairs
lens_holders = {
    '1': {'sts': 'P8_42', 'cmd': 'P8_7' , 'dir': 'P9_16', 'up_setting': [[0.8, 0.04]], 'down_setting': [[0.3, 0.1]]},
    '2': {'sts': 'P8_40', 'cmd': 'P8_9' , 'dir': 'P9_18', 'up_setting': [[0.8, 0.04]], 'down_setting': [[0.3, 0.1]]},
    '3': {'sts': 'P8_30', 'cmd': 'P8_11', 'dir': 'P9_22', 'up_setting': [[0.8, 0.04]], 'down_setting': [[0.3, 0.1]]},
    '4': {'sts': 'P8_28', 'cmd': 'P8_13', 'dir': 'P9_24', 'up_setting': [[0.8, 0.04]], 'down_setting': [[0.3, 0.1]]},
    '5': {'sts': 'P8_26', 'cmd': 'P8_15', 'dir': 'P9_26', 'up_setting': [[0.8, 0.04]], 'down_setting': [[0.3, 0.1]]},
    '6': {'sts': 'P8_18', 'cmd': 'P8_17', 'dir': 'P9_28', 'up_setting': [[0.8, 0.04]], 'down_setting': [[0.3, 0.1]]},
    '7': {'sts': 'P8_16', 'cmd': 'P8_19', 'dir': 'P9_30', 'up_setting': [[0.9, 0.04]], 'down_setting': [[0.3, 0.1]]},
    '8': {'sts': 'P8_14', 'cmd': 'P8_27', 'dir': 'P9_42', 'up_setting': [[0.9, 0.07]], 'down_setting': [[0.3, 0.1]]},
    '9': {'sts': 'P8_12', 'cmd': 'P8_29', 'dir': 'P8_45', 'up_setting': [[0.9, 0.1]], 'down_setting': [[0.3, 0.1]]}
}  


pin_PWM = 'P9_14'
pin_ENABLE = 'P9_12'

# the state of each lens group is indicated by a limit switch, closed when the lens holder is down
# lens holder up correspond to sts_hi
sts_up = 1
sts_dn = 0
# value on the dir pin in order for the lend holder to go up/down
dir_up = 0
dir_dn = 1

class myDriver(Driver):
    def __init__(self):
        #super().__init__()   # python3
        super(self.__class__, self).__init__()  # python2.7
        self.lock = threading.Lock()
        self.busy = 0
        # configure BBG pins
        gpio.setup(pin_ENABLE, gpio.OUT)
        gpio.output(pin_ENABLE, gpio.LOW)
        for i in lens_holders:
            gpio.setup(lens_holders[i]['sts'], gpio.IN, pull_up_down=gpio.PUD_UP)
            gpio.setup(lens_holders[i]['cmd'], gpio.OUT)
            gpio.setup(lens_holders[i]['dir'], gpio.OUT)            
            self.read("{CRL:%s}sts" % i)

    def move_crl(self, holder, state):
        self.lock.acquire()

        if state==sts_dn:
            settings = holder['down_setting']
            gpio.output(holder['dir'], dir_dn)
        elif state==sts_up:
            settings = holder['up_setting']
            gpio.output(holder['dir'], dir_up)
        else:
            print("invalid state requested: %d on CRL#%d" % (state,holder))         

        gpio.output(holder['cmd'], gpio.HIGH)
        print("enabling %s" % holder['cmd'])
        for s in settings:
            duty_cycle = 100*s[0]
            duration = s[1]
            #print('turning on PWM and %s for %.3fs' % (holder['cmd'],duration))
            pwm.start(pin_PWM, duty_cycle, 1000, 0)
            gpio.output(pin_ENABLE, gpio.HIGH)
            print("setting PWM at %d %% for %.2f s" % (duty_cycle, duration))
            time.sleep(duration)
            gpio.output(pin_ENABLE, gpio.LOW)

        gpio.output(holder['cmd'], gpio.LOW)
        pwm.stop(pin_PWM)        
        print('done.')
        
        self.lock.release()
        self.busy -= 1


    def read(self, reason):
        #print(reason)
        if re.compile("\{CRL:+[1-9]+\}sts").match(reason):
            print("reading state for #%s" % reason[5])
            print(lens_holders[reason[5]]['sts'])
            value = gpio.input(lens_holders[reason[5]]['sts'])
        elif reason=='{CRL}busy':
            print("%d requests being processed." % self.busy)
            value = self.busy
        else:
            value = self.getParam(reason)
            #print(value)
        return value            

    def write(self, reason, value):
        # take proper actions
        if re.compile("\{CRL:+[1-9]+\}sts").match(reason):
            print("writing state for #%s to %d" % (reason[5],value))
            if value!=0:
                value = 1
            self.setParam(reason, value)
            # queue the requested operation, if the state of the solenoid is expected to be changed
            #if value!= self.read(reason):
            if True:   # testing only
                self.busy += 1
                th = threading.Thread(target=self.move_crl, args=(lens_holders[reason[5]], value, ) )
                th.start()
        else:
            return False
        
        return True

if __name__ == '__main__':
    server = SimpleServer()
    server.createPV(prefix, pvdb)
    driver = myDriver()

    # process CA transactions
    while True:
        server.process(0.1)
  
