import threading
import re
import socket, time, os

from pcaspy import Driver, SimpleServer
from Adafruit_BBIO import GPIO as gpio
from Adafruit_BBIO import PWM as pwm

pin_PWM = {'1' : 'P9_14', '2' : 'P9_22'}
pin_DIR = {'1' : 'P8_15', '2' : 'P8_17'}
pin_BRAKE = {'1' : 'P8_12', '2' : 'P8_16'}
pin_FAULT = {'1' : 'P8_10', '2' : 'P8_14'}

#initial_duration = {'1' : 10, '2' : 10}   # duration of the pulse to switch the solenoid state, in milliseond

shutter_states = ['closed', 'open']
GPIO_level = [gpio.HIGH, gpio.LOW]

# AO: analog output to drive a piezo amplifier, only config_duty_cycle['open'] is useful
# blade: bistable solenoid
config_type = {'1' : 'AO', 
               '2' : 'blade'}

config_duty_cycle = {'1' : {'open': 95, 'closed': 55},
                     '2' : {'open': 20, 'closed': 15}}

config_duration = {'1' : {'open': 0.001, 'closed': 0.001}, 
                  '2' : {'open': 0.001, 'closed': 0.002 }}

hold_duty_cycle = 25
hold_duration = 0.005

# only 1000Hz seems to work
freq = 20000
freq_ao = 1000000

prefix = 'XF:16IDB-BI'

pvdb = {
    '{shutter:1}sts': {'type' : 'enum',    'enums' :  shutter_states },
    '{shutter:2}sts': {'type' : 'enum',    'enums' :  shutter_states },
    '{shutter}busy': {'type': 'short', 'scan': 0.5 },
}



class myDriver(Driver):
    def __init__(self):
        super(self.__class__, self).__init__() 
        self.lock = threading.Lock()
        self.busy = False
        for b in ['1', '2']:
            print(pin_DIR[b], pin_PWM[b])
            gpio.setup(pin_DIR[b], gpio.OUT)
            gpio.output(pin_DIR[b], GPIO_level[0])
            gpio.setup(pin_FAULT[b], gpio.IN)
            gpio.setup(pin_BRAKE[b], gpio.OUT)
            gpio.output(pin_BRAKE[b], GPIO_level[0])
            pwm.start(pin_PWM[b], 0, freq, 0)
            pwm.stop(pin_PWM[b])

    def rest(self):
        os.system('/epics/iocs/shutter/setup-pins.sh')       

    def move_shutter(self, blade, state):
        self.lock.acquire()
        self.busy = True

        #duration = self.getParam('{shutter:%s}duration' % blade)
        #duty_cycle = self.getParam('{shutter:%s}duty_cycle' % blade)

        if config_type[blade]=='blade':
            print("bistable solenoid ...")
            duration = config_duration[blade][shutter_states[state]]
            duty_cycle = config_duty_cycle[blade][shutter_states[state]]

            gpio.output(pin_DIR[blade], GPIO_level[state])
            print("moving shutter %s to state %s" % (blade, shutter_states[state]) )
            pwm.start(pin_PWM[blade], duty_cycle, freq, 0)
            print("setting PWM at %d %% for %f ms" % (duty_cycle, duration))
            time.sleep(duration)
            pwm.start(pin_PWM[blade], hold_duty_cycle, freq, 0)
            time.sleep(hold_duration)
            pwm.start(pin_PWM[blade], 0, freq, 0)
            pwm.stop(pin_PWM[blade]) 
        elif config_type[blade]=='AO':
            print("analog output ...")
            if state=='open' or state==1:
                #print("open")
                duty_cycle = config_duty_cycle[blade][shutter_states[state]]
                #gpio.output(pin_DIR[blade], GPIO_level[state])
                while True:
                    try:
                        pwm.start(pin_PWM[blade], duty_cycle, freq_ao, 0)
                    except RuntimeError:
                        # there have been frequent occurences of this error:
                        # Exception in thread Thread-2020:
                        #   Traceback (most recent call last):
                        #   File "/usr/lib/python2.7/threading.py", line 810, in __bootstrap_inner
                        #     self.run()
                        #   File "/usr/lib/python2.7/threading.py", line 763, in run
                        #     self.__target(*self.__args, **self.__kwargs)
                        #   File "shutter-CA.py", line 86, in move_shutter
                        #     pwm.start(pin_PWM[blade], duty_cycle, freq_ao, 0)
                        # RuntimeError: Problem with a sysfs file
                        print('unable to open AO shutter: ', blade)
                        self.reset()
                        time.sleep(1)
                        print('re-try ...')
                    else:
                        break
            else:
                #pwm.start(pin_PWM[blade], 0, freq, 0)
                pwm.stop(pin_PWM[blade]) 
        else:
            print('unknown shutter config type: %s' % config_type[blade])                

        fs = gpio.input(pin_FAULT[blade])       
        print('done. driver status is %d' % fs)
        
        self.busy = False
        self.lock.release()

    def read(self, reason):
        print(reason)
        if reason == '{shutter}busy':
            return self.busy
        return self.getParam(reason)

    def write(self, reason, value):
        if re.compile("\{shutter:+[1-2]+\}sts").match(reason):
            print("writing state for shutter #%s to %d" % (reason[9],value))
            if value!=0:
                value = 1
            # queue the requested operation, if the state of the solenoid is expected to be changed
            print(value, self.getParam(reason))
#            if value!= self.getParam(reason):
            if True:
                th = threading.Thread(target=self.move_shutter, args=(reason[9], value, ) )
                th.start()
            self.setParam(reason, value)
        #elif re.compile("\{shutter:+[1-2]+\}duration").match(reason):
        #    print("changing the solenoid on-duration for shutter #%s to %d" % (reason[9],value))
        #    self.setParam(reason, value)
        #elif re.compile("\{shutter:+[1-2]+\}duty_cycle").match(reason):
        #    print("changing the solenoid duty cycle for shutter #%s to %d" % (reason[9],value))
        #    self.setParam(reason, value)
        #elif re.compile("\{shutter:+[1-2]+\}brake").match(reason):
        #    if value!=0:
        #        value=1
        #    print("changing the solenoid #%s brake config to %d" % (reason[9],value))
        #    gpio.output(pin_BRAKE[reason[9]], GPIO_level[value])
        #    self.setParam(reason, value)
        else:
            print("not responding to: ", reason, value)
            return False
        
        return True
        
if __name__ == '__main__':
    server = SimpleServer()
    server.createPV(prefix, pvdb)
    driver = myDriver()

    # process CA transactions
    while True:
        server.process(0.1)
