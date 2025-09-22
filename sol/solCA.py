#!/opt/conda/bin/python3
#
# CA for the control unit for solution scattering
# This handles the communications to the syringe pump and various solenoid valves
# This does NOT handle the motion of any motors in the colution scattering setup
#
# merged with HPLC related stuff since two seprate IOCs seem to cause problems
# something to do with the TCP port used by CA

import threading
import numpy as np
import time
import Adafruit_BBIO.GPIO as GPIO
from Adafruit_BBIO import PWM as pwm

from pcaspy import Driver, SimpleServer
import sol_devices as sd
import Tctrl

prefix = 'XF:16IDC-ES:Sol{ctrl}'

#pwm_GN2box = "P9_16"  # GN2 for RH control, d/c 60/20 # SC changed pin 14 to 16 on 4/14/20
#pwm_GN2dry = "P9_14"  # GN2 for cell drying, d/c 60/20 # SC changed pin 16 to 14 on 4/14/20
pwm_sel = "P8_19" #"P8_13"     # selection valve, d/c 60/20
pwm_water_pump = "P9_16" #"P8_19"  # water pump, d/c ??

def drive_pwm(pin, duty_cycle1, holdtime=0, duty_cycle2=0, freq=-1):
    """ duty_cycle: 0-100
        holdtime: in seconds
    """
    if duty_cycle1==0:
        pwm.stop(pin)
        return
    pwm.start(pin, duty_cycle1)
    if holdtime>0:
        time.sleep(holdtime)
        pwm.start(pin, duty_cycle2)
    if freq>0:
        pwm.set_frequency(pin, freq)

io_holder_down = "P9_12"    # in+, holder down
io_holder_aligned = "P9_18" # in+, holder aligned
io_drop_cnt1 = "P9_19"      # in+, drop counter 1
io_drop_cnt2 = "P9_23"      # in+, drop counter 2
#io_door_open = "P9_25"      # in+, door open
io_holder_present = "P9_27" # in+, holder present
#io_sampley_home = "P9_28"   # in+, sample_y home. NOTE: may have issue with this input

# swappped in1/in2, 2023May
io_hplc_in1 = "P9_30"          # in+, HPLC
io_hplc_in2 = "P9_29"          # in+, HPLC
io_hplc_out = "P9_41"          # 12 or 18 out, HPLC

# PV list
# valves: 0/1 (on/off for solenoid valves) 
# syringe piston position
# syringe piston target position
# syringe pump default speed
# syringe pump speed
# syringe pump status
# syringe pump reset
# interrupt syringe motion ("T" command for Versa")

# slow_move is needed only for speed lower than ~20ul/min, unlikely; not supported

pvdb = {
    "EMSolReady"     : {'type' : 'short', 'scan' : 0.5},    # this is the overall ready flag of the solution scattering box, needs to be updated by python code 
    "pp1c_halt"      : {'type' : 'short'},                  # this is a trigger only   
    "pp1c_reset"     : {'type' : 'short'},
    "pp1c_status"    : {'type' : 'short'},                  # 1 is busy, 0 is ready
    "pp1c_spd"       : {'prec' : 1, 'unit' : 'ul/min', 'value' : 1200},
    "pp1c_valve_pos" : {'type' : 'enum',    'enums':  ['sam', 'res'], 'value' : 0},
    "pp1c_piston_pos": {'prec' : 1, 'unit' : 'ul'},		# read only
    "sv_water"       : {'type' : 'enum',    'enums':  ['off', 'on'], 'value' : 0},
    "sv_sel"         : {'type' : 'enum',    'enums':  ['water', 'N2'], 'value' : 0},
    "sv_N2"	          : {'type' : 'enum',    'enums':  ['off', 'on'], 'value' : 0},
    "sv_solenoid"        : {'type' : 'enum',    'enums':  ['off', 'on'], 'value' : 0},
    "sv_drain1"	    : {'type' : 'enum',    'enums':  ['off', 'on'], 'value' : 0},
    "sv_drain2"      : {'type' : 'enum',    'enums':  ['off', 'on'], 'value' : 0},
    "sv_door_lower"  : {'type' : 'enum',    'enums':  ['close', 'open'], 'value' : 0},
    "sv_pcr_tubes"   : {'type' : 'enum',    'enums':  ['down', 'up'], 'value' : 0},
    "sv_N2_box"      : {'type' : 'short'},        # open the valve for the specified time, unit is 100ms 
    "vc_4port_valve" : {'type' : 'enum',    'type' : 'short'},      # read/write
    "ERROR"		    : {'type' : 'string', 'value' : ''},
    "busy"           : {'type' : 'short'},
    "pause"          : {'type' : 'short'},
    "ready"          : {'type' : 'short'}, 
    "SampleYHome"    : {'type' : 'short'},                  # home sensor on sample y, currently not working 
    "SampleAligned"  : {'type' : 'short'},                  # PCR tube holder aligned to needles 
    "HolderPresent"  : {'type' : 'short', 'scan' : 0.5},    # PCR tube holder present in the enclosure
    "DoorOpen"       : {'type' : 'short'},                  # sample door open
    "HolderDown"     : {'type' : 'short'},                  # PCR tube holder raised by the pneumatic actuator
    "HPLCin1"        : {'type' : 'short', 'scan' : 0.5},    # output to HPLC, scan is needed for camonitor?   
    "HPLCin2"        : {'type' : 'short', 'scan' : 0.5},    # input from HPLC
    "HPLCout"        : {'type' : 'short', 'scan' : 0.5},    # input from HPLC
    "HPLC_bypass"    : {'type' : 'short'},                  # input from HPLC
    #"sample_temp_SP" : {'type' : 'float'}              ,    # sample cell temperature set point, allow 5-50
    #"sample_temp"    : {'type' : 'float', 'scan' : 1.0},    # sample cell temperature
    #"sample_TCsts"  : {'type' : 'enum',     'enums': ['disabled', 'enabled'], 'value' : 0 },
    "water_pump_spd" : {'type' : 'float', 'value' : 0.5},   # fan power, 0-1
}


class myDriver(Driver):
    FTS_evlist = []
    FTS_IP = "10.16.2.194"
    def __init__(self):
        super().__init__()                     # python3
        #super(self.__class__, self).__init__()  # python2.7
        # syringe pump box
        #self.p1 = sd.versa6(sd.SOCK_SYRINGE_PUMP, 250)
        self.p1 = sd.C3000_pump(sd.SOCK_SYRINGE_PUMP, 250)
        self.vc = sd.VICI(sd.HT4PORT_SOCK)
        self.sc = sd.HTSC5_init()
        #self.tctrl = Tctrl.tctrl_FTC100D(sd.SOCK_TCTRL)
        #self.tctrl.enable(False)
        self.lock = threading.Lock()
        self.busy = 0

        #GPIO.setup(io_sampley_home, GPIO.IN, pull_up_down=GPIO.PUD_UP)    # in+, sample_y home
        GPIO.setup(io_drop_cnt1, GPIO.IN, pull_up_down=GPIO.PUD_UP)                                 # in, drop counter
        GPIO.setup(io_drop_cnt2, GPIO.IN, pull_up_down=GPIO.PUD_UP)                                 # in, drop counter
        GPIO.setup(io_holder_down, GPIO.IN, pull_up_down=GPIO.PUD_UP)     # in+, holder down, 0=yes
        GPIO.setup(io_holder_present, GPIO.IN, pull_up_down=GPIO.PUD_UP)  # in+, holder present, 0=yes
        GPIO.setup(io_holder_aligned, GPIO.IN, pull_up_down=GPIO.PUD_UP)  # in+, holder aligned, 1=yes
        #GPIO.setup(io_door_open, GPIO.IN, pull_up_down=GPIO.PUD_UP)       # in+, door open, 0=yes

        GPIO.setup(io_hplc_out, GPIO.OUT)                                    # 12 or 18 out, HPLC
        GPIO.setup(io_hplc_in1, GPIO.IN, pull_up_down=GPIO.PUD_UP)           # in+, HPLC
        GPIO.setup(io_hplc_in2, GPIO.IN, pull_up_down=GPIO.PUD_UP)           # in+, HPLC

        self.hplc_in1_status = 0
        GPIO.add_event_detect(io_hplc_in1, GPIO.FALLING, callback=self.update_hplc_in1, bouncetime=10)

    def update_hplc_in1(self, pin=None):
        print(f"{time.asctime()}: update_hplc_in1() called, pin={pin}")
        if pin==io_hplc_in1:
            print("set hplc_in1 status to 1 ...")
            self.hplc_in1_status = 1
            threading.Timer(5, self.update_hplc_in1, args=[None]).start()
        else:
            print("reset hplc_in1 status to 0 ...")
            self.hplc_in1_status = 0

    def execute(self, action, *arg):
        print("executing %s(%s)" % (action,arg))
        self.busy += 1
        self.lock.acquire()
        action(*arg)
        self.lock.release()
        self.busy -= 1
        print("Done.")

    def read(self, reason):
        if reason == 'busy':
            print('# of requests being processed: %d' % self.busy)
            return self.busy
        elif reason == 'HPLCin1':
            return self.hplc_in1_status
            # open contact results in logic high, but we want this to be 0
        elif reason == 'HPLCin2':
            return 1-GPIO.input(io_hplc_in2)
        elif reason == 'SampleAligned':
            return GPIO.input(io_holder_aligned)
        elif reason == 'HolderPresent':
            return GPIO.input(io_holder_present)
        elif reason == 'HolderDown':
            return 1-GPIO.input(io_holder_down)
        #elif reason == 'DoorOpen':
        #    return 1-GPIO.input(io_door_open)
        #elif reason == 'SampleYHome':
        #return 1-GPIO.input(io_sampley_home)
        print("read request: %s" % reason)
        if self.busy>0:
            print("devices busy.")
            return -1

        # everything below requires serial communication
        self.lock.acquire()
        if reason == 'pp1c_status':
            value = self.p1.status()
            print("status checked")
        elif reason == 'pp1c_piston_pos':
            value = self.p1.get_pos()
        elif reason == 'pp1c_valve_pos':
            value = self.p1.get_valve()
            if value==sd.PUMP_VALVE_SAMPLE:
                value=0
            elif value==sd.PUMP_VALVE_TANK:
                value=1
            else:
                self.setParam("ERROR", f"invalid pump valve position: {value}" )
        elif reason == 'pp1c_spd':
            value = self.p1.get_speed()
        #elif reason == 'sample_temp':
        #    value = self.tctrl.getT()  ##### READ TEMPERATURE
        #elif reason == 'sample_TCsts':
        #    value = self.tctrl.get_enable_status()
        else:
            value = self.getParam(reason)
        self.lock.release()

        return value


    def write(self, reason, value):
        status = True
        busy_debug = []
        busy_debug.append(reason)
        print("check",busy_debug)
        # take proper actions
        print(reason,value)

        if reason=='ready' or reason=="pause":
            self.setParam(reason, value)
            print(reason, value)
            return status

        if reason == 'EMSolReady':
            self.setParam(reason, value)
            return status

        if reason == 'HPLCout':
            if value==0:
                GPIO.output(io_hplc_out, GPIO.LOW)
            else:
                value = 1
                GPIO.output(io_hplc_out, GPIO.HIGH)
            self.setParam(reason, value)
            return status
        elif reason=='HPLC_bypass':
            if value!=1 and value!=2 :
                value = 0
            self.setParam(reason, value)
            return status

        self.busy += 1
        self.lock.acquire()
        if reason == 'pp1c_spd':
            value = np.min([self.p1.max_spd, value])
            print("setting pump speed to %.1f uL/min" % value)
            self.p1.set_speed(value)
            print(self.busy)
        elif reason == 'pp1c_halt' and value == 1:
            self.p1.halt()
            value = 0
        elif reason == 'pp1c_reset' and value == 1:
            self.p1.reset()
            value = 0
        elif reason == 'pp1c_valve_pos':
            if value!=0 and value!=1:
                self.setParam("ERROR", "invalid pump valve position: %d"%value )
                status = False
            else:
                if value==0: # sample
                    self.p1.set_valve(sd.PUMP_VALVE_SAMPLE)
                else:  # reservoir
                    self.p1.set_valve(sd.PUMP_VALVE_TANK)
        elif reason == 'pp1c_piston_pos':
            value = np.max([0., value])
            value = np.min([value, self.p1.max_vol])  
            for n in range(5):
                try:
                    cur = self.p1.get_pos()
                except:
                    print("failed connection")
            cur = self.p1.get_pos()
            if np.fabs(cur-value)>0.1:
                self.p1.mvA(value)
            else:
                value = cur
            print(self.busy)
        #elif reason == "sample_temp_SP":
        #    if value<=0:
        #        self.tctrl.enable(False)
        #    else:
        #        if value>50:
        #            value = 50
        #        elif value<5:
        #            value = 5
        #        self.tctrl.setT(value)
        #        self.tctrl.enable(True)
        elif reason == 'water_pump_spd':
            if value>1:
                value = 1
            elif value<0:
                value = 0
            state = self.getParam("sv_water")
            if state>0:
                drive_pwm(pwm_water_pump, value*100)
        elif reason == 'sv_water':
            dc = self.getParam("water_pump_spd")*100
            if value != 0:
                value = 1
                drive_pwm(pwm_water_pump, dc)
            else: 
                drive_pwm(pwm_water_pump, 0)
        elif reason == 'sv_sel':
            # 0: water, 1: N2
            if value != 0:
                value = 1
                drive_pwm(pwm_sel, 90, 0.2, 50)  
                # some issue with keeping the valve open, flaky driver connection 
            else: 
                drive_pwm(pwm_sel, 0)
        elif reason == 'sv_N2':
            if value != 0:
                value = 1
            #    drive_pwm(pwm_GN2dry, 80, 0.2, 20)
            #else: 
            #    drive_pwm(pwm_GN2dry, 0)
            self.sc.set(sd.SC5_N2, value)
        #elif reason == 'sv_N2_box':
        #    if value != 0:
        #        value = 1
        #        drive_pwm(pwm_GN2box, 80, 0.2, 20)
        #    else: 
        #        drive_pwm(pwm_GN2box, 0)
        #elif reason == 'sv_fan':
        #    if value != 0:
        #        value = 1
        #    self.sc.set(sd.SC5_Fan, value)
        elif reason == 'sv_drain1':
            if value != 0:
                value = 1
            self.sc.set(sd.SC5_Drain1, value)
        elif reason == 'sv_drain2':
            if value != 0:
                value = 1
            self.sc.set(sd.SC5_Drain2, value)
        elif reason == "sv_solenoid":
            if value != 0:
                value = 1
            self.sc.set(sd.SC5_solenoid, value)
        #elif reason == 'sv_door_lower':
        #    if value != 0:
        #        value = 1
        #    self.sc.set(sd.SC5_Dr_PCR, value)
        elif reason == 'sv_pcr_tubes':
            if value != 0:
                value = 1
            self.sc.set(sd.SC5_PCR_UP, value)
        #elif reason == 'fan_power':
        #    if value > 1:
        #        value = 1
        #    elif value<0:
        #        value = 0
        #    hold_level = int(256*value)
        #    if value<0.1:  # turn off the fan if the requested value is <0.1
        #        self.sc.set(sd.SC5_Fan, 0)
        #    else:                
        #        self.sc.set_param(sd.SC5_Fan, hold_level, 250, hold_level)                
        #        self.sc.set(sd.SC5_Fan, 1)
        elif reason == 'vc_4port_valve':
            if value != 0:
                value = 1
            self.vc.set(value)
        else:
            status = False
        self.busy -= 1
        self.lock.release()

        # store the values
        if status:
            print(f"This is stored values")
            self.setParam(reason, value)
        return status

if __name__ == '__main__':
    server = SimpleServer()
    server.createPV(prefix, pvdb)
    #server.createPV(prefix_FTS, pvdb_FTS)
    driver = myDriver()

    # process CA transactions
    while True:
        server.process(0.1)


