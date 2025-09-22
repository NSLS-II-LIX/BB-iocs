#!/opt/conda/bin/python3
# this is needed to print without newline

import socket, time
import numpy as np
from threading import Timer

class Serial_device:
    def __init__(self, sock_addr):
        self.delay = 0.05
        self.sock = socket.create_connection(sock_addr)
        self.sock.settimeout(5)

    def comm(self, cmd, get_ret=True):
        print(cmd)
        self.sock.send(cmd.encode())
        if get_ret:
            time.sleep(self.delay)
            try:
                ret = self.sock.recv(256)
            except:
                print("comm timeout occured ...\n")
                return ""
            else:
                print(ret)
                ret = ret.decode('utf8','ignore')
                return ret

    def set_delay(self, t):
        self.delay = t


# this defines the SC5 solenoid driver
class SC5(Serial_device):
    def __init__(self, sock_addr):
        #super().__init__(sock_addr) 
        Serial_device.__init__(self, sock_addr)  # python2.7

    def set_param(self, ch, peak_level=256, peak_duration=250, hold_level=64):
        """ peak_level/hold_level: 0-256
            peak_duration: 0-65536 ms
        """
        self.comm("P%d,%d,%d,%d\r" % (ch,peak_level,peak_duration,hold_level))
        # write parameters to the flash memory
        print(self.comm("W\r"))

    def read(self, ch):
        ret = self.comm("Q\r")
        if ch<0 or ch>4:
            print("invalid channel number: %d (must be between 0 and 4)" % ch)
            print("SC5 state = %s" % ret)
            return
        print(ret)
        self.state = np.asarray(ret.strip("Q\r").split(","), np.int)
        return self.state[ch]

    def set(self, ch, st):
        if ch<0 or ch>4:
            print("invalid channel number: %d (must be between 0 and 4)" % ch)
            return
        if st!=0:
            st=1
        self.comm("S%d,%d\r" % (ch,st))
        time.sleep(0.2)

    # this turns on a channel for t_on then turn it off
    def set_timed_on(self, ch, t_on):
        self.set(ch, 1)
        Timer(t_on, self.set, (ch, 0)).start()
        print("Timer set for %.2f sec to close sv." % t_on)

# this defines a syringe pump
class C3000_pump(Serial_device):
    """ for TriContinent C3000 series pump
        command set appear to be the same as Versa
        3-port 120deg valve
    """
    max_pos = 3000    # number of steps/increments for the full range
    init_char = "Z"   # this sets the left port as input; use "Y" if the right port is preferred

    def __init__(self, sock_addr, vol=250, max_motor_spd=3000, min_motor_spd=60):
        super().__init__(sock_addr)
        self.max_vol = vol                      # syringe volume in ul
        self.cv_factor = self.max_pos/vol
        # motor speed is in steps/sec
        # pump speed is in uL/min
        self.max_motor_spd = max_motor_spd
        self.min_motor_spd = min_motor_spd
        self.max_spd = np.max([6000, max_motor_spd*60./self.cv_factor])
        self.min_spd = min_motor_spd*60./self.cv_factor
        self.default_spd = 3000
        self.set_speed(self.default_spd)
        self.debug = False

    def wait(self):
        ret0 = ''
        while True:
            ret = self.comm("/1\r")[:3]
            if ret0!=ret:
                ret0 = ret[:]
                print(f"checking pump ... : status= {ret} - {ret0} \r", end="")
            if ret=="/0`":
                break
            time.sleep(0.5)
        print("\n")

    def status(self):
        ret = self.comm("/1\r")
        if ret[:3]=="/0`":
            return 0    # ready
        else:
            return 1    # busy

    def halt(self):
        print(self.comm("/1T\r"))
        self.wait()

    def reset(self):
        print(self.comm(f"/1{self.init_char}R\r"))
        self.wait()

    # position in ul
    def get_pos(self):
        try:
            ret = self.comm("/1?\r")                  # return looks like this: '/0`2880 \x03\r\n'
        except:
            print("get_pos timeout")
            return ""
        else:
            ret = float(ret[3:-3])/self.cv_factor
            print("got position")
            return ret

    def mvA(self, vol):
        print("mvA initiated")
        _pos = vol*self.cv_factor
        if _pos<0 or _pos>self.max_pos: # out of range
            print("pump out of range. better check.")
            exit
        print(f"moving pump to {int(_pos):d} (steps) / {vol:.1f} (uL)\n")
        self.comm(f"/1A{int(_pos):d}R\r")
        self.comm("/1\r")

    def umvA(self, vol):
        self.mvA(vol)
        self.wait()

    def mvR(self, dv):
        print("mvR initiated")
        self.wait() # just in case the pump is busy
        # get current position first
        vol0 = self.get_pos()
        _pos0 = vol0*self.cv_factor
        print(f"current pump position is {int(_pos0):d} (steps) / {vol0:.1f} (uL)")
        # calculate new position (ul)
        _dp = dv*self.cv_factor
        print(f"pump_mvR: {int(_dp):d} (steps) / {dv:.1f} (uL)\n")
        self.mvA(vol0+dv)

    def umvR(self, dv):
        self.mvR(dv)
        self.wait()

    def get_motor_speed(self):
        ret = self.comm("/1?2\r")  # return looks like this: '/0`5000 \x03\r\n'
        return float(ret[3:-3])

    def set_motor_speed(self, motor_spd, retry=6):
        while (retry>0):
            print('in set_motor_speed')
            ret = self.comm(f"/1V{motor_spd:d}R\r")
            self.wait()
            av = self.get_motor_speed()
            if np.fabs(av-motor_spd)<0.05*motor_spd: 
                print("successfully set pump speed ...")
                return av
            print(f"pump_set_speed failed. requested: {motor_spd:.1f}, actual: {av:.1f}")
            print("retry ...");
            time.sleep(0.5)
            retry -= 1
        print("failed to set pump speed, giving up ...")
        return av

    def get_speed(self):
        return self.get_motor_speed()*60/self.cv_factor

    def set_speed(self, vel):
        motor_spd = int(vel*self.cv_factor/60)
        if motor_spd>self.max_motor_spd or motor_spd<self.min_motor_spd:
            print(f"pump speed must in the range of {self.min_spd:.1f}-{self.max_spd:.1f} ul/min\n")
            return
        av = self.set_motor_speed(motor_spd)
        print(f"pump speed (uL/min): requested: {vel:.1f}, actual: {av*60/self.cv_factor:.1f}")

    def prime(self, rep=3):
        # home pump first, max speed?
        # switch valve to input, run pump to max volume
        # switch valve to output, rum pump to 0 volume
        # repreat {rep} times
        ret = self.comm(f"/1{self.init_char}V{self.max_motor_spd:d}gIA{self.max_pos:d}OA0G{rep}R\r")
        self.wait()

    def get_valve(self):
        ret = self.comm("/1?6\r").upper() # return looks like this: '/0`3 \x03\r\n'
        return str(ret[3:4])

    def set_valve(self, vv, retry=6):
        """ input/output are preset at the time of initialization/reset
            use the port on the right as input due to the location of the water reservoir
            accepted commands are I (input), O (output), and B (bypass)
        """
        if not vv in ['I', 'O', 'B']:
            print(f"invalid valve position: {vv}")
            return

        while retry>0:
            self.comm(f"/1{vv}R\r")
            self.wait()
            sv = self.get_valve()
            if sv==vv: return
            print(f"error setting selection valve. requested pos {vv}, actual pos {sv}\n")
            ret = self.comm("/1$\r")
            print(f"valve stall query returns: {ret}\n")
            time.sleep(0.5)
            print("retry ...")
            retry -= 1

        print("failed to set valve position, giving up ...")
        return


# VICI valve
class VICI(Serial_device):
    def __init__(self, sock_addr):
        super().__init__(sock_addr)

    def set(self, pos):
        if pos!=0: pos=1
        print("moving VICI valve: ")
        # communication problem to get back position, set blindly for now
        self.comm("GO%c\r" % chr(ord("A")+pos), get_ret=False)
        print(self.comm("CP\r"))
#    while True: 
#      self.comm("GO%c\r" % chr(ord("A")+pos), get_ret=False)
#      if self.get()==pos: break
#      print("unsuccessful attempt to move VICI valve")
#      time.sleep(1)
#      print("re-try ...")

    def get(self):
        print("getting 4 port value")
        ret = self.comm("CP\r") # return looks like this: 'Position is B\r'
        return ord(ret[-2])-ord("A")


SOL_MOXA = "xf16idc-tsvr-sol"
# Ports: 1=T-ctrl, 2=solenoid , 3=4-port valve, 4=syringe pump
SOCK_TCTRL = (SOL_MOXA, 4001)

# port #3 on Moxa
# baud rate 9600, 8N1, no flow control
HT4PORT_SOCK=(SOL_MOXA, 4003)
# position A (0):
# position B (1):

# port #2 on Moxa
# baud rate 19200
HT_SC5_SOCK=(SOL_MOXA, 4002)
# values as of end of 2022
#SC5_Fan = 2      # fan
#SC5_Dr_PCR = 0   # PCR tube door
#SC5_PCR_UP = 1	 # PCR tubes up
#SC5_Drain1 = 3	 # drain 1 for PCR tubes, upstream row
#SC5_Drain2 = 4	 # drain 2 for PCR tubes, downstream row
# values for the new combined sample handler, 2023
SC5_N2 = 2        # N2 for drying flow cells
SC5_solenoid = 4  # PCR tube door
SC5_PCR_UP = 1    # PCR tubes up
SC5_Drain1 = 3    # drain 1 for PCR tubes, upstream row
SC5_Drain2 = 0    # drain 2 for PCR tubes, downstream row


# port #4 on Moxa
# baud rate 9600
SOCK_SYRINGE_PUMP=(SOL_MOXA, 4004)
# 3-port valve, valid positions are I,O,B
PUMP_VALVE_SAMPLE='O'
PUMP_VALVE_TANK='I'

# set the PWM duty cycles
def HTSC5_init():
    sc5 = SC5(HT_SC5_SOCK)
    # default solenoid parameters are 256,250,64
    # the parameters are peak_level, peak_duration; hold_level
    # set the other drivers to default settings
    print("setting other drivers to default parameters:")
    sc5.set_param(SC5_Drain1, 256, 250, 64)
    sc5.set_param(SC5_Drain2, 256, 250, 64)
    sc5.set_param(SC5_PCR_UP, 256, 250, 64)
    #sc5.set_param(SC5_Dr_PCR, 256, 250, 64)
    #sc5.set_param(SC5_Fan, 128, 250, 128)
    sc5.set_param(SC5_N2, 256, 250, 64)
    sc5.set_param(SC5_solenoid, 256, 250, 64)

    return sc5

