from machine import Pin, I2C, PWM, DAC
import time
import ads1x15
import math
from ubinascii import unhexlify
import wsm
import os
from machine import WDT
import esp32
import bmm150
import sys
import gc

# Constants
GPS_I2C_ADDRESS = 0x42
IMU_GOOD_ACCURACY_THR = 5
IMU_SAVE_CALIBRATION_DELAY = 10 # loop 1Hz 250 # About 10 seconds (main loop @ about 25 Hz)
internet_available=0
db_access_status=0
MIN_WIDTH=990		# temporary. otherwise 1100-1900
MAX_WIDTH=2010

# global variables
heading = 0	 # from IMU task
headingFilt = 1000 # Init at 1000 (outside heading range) in order to recognize it need to be set with the sensor value at start
# IMUmode=0x02  # 1="geomag" ; 2="fusion"
timeGPS="000001"
lat=45.8 # gps latitude
lon=-8.8 # gps longitude
oldLat=lat; oldLon=lon
NumSat=0; FixQuality= 0; HorDilPos=1000;
#SNR=[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]
GPSprecision=99; GPSdeltaDist=0; GPSheading=0
#SNRsum=0
warnings=" "
PhoneNumber=""
GPSnormPrec=[99, 10, 1.5, 99, 0.1, 0.8, 99,99,99] # normal (best) GPS precision depending on fix quality
freshGPS=0; GPS_HZ=5; time_refreshGPS=0.2 # time between fresh data
date_day = 0
date_month = 0
date_year = 0
btn_free_pushed = False
gps_init_ok = False
print("starting main.py")

# LED init
strobo = PWM(Pin(4), freq=800, duty_u16=0) # 100 hz, 10ms; off
#strobo = Pin(4, Pin.OUT, value=0)
#strobo.on()
## time.sleep(1)
#strobo.off()

global_status_warnings = 0

nmea_rmc_disabled = False

# Buttons init
# Free button handled in C side using ADC
FIXButton = Pin(25, Pin.IN, Pin.PULL_UP)

# Motors init
PWMright = PWM(Pin(14), freq=50, duty_u16=4915) # 50 hz, 20ms; 1.5 ms
PWMright.duty_ns(1500_000)     # 1500us 
PWMleft = PWM(Pin(12), freq=50, duty_u16=4915) # 50 hz, 20ms; 1.5 ms
PWMleft.duty_ns(1500_000)     # 1500us 

# Audio init
#AUDIO_OUT = DAC(Pin(26))  # create an DAC object acting on a pin
#AUDIO_OUT.write(128)      # set a raw analog value in the range 0-255, 50% now
audio_en = Pin(27, Pin.OUT, value=1)
audio_en.off()
AUDIO_FREQ_BUTTON = 5000 # tone of the button feedback sound
AUDIO_OUT = PWM(Pin(26), freq=AUDIO_FREQ_BUTTON, duty=512) # 50% square wave, gated by audio_en

class ToneSeq:
    # Non blocking tone player on AUDIO_OUT. A sequence is a tuple of (freq_hz, duration_ms) steps,
    # freq 0 = silence. update() must be called from the main loop (25 Hz: 40 ms resolution).
    # The PWM duty is kept by the driver when the frequency changes.
    def __init__(self):
        self.seq = None
        self.idx = 0
        self.step_end = 0
    def play(self, seq):
        self.seq = seq
        self.idx = -1
    def stop(self):
        if self.seq != None:
            self.seq = None
            audio_en.off()
            AUDIO_OUT.freq(AUDIO_FREQ_BUTTON) # leave the button sound as it was
    def update(self):
        if self.seq == None:
            return
        now = time.ticks_ms()
        if self.idx >= 0 and time.ticks_diff(now, self.step_end) < 0:
            return
        self.idx += 1
        if self.idx >= len(self.seq):
            self.stop()
            return
        f, d = self.seq[self.idx]
        if f > 0:
            AUDIO_OUT.freq(f)
            audio_en.on()
        else:
            audio_en.off()
        self.step_end = time.ticks_add(now, d)

tones = ToneSeq()
IDLE_BEEP = ((1000, 1000),) # 1 kHz for 1 s
IDLE_BEEP_START_S = 420     # 7 minutes of inactivity before the first beep
IDLE_BEEP_PERIOD_S = 30     # then one beep every 30 s
GPS_FIX_JINGLE = ((1047,120),(0,40),(1319,120),(0,40),(1568,120),(0,40),(2093,320)) # C6 E6 G6 C7
GPS_FIX_LOST_S = 10         # fix considered lost only after 10 s without it (no repeats on a flickering fix)

# Low battery thresholds [V] for each battery type (nominal max voltage of the Li-ion pack):
# (warning, standby, shutdown), about 3.625 / 3.05 / 2.75 V per cell.
# The type is chosen via BLE and saved in flash (NVS) by the C side, default 16V.
BATT_THRESHOLDS = {
    12: (10.9, 9.15, 8.25),    # 3S
    16: (14.5, 12.2, 11.0),    # 4S
    20: (18.1, 15.25, 13.75),  # 5S
    24: (21.75, 18.3, 16.5),   # 6S
    29: (25.4, 21.35, 19.25),  # 7S
}
BATT_NO_SHUTDOWN_S = 300 # first 5 minutes after boot: no shutdown (standby only), so that a wrong battery
                         # type can still be fixed via BLE (otherwise the mark would power off at every boot)

# I2C init
i2c = I2C(0, scl=Pin(22), sda=Pin(21), freq=400000)

# ADC init
#adcMode=2 #0=use INA256, 1=adc old board, 2=adc pcb v1.0
RESISTOR_R1 = 100.0 #kohm
RESISTOR_R2 = 10.0
VOLTAGE_DIVIDER = (RESISTOR_R2 / (RESISTOR_R1 + RESISTOR_R2))
ADC_TO_AMP = (0.256/32768.0)*1000.0
AMP_TO_ADC = (32768.0/0.256)/1000.0
adc = None
try:
    #adc = ads1x15.ADS1015(i2c, address=0x48, gain=1) # Range is +/- 4.096V.
    adc = ads1x15.ADS1115(i2c, address=0x48, gain=1) # Range is +/- 4.096V.
except:
    adc = None
temp=20.0
volt=16.0
amp=0.1
wsm.set_amp(amp)
mAh=10000
wsm.set_mah(mAh)

# If there is a problem with the I2C bus then the following call blocks forever.
#i2cDev=i2c.scan() # returns 72 (0x48 ADS1015); 74 0x4A BNO085; 66 GPS
#print("I2C devices found:",i2cDev)

#i2c.readfrom(0x48, 1)
ADC_TO_VOLT = (4.096/(32768.0*VOLTAGE_DIVIDER))
if adc != None:
    try:
        volt = adc.read(4,0)
    except:
        volt = 0
else:
    volt = 0
volt = volt*ADC_TO_VOLT # conversione corretta? 
wsm.set_volt(volt)
print("volt",volt)

# IMU init
USE_BNO085 = 0
USE_BNO086 = 1
imu_dev_used = USE_BNO085
if imu_dev_used == USE_BNO085:
    from bno08x_i2c import *
else:
    from bno08x import *
bno086_int_pin = Pin(17, Pin.IN, Pin.PULL_UP)
bno = None
def init_bno086():
    global bno, warnings

    # BNO086 class init (simply init variables)
    trials = 0
    while trials < 3:
        try:
            #print("init BNO086" + str(trials))
            bno = BNO08X(i2c, address=0x4A, int_pin=bno086_int_pin, debug=False)
            #print("init BNO086 done")
            break
        except:
            bno = None
            trials = trials + 1
            time.sleep(0.2)
    if trials == 3:
        bno = None
        warnings += ";IMU init error"
        return

    # BNO086 soft reset issue and wait response
    #print("BNO086 issue soft reset")
    bno.soft_reset() # send the command on channel 0x01 with payload id 0x01
    #print("BNO086 soft reset sent")
    trials = 0
    while trials < 3: # wait for the reset complete response: channel 0x01 with payload 0x01
        #print("reading reset resp")
        if bno.soft_reset_complete():
            #print("BNO086 reset complete")
            break            
        trials = trials + 1
        #print("BNO086 waiting reset complete " + str(trials))
        time.sleep(0.2)
    if trials == 3:
        bno = None
        warnings += ";IMU init error"
        return
    
    # Empty the queue if there is something to read (e.g. advertisment packet or initalize packet)
    trials = 0
    while (bno086_int_pin.value() == 0): # The interrupt is active low
        #print("BNO086 int still low after reset, reading data")
        bno.process_queue()
        trials = trials + 1
        if trials >= 10: # something strange is happening (pin stuck low?)
            bno = None
            return
        time.sleep(0.2)

    # BNO086 enable calibration and wait command response
    #print("BNO086 issue calibration enable")
    bno.calibration() # send the command on channel 0x02 with payload id 0xF2
    #print("BNO086 calibration enable sent")
    trials = 0
    while trials < 3: # wait for the command response
        #print("reading calib resp")
        bno.process_queue()
        if bno.calibration_completed():
            #print("BNO086 calibration completed")
            break            
        trials = trials + 1
        #print("BNO086 waiting calibration complete " + str(trials))
        time.sleep(0.2)
    if trials == 3:
        bno = None
        warnings += ";IMU init error"
        return
    
    # BNO086 enable rotation vector and wait command response
    #print("BNO086 issue rotation vector enable")
    bno.enable_feature(BNO_REPORT_ROTATION_VECTOR, 30) # 30 Hz (send the command on channel 0x02 with payload id 0xF2)
    #print("BNO086 rotation vector enable sent")
    trials = 0
    while trials < 3: # wait for the command response
        bno.process_queue()
        if bno.feature_enabled(BNO_REPORT_ROTATION_VECTOR):
            #print("BNO086 rotation vector enabled")
            break
        trials = trials + 1
        #print("BNO086 waiting rotation vector complete " + str(trials))
        time.sleep(0.2)
    if trials == 3:
        bno = None
        warnings += ";IMU init error"
        return

IMU_REINIT_PERIOD_MS = 5000 # minimum time between two reinit attempts
imu_last_init = None        # time of the last reinit attempt (None: never tried)

def imu_reinit():
    # Reinit of the IMU: every error is caught here on purpose. Letting an I2C exception reach the
    # main loop used to skip the whole control cycle (motors, buttons, battery, log) and, with the
    # IMU missing, that happened at every cycle: the mark kept the last motor command, ignored the
    # buttons and never powered off on low battery. The attempts are also rate limited, otherwise a
    # missing IMU means one init attempt (with its I2C timeouts) every 40 ms.
    global bno, warnings, imu_last_init
    now = time.ticks_ms()
    if imu_last_init != None and time.ticks_diff(now, imu_last_init) < IMU_REINIT_PERIOD_MS:
        return False
    imu_last_init = now
    warnings += ";reinit bno"
    try:
        if imu_dev_used == USE_BNO085:
            bno = BNO08X_I2C(i2c, address=0x4A, debug=False)
            bno.calibration() # calibrate accel + mag
            bno.enable_feature(BNO_REPORT_ROTATION_VECTOR) # default every 50 ms
        else:
            init_bno086() # can leave bno at None, it is retried later
        return bno != None
    except Exception as e:
        bno = None
        print("imu reinit error: " + str(e))
        return False

if imu_dev_used == USE_BNO085:
    try:
        bno = BNO08X_I2C(i2c, address=0x4A, debug=False)
        bno.calibration() # calibrate accel + mag
        bno.enable_feature(BNO_REPORT_ROTATION_VECTOR) # default every 50 ms
        #print("IMU configured")
    except:
        warnings += ";IMU init error"
        bno = None
else:
    init_bno086()
imu_last_init = time.ticks_ms()

# GPS init
startTgps = time.ticks_ms()
bufmsb = unhexlify("fd")  # bytes in buffer,
data = unhexlify("ff")  # data stream
# PUBX,40 command that turns a sentence off: same commands sent at init, resent if the sentence shows up again
GPS_DISABLE_CMD = {
    b'GLL': b'$PUBX,40,GLL,0,0,0,0,0,0*5C\r\n',
    b'GSA': b'$PUBX,40,GSA,0,0,0,0,0,0*4E\r\n',
    b'VTG': b'$PUBX,40,VTG,0,0,0,0,0,0*5E\r\n',
    b'GSV': b'$PUBX,40,GSV,0,0,0,0,0,0*59\r\n',
    b'RMC': b'$PUBX,40,RMC,0,0,0,0,0,0*47\r\n',
}
GPS_RATE_CMD = b'\xB5\x62\x06\x08\x06\x00\xC8\x00\x01\x00\x01\x00\xDE\x6A' # 5Hz, same command sent at init
GPS_SLOW_REFRESH = 0.8          # a refresh time above this means the 5Hz rate is not honoured
GPS_SLOW_CONFIRM_MS = 600000    # the refresh must stay degraded this long before resending the rate
GPS_RECONFIG_PERIOD_MS = 600000 # minimum time between two identical reconfigurations
GPS_CFG_SETTLE_MS = 2000        # sentences already in the module buffer when configuring are ignored
GPS_NO_MSG_LOG = 2.0            # log every time the GPS stays silent this many seconds
GPS_SLOW_ALERT = 5.0            # refresh time (s) above which one alert SMS is sent
GPS_ALERT_PHONE = "+41786011113"
gps_last_cfg = startTgps        # time of the configuration sent below
gps_last_rate_cfg = time.ticks_add(startTgps, -GPS_RECONFIG_PERIOD_MS)
gps_disable_resend = {}         # sentence -> last time its disable command was resent
gps_slow_since = -1             # first time the refresh was found degraded (-1: not degraded)
gps_first_gga = True            # the first GGA after boot carries no usable refresh time
gps_no_msg_logged = False       # silence already logged, re-armed as soon as a sentence comes back
gps_alert_sent = False          # one GPS alert SMS per session
for _s in GPS_DISABLE_CMD:
    gps_disable_resend[_s] = time.ticks_add(startTgps, -GPS_RECONFIG_PERIOD_MS)
# m8n ublox disable GLL, GSA, VTG
# enable RMC (RMC will be disabled once date is parsed) and GSV (Satellites in View)
# GGA enabled by default
try:
    i2c.writeto(GPS_I2C_ADDRESS, b'$PUBX,40,GLL,0,0,0,0,0,0*5C\r\n', False)
    i2c.writeto(GPS_I2C_ADDRESS, b'$PUBX,40,GSA,0,0,0,0,0,0*4E\r\n', False)
    i2c.writeto(GPS_I2C_ADDRESS, b'$PUBX,40,VTG,0,0,0,0,0,0*5E\r\n', False)
    #i2c.writeto(GPS_I2C_ADDRESS, b'$PUBX,40,RMC,0,0,0,0,0,0*47\r\n', False)
    i2c.writeto(GPS_I2C_ADDRESS, b'$PUBX,40,RMC,1,1,1,1,0,0*47\r\n', False) # Enable RMC to get Date
    #i2c.writeto(GPS_I2C_ADDRESS, b'$PUBX,40,GSV,0,20,0,0,0,0*6B\r\n', False) # print each 20
    i2c.writeto(GPS_I2C_ADDRESS, b'$PUBX,40,GSV,0,0,0,0,0,0*59\r\n', False) # Disable GSV
    # See "UBX-CFG-RATE" from "u-blox M8 Receiver Description"
    # \xB5\x62\x06\x08\x06\x00\xC8\x00\x01\x00\x01\x00\xDE\x6A => set update rate to 5hz
    # \xB5\x62\x06\x08\x00\x00\x0E\x30 => get current rate
    #i2c.writeto(GPS_I2C_ADDRESS, b'\xB5\x62\x06\x08\x06\x00\xC8\x00\x01\x00\x01\x00\xDE\x6A\xB5\x62\x06\x08\x00\x00\x0E\x30', False) # 5Hz + read setting
    i2c.writeto(GPS_I2C_ADDRESS, b'\xB5\x62\x06\x08\x06\x00\xC8\x00\x01\x00\x01\x00\xDE\x6A', False) # 5Hz
    #i2c.writeto(GPS_I2C_ADDRESS, b'\xB5\x62\x06\x08\x06\x00\xF4\x01\x01\x00\x01\x00\x0B\x77', False) # 2Hz
    gps_init_ok = True
except:
    print("Cannot init GPS")
    pass

# Magnetometer init
mag_degrees = 0
mag_offsets_max = [-1000, -1000, -1000]
mag_offsets_min = [1000, 1000, 1000]
mag_offsets = [0, 0, 0]
bmm = None
try:
    bmm = bmm150.BMM150(i2c, address=0x10)
except:
    print("Cannot init BMM150")
    bmm = None

def set2Range(angle):
    if angle > 180:
        angle = angle-360
    if angle <= -180:
        angle = angle+360		# set to range -180;180 deg
    return angle
def limitDuty(duty):   # set to range 1000;2000us
    if duty < MIN_WIDTH:
        duty = MIN_WIDTH
    if duty > MAX_WIDTH:
        duty = MAX_WIDTH
    return duty
def updateMotorPwm(pwm, duty, inverted, deadLow, deadHigh):
    # Final output stage: duty is the logical pulse width in us (1500 = stop).
    # If the motor is mounted reversed, the pulse is mirrored around 1500us here,
    # so all the control logic above keeps working on logical values.
    # deadLow/deadHigh: ESC deadband limits in us, between them the motor is stopped.
    if inverted:
        duty = 3000 - duty
    # ESC deadband compensation (physical, applied after the mirroring)
    if duty < deadLow:
        pwm.duty_ns((duty - 20) * 1000)
    elif duty > deadHigh:
        pwm.duty_ns((duty + 15) * 1000)
    else:
        pwm.duty_ns(1500_000)
def limitMotor(m,max):   # set to range -max,max
    global warnings
    if max<0:
        max=0
        warnings+=";warning function limitMotor had negative limnit"
    if m < -max:
        m = -max
    if m > max:
        m = max
    return m
def limitIncrement(val,old_val,inc):   # limit increment, no limit to decrement
    if (val>0) and ((val-old_val)>inc):
        val=old_val+inc
    if (val<0) and ((val-old_val)<-inc):
        val=old_val-inc
    return val
def limitIncDec(val,old_val,inc):   # limit increment and decrement
    if (val-old_val)>inc:
        val=old_val+inc
    if (val-old_val)<-inc:
        val=old_val-inc
    return val

def i2c_read_reg(dev, reg, length):
    i2c.writeto(dev, reg, False)
    return i2c.readfrom(dev, length)

def decode(coord):
    # Converts DDDMM.MMMM -> DDD.DDDDDD float
    x = coord.split(b'.')
    head = x[0]
    #tail =0
    #if len(x)>0:
    #	tail = x[1]
    try:
        deg = float(head[0:-2])
    except:
        deg=45
    try:
        min = float(coord)-deg*100
    except:
        min=0
    #print("c:%s , d:%3.1f, m:%2.4f" % (coord,deg, min))
    return (deg +min/60)

def gps_check_unwanted(sentence):
    # a sentence that should be off showed up again: only the guilty one is disabled,
    # at once the first time and then at most once per GPS_RECONFIG_PERIOD_MS. Each
    # sentence has its own timer, so they do not mask each other
    global warnings
    if sentence not in gps_disable_resend:
        return
    if sentence == b'RMC' and nmea_rmc_disabled == False:
        return # RMC is enabled on purpose until the date has been parsed
    now = time.ticks_ms()
    if time.ticks_diff(now, gps_last_cfg) < GPS_CFG_SETTLE_MS:
        return # it was already in the module buffer when the configuration was sent
    if time.ticks_diff(now, gps_disable_resend[sentence]) < GPS_RECONFIG_PERIOD_MS:
        return
    gps_disable_resend[sentence] = now
    try:
        i2c.writeto(GPS_I2C_ADDRESS, GPS_DISABLE_CMD[sentence], False)
    except Exception as e:
        #print("gps cfg err: " + str(e))
        pass
    warnings += ";GPS " + sentence.decode() + " resent"
    #print("GPS: " + sentence.decode() + " received, disable command resent")

def gps_check_rate(refresh):
    # the rate is resent only after GPS_SLOW_CONFIRM_MS of uninterrupted degradation,
    # then at most once per GPS_RECONFIG_PERIOD_MS. A single good refresh clears the state
    global gps_slow_since, gps_last_rate_cfg, warnings
    now = time.ticks_ms()
    if refresh > GPS_SLOW_REFRESH:
        if gps_slow_since < 0:
            gps_slow_since = now
        elif time.ticks_diff(now, gps_slow_since) >= GPS_SLOW_CONFIRM_MS and time.ticks_diff(now, gps_last_rate_cfg) >= GPS_RECONFIG_PERIOD_MS:
            gps_last_rate_cfg = now
            try:
                i2c.writeto(GPS_I2C_ADDRESS, GPS_RATE_CMD, False)
            except Exception as e:
                #print("gps cfg err: " + str(e))
                pass
            warnings += ";GPS 5Hz cfg resent"
            #print("GPS: refresh above %.1f s for %.0f s, 5Hz configuration resent" % (GPS_SLOW_REFRESH, time.ticks_diff(now, gps_slow_since)/1000))
    else:
        gps_slow_since = -1

def read_gps():
    global oldLat, oldLon, startTgps, global_status_warnings, nmea_rmc_disabled, warnings
    global lat, lon, timeGPS, FixQuality, NumSat, HorDilPos, GPSdeltaDist
    global GPSheading, GPSprecision, freshGPS, GPS_HZ, time_refreshGPS
    global date_day, date_month, date_year
    global gps_first_gga, gps_no_msg_logged, gps_alert_sent
    if gps_init_ok == False:
        return
    # the refresh timer keeps running while the GPS is silent: log every time the silence
    # reaches GPS_NO_MSG_LOG (re-armed as soon as a sentence comes back) and send one SMS
    silence = time.ticks_diff(time.ticks_ms(), startTgps)/1000
    if gps_first_gga == False and silence > GPS_NO_MSG_LOG:
        if gps_no_msg_logged == False:
            gps_no_msg_logged = True
            warnings += ";GPS no msg"
            #print("GPS: no message for " + str(silence) + " s")
        if silence > GPS_SLOW_ALERT and gps_alert_sent == False:
            gps_alert_sent = True # flag set before sending: a SMS failure cannot turn into a burst
            #wsm.set_custom_alert("GPS: no message for " + str(int(silence)) + "s", GPS_ALERT_PHONE) # to be implemented on C side...    
    try:
        buflen = int.from_bytes(i2c_read_reg(GPS_I2C_ADDRESS, bufmsb, 2), "big")
        #print("buflen = " + str(buflen))        
        if buflen > 0:
            nmeas = i2c_read_reg(GPS_I2C_ADDRESS, data, buflen).decode().splitlines()
            if buflen>100:
                warnings+=";W,gps~full.." + str(buflen)

            for nmea in nmeas:
                #print("nmea = " + str(nmea))
                
                if nmea_rmc_disabled == False:
                    if (nmea[0:6] == '$GNRMC'):
                        sdata = nmea.split(',')
                        date_string = sdata[9]
                        if date_string:  # Possible date stamp found
                            date_day = int(date_string[0:2])
                            date_month = int(date_string[2:4])
                            date_year = int(date_string[4:6])                        
                            nmea_rmc_disabled = True
                            i2c.writeto(GPS_I2C_ADDRESS, GPS_DISABLE_CMD[b'RMC'], False)
                            gps_disable_resend[b'RMC'] = time.ticks_ms() # from now on RMC is checked like the others
                            print("date: " + str((date_day,date_month,date_year)))
                            warnings += ";date:"+str((date_day,date_month,date_year))
                        
                nmea = bytes(nmea, 'utf-8')            
                if (nmea[0:6] == b'$GPGGA') or (nmea[0:6] == b'$GNGGA'):
                    #print(" ", data)
                    sdata = nmea.split(b',')
                    #print ("c %f" % float(sdata[1]))
                    prevLat = lat # lat and lon are assigned one by one below: on a sentence with empty
                    prevLon = lon # fields the exception fires between the two, leaving lat with a value
                                  # coming from nowhere (decode() returns 45.0 instead of raising) and lon
                                  # still holding the previous fix. The pair is restored in the except
                    try:
                        timeGPS = sdata[1] #sdata[1][0:2] + ":" + sdata[1][2:4] + ":" + sdata[1][4:6]
                        lat = decode(sdata[2]) #latitude
                        dirLat = sdata[3][0]     #latitude direction N/S
                        if dirLat == 83: #b'S':
                            lat=-lat
                        lon = decode(sdata[4]) #longitude
                        dirLon = sdata[5][0]      #longitude direction E/W
                        #print("dirLon = " + str(dirLon) + ", " + str(sdata[5][0]))
                        if dirLon == 69: #b'E':
                            lon=-lon
                        FixQuality= float(sdata[6])
                        NumSat= float(sdata[7])
                        HorDilPos= float(sdata[8])
                        height= float(sdata[9])
                    except Exception as e:
                        #print("gga err: " + str(sdata) + "," + str(e))
                        lat = prevLat # nothing usable was parsed: go back to the last complete position
                        lon = prevLon # instead of publishing a mix of a new lat and an old lon
                        FixQuality= 0
                        NumSat= 0
                        HorDilPos= 200
                        height= 100
                    wsm.set_gps_fix_quality(FixQuality)
                    wsm.set_lat(lat)
                    wsm.set_lon(lon)
                    wsm.set_gpstime(timeGPS)
                    moved_lat = (lat - oldLat) * 111319.4 # last second movement in meter
                    moved_lon =  111319.4 * (lon -oldLon) * math.cos(math.radians(lat)) # in meter
                    GPSdeltaDist = math.sqrt(moved_lat*moved_lat + moved_lon*moved_lon) # distance from last fix
                    wsm.set_gps_delta_dist(GPSdeltaDist)
                    GPSheading = math.degrees(math.atan2(moved_lon, moved_lat))  # angle of the last second movement
                    wsm.set_gps_heading(GPSheading)
                    oldLat=lat
                    oldLon=lon
                    delta_lat = (lat - wsm.get_start_lat()) * 111319.4 # from start in meter
                    wsm.set_delta_lat(delta_lat)
                    delta_lon =  40075000 * (lon - wsm.get_start_lon()) /360 * math.cos(math.radians(lat)) # in meter
                    wsm.set_delta_lon(delta_lon)
                    GPSprecision=GPSnormPrec[int(FixQuality)] * HorDilPos  # simplified estimation of precision in m                    
                    if GPSprecision>999:
                        GPSprecision=999
                    wsm.set_gps_precision(GPSprecision)
                    time_refreshGPS = time.ticks_diff(time.ticks_ms(), startTgps) # ticks_diff: handles the wrap of ticks_ms()
                    time_refreshGPS = time_refreshGPS/1000
                    #print("time_refreshGPS = " + str(time_refreshGPS))
                    startTgps = time.ticks_ms()
                    gps_no_msg_logged = False # a sentence came back, next silence is logged again
                    if gps_first_gga: # first sentence after boot: the elapsed time is meaningless
                        gps_first_gga = False
                        time_refreshGPS = 0.2
                    if time_refreshGPS > GPS_SLOW_REFRESH: # 5Hz was not accepted. try again
                        warnings+=";GPS slow:" + str(time_refreshGPS) + "\n" # printed before the limitation below
                    if time_refreshGPS > GPS_SLOW_ALERT and gps_alert_sent == False:
                        gps_alert_sent = True # flag set before sending: a SMS failure cannot turn into a burst
                        #wsm.set_custom_alert("GPS slow: refresh " + str(int(time_refreshGPS)) + "s", GPS_ALERT_PHONE) # to be implemented on C side...
                    gps_check_rate(time_refreshGPS) # resend the 5Hz command if the refresh stays slow
                    if time_refreshGPS>2:
                        time_refreshGPS = 2 # in case time is too long to avoid crazy effects
                    if time_refreshGPS<0.01:
                        time_refreshGPS = 0.01 #  to avoid crazy effects   
                    GPS_HZ=1/time_refreshGPS
                    #print("GPS_HZ = " + str(GPS_HZ))
                    freshGPS=1
                    wsm.set_fresh_gps(True)
                    if FixQuality > 1: # FixQuality: 0=no fix, 1=minimal, 2=assisted, 3=differential
                        global_status_warnings &= ~(0x04)
                    else:
                        global_status_warnings |= (0x04)                    
                elif len(nmea) > 6 and nmea[0:1] == b'$':
                    gps_check_unwanted(nmea[3:6]) # talker independent: $GPGLL, $GNGLL, ...

    except UnicodeError as e: # if stray \xff chars make it into the buffer, don't crash
        print("UnicodeError: " + str(e))
        pass
    except IndexError as e: # if data is not transferred properly, don't crash
        print("IndexError: " + str(e))
        pass
    except Exception as e:
        print("readgps err: " + str(e))
        pass

def read_compass():
    global mag_degrees, btn_free_pushed, warnings
    if bmm == None:
        return
    try:
        magx, magy, magz, _ = bmm.measurements
        #print(f"x: {magx}uT, y: {magy}uT, z:{magz}uT")

        # if wsm.free_pressed():
        #     btn_free_pushed = True
        #     if(mag_offsets_max[0] < magx):
        #         mag_offsets_max[0] = magx
        #     if(mag_offsets_max[1] < magy):
        #         mag_offsets_max[1] = magy
        #     if(mag_offsets_max[2] < magz):
        #         mag_offsets_max[2] = magz
        #     if(mag_offsets_min[0] > magx):
        #         mag_offsets_min[0] = magx
        #     if(mag_offsets_min[1] > magy):
        #         mag_offsets_min[1] = magy
        #     if(mag_offsets_min[2] > magz):
        #         mag_offsets_min[2] = magz  
        #     mag_offsets[0] = (mag_offsets_max[0] + mag_offsets_min[0])/2
        #     mag_offsets[1] = (mag_offsets_max[1] + mag_offsets_min[1])/2
        #     mag_offsets[2] = (mag_offsets_max[2] + mag_offsets_min[2])/2
        #     #print("mag offsets: " + str(mag_offsets))
        # else:
        #     if btn_free_pushed:
        #         btn_free_pushed = False
        #         warnings+=";mag offsets: " + str(mag_offsets)

        compass = math.atan2(magx-mag_offsets[0], magy-mag_offsets[1])
        # Convert to range 0..360
        #if compass < 0:
        #    compass += 2 * math.pi
        #if compass > 2 * math.pi:
        #    compass -= 2 * math.pi    
        mag_degrees = compass * 180 / math.pi
        mag_degrees = set2Range(mag_degrees+90);
        wsm.set_mag_degrees(mag_degrees)
        #print("mag heading:  %.2f "%mag_degrees)
    except Exception as e:
        print("error reading magnetometer " + str(e))

def start_control_loop():
    global freshGPS, GPSdeltaDist, GPS_HZ, GPSheading, GPSprecision, time_refreshGPS, warnings, amp, volt, adc, mAh, headingFilt, global_status_warnings, VOLTAGE_DIVIDER, MIN_WIDTH, MAX_WIDTH, timeGPS, date_day, date_month, bno, mag_degrees, lat, lon

    MOTlimit = 500
    SOFT_ACC_STEP = 2 # When goal changed, for 10 seconds is active

    max_time = 0
    min_time = 1000000
    imu_best_confidence = 100
    imu_save_cal_count = 0
    imu_cal_done_count = 0
    amp_offset_raw = 0
    base_consumption_amp = 0.1
    btnPushed = False
    btnCounter = 0
    fix_cnt = 0  # consecutive 1Hz samples with FIX pressed (11 = stuck, inhibited until released)
    free_cnt = 0 # consecutive 1Hz samples with FREE pressed (11 = stuck, inhibited until released)
    idle_sec = 0 # seconds with controlType 0 and motors stopped (inactivity beep)
    bootWindowStart = time.ticks_ms() # start of the no-shutdown window
    bootWindowOver = False            # latched: ticks_diff wraps after some days, check the window only once
    shutdownPostponedLogged = False
    gpsFixLostSec = GPS_FIX_LOST_S # seconds without a good GPS fix (saturated), start as lost
    #stroboToggle = 0
    log_count = 0 # counter for log and prints, each 1s
    delta_time = [0] * 25
    heading = 0
    mR = 0
    mL = 0
    warn = ""
    distance = 0
    controlType = 0
    desFW = 0
    yawStart = 0
    goalChanged = 0
    k_headingDrift = 0.10 # 0.15   slower filter 26apr2024
    headingDriftFiltered = 0.0
    headingDrift = 0.0
    driftVariation = 0.0
    HeadingWarning = 0
    magCal = 0
    forwardControl = 0
    alpha = 0
    delta_a = 0
    old_a = 0
    integr_a = 0.0
    rot = 0
    firstPosFix = 0
    #limitAmp = 12 # from here limit the current 12A ~190W
    limitAmp = 25 # from here limit the current 18A ~290W
    mR_duty = 1500
    mL_duty = 1500
    vWind = -1  # estimated wind speed, resolution 0.1m/s
    angWind = -1 # estimated wind direction [0-360]
    AtPos = 0 # at position =1, or driving to a position =0
    goalChangedCounter = 0
    AlertToSend = 0
    rotProblCounterR = 0
    rotProblCounterL = 0
    stallProtectionLeft = 0
    stallProtectionRight = 0
    stallLeftCounter = 0
    stallRightCounter = 0
    ctrlChanged = 0
    vel = 0
    old_vel = 0
    old_rot = 0
    controlT = 0.040	# time [s] period of the control cycle 0.05-> 20Hz
    disableControlAndStop = 0 # If the distance to the goal is too big then disable control and stop the mark
    audioErrorCounter = 0
    firstDistError = 1
    global_status_errors = 0
    last_mR_duty = 1500
    last_mL_duty = 1500
    updateCntrOnDB = 0 # they are not needed...
    updateGoalOnDB = 1 # they are not needed...
    # position control PID parameters
    ka = 1.0  #1.5 k too much strong
    kaD = 1.5  # k for diff rotation
    kaI = 0.2  # small Integral to force rotation
    kWind = 1 # coefficient dependent on type of motors
    integr_d = 0 # integrated (low pass) dist for PID	
    kd = 20 # k for distance (was 40 on big)
    kdD = 20 # k for diff distance
    kdI = 9 # k for integr distance    
    delta_d = 0 # dist-old - dist for PID
    delta_d2 = 0
    old_d = 0
    old_d2 = 0
    SPEEDlimit = 0.6 # m/s then start to decrease the motor speed
    tempMOTlimit = MOTlimit  # eventually decreased the tempMOTlimit if GPS speed too high or electrical current too high
    long_message_count = 0
    longMessage = ""
    delta_lat = 0
    delta_lon = 0
    xx = 0
    yy = 0
    x_des = 0
    y_des = 0
    boaID = 0
    motorType = 2
    IMUupsidedown_back = 1 # electronic board normal position VS upsidedown and facing backward
    forceForward = 0
    imuPitchRoll = 1
    roll = 0
    pitch = 0
    confidence = 0
    confidence_prev = 0
    fastFlash = 1
    led_phase = 0
    ledPWM = 1
    conf_shunt_low = 1
    freshGPS = 0 # this variable is defined to read from BT if connected, but then it is not used because handled from C side (set_fresh_gps/get_fresh_gps). It shuuld be deleted after modfiyng the "bt_updated" function.
    bnoErrorCount = 0
    useGpsSim7600 = False
    wsm.use_gps_sim7600(useGpsSim7600)
    useMagBmm150 = False
    ampMeasureCount = 10 # Start measuring base consumption after 10 seconds
    ampMeasureState = 0
    ampMeasureMin = 32000.0
    ampMeasureNum = 0
    escType = 1 # 0=normal, 1=waterproof ESC
    motLeftInverted = 0  # 1 = left motor mounted reversed
    motRightInverted = 0 # 1 = right motor mounted reversed
    pitch_imu = 0
    roll_imu = 0
    yaw_imu = 0
    confidence_imu = 0
    imu_data_not_ready = 0

    boaID = wsm.get_mark_id()
    print("boa id = " + str(boaID))
    wsm.print_log("boa id = " + str(boaID) + "\r\n")

    # Change PID control parameters, ...
    # hardware id / electronic board id
    if boaID == 220100304699472: # 4D
        IMUupsidedown_back = 0
        escType = 0

    if boaID == 154270941121264: # 102/6F
        IMUupsidedown_back = 0
        escType = 0

    if boaID == 154270941103344: # 6C
        IMUupsidedown_back = 0
        escType = 0

    #if boaID == 220100304698868: # 6A

    #if boaID == 154270941121312: # 6E

    if boaID == 202481601870635: # 114/113
        IMUupsidedown_back = 0
        escType = 0        

    if boaID == 224830196571032: # 134/121
        IMUupsidedown_back = 0
        escType = 0  

    if boaID == 220100304698896: # 120/5C
        conf_shunt_low = 0
        IMUupsidedown_back = 0
        escType = 0

    if boaID == 220100304698936: # 128/5A
        conf_shunt_low = 0
        IMUupsidedown_back = 0
        escType = 0        

    if boaID == 220100304698880: # p11/5E
        IMUupsidedown_back = 1
        escType = 0
        conf_shunt_low = 0

    if boaID == 220100304702492: # p12/5B
        IMUupsidedown_back = 1
        escType = 0
        conf_shunt_low = 0

    if boaID == 220100304698904: # 122/5D
        IMUupsidedown_back = 1
        conf_shunt_low = 0
        escType = 1  # waterproof ESC

    if boaID == 220100304703464: # 125/6B
        IMUupsidedown_back = 1
        escType = 1  # waterproof ESC

    if boaID == 154270941121492: # 135/6B_2
        IMUupsidedown_back = 1
        escType = 1  # waterproof ESC

    if boaID == 154270941103312: # 130/6D
        IMUupsidedown_back = 1
        escType = 1  # waterproof ESC

    if boaID == 220100304698944: # 106/5F
        IMUupsidedown_back = 0
        escType = 1  # waterproof ESC

    if boaID == 154270941121296: # 7A
        IMUupsidedown_back = 1
        escType = 1  # waterproof ESC

    if boaID == 154270941121204: # 7B
        IMUupsidedown_back = 1
        escType = 1  # waterproof ESC

    if boaID == 220100304700752: # el. 111
        conf_shunt_low = 0

    if boaID == 154270941121212: # 144
        conf_shunt_low = 0
        motorType = 8

    if boaID == 154270941121092: # 146
        conf_shunt_low = 0

    if boaID == 154270941103336: # 4Cel
        conf_shunt_low = 0

    if boaID == 154270941121228: # 120el
        conf_shunt_low = 0

    if boaID == 141784839105240: # B5, traino
        forceForward = 1

    if boaID == 150570106520296: # 71, left motor mounted reversed
        motLeftInverted = 1

    if boaID == 181350967346404: # p20, 12V battery unless another type was set via BLE
        wsm.set_batt_type_default(12)

    wsm.set_force_forward(forceForward)

    if motorType==2:
        #ka=1
        #kaD=1.5
        #kaI=0.2  # small Integral to force rotation
        #integr_a=0.0
        #kd=20 # k for distance (was 40 on big)
        #kdD=20 # k for diff distance
        #kdI=9 # k for integr distance
        #kWind=1 # coefficient dependent on type of motors
        kWind=0.5
    if motorType==3:# fast medium cina
        ka=0.8
        kWind=2.0
        kaD=0.3  # k for diff rotation
        kd=30 # 20 # k for distance
        kdD=30# 20 # k for diff distance
        kdI=0 # 6 # k for integr distance
        MIN_WIDTH=1300		# temporary. otherwise 1100-1900
        MAX_WIDTH=1700
        MOTlimit=110
    if motorType==4:# big 48v cina
        ka=0.8
        kaD=0.3  # k for diff rotation
        kd=20 # k for distance
        kdD=20 # 10 # k for diff distance
        kdI=0 # k for integr distance
        kWind=1.0
    if motorType==5:  # slower vd70
        ka=1.2
        kWind=2.0
        kaD=0.3  # k for diff rotation
        kd=40# 30 # k for distance
        kdD=30 # 20 # k for diff distance
    if motorType==6:# big 48v cina e per traino
        ka=3
        kaD=4  # k for diff rotation
        kd=40 # k for distance
        kdD=100 # k for diff distance
        kdI=0 # k for integr distance
        kWind=1.0
    if motorType==7:# big 48v cina e per traino + ESC big water
        ka=1
        kaD=1  # k for diff rotation
        kd=30 # k for distance
        kdD=50 # k for diff distance
        kdI=0 # k for integr distance
        kWind=1.0
    if motorType==8:# like T200 fast + ESC big water
        MOTlimit=230

    if escType==1: # waterproof esc
        limitAmp = 35

    wdt = WDT(timeout=10000)  # enable it with a timeout of 10s

    start = time.ticks_ms()  
    cycle_start = start  # timestamp of the previous cycle, used to measure the real period (execution + sleep)

    wsm.print_log("xGPS; yGPS; heading;(CalMag);  mR, mL, GPSprecision, lat, lon, ,GPStime hhmmss, heading drift, mAh, Volt, Amp, Mag\n")

    worst_time = 0
    LOOP_SLOW_AVG_MS = 65          # average loop period threshold (nominal 40 ms) for the slow-loop log
    LOOP_SLOW_LOG_PERIOD_MS = 60000 # at most one slow-loop log per minute
    loop_slow_last_log = 0
    loop_slow_logged_once = False
    loop_slow_count = 0            # seconds above threshold since last log

    while 1:
        try:
            wdt.feed()
            # warnings is emptied by the 1 Hz block: if that block is skipped (an exception earlier in
            # the cycle) the string would grow at every cycle until the memory is exhausted
            if len(warnings) > 400:
                warnings = warnings[:400] + ";(cut)"
            # main loop at 25 Hz
            now_cycle = time.ticks_ms()
            delta = time.ticks_diff(now_cycle, start) # execution time of the loop body (used for sleep compensation)
            period = time.ticks_diff(now_cycle, cycle_start) # real cycle period: execution + sleep
            cycle_start = now_cycle
            #if max_time < delta:
            #    max_time = delta
            #if min_time > delta:
            #    min_time = delta
            #print("time="+str(delta))
            delta_time[log_count] = period
            if period > worst_time:
                worst_time = period
            if delta < 40:
                time.sleep_ms(40-delta)  # period 40ms: 25Hz
            start = time.ticks_ms()
            
            
            #if fastFlash>0:
            #    ## LED fast flash, turn off as soon as possible
            #    strobo.duty_u16(0) # PWM off
            
            if btnPushed:
                btnCounter = btnCounter + 1
                if btnCounter == 10:
                    #print("btn audio stop")
                    audio_en.off()
                    btnPushed = False
            else:
                controlType = wsm.get_control_type()
                if tones.seq != None: # tone sequences wait for the end of the button sound
                    tones.update()

            if wsm.bt_updated():
                desFW, yawStart, controlType, start_lat, start_lon, goalChanged, xx, yy, delta_lat, delta_lon, freshGPS, x_des, y_des, k_headingDrift = wsm.get_bt_update()
            goalChanged = wsm.get_goal_changed()
            AlertToSend = wsm.get_alert()
                #print("desFW = " + str(desFW))
            #******* read imu at 25Hz
            #print("bno.euler = " + str(bno.euler))
            #start = time.ticks_ms()
            #print("imu_data_not_ready = " + str(imu_data_not_ready))
            #before = gc.mem_free()
            #start_imu = time.ticks_ms()
            if bno != None:
                try: # sometimes I get error here...
                    if imu_dev_used == USE_BNO085:
                        pitch_imu, roll_imu, yaw_imu, confidence_imu = bno.euler  # pitch and roll inverted to be aligned as in the mark
                        #print("roll = " + str(int(roll_imu)))
                        #print("pitch = " + str(int(pitch_imu)))
                        bnoErrorCount = 0
                    else:
                        pitch_imu, roll_imu, yaw_imu, confidence_imu = bno.euler  # pitch and roll inverted to be aligned as in the mark
                        if bno.euler_ready(): # When calling "bno.euler" a flag is set if data were actually available to be read. This library flag is cleared automatically when calling this function.
                            imu_data_not_ready = 0
                        else:
                            imu_data_not_ready = imu_data_not_ready + 1
                            if imu_data_not_ready > 5:
                                #print("IMU data not ready for a long time, reinit bno...")
                                warnings+=";IMU data not ready, reinit bno"
                                imu_reinit()
                                imu_data_not_ready = 0                                      

                        #print("roll = " + str(int(roll_imu)))
                        #print("pitch = " + str(int(pitch_imu)))
                        bnoErrorCount = 0
                except Exception as e:
                    print("imu read error: " + str(e) + ", count = " + str(bnoErrorCount))
                    #sys.print_exception(e)
                    #confidence_imu = -1 # keep previous
                    bnoErrorCount = bnoErrorCount + 1
                    if bnoErrorCount == 3:
                        bnoErrorCount = 0
                        #print("reinit bno...")
                        imu_reinit()
            else:
                #roll_imu = 0 # keep previous
                #pitch_imu = 0 # keep previous
                #yaw_imu = 0  # keep previous
                #confidence_imu = -1 # keep previous
                #print("reinit bno...")
                imu_reinit() # never raises: the rest of the cycle must run even without IMU
            #print("imu read time = " + str(time.ticks_diff(time.ticks_ms(), start_imu)))
            #print("delta mem = " + str(before - gc.mem_free()))
            #delta = time.ticks_diff(time.ticks_ms(), start) # compute time difference
            #delta_time[log_count] = delta

            if(imuPitchRoll == 0):
                roll = 0
                pitch = 0
            else:
                roll = int(roll_imu)
                wsm.set_pitch(pitch_imu)
                pitch = int(pitch_imu)
                if IMUupsidedown_back == 1:
                    pitch = set2Range(pitch - 180.0)
            heading=int(yaw_imu)
            read_compass()
            if useMagBmm150:
                heading=int(mag_degrees)
            wsm.set_heading(heading)
            if headingFilt == 1000: # At boot headingFilt is initialized at 1000 in order to start with the same value read from the sensor
                headingFilt = heading
            else:
                headingFilt = int(headingFilt*0.9 + heading*0.1)
            wsm.set_heading_filt(headingFilt)
            
            confidence = int(confidence_imu*100) # accuracy estimate (condfidence variable) given in radians
            magCal=0
            if confidence < 0:
                magCal = -1
            elif confidence < 3:
                magCal = 3
                #if confidence != confidence_prev:
                #    wsm.print_log("Confidence OK:" + str(magCal) + "\n")
            elif confidence < 10:
                magCal = 2
            elif confidence < 40:
                magCal = 1
                #if confidence != confidence_prev:
                #    wsm.print_log("Low confidence:" + str(magCal) + "\n")
            #else: #>=40
                #if confidence != confidence_prev:
                #    wsm.print_log("Low confidence:" + str(magCal) + "\n")
            wsm.set_mag_cal(magCal)
            confidence_prev = confidence

        #     option to save IMU calibration below in tasks at 1HZ

            #******* read GPS (when data ready) at 5Hz
            # When data available:
            # - with micropyGPS library read takes about 33-35 ms
            # - with manual parsing of only GGA read takes 8-10 ms
            # 1 every 5 loops the data are available.
            # message length (nmea GGA) is 75 bytes.
            #start_gps = time.ticks_ms()
            if useGpsSim7600:
                freshGPS = wsm.get_fresh_gps_sim7600()
                wsm.set_fresh_gps_sim7600(False)
                lat = wsm.get_lat_sim7600()
                lon = wsm.get_lon_sim7600()
                GPSdeltaDist = wsm.get_gps_delta_dist_sim7600()
                GPSheading = wsm.get_gps_heading_sim7600()
                GPSprecision = wsm.get_gps_precision_sim7600()
                time_refreshGPS = 0.2
                GPS_HZ = 5
            else:
                read_gps()
            #delta_gps = time.ticks_diff(time.ticks_ms(), start_gps) # compute time difference
            #delta_time[log_count] = delta_gps
            #print("gps time = " + str(delta_gps))
            if freshGPS==1:
                #headingDrift filter decay
                if headingDriftFiltered>0:
                    #headingDriftFiltered-=(0.15 * time_refreshGPS)
                    headingDriftFiltered-=(1.5 * time_refreshGPS)
                    if headingDriftFiltered<0:	# passed from + to - as security set to 0
                        headingDriftFiltered=0
                else:
                    headingDriftFiltered+=(1.5 * time_refreshGPS)
                    if headingDriftFiltered>0:
                        headingDriftFiltered=0
                if (controlType==1 or controlType==3) and forwardControl==1 and (GPSdeltaDist*GPS_HZ)>0.5 and math.fabs(mR-mL)<100:
                    headingDrift = set2Range(GPSheading - heading)
                    driftVariation= set2Range(headingDrift-headingDriftFiltered) # to avoid bug when passing 180'
                    #headingDriftFiltered= headingDriftFiltered + (0.3/GPS_HZ)*driftVariation # add only part of the variation
                    headingDriftFiltered= headingDriftFiltered + (k_headingDrift*time_refreshGPS)*driftVariation # add only part of the variation
                    headingDriftFiltered=set2Range(headingDriftFiltered)
                    if math.fabs(headingDrift)>55 :
                        if controlType==3:
                            HeadingWarning+=1
                        warn=";w%d, drift:%d" %(HeadingWarning,headingDrift)
                        warnings+=warn
                        # !!! condition still not sure if moving back because of wind/waves or wrong IMU heading!!!
                        # Warning level 4, time to recalibrate the IMU? or use the GPS angle? or use the heading+drift?
                        if HeadingWarning>3:
                            #relativeYaw = set2Range(heading + headingDriftFiltered)	## the IMU heading has drifted, add the estimated drift
                            HeadingWarning=4 # limit increment of warning
                    if math.fabs(headingDrift)<35 :
                        HeadingWarning-=1
                        if HeadingWarning<0:
                            HeadingWarning=0
            ### attention, if distance >4m, we add ALWAYS the heading drift calculated from GPS. good idea??
            relativeYaw=heading
            if distance>4:
                relativeYaw = set2Range(heading + headingDriftFiltered)	## the IMU heading has some drift, add the estimated drift

            #******** CONTROL yawStart=heading
            if controlType ==1:   # yaw stabilization at desired yaw
                desFW = wsm.get_desfw()
                yawStart = wsm.get_yaw_start()
                alpha=set2Range(yawStart-heading )
                delta_a=alpha-old_a
                old_a=alpha
                integr_a=limitMotor(0.95*integr_a+0.05*alpha,100)  # low pass angle as I term @20Hz
                rot=ka*alpha + kaD*delta_a + kaI*integr_a # PID controller
                rot=limitMotor(rot,400)# temporary limit 400, later 500
                mR= desFW + rot
                mL= desFW - rot

                # 1. Find the "worst" violation of the limits among the two motors if any (mR or mL above the max or below the min)
                # If mR is 300 and limit is 250, shift is 50.
                # If mL is -300 and limit is 250, shift is -50.
                shift = 0                
                # Check Right Motor
                if mR > MOTlimit:
                    shift = mR - MOTlimit
                elif mR < (-MOTlimit):
                    shift = mR + MOTlimit
                # Check Left Motor (and see if its violation is worse than the right one)
                if mL > MOTlimit:
                    if (mL - MOTlimit) > abs(shift):
                        shift = mL - MOTlimit
                elif mL < (-MOTlimit):
                    if abs(mL + MOTlimit) > abs(shift):
                        shift = mL + MOTlimit
                # 2. Apply the shift to both motors to preserve the rotation (mR - mL)
                mR -= shift
                mL -= shift
                # 3. Emergency individual clip in case the desired rotation difference itself is wider than the limited total motor span.
                # E.g. if the limits can only go from -250 to +250, the total "window" of power is 500 units, but the PID controller asks for a rotation that requires a difference of 600 units.
                mR = max(min(mR, MOTlimit), (-MOTlimit))
                mL = max(min(mL, MOTlimit), (-MOTlimit))

                if firstPosFix==0: # before first fix do not control angle. used to check motors
                    mR= desFW
                    mL= desFW
                # limit current (amp) to limitAmp
                if amp > limitAmp:
                    decr=limitAmp/amp
                    mR= mR * decr
                    mL= mL * decr
                    warn=";%dA" %(int(amp))
                    warnings+=warn
                # limitation from pitch
                if (pitch>22 and pitch<67) : # 
                    mR=mR *(67-pitch)/45
                    mL=mL *(67-pitch)/45
                if (pitch>-90 and pitch<-45): # 
                    mR=mR *(pitch+90)/45
                    mL=mL *(pitch+90)/45
                if (pitch>66 or pitch<-89):
                    #print("pitch limit " + str(pitch) + ", " + str(pitch_imu))
                    mR=0
                    mL=0
                mR_duty=1500 + mR
                wsm.set_mr_duty(int(mR_duty))
                mL_duty=1500 + mL
                wsm.set_ml_duty(int(mL_duty))
                vWind=-1
                wsm.set_vwind(vWind)
                angWind=-1
                wsm.set_ang_wind(angWind)
                #print("CT1: desFW=%d, rot=%d, mR=%d, mL=%d, pitch=%d, heading=%d, relYaw=%d, yawStart=%d" % (desFW, int(rot), int(mR_duty), int(mL_duty), int(pitch), int(heading), int(relativeYaw), int(yawStart)))

            if freshGPS==1:
                SPEEDlimit = wsm.get_speed_limit()
                #print("SPEEDlimit = " + str(SPEEDlimit))
                freshGPS=0
                if(useGpsSim7600):
                    delta_lat = wsm.get_delta_lat_sim7600()
                    delta_lon = wsm.get_delta_lon_sim7600()
                else:
                    delta_lat = wsm.get_delta_lat()
                    delta_lon = wsm.get_delta_lon()
                xx = delta_lat
                yy = delta_lon
                # x_des and y_des on servo_demo.py are always zero...
                distance= math.sqrt((x_des-xx)*(x_des-xx) + (y_des-yy)*(y_des-yy)) # calculate only with new GPS pos
                delta_d=distance-old_d	# delta distance calculation only with new GPS pos
                delta_d2=distance-old_d2
                old_d2=old_d
                old_d=distance
                if controlType ==3: # limit speed filter only if GPS controlled
                    if ((GPSdeltaDist*GPS_HZ) > SPEEDlimit) and (delta_d<0): # gps distance * GPSrate = speed
                        #print("tempMOTlimit = " + str(tempMOTlimit))
                        tempMOTlimit-=5   # if faster then decrease the motor limit
                        if tempMOTlimit<50:
                            tempMOTlimit=50
                    else:
                        tempMOTlimit+=6   # otherwise increase the motor limit
                        if tempMOTlimit > MOTlimit:
                            tempMOTlimit=MOTlimit  # untill the defined max
                    if distance <2:
                        AtPos=1
                        SPEEDlimit=0.6
                        wsm.set_speed_limit(SPEEDlimit)
                    if goalChanged==1:
                        warnings+="; goal changed "+str(int(distance))+"m"
                        AtPos=0
                        goalChanged=0
                        goalChangedCounter = 0
                        wsm.set_goal_changed(0)
                    if distance > 7: #no valid wind estimation
                        vWind=-1
                        wsm.set_vwind(vWind)
                        angWind=-1
                        wsm.set_ang_wind(angWind)
                    if AtPos==1 and distance >7 and goalChanged==0:
                        AlertToSend |= (0x01)
                        wsm.set_alert(AlertToSend)
                        AtPos=0
                        warnings+="; alert 6m"
                    ## alert for abnormal rotation reaction, maybe 1 motor blocked or damaged
                    if rot>90 and delta_a<5 :
                        rotProblCounterR+=1
                        if rotProblCounterR>90:
                            rotProblCounterR=0
                            warnings+="motR~?" + str(int(rot)) + "; " + str(int(delta_a))
                            AlertToSend |= (0x02)
                            wsm.set_alert(AlertToSend)
                            stallProtectionRight = 1
                            stallRightCounter = 0
                    else:
                        rotProblCounterR-=1
                        if rotProblCounterR<0:
                            rotProblCounterR=0
                    if rot<-90 and delta_a>-5 :
                        rotProblCounterL+=1
                        if rotProblCounterL>90:
                            rotProblCounterL=0
                            warnings+="motL~?" + str(int(rot)) + "; " + str(int(delta_a))
                            AlertToSend |= (0x04)
                            wsm.set_alert(AlertToSend)
                            stallProtectionLeft = 1
                            stallLeftCounter = 0
                    else:
                        rotProblCounterL-=1
                        if rotProblCounterL<0:
                            rotProblCounterL=0

                    if ctrlChanged==1:
                        warnings+="; ctrl changed"
                        ctrlChanged=0
                        
                    # vWind= int(math.sqrt((delta_lat)*(delta_lat) + (delta_lon)*(delta_lon)) *30.0) # wind estimation proportional to distance to goal
                    # estimated wind speed, resolution 0.1m/s
                    vWind= int(((mR_duty-1500)+(mL_duty-1500))/3*	kWind) # wind estimation proportional to motor speed
                    wsm.set_vwind(vWind)
                    dirGoal= int( math.degrees(math.atan2(-delta_lon,-delta_lat))) # estimated wind direction... simply direction to goal.
                    if dirGoal <0:
                        dirGoal+=360
                    angWind= 0.95*angWind+0.05*dirGoal  # simple low pass filter. requires propper reset and filter adjustment
                    wsm.set_ang_wind(int(angWind))

            if controlType ==3:   # GPS position control
                # limit current (amp) to limitAmp
                if amp > limitAmp:
                    tempMOTlimit-= 4		# rapidly decrease max mot speed, 37 @1s
                    if tempMOTlimit<15: # try to keep at least some motor speed
                            tempMOTlimit=15	
                    # if current not high anymore, above in the GPS code will indrease again 3 @1s
                    #decr=limitAmp/amp
                    #mR= mR * decr
                    #mL= mL * decr
                    warn=";%dA" %(int(amp))
                    warnings+=warn

                firstPosFix=1
                # position control (Astolfi+eurisitc+PID)
                integr_d=limitMotor(0.8*integr_d+0.2*distance,10)  # low pass distance as I term. and limit to 10
                alpha= set2Range(math.degrees(math.atan2(y_des-yy, x_des-xx))- relativeYaw) # angle to goal
                integr_a=limitMotor(0.95*integr_a+0.05*alpha,100)  # low pass angle as I term @20Hz
                delta_a=alpha-old_a
                old_a=alpha
                #if ((alpha>-100) and(alpha<100))or(distance>1.5):	# move forward
                if (forceForward==1) or ((alpha>-110) and(alpha<110))or(distance>1.2):	# move forward
                    forwardControl=1
                    if ((alpha<-50) or (alpha>50)):	# direction not good
                        if integr_d>2:
                            integr_d=2 # limit integral part
                    #vel=kd*distance + kdD*delta_d + kdI*integr_d - 2*math.fabs(alpha)
                    distance2=distance
                    if distance>20:
                        distance2=20
                    vel=kd*distance2 + kdD*delta_d+ kdD*delta_d2 + kdI*integr_d - 1*math.fabs(alpha)
                    if math.fabs(alpha) >80: # first rotate then advance
                        vel=0.2*vel
                    if vel<0:
                        vel=0
                else:
                    forwardControl=0
                    integr_d=0
                    alpha=set2Range(alpha-180)
                    #vel=kd*distance + kdD*delta_d + kdI*integr_d - 2*math.fabs(alpha)
                    vel=kd*distance + kdD*delta_d - 1*math.fabs(alpha)
                    if vel<0:
                        vel=0
                    vel= -vel # move backward
                vel=limitMotor(vel,tempMOTlimit)
                # slow accelerations
                vel= limitIncrement(vel, old_vel, 40*controlT) # 2@20Hz, 40 @1Hz
                if goalChangedCounter < 25*10: # active for about 10 seconds (control run @ 25 hz) after goal is changed from DB
                    goalChangedCounter = goalChangedCounter + 1
                    if (vel - old_vel) > SOFT_ACC_STEP: # Too big acceleration, avoid it to avoid consumption's peaks...in about 10 seconds it goes to max
                        vel = old_vel + SOFT_ACC_STEP
                    if (vel - old_vel) < -SOFT_ACC_STEP: # Too big deceleration, avoid it to avoid consumption's peaks...in about 10 seconds it goes to max
                        vel = old_vel - SOFT_ACC_STEP
                    if vel > 200:
                        vel = 200
                    if vel < -200:
                        vel = -200
                mR= vel
                mL= vel
                old_vel=vel
                
                rot=ka*alpha + kaD*delta_a + kaI*integr_a # PID controller
                rot=limitMotor(rot,MOTlimit)
                if distance<1:
                    rot=rot/2  # slower if close
                if forceForward==1: # Boa di traino...
                    if distance<3:
                        #rot=rot/2  # slower if close
                        mR= vel/2
                        mL= vel/2

                # rot= limitIncrement(rot, old_rot, 40*controlT) # better change rotation fast or slow??
                old_rot=rot
                mR += rot
                mL += -rot
                # if not too close, avoid turning on spot with negative motor speed
                if forwardControl==1 and distance>2.0 and vel<math.fabs(rot): # and math.fabs(alpha)<70:
                    if mR<0:
                        mL=mL-mR # add instead both speeds to 1 motor while the other at 0
                        mR=0
                    if mL<0:
                        mR=mR-mL
                        mL=0
                # 9mar larger 2x circle
                if distance < (2.0*GPSprecision*1.5): #(GPSprecision*1.5): # slower reaction zone 
                    coef=distance/(2.0*GPSprecision*1.5) #coef=distance/(GPSprecision*1.5)
                    mR=mR*coef
                    mL=mL*coef
                    # proportional vs 3 circles
                
                if 	magCal < 0: # security
                    mR=0
                    mL=0
                if 	mR<-60 : # avoid motor out of water
                    mR=-60
                if 	mL<-60 : # avoid motor out of water
                    mL=-60
                                    
                #if 	distance>50 : # security
                #	mR=0
                #	mL=0
                
                if distance > 2000:
                    disableControlAndStop = 1
                    if firstDistError == 1:
                        firstDistError = 0
                        warnings+="; too big dist "+str(int(distance))+"m"
                        audioErrorCounter = 199
                    mR = 0
                    mL = 0
                else:
                    disableControlAndStop = 0
                    firstDistError = 1

                # 1. Find the "worst" violation of the limits among the two motors if any (mR or mL above the max or below the min)
                # If mR is 300 and limit is 250, shift is 50.
                # If mL is -300 and limit is 250, shift is -50.
                shift = 0                
                # Check Right Motor
                if mR > MOTlimit:
                    shift = mR - MOTlimit
                elif mR < (-MOTlimit):
                    shift = mR + MOTlimit
                # Check Left Motor (and see if its violation is worse than the right one)
                if mL > MOTlimit:
                    if (mL - MOTlimit) > abs(shift):
                        shift = mL - MOTlimit
                elif mL < (-MOTlimit):
                    if abs(mL + MOTlimit) > abs(shift):
                        shift = mL + MOTlimit
                # 2. Apply the shift to both motors to preserve the rotation (mR - mL)
                mR -= shift
                mL -= shift
                # 3. Emergency individual clip in case the desired rotation difference itself is wider than the limited total motor span.
                # E.g. if the limits can only go from -250 to +250, the total "window" of power is 500 units, but the PID controller asks for a rotation that requires a difference of 600 units.
                mR = max(min(mR, MOTlimit), (-MOTlimit))
                mL = max(min(mL, MOTlimit), (-MOTlimit))

                # limitation from pitch
                if (pitch>22 and pitch<67) : # 
                    mR=mR *(67-pitch)/45
                    mL=mL *(67-pitch)/45
                if (pitch>-90 and pitch<-45): # 
                    mR=mR *(pitch+90)/45
                    mL=mL *(pitch+90)/45
                if (pitch>66 or pitch<-89):
                    mR=0
                    mL=0

                mR_duty=1500 + mR
                wsm.set_mr_duty(int(mR_duty))
                mL_duty=1500 + mL
                wsm.set_ml_duty(int(mL_duty))

                if (global_status_errors == 1) or (disableControlAndStop == 1):
                    audioErrorCounter = audioErrorCounter + 1;
                    if audioErrorCounter == 200: # play a sound every 10 seconds
                        audioErrorCounter = 0	
                        #audio_play_once("/home/pi/Desktop/boa/wav/status_error.wav")
        #         end control type 3


        #******** CONTROL STOP
            if controlType ==0:   # turn off motors
                mR=0
                mL=0
                old_vel=0
                old_rot=0
                mR_duty=1500
                mL_duty=1500
                wsm.set_mr_duty(int(mR_duty))
                wsm.set_ml_duty(int(mL_duty))
                vWind=-1
                wsm.set_vwind(vWind)
                angWind=-1
                wsm.set_ang_wind(angWind)
                headingDriftFiltered=0
                
            # fast LED flahes
            if fastFlash==1 and controlType==3 and distance<3:   # flash mode IN POSITION
                ## LED sequence: 1, 0, 0, 0, 1, 20x0  @55ms
                if led_phase==0 or led_phase==4:
                    strobo.duty_u16(ledPWM*256) # RPi code pwm was between 0..255, now the range is 0..65535
                else:
                    strobo.duty_u16(0) # PWM off
                led_phase+=1
                if led_phase>30:
                    led_phase=0			
            # fast LED flahes
            if fastFlash==1 and controlType==3 and distance>=3:   # flash mode IN MOVEMENT
                ## LED sequence: 1, 0, 0, 0, 1, 20x0  @55ms
                if led_phase==0 or led_phase==4 or led_phase==8:
                    strobo.duty_u16(ledPWM*256) # RPi code pwm was between 0..255, now the range is 0..65535
                else:
                    strobo.duty_u16(0) # PWM off
                led_phase+=1
                if led_phase>15:
                    led_phase=0			
            # fast LED flahes
            if fastFlash==1 and controlType!=3:   # flash mode IN STANDBY
                ## LED sequence: 1, 0, 0, 0, 1, 20x0  @55ms
                if led_phase==0:# or led_phase==4:
                    strobo.duty_u16(ledPWM*256) # RPi code pwm was between 0..255, now the range is 0..65535
                else:
                    strobo.duty_u16(0) # PWM off
                led_phase+=1
                if led_phase>30:
                    led_phase=0	        


        # #SERVO HANDLING
            if stallProtectionRight == 1:
                warnings += ";stallProtectionRight"
                PWMright.duty_ns(1500_000)     # 1500us stop
                stallRightCounter += 1
                if(stallRightCounter == 10):
                    stallProtectionRight = 0
            else:
                mR_duty=int(limitDuty(mR_duty))
                wsm.set_mr_duty(int(mR_duty))
                #mR_duty1= limitIncDec(mR_duty, last_mR_duty, 5) # 5@25Hz, 125 @1Hz
                mR_duty1= limitIncDec(mR_duty, last_mR_duty, 10) # 10@25Hz, 250 @1Hz
                updateMotorPwm(PWMright, mR_duty1, motRightInverted, 1480, 1525)
                last_mR_duty=mR_duty1
                
            if stallProtectionLeft == 1:
                warnings += ";stallProtectionLeft"
                PWMleft.duty_ns(1500_000)     # 1500us stop
                stallLeftCounter += 1
                if(stallLeftCounter == 10):
                    stallProtectionLeft = 0
            else:
                mL_duty=int(limitDuty(mL_duty))
                wsm.set_ml_duty(int(mL_duty))
                #mL_duty1= limitIncDec(mL_duty, last_mL_duty, 5) # 5@25Hz, 125 @1Hz
                mL_duty1= limitIncDec(mL_duty, last_mL_duty, 10) # 10@25Hz, 250 @1Hz
                updateMotorPwm(PWMleft, mL_duty1, motLeftInverted, 1485, 1525)
                last_mL_duty=mL_duty1
        
        #### ****** TASKS at 1Hz
            log_count = log_count + 1
            if log_count == 25:# each 25 times: 1Hz
                log_count = 0

                #stroboToggle = 1 - stroboToggle
                #if stroboToggle:
                #    strobo.on()
                #else:
                #    strobo.off()
                
                if adc != None:
                    try:
                        adc.gain = 1 # 1x 4.096V
                        volt = float(adc.read(4,0))
                    except:
                        volt = 0
                else:
                    volt = 0    
                volt = volt*ADC_TO_VOLT # conversione corretta? 
                wsm.set_volt(volt)
                #print("volt = " + str(volt))
                volt2=volt+0.07*amp # 0.04*amp
                battWarn, battStandby, battShutdown = BATT_THRESHOLDS.get(wsm.get_batt_type(), BATT_THRESHOLDS[16])
                if volt2<battWarn and volt!=0:
                    global_status_warnings |= (0x01)
                    # send a SMS
                    AlertToSend |= (0x08)  # bit4
                    wsm.set_alert(AlertToSend)
                else:
                    global_status_warnings &= ~(0x01)
                if volt2<battStandby and volt!=0:
                    print("standby because of low voltage")
                    warnings+=";standby because of low voltage\n"
                    # send a SMS
                    AlertToSend |= (0x08)  # bit4
                    wsm.set_alert(AlertToSend)
                    controlType =0   # turn off motors to save batteries
                    wsm.set_control_type(controlType) 
                    updateCntrOnDB=1
                    global_status_errors |= (0x04)
                else:
                    global_status_errors &= ~(0x04)
                if not bootWindowOver and time.ticks_diff(time.ticks_ms(), bootWindowStart) >= BATT_NO_SHUTDOWN_S*1000:
                    bootWindowOver = True
                if volt2<battShutdown and volt!=0 and not bootWindowOver:
                    # Shutdown postponed: the standby above already stopped the motors
                    if not shutdownPostponedLogged:
                        shutdownPostponedLogged = True
                        wsm.print_log("shutdown postponed (boot window)\n")
                        warnings+=";shutdown postponed (boot window)\n"
                elif volt2<battShutdown and volt!=0:
                    # send a SMS
                    AlertToSend |= (0x08)
                    wsm.set_alert(AlertToSend)
                    controlType =0   # should shutdown completely
                    updateCntrOnDB=1
                    wsm.set_control_type(controlType)            
                    wsm.print_log("shutdown\n")
                    print("shutdown")
                    # Power down first: it must not depend on the IMU. With bno at None (IMU missing or
                    # failed) bno.soft_reset() raises and the mark used to never power off, draining the
                    # battery below the safe voltage.
                    wsm.turn_off()
                    if bno != None:
                        try:
                            bno.soft_reset()
                        except Exception as e:
                            print("imu soft reset error: " + str(e))
                    #time.sleep(5) # wait to power off (must be < 10 seconds otherwise WDT will raise)

                if adc != None:
                    try:
                        adc.gain = 5 # 16x (0.256V)
                        amp = float(adc.read(4,1))
                        #print("amp adc = " + str(amp))
                        if conf_shunt_low == 1:
                            amp = amp*6.0                                  
                    except:
                        amp = 0.0
                else:
                    amp = 0.0
                #print("amp raw = " + str(amp))

                if(ampMeasureState == 0): # measuring base consumption
                    ampMeasureCount = ampMeasureCount - 1
                    if ampMeasureCount == 0:
                        ampMeasureCount = 1 # following measures done every second
                        wsm.print_log(str(ampMeasureNum) + ") I measure[V] = " + str(amp) + "\n")
                        #print(str(ampMeasureNum) + ") I measure[V] = " + str(amp) + "\n")
                        curr_amp = amp*ADC_TO_AMP
                        wsm.print_log(str(ampMeasureNum) + ") curr_amp = " + str(curr_amp) + "\n")
                        #print(str(ampMeasureNum) + ") curr_amp = " + str(curr_amp) + "\n")
                        diff_amp = curr_amp - base_consumption_amp
                        wsm.print_log(str(ampMeasureNum) + ") diff_amp = " + str(diff_amp) + "\n")
                        #print(str(ampMeasureNum) + ") diff_amp = " + str(diff_amp) + "\n")
                        amp_offset_temp = diff_amp*AMP_TO_ADC
                        wsm.print_log(str(ampMeasureNum) + ") amp_offset_raw = " + str(amp_offset_temp) + "\n")
                        #print(str(ampMeasureNum) + ") amp_offset_raw = " + str(amp_offset_temp) + "\n")
                        if amp_offset_temp < ampMeasureMin:
                            ampMeasureMin = amp_offset_temp                        
                        ampMeasureNum = ampMeasureNum + 1
                        if ampMeasureNum >= 5:
                            amp_offset_raw = ampMeasureMin
                            wsm.print_log("Final amp_offset_raw = " + str(amp_offset_raw) + "\n")
                            #print("Final amp_offset_raw = " + str(amp_offset_raw) + "\n")
                            ampMeasureState = 1 # normal measuring

                #amp_offset_raw = -200;
                amp -= amp_offset_raw
                #print("amp raw - offset = " + str(amp))
                if(amp < 0.0):
                    amp = 0.0
                amp = amp*ADC_TO_AMP
                #print("amp [A] = " + str(amp))
                wsm.set_amp(amp)
                mAh -= amp/3.6
                wsm.set_mah(mAh)

                #for val in delta_time:
                #    print(str(val)+",", end="")
                
                #print("max="+str(max_time)+",min="+str(min_time))
                #min_time = 1000000
                #max_time = 0
                
                # Buttons: a button held for more than 10 consecutive seconds is considered stuck and ignored until released
                if FIXButton.value()==0:
                    if fix_cnt == 10:
                        warnings+="; button FIX stuck, inhibited"
                        #print("fix inhibited")
                    if fix_cnt < 11:
                        fix_cnt += 1
                else:
                    if fix_cnt == 11:
                        warnings+="; button FIX re-enabled"
                        #print("fix re-enabled")
                    fix_cnt = 0
                if wsm.free_pressed():
                    if free_cnt == 10:
                        warnings+="; button FREE stuck, inhibited"
                        #print("free inhibited")
                    if free_cnt < 11:
                        free_cnt += 1
                else:
                    if free_cnt == 11:
                        warnings+="; button FREE re-enabled"
                        #print("free re-enabled")
                    free_cnt = 0
                if 0 < fix_cnt <= 10: # FIX BUTTON PUSHED
                    #print("fixPushed")
                    btnPushed = True
                    btnCounter = 0
                    idle_sec = 0 # someone is handling the mark
                    tones.stop() # restore the button tone
                    audio_en.on()
                    #print("button:GPSfix")
                # FIX button -> fix here
                    #audio_play_once("/home/pi/Desktop/boa/wav/button_feedback.wav")
                    controlType=3
                    wsm.set_control_type(controlType)
                    xx=0			# reset x y 
                    yy=0
                    wsm.set_start_lat(lat)
                    wsm.set_start_lon(lon)
                    x_des=0
                    y_des=0
                    goalChanged=1
                    wsm.set_goal_changed(1)
                    updateGoalOnDB=1
                    updateCntrOnDB=1
                    wsm.set_update_goal_on_db(updateGoalOnDB);
                    warnings+="; button FIX"
                    wsm.set_delta_lat(0)
                    wsm.set_delta_lon(0)
                    wsm.set_delta_lat_sim7600(0)
                    wsm.set_delta_lon_sim7600(0)                    
                if 0 < free_cnt <= 10: # FREE BUTTON PUSHED
                    #print("freePushed")
                    btnPushed = True
                    btnCounter = 0
                    idle_sec = 0 # someone is handling the mark
                    tones.stop() # restore the button tone
                    audio_en.on()
                    if controlType == 0: # Give audio status when "free" is pressed twice or more times.
                        if global_status_errors == 0:
                            if global_status_warnings == 0: # Status ok
                                #audio_play_once("/home/pi/Desktop/boa/wav/status_ok.wav")
                                warnings+="; status ok"
                            else: # Status warning
                                #audio_play_once("/home/pi/Desktop/boa/wav/status_warning.wav")
                                warnings+="; status warning" #print("status warning")
                        else: # Status error
                            #audio_play_once("/home/pi/Desktop/boa/wav/status_error.wav")
                            warnings+="; status error" #print("status error")
                    #else:
                        #audio_play_once("/home/pi/Desktop/boa/wav/button_feedback.wav")
                    controlType=0
                    wsm.set_control_type(controlType)
                    updateCntrOnDB=1
                    warnings+="; button FREE"

                # Inactivity beep: after 7 min with controlType 0 and motors stopped, 1 kHz for 1 s every 30 s.
                # It stops as soon as the mark is used again.
                if controlType == 0 and last_mR_duty == 1500 and last_mL_duty == 1500:
                    idle_sec += 1
                    if idle_sec >= IDLE_BEEP_START_S + IDLE_BEEP_PERIOD_S:
                        idle_sec = IDLE_BEEP_START_S # keep the counter bounded
                    if idle_sec == IDLE_BEEP_START_S and tones.seq == None:
                        tones.play(IDLE_BEEP)
                else:
                    if tones.seq is IDLE_BEEP:
                        tones.stop()
                    idle_sec = 0

                # GPS fix jingle: played when the fix becomes good (FixQuality > 1, same threshold as the LED
                # and the GPS warning). It plays again only after the fix has been lost for GPS_FIX_LOST_S.
                if FixQuality > 1:
                    if gpsFixLostSec >= GPS_FIX_LOST_S:
                        tones.play(GPS_FIX_JINGLE)
                    gpsFixLostSec = 0
                elif gpsFixLostSec < GPS_FIX_LOST_S:
                    gpsFixLostSec += 1

                # LED strong flash or sequence
                if fastFlash==0:
                    ## LED sequence: 0, 0, 1, GPSfix=2, magCal>1 
                    if led_phase==0:
                        strobo.duty_u16(0) # PWM off
                    if led_phase==1:
                        strobo.duty_u16(0) # PWM off
                    if led_phase==2:
                        strobo.duty_u16(65535) # PWM on
                    if (led_phase==3 and FixQuality<2):
                        strobo.duty_u16(0) # PWM off
                    if led_phase==4:
                        strobo.duty_u16(0) # PWM off
                        if magCal>1:
                            strobo.duty_u16(65535) # PWM on
                    led_phase+=1
                    if led_phase>4:
                        led_phase=0

                if isinstance(timeGPS, bytes):
                    #print("timeGPS is bytes")
                    timeGPSstr = timeGPS.decode('utf-8').split('.')[0]
                else:
                    #print("timeGPS is string")
                    timeGPSstr = timeGPS.split('.')[0]
                if timeGPSstr == "":
                    timeGPSstr = "000001"
                #print("timeGPStemp = " + timeGPSstr + ", len=" + str(len(timeGPSstr)) + ", isdigit=" + str(timeGPSstr.isdigit()))
                #localTime=int(timeGPS[0])*10+int(timeGPS[1])+int(timeGPS[2])*0.16+int(timeGPS[2])*0.166+int(timeGPS[2])*0.0166 # time in h decimal => old method from servo_demo.py
                if len(timeGPSstr)==6 and timeGPSstr.isdigit():
                    localTime = int(timeGPSstr[0:2]) + int(timeGPSstr[2:4])*0.0166						
                else:
                    localTime = 0
                #print("h decimal = " + str(localTime))            
                localTime+=lon/15 # UTC time + longitude delta
                if localTime>24:
                    localTime-=24
                if localTime<0:
                    localTime+=24
                day=date_month*30+date_day   # day of the year
                sunset=4+3*math.sin(day/365.0*3.14)			# very simple estimation of sunset or ~daylight
                if localTime>=(12-sunset) and localTime<=(12+sunset):
                    ledPWM=255		# max
                if localTime<=(12-sunset-3) or localTime>=(12+sunset+3):
                    ledPWM=5			# min./sto	
                if localTime>(12+sunset) and localTime<(12+sunset+3):
                    ledPWM=int(255-(250/3)*(localTime-(12+sunset))	)	# linear
                if localTime>(12-sunset-3) and localTime<(12-sunset):
                    ledPWM=int(5+(250/3)*(localTime-(12-sunset-3)))		# linear
                #print(day, sunset, localTime , ledPWM, timeGPS)                    

                #print("timeGPS =  " + str(timeGPS))
                #print("timeGPSstr = " + timeGPSstr)
                #print("%d" % (int(float(timeGPSstr))))

                # SEND MESSAGE
                long_message_count = long_message_count + 1
                if(long_message_count == 10): # every 10 seconds
                    long_message_count = 0
                    longMessage="%1.2f;%1.2f;%3.0f;(%d);%1.0f;%1.0f;%.1f;%.7f;%.7f;%d;%.0f;%.1f;%.2f;%.1f;%3.0f" % (xx,yy,heading, magCal,mR_duty-1500,mL_duty-1500, GPSprecision, lat, lon,int(float(timeGPSstr)),headingDriftFiltered,mAh,volt,amp,mag_degrees)
                else:
                    longMessage="%1.2f;%1.2f;%3.0f;%1.0f;%1.0f;%.0f;%.1f;%3.0f" % (xx,yy,heading, mR_duty-1500,mL_duty-1500,headingDriftFiltered,amp,mag_degrees)	
                #confidence
                #print(longMessage+warnings)
                
                #start = time.ticks_ms()
                #log_file.write(longMessage+warnings)
                #log_file.write("\r\n")
                #log_file.flush()
                #if worst_time > 40:                
                #avg_time = sum(delta_time) // len(delta_time)
                #warnings+="; " + str(worst_time) + "/" + str(avg_time)
                sum_loop_time = sum(delta_time)
                if sum_loop_time > LOOP_SLOW_AVG_MS * len(delta_time):
                    loop_slow_count += 1
                    now_ms = time.ticks_ms()
                    if not loop_slow_logged_once or time.ticks_diff(now_ms, loop_slow_last_log) >= LOOP_SLOW_LOG_PERIOD_MS:
                        wsm.print_log("slow loop: avg=%d ms, worst=%d ms, num cycles above=%d\r\n" % (sum_loop_time // len(delta_time), worst_time, loop_slow_count))
                        loop_slow_last_log = now_ms
                        loop_slow_logged_once = True
                        loop_slow_count = 0
                worst_time = 0
                wsm.print_log(longMessage+warnings +"\r\n")
                #delta = time.ticks_diff(time.ticks_ms(), start) # compute time difference
                #print("log write time = " + str(delta))
                
                warnings=""
                
                #print(delta_lat, delta_lon, heading, "[", magCal, lat, lon)

                # check if it is time and quality to save a IMU calibration
                if bno != None:
                    try:
                        if not bno.calibration_completed():
                            imu_cal_done_count = imu_cal_done_count + 1
                            if imu_cal_done_count == 5:#125: # If after 4 seconds calibration still not started, then resend command
                                imu_cal_done_count = 0
                                bno.calibration() # calibrate accel + mag
                                print("restart imu cal")
                        if confidence < IMU_GOOD_ACCURACY_THR:
                            if confidence < imu_best_confidence:
                                imu_save_cal_count = imu_save_cal_count + 1
                                if imu_save_cal_count == IMU_SAVE_CALIBRATION_DELAY:
                                    imu_save_cal_count = 0
                                    imu_best_confidence = confidence
                                    if imu_dev_used == USE_BNO085:
                                        bno.save_calibration_data()
                                    else:
                                        bno.calibration_save()
                                    print("calibration saved")
                            else:
                                imu_save_cal_count = 0    
                    except:
                        print("imu calib error")

        # end tasks at 1 Hz
        except Exception as e: # while loop general exception
            print("while loop error " + str(e))
            #sys.print_exception(e)
            wsm.print_log("while loop error " + str(e))

         



