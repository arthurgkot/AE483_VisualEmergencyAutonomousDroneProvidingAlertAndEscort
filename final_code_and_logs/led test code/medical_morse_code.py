
import time
import cflib.crtp
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie


###################################
# PARAMETERS

# use your own radio here 
uri = 'radio://0/13/2M/E7E7E7E7E7'

# Blue RGB values
red = 0
green = 225
blue = 0

# timing in seconds 
dot = 0.2
dash = 0.6
gap = 0.2


# LED CODE

cflib.crtp.init_drivers()

with SyncCrazyflie(uri) as scf:
    cf = scf.cf

    # Set LED color
    cf.param.set_value('ring.solidRed', str(red))
    cf.param.set_value('ring.solidGreen', str(green))
    cf.param.set_value('ring.solidBlue', str(blue))

    time.sleep(0.2)

    # Flash LEDs
    def flash(duration):
        cf.param.set_value('ring.effect', '7') #<-- Allows for solid color, in this case purple 
        time.sleep(duration) #pause 
        cf.param.set_value('ring.effect', '0') # <--- stops led, so lights off
        time.sleep(gap) #pause 

    try:
        while True:
            print('Medical Morse Code') #<-- so we know its running

            # M: 2 dashes
            for i in range(2): #<-- 3 flashses 
                flash(dash) # interval 

            #time.sleep(0.4) #pause but in traditional SOS is all together w/o any pauses 

            # E: one dot
            for i in range(1): #<-- 3 flashses 
                 flash(dot) # interval 
            #time.sleep(0.4)

            # D: dash_dot_dot
            for i in range(1): # <-- 3 flashes 
                flash(dash) #interval
                flash(dot)
                flash(dot)
            #time.sleep(0.4)
    

    except KeyboardInterrupt:
        print('Stopping SOS') #<-- so when cntrl c we know it ends 

    finally:
        cf.param.set_value('ring.effect', '0')