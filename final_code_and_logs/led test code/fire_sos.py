
import time
import cflib.crtp
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie


###################################
# PARAMETERS

# use your own radio here 
uri = 'radio://0/13/2M/E7E7E7E7E7'

# Purple RGB values
red = 180
green = 0
blue = 255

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
            print('Fire SOS') #<-- so we know its running

            # S: three short flashes
            for i in range(3): #<-- 3 flashses 
                flash(dot) # interval 

            #time.sleep(0.4) #pause but in traditional SOS is all together w/o any pauses 

            # O: three long flashes
            for i in range(3): # <-- 3 flashes 
                flash(dash) #interval

           #time.sleep(0.4) #pause but in traditional SOS is all together w/o any pauses 

            # S: three short flashes
            for i in range(3):
                flash(dot)

            #time.sleep(1.2) #pause but in traditional SOS is all together w/o any pauses 

    except KeyboardInterrupt:
        print('Stopping SOS') #<-- so when cntrl c we know it ends 

    finally:
        cf.param.set_value('ring.effect', '0')
