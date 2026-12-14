###################################
# IMPORTS

import json
import os
from ae483.clients import QualisysClient
from ae483.myclients import MyCrazyflieClient
import time 

###################################
# PARAMETERS

# -- PROBABLY THE SAME FOR EVERY FLIGHT IN LABS 1-10 --

# Specify the uri of the drone to which you want to connect (if your radio
# channel is X, the uri should be 'radio://0/X/2M/E7E7E7E7E7')
uri = 'radio://0/13/2M/E7E7E7E7E7'

# Specify the name of the rigid body that corresponds to your active marker
# deck in the motion capture system. If your marker deck number is X, this name
# should be 'marker_deck_X'.
marker_deck_name = 'marker_deck_60'

# Specify the marker IDs that correspond to your active marker deck in the
# motion capture system. If your marker deck number is X, these IDs should be
# [X + 1, X + 2, X + 3, X + 4]. They are listed in clockwise order (viewed
# top-down), starting from the front.
marker_deck_ids = [61, 62, 63, 64]

# -- MAY CHANGE FROM FLIGHT TO FLIGHT --

# Specify whether or not to use the motion capture system
use_mocap = True

# Specify whether or not to use a custom controller
use_controller = True

# Specify whether or not to use a custom observer
use_observer = True

# Specify the name of the file in which to save flight data
data_filename = 'hardware_data.json'

# Specify the name of the file from which to read control gains, or None if
# this flight does not use a custom controller. This file is written by your
# design notebook.
gains_filename = 'gains.json' if use_controller else None

# Specify the variables you want to log at 100 Hz from the drone
variables = [
    # State estimates (custom observer)
    'ae483log.p_x',
    'ae483log.p_y',
    'ae483log.p_z',
    'ae483log.psi',
    'ae483log.theta',
    'ae483log.phi',
    'ae483log.v_x',
    'ae483log.v_y',
    'ae483log.v_z',
    # State estimates (default observer)
    'stateEstimate.x',
    'stateEstimate.y',
    'stateEstimate.z',
    'stateEstimate.yaw',
    'stateEstimate.pitch',
    'stateEstimate.roll',
    'stateEstimate.vx',
    'stateEstimate.vy',
    'stateEstimate.vz',
    # Measurements
    'ae483log.w_x',
    'ae483log.w_y',
    'ae483log.w_z',
    'ae483log.n_x',
    'ae483log.n_y',
    'ae483log.r',
    'ae483log.a_z',
    # Desired position (custom controller)
    'ae483log.p_x_des',
    'ae483log.p_y_des',
    'ae483log.p_z_des',
    # Desired position (default controller)
    'ctrltarget.x',
    'ctrltarget.y',
    'ctrltarget.z',
    # Motor power commands
    'ae483log.m_1',
    'ae483log.m_2',
    'ae483log.m_3',
    'ae483log.m_4',
    # Mocap
    'ae483log.p_x_mocap',
    'ae483log.p_y_mocap',
    'ae483log.p_z_mocap',
    'ae483log.psi_mocap',
    'ae483log.theta_mocap',
    'ae483log.phi_mocap',
    # Battery Voltage
    'pm.vbat',
]


###################################
# FLIGHT CODE

# Read control gains, if this flight uses a custom controller. The date is
# printed so that you notice if you are about to fly with gains from an
# earlier design that you forgot to export.
gains = None
gains_created = None
if gains_filename is not None:
    with open(gains_filename, 'r') as f:
        gains_file = json.load(f)
    gains = gains_file['gains']
    gains_created = gains_file['created']
    print(f'Using {len(gains)} gains from {gains_filename}, written {gains_created}')

# Create and start the client that will connect to the drone
drone_client = MyCrazyflieClient(
    uri,
    use_controller=use_controller,
    use_observer=use_observer,
    marker_deck_ids=marker_deck_ids if use_mocap else None,
    variables=variables,
)

# Create this now so that it always exists, even if we never get far enough to
# connect to the motion capture system
mocap_client = None

# Everything from here until "finally" is what happens during your flight. If
# anything goes wrong - including if you press Ctrl-C - the code in the
# "finally" block still runs, stopping the motors, disarming the drone, and
# disconnecting.
try:
    # Wait until the client is fully connected to the drone and until the state
    # estimate has had time to converge
    drone_client.wait_until_ready()

    # Send the control gains to the drone and confirm they arrived. This does
    # nothing if gains is None. It happens before the motion capture system is
    # started so that as little time as possible passes between the start of
    # motion capture data and the start of flight - the smaller that gap, the
    # easier it is to align the two sets of data afterward.
    drone_client.set_gains(gains)

    # Create and start the client that will connect to the motion capture system
    if use_mocap:
        mocap_client = QualisysClient([{'name': marker_deck_name, 'callback': drone_client.send_pose}])

    # Arm the drone. Brushless drones will not spin their motors until they are
    # armed. Brushed drones do not need to be armed, but arming them does no
    # harm, so the same flight code works for both.
    # drone_client.arm()

    # Wait for motion capture position data
    start_time = time.monotonic()

    x0 = None
    y0 = None
    z0 = None

    while time.monotonic() - start_time < 10.0:

        # Retrieve the latest motion capture data
        mocap_data = mocap_client.data.get(marker_deck_name, {})

        # Check whether position data is available
        if mocap_data:
            x_data = mocap_data.get('x', [])
            y_data = mocap_data.get('y', [])
            z_data = mocap_data.get('z', [])

            if len(x_data) > 0 and len(y_data) > 0 and len(z_data) > 0:
                x0 = x_data[-1]
                y0 = y_data[-1]
                z0 = z_data[-1]
                break

        time.sleep(0.01)

    # Make sure valid position data was received
    if x0 is None or y0 is None or z0 is None:
        raise ValueError(
            'Motion capture failed to provide position data within 10 seconds.'
        )

    print(f'Initial position: x={x0}, y={y0}, z={z0}')

    # Pause before takeoff
    drone_client.stop(1.0)
    # Graceful takeoff
    drone_client.move(x0, y0, z0+0.20, 0.0, 1.0)
    drone_client.move(x0, y0, z0+0.35, 0.0, 1.0)
    drone_client.move(x0, y0, z0+0.50, 0.0, 1.0)
    drone_client.move(x0, y0, z0+0.75, 0.0, 1.0)
    drone_client.move(x0, y0, z0+1.00, 0.0, 1.0)
    drone_client.move(x0, y0, z0+1.25, 0.0, 1.0)
    drone_client.move(x0, y0, z0+1.50, 0.0, 1.0)
    drone_client.set_led_color(0, 0, 225) # Set LED ring to blue
    # Leg 1: Move 1.00 m in x to (-1.00, 0.00)
    drone_client.move_smooth([x0, y0, z0+1.50], [x0-1.00, y0, z0+1.50], 0.0, 3.0)
    drone_client.move(x0-1.00, y0, z0+1.50, 0.0, 1.5)

    # Leg 2: move to (-1.00, -0.50)
    drone_client.move_smooth([x0-1.00, y0, z0+1.50], [x0-1.00, y0-0.50, z0+1.50], 0.0, 2.0)

    # Hover Location 1 (Cyan Marker 1 - 90 deg turn)
    drone_client.start_led_seq('storm_sos')
    drone_client.move(x0-1.00, y0-0.50, z0+1.50, 0.0, 10.0)
    drone_client.stop_led_seq()

    # Leg 3: Turn 90 deg left, move 0.50 m South to (-1.50, -0.50)
    drone_client.move_smooth([x0-1.00, y0-0.50, z0+1.50], [x0-1.50, y0-0.50, z0+1.50], 0.0, 2.0)

    # Hover Location 2 (Cyan Marker 2 - 90 deg turn)
    drone_client.start_led_seq('storm_sos')
    drone_client.move(x0-1.50, y0-0.50, z0+1.50, 0.0, 10.0)
    drone_client.stop_led_seq()

    # Leg 4: Turn 90 deg right, move 0.50 m West to (-1.50, -1.00)
    drone_client.move_smooth([x0-1.50, y0-0.50, z0+1.50], [x0-1.50, y0-1.00, z0+1.50], 0.0, 2.0)

    # Hover Location 3 (Cyan Marker 3 - 120 deg interior angle turn)
    drone_client.start_led_seq('storm_sos')
    drone_client.move(x0-1.50, y0-1.00, z0+1.50, 0.0, 10.0)
    drone_client.stop_led_seq()

    # Leg 5: Final diagonal approach (0.30 m West, 0.52 m North to (-0.98, -1.30))
    drone_client.move_smooth([x0-1.50, y0-1.00, z0+1.50], [x0-0.98, y0-1.30, z0+1.50], 0.0, 2.5)

    # End Location: Hover briefly at exit before landing
    drone_client.start_led_seq('storm_sos')
    drone_client.move(x0-0.98, y0-1.30, z0+1.50, 0.0, 10.0)    
    drone_client.stop_led_seq()

    # Graceful landing
    drone_client.move(x0-0.98, y0-1.30, z0+1.50, 0.0, 1.0)
    drone_client.move(x0-0.98, y0-1.30, z0+1.25, 0.0, 1.0)
    drone_client.move(x0-0.98, y0-1.30, z0+1.00, 0.0, 1.0)
    drone_client.move(x0-0.98, y0-1.30, z0+0.75, 0.0, 1.0)
    drone_client.move(x0-0.98, y0-1.30, z0+0.50, 0.0, 1.0)
    drone_client.move(x0-0.98, y0-1.30, z0+0.35, 0.0, 1.0)
    drone_client.move(x0-0.98, y0-1.30, z0+0.20, 0.0, 1.0)

    # Pause after landing
    drone_client.stop(1.0)

except KeyboardInterrupt:
    print('\nInterrupted - stopping the motors and saving whatever data were collected.')

finally:
    # Stop the motors, disarm, and disconnect from the drone. Each step is
    # guarded so that a failure in one of them cannot prevent the others - and,
    # in particular, cannot prevent your flight data from being saved.
    try:
        drone_client.close()
    except Exception as e:
        print(f'Error while closing the connection to the drone: {e}')

    # Disconnect from the motion capture system
    if mocap_client is not None:
        try:
            mocap_client.close()
        except Exception as e:
            print(f'Error while closing the connection to the motion capture system: {e}')

    # Assemble flight data from both clients. The gains are saved along with the
    # data, so that every flight says for itself which controller flew it.
    data = {}
    data['gains'] = drone_client.gains
    data['gains_created'] = gains_created if drone_client.gains is not None else None
    data['use_controller'] = use_controller
    data['drone'] = drone_client.data
    data['mocap'] = mocap_client.data.get(marker_deck_name, {}) if use_mocap and mocap_client is not None else {}
    data['bodies'] = mocap_client.data if use_mocap and mocap_client is not None else {}

    # Write flight data to a file. We write to a temporary file first and then
    # rename it, which is an operation the operating system does all at once.
    # That way, if anything interrupts the writing, you are left with your
    # previous data file rather than with a half-written one that cannot be
    # read at all.
    temporary_filename = data_filename + '.partial'
    with open(temporary_filename, 'w') as outfile:
        json.dump(data, outfile, sort_keys=False)
    os.replace(temporary_filename, data_filename)
    print(f'Wrote flight data to {data_filename}')
