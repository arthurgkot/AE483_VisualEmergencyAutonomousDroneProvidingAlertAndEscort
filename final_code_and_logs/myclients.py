"""Client code that you write."""

import time
import numpy as np
from ae483.clients import CrazyflieClient
import threading
from cflib.crazyflie.mem import MemoryElement


class MyCrazyflieClient(CrazyflieClient):
    DOT = 0.5
    DASH = 1.5
    GAP = 0.2
    BREAK = 0.5
    PAUSE = 1.2

    def _set_led_color(self, color):
        """Select virtual-memory mode and remember the color for flashes."""
        self.cf.param.set_value('ring.effect', '13')
        memories = self.cf.mem.get_mems(MemoryElement.TYPE_DRIVER_LED)
        if not memories:
            raise RuntimeError('LED ring memory is unavailable.')
        self.led_memory = memories[0]
        self.led_color = color

    def set_led_color(self, red, green, blue):
        """Set every LED in the ring to an RGB color and leave it on."""
        self._set_led_color((red, green, blue))
        for led in self.led_memory.leds:
            led.set(r=red, g=green, b=blue)
        self.led_memory.write_data(None)

    def _flash(self, duration):
        try:
            red, green, blue = self.led_color
            for led in self.led_memory.leds:
                led.set(r=red, g=green, b=blue)
            self.led_memory.write_data(None)
            time.sleep(duration)
            for led in self.led_memory.leds:
                led.set(r=0, g=0, b=0)
            self.led_memory.write_data(None)
            time.sleep(self.GAP)
        except KeyError:
            pass

    def _storm_sos_sequence(self):
        try:
            self._set_led_color((0, 0, 225))
            # time.sleep(self.GAP)
            while not self.stop_led_flag.is_set():
                for _ in range(3):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DOT)
                for _ in range(3):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DASH)
                for _ in range(3):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DOT)
                time.sleep(self.PAUSE)
        except (KeyError, RuntimeError):
            print("WARNING: LED Ring deck not detected.")
        finally:
            try:
                self.cf.param.set_value('ring.effect', '0')
            except KeyError:
                pass

    def _storm_morse_sequence(self):
        try: 
            self._set_led_color((225, 0, 0))
            time.sleep(self.GAP)

            while not self.stop_led_flag.is_set():
                for _ in range(3):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DOT)
                for _ in range(1):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DASH)
                for _ in range(3):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DASH)
        except (KeyError, RuntimeError):
            print("WARNING: LED Ring deck not detected.")
        finally:
            try:
                self.cf.param.set_value('ring.effect', '0')
            except KeyError:
                pass
            
    def _medical_sos_sequence(self):
        try:
            self._set_led_color((0, 225, 0))
            time.sleep(self.GAP)

            while not self.stop_led_flag.is_set():
                for _ in range(3):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DOT)
                time.sleep(self.BREAK)
                for _ in range(3):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DASH)
                time.sleep(self.BREAK)
                for _ in range(3):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DOT)
                time.sleep(self.PAUSE)
        except (KeyError, RuntimeError):
            print("WARNING: LED Ring deck not detected.")
        finally:
            try:
                self.cf.param.set_value('ring.effect', '0')
            except KeyError:
                pass

    def _medical_morse_sequence(self):
        try: 
            self._set_led_color((0, 225, 0))
            time.sleep(self.GAP)
            while not self.stop_led_flag.is_set():
                for _ in range(2):
                    self._flash(self.DASH)
                time.sleep(self.BREAK)
                for _ in range(1):
                    self._flash(self.DOT)
                time.sleep(self.BREAK)
                for _ in range(1):
                    self._flash(self.DASH)
                    self._flash(self.DOT)
                    self._flash(self.DOT)
                time.sleep(self.PAUSE)
        except (KeyError, RuntimeError):
            print("WARNING: LED Ring deck not detected.")
        finally:
            try:
                self.cf.param.set_value('ring.effect', '0')
            except KeyError:
                pass

    def _fire_morse_sequence(self):
        try:
            self._set_led_color((180, 0, 255))
            time.sleep(0.2)

            while not self.stop_led_flag.is_set():
                for _ in range(1):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DOT)
                    self._flash(self.DOT)
                    self._flash(self.DASH)
                    self._flash(self.DOT)
                time.sleep(self.BREAK)
                for _ in range(1):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DOT)
                    self._flash(self.DOT)
                time.sleep(self.BREAK)
                for _ in range(1):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DOT)
                time.sleep(self.PAUSE)
        except (KeyError, RuntimeError):
            print("WARNING: LED Ring deck not detected.")
        finally:
            try:
                self.cf.param.set_value('ring.effect', '0')
            except KeyError:
                pass

    def _fire_sos_sequence(self):
        try:
            self._set_led_color((180, 0, 255))
            time.sleep(0.2)

            # Loop continuously until we signal it to stop
            while not self.stop_led_flag.is_set():
                # S: three short flashes
                for _ in range(3):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DOT)
                
                # O: three long flashes
                for _ in range(3):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DASH)
                
                # S: three short flashes
                for _ in range(3):
                    if self.stop_led_flag.is_set(): break
                    self._flash(self.DOT)
                
                time.sleep(self.PAUSE) # Pause between full SOS calls

        except (KeyError, RuntimeError):
            print("WARNING: LED Ring deck not detected.")
        finally:
            try:
                self.cf.param.set_value('ring.effect', '0')
            except KeyError:
                pass
    
    def start_led_seq(self, sequence_name):
        """Starts the looping LED sequence."""
        sequences = {
            'fire_sos': self._fire_sos_sequence,
            'fire_morse': self._fire_morse_sequence,
            'medical_sos': self._medical_sos_sequence,
            'medical_morse': self._medical_morse_sequence,
            'storm_sos': self._storm_sos_sequence,
            'storm_morse': self._storm_morse_sequence
        }

        if sequence_name not in sequences:
            print(f"WARNING!!!! Unknown LED sequence '{sequence_name}")
            return
        
        self.stop_led_flag = threading.Event()
        self.led_thread = threading.Thread(target=sequences[sequence_name])
        self.led_thread.start()

    def stop_led_seq(self):
        """Signals the background thread to stop and waits for it to finish."""
        if hasattr(self, 'stop_led_flag'):
            self.stop_led_flag.set() # Flip the switch to stop the while loop
            self.led_thread.join(timeout=1.0) # Wait up to 1 second for it to shut off cleanly

    def move_smooth(self, p_inW_1, p_inW_2, yaw, v):
        print(f'Move smoothly from {p_inW_1} to {p_inW_2} at {v} meters / second')

        p_inW_1 = np.array(p_inW_1) + [0., 0., 0.]
        p_inW_2 = np.array(p_inW_2) + [0., 0., 0.]

        d = np.linalg.norm(p_inW_2 - p_inW_1)               # FIXME (A) — distance from p_inW_1 to p_inW_2
        dt = d/v              # FIXME (B) — time to travel that distance at speed v

        start_time = time.time()
        while True:
            t = time.time()
            if t < start_time : 
                s = 0
            elif start_time <= t <= start_time + dt :
                s = (t - start_time)/dt           # FIXME (C) — fraction of the distance travelled by time t
            else:
                s = 1
            p_inW_des = (1 - s)*p_inW_1 + s*p_inW_2   # FIXME (D) — desired position at time t

            self.cf.commander.send_position_setpoint(
                p_inW_des[0], p_inW_des[1], p_inW_des[2], yaw
            )

            if s >= 1:
                return
            else:
                time.sleep(0.1)
