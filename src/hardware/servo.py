import RPi.GPIO as GPIO
import time
import argparse  
import json
import os
import sys  

# Configure GPIO mode.
GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)

# GPIO pins used by the servo channels.
SERVO_PIN = 23
SERVO_PIN_2 = 24
SERVO_PIN_3 = 13
SERVO_PIN_4 = 5
SERVO_PIN_5 = 6
# SERVO_PIN = 12
# SERVO_PIN_2 = 19
# SERVO_PIN_3 = 16
# SERVO_PIN_4 = 5
# SERVO_PIN_5 = 6
GPIO.setup(SERVO_PIN, GPIO.OUT)
GPIO.setup(SERVO_PIN_2, GPIO.OUT)
GPIO.setup(SERVO_PIN_3, GPIO.OUT)
GPIO.setup(SERVO_PIN_4, GPIO.OUT)
GPIO.setup(SERVO_PIN_5, GPIO.OUT)

# Configure PWM at 50 Hz.
pwm = GPIO.PWM(SERVO_PIN, 50)
pwm.start(0)
pwm2 = GPIO.PWM(SERVO_PIN_2, 50)
pwm2.start(0)
pwm3 = GPIO.PWM(SERVO_PIN_3, 50)
pwm3.start(0)
pwm4 = GPIO.PWM(SERVO_PIN_4, 50)
pwm4.start(0)
pwm5 = GPIO.PWM(SERVO_PIN_5, 50)
pwm5.start(0)

class ServoController():
    def __init__(self):
        self.servo_pins = [SERVO_PIN, SERVO_PIN_2, SERVO_PIN_3, SERVO_PIN_4, SERVO_PIN_5]
        self.servo_index = 0  
        self.servo_count = 0  
        self.servo_states = {str(pin): False for pin in self.servo_pins}  
        self.pin_mapping = {
            SERVO_PIN: "Servo 1",
            SERVO_PIN_2: "Servo 2",
            SERVO_PIN_3: "Servo 3",
            SERVO_PIN_4: "Servo 4",
            SERVO_PIN_5: "Servo 5"
        }
        
        self.number_to_pin = {
            1: SERVO_PIN,
            2: SERVO_PIN_2,
            3: SERVO_PIN_3,
            4: SERVO_PIN_4,
            5: SERVO_PIN_5
        }
        self.state_file_path = os.path.join(os.path.dirname(__file__), 'servo_state.json')
        self._load_state()

    def _load_state(self):
        """Load servo state from file if it exists"""
        try:
            if os.path.exists(self.state_file_path):
                with open(self.state_file_path, 'r') as f:
                    data = json.load(f)
                    self.servo_count = data.get('count', 0)
                    self.servo_states = data.get('states', self.servo_states)
                    print(f"Loaded servo state: {self.servo_count} servos triggered")
        except Exception as e:
            print(f"Error loading servo state: {e}")

    def _save_state(self):
        """Save servo state to file"""
        try:
            with open(self.state_file_path, 'w') as f:
                json.dump({
                    'count': self.servo_count,
                    'states': self.servo_states
                }, f)
        except Exception as e:
            print(f"Error saving servo state: {e}")

    # Control a servo angle.
    def set_angle(self, angle=90, pin_number=SERVO_PIN):
        
        if pin_number == SERVO_PIN:
            pwm_obj = pwm
        elif pin_number == SERVO_PIN_2:
            pwm_obj = pwm2
        elif pin_number == SERVO_PIN_3:
            pwm_obj = pwm3
        elif pin_number == SERVO_PIN_4:
            pwm_obj = pwm4
        elif pin_number == SERVO_PIN_5:
            pwm_obj = pwm5
        else:
            print(f"No servo found on pin {pin_number}")
            return
            
        duty_cycle = angle / 18 + 2.5  # Convert angle to duty cycle.
        pwm_obj.ChangeDutyCycle(duty_cycle)
        time.sleep(0.5)
        pwm_obj.ChangeDutyCycle(0)  # Reduce servo jitter.

        
        if angle == 90 and not self.servo_states.get(str(pin_number), False):
            self.servo_states[str(pin_number)] = True
            self.servo_count += 1
            servo_name = self.pin_mapping.get(pin_number, f"Servo pin {pin_number}")
            print(f"{servo_name} triggered. Total triggered servos: {self.servo_count}")
            self._save_state()
        elif angle == 0 and self.servo_states.get(str(pin_number), True):
            self.servo_states[str(pin_number)] = False
            if self.servo_count > 0:
                self.servo_count -= 1
            servo_name = self.pin_mapping.get(pin_number, f"Servo pin {pin_number}")
            print(f"{servo_name} returned to the initial position. Total triggered servos: {self.servo_count}")
            self._save_state()

    def angle90(self, pin_number=SERVO_PIN):
        servo_name = self.pin_mapping.get(pin_number, f"Servo pin {pin_number}")
        print(f"Rotating {servo_name} to angle 90 degrees...")
        self.set_angle(90, pin_number)
        # time.sleep(5)
        
    def angle0(self, pin_number=SERVO_PIN):
        servo_name = self.pin_mapping.get(pin_number, f"Servo pin {pin_number}")
        print(f"Rotating {servo_name} back to 0 degrees...")
        self.set_angle(0, pin_number)
        # time.sleep(3)

    def run(self, pin_number=SERVO_PIN):
        # self.angle0(pin_number)
        self.angle90(pin_number)
        # time.sleep(3)
        # self.angle0(pin_number)
        
    
    def run_all_servos(self):
        # servo_pins = [SERVO_PIN, SERVO_PIN_2, SERVO_PIN_3, SERVO_PIN_4, SERVO_PIN_5]
        
        
        # for pin in servo_pins:
        #     self.angle0(pin)
        #     time.sleep(0.1)
        
        
        # for pin in servo_pins:
        #     self.angle90(pin)
        #     time.sleep(1)
        
        # for pin in servo_pins:
        #     self.angle0(pin)
        #     # time.sleep(0.1)
        self.set_angle(0, SERVO_PIN)
        self.set_angle(0, SERVO_PIN_2)
        self.set_angle(0, SERVO_PIN_3)
        self.set_angle(0, SERVO_PIN_4)
        self.set_angle(0, SERVO_PIN_5)
        time.sleep(2)

        self.set_angle(90, SERVO_PIN)
        self.set_angle(90, SERVO_PIN_2)
        self.set_angle(90, SERVO_PIN_3)
        self.set_angle(90, SERVO_PIN_4)
        self.set_angle(90, SERVO_PIN_5)
        time.sleep(5)

    def run_next_servo(self):
        """
        Run servos in sequence; each call controls the next servo.
        """
        pin = self.servo_pins[self.servo_index]
        servo_name = self.pin_mapping.get(pin, f"Servo {self.servo_index + 1}")
        print(f"Running {servo_name} (pin {pin})")
        # self.angle0(pin)
        # time.sleep(1)
        self.angle90(pin)
        # time.sleep(1)
        self.servo_index = (self.servo_index + 1) % len(self.servo_pins)
        
    def set_all_servos_angle(self, angle):
        """
        Set all servos to the specified angle
        """
        print(f"Setting all servos to angle {angle} degrees...")
        for pin in self.servo_pins:
            self.set_angle(angle, pin)
            time.sleep(0.2)  
            
    def get_servo_status(self):
        """
        Display the status of all servos
        """
        status_str = "Servo status:\n"
        for pin in self.servo_pins:
            servo_name = self.pin_mapping.get(pin, f"Servo pin {pin}")
            status = "triggered" if self.servo_states.get(str(pin), False) else "not triggered"
            status_str += f"- {servo_name}: {status}\n"
        status_str += f"Total triggered servos: {self.servo_count}/{len(self.servo_pins)}"
        print(status_str)
        return status_str
    
    def get_stt(self):
        """
        Return the current servo status
        """
        return {
            'count': self.servo_count,
            'states': self.servo_states
        }
        
    def reset_servo_count(self):
        """
        Reset the servo counter and states
        """
        self.servo_count = 0
        self.servo_states = {str(pin): False for pin in self.servo_pins}
        self._save_state()
        print("Servo counter reset to 0 and all servo states reset")
    
    def get_pin_from_servo_number(self, servo_number):
        """
        Convert servo number (1-5) to the corresponding GPIO pin
        """
        pin = self.number_to_pin.get(servo_number)
        if pin is None:
            print(f"Error: No servo number found {servo_number}. Enter a number from 1 to 5.")
            return None
        return pin

    def cleanup(self):
        """
        Clean up resources and stop PWM before exiting
        """
        try:
            
            self._save_state()
            
            
            
            try:
                if pwm is not None:
                    pwm.ChangeDutyCycle(0)
                if pwm2 is not None:
                    pwm2.ChangeDutyCycle(0)
                if pwm3 is not None:
                    pwm3.ChangeDutyCycle(0)
                if pwm4 is not None:
                    pwm4.ChangeDutyCycle(0)
                if pwm5 is not None:
                    pwm5.ChangeDutyCycle(0)
                
                time.sleep(0.1)  
            except:
                pass
                
            
            
            print("GPIO cleaned up")
        except Exception as e:
            print(f"Warning during GPIO cleanup: {e}")
            


if __name__ == "__main__":
    
    parser = argparse.ArgumentParser(description='Servo control')
    parser.add_argument('--angle', '--angel', type=int, default=None, 
                        help='Angle for all servos (0-180 degrees)')
    parser.add_argument('--status', action='store_true',
                        help='Display the status of all servos')
    parser.add_argument('--reset', action='store_true',
                        help='Reset the servo counter to 0')
    
    parser.add_argument('--servo', type=int, choices=range(1, 6),
                       help='Select a specific servo to control (1-5)')
    parser.add_argument('--servo-angle', type=int, choices=range(0, 181),
                       help='Angle for the selected servo (0-180 degrees)')
    args = parser.parse_args()
    
    servo = ServoController()
    
    try:
        
        if args.status:
            servo.get_servo_status()
            servo.cleanup()
            
            sys.exit(0)
        
        
        if args.reset:
            servo.reset_servo_count()
            servo.cleanup()
            
            sys.exit(0)
        
        
        if args.servo is not None:
            pin = servo.get_pin_from_servo_number(args.servo)
            if pin is not None:
                servo_name = servo.pin_mapping.get(pin, f"Servo {args.servo}")
                if args.servo_angle is not None:
                    print(f"Control {servo_name} (pin {pin}) to angle {args.servo_angle} degrees")
                    servo.set_angle(args.servo_angle, pin)
                else:
                    
                    print(f"Control {servo_name} (pin {pin}) to angle 90 degrees (trigger)")
                    servo.angle90(pin)
                servo.cleanup()
                
                sys.exit(0)
        
        
        if args.angle is not None:
            if 0 <= args.angle <= 180:
                servo.set_all_servos_angle(args.angle)
                print(f"Set all servos to angle {args.angle} degrees")
            else:
                print(f"Error: Angle must be in the range 0-180 degrees")
            
            servo.cleanup()
            
            sys.exit(0)
        
        
        while True:
            servo.run_next_servo()
            
    except KeyboardInterrupt:
        print("Program interrupted by user")
    except Exception as e:
        print(f"Error: {e}")
    finally:
        servo.cleanup()
        
