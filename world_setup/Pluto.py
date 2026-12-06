import socket

try:
    import msp_auth
except ImportError:
    from world_setup import msp_auth
from threading import Thread, Lock, Event
import time
from typing import Optional, List, Dict, Union, Any

TRIM_MAX = 1000
TRIM_MIN = -1000
MSP_HEADER_IN = "244d3c"

BATTERY_MAX_VOLTAGE = 4.2
BATTERY_IDLE_VOLTAGE = 3.7
BATTERY_CRITICAL_VOLTAGE = 3.0
BATTERY_DEFAULT_CAPACITY_MAH = 600


MSP_FC_VERSION = 3
MSP_RAW_IMU = 102
MSP_RC = 105
MSP_ATTITUDE = 108
MSP_ALTITUDE = 109
MSP_ANALOG = 110
MSP_SET_RAW_RC = 200
MSP_ACC_CALIBRATION = 205
MSP_MAG_CALIBRATION = 206
MSP_SET_MOTOR = 214
MSP_SET_ACC_TRIM = 239
MSP_ACC_TRIM = 240
MSP_EEPROM_WRITE = 250
MSP_SET_POS = 216
MSP_SET_COMMAND = 217
MSP_SET_1WIRE = 243
MSP_VARIO = 122
RETRY_COUNT = 3

class Pluto:
    def __init__(self, ip='192.168.4.1', port=23, key_file=msp_auth.DEFAULT_KEY_FILE):
        self.key_file = key_file
        self.rcRoll = 1500
        self.rcPitch = 1500
        self.rcThrottle = 1500
        self.rcYaw = 1500
        self.rcAUX1 = 1500
        self.rcAUX2 = 1000
        self.rcAUX3 = 1500
        self.rcAUX4 = 1000
        self.command_type = 0
        self.droneRC = [1500, 1500, 1500, 1500, 1500, 1000, 1500, 1000]
        
        self.NONE_COMMAND = 0
        self.TAKE_OFF = 1
        self.LAND = 2
        
        self.connected = False
        self.cam_connected = False
        self.TCP_IP = ip
        self.TCP_PORT = port
        
        self.MSP_Protocol_Version = 1
        
        self.vBatComp = 0
        self.mAmpRaw = 0
        self.mAhDrawn = 0
        self.mAhRemain = 0
        self.soc_Fused = 0
        self.auto_LandMode = 0
        
        self.bytevbat = 0
        self.pMeterSum = 0
        self.rssi = 0
        self.amperage = 0
        
        self._lock = Lock()
        self._stop_event = Event()
        self.thread = None
        self.client = None
        
        self.dev_mode_enabled = False
        self.debug_buffer = bytearray()


    def start_write_function(self):
        if self.thread is None or not self.thread.is_alive():
            self._stop_event.clear()
            self.thread = Thread(target=self.write_function, daemon=True)
            self.thread.start()
        
    def connect(self) -> None:
        if not self.connected:
            self.client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.client.settimeout(5.0)
            try:
                self.client.connect((self.TCP_IP, self.TCP_PORT))
                self.client = msp_auth.SignedSocket.wrap(self.client, msp_auth.key_from_path(self.key_file),
                                                         batch_s=0.02)
                self.client.settimeout(1.0)
                self.connected = True
                print(f"Connected to drone at {self.TCP_IP}:{self.TCP_PORT}")
                self.start_write_function()
            except socket.timeout:
                print(f"Connection timeout: Unable to connect to {self.TCP_IP}:{self.TCP_PORT}")
                self.connected = False
            except Exception as e:
                print(f"Error connecting to server: {e}")
                self.connected = False

    def disconnect(self) -> None:
        if self.connected:
            self.connected = False
            self._stop_event.set()
            
            if self.thread and self.thread.is_alive():
                self.thread.join(timeout=1.0)
            
            if self.client:
                try:
                    self.client.close()
                except Exception:
                    pass
            
            print("Disconnected from drone")

    def cam(self) -> None:
        self.TCP_IP = '192.168.0.1'
        self.TCP_PORT = 9060
        self.camera_mode = True
        
    def arm(self) -> None:
        print("Arming")
        with self._lock:
            self.rcRoll = 1500
            self.rcYaw = 1500
            self.rcPitch = 1500
            self.rcThrottle = 1000
            self.rcAUX4 = 1500

    def box_arm(self) -> None:
        print("boxarm")
        with self._lock:
            self.rcRoll = 1500
            self.rcYaw = 1500
            self.rcPitch = 1500
            self.rcThrottle = 1800
            self.rcAUX4 = 1500

    def disarm(self) -> None:
        print("Disarm")
        with self._lock:
            self.rcThrottle = 1300
            self.rcAUX4 = 1200

    def devOn(self) -> None:
        print("Developer mode ON")
        with self._lock:
            self.rcAUX2 = 1500
        self.dev_mode_enabled = True
        
    def devOff(self) -> None:
        print("Developer mode OFF")
        with self._lock:
            self.rcAUX2 = 1000
        self.dev_mode_enabled = False
        
    def forward(self) -> None:
        print("Forward")
        with self._lock:
            self.rcPitch = 1600

    def backward(self) -> None:
        print("Backward")
        with self._lock:
            self.rcPitch = 1300

    def left(self) -> None:
        print("Left Roll")
        with self._lock:
            self.rcRoll = 1200

    def right(self) -> None:
        print("Right Roll")
        with self._lock:
            self.rcRoll = 1600

    def left_yaw(self) -> None:
        print("Left Yaw")
        with self._lock:
            self.rcYaw = 1300

    def right_yaw(self) -> None:
        print("Right Yaw")
        with self._lock:
            self.rcYaw = 1600

    def reset(self) -> None:
        print("Reset RC")
        with self._lock:
            self.rcRoll = 1500
            self.rcThrottle = 1500
            self.rcPitch = 1500
            self.rcYaw = 1500
            self.command_type = self.NONE_COMMAND

    def increase_height(self) -> None:
        print("Increasing height")
        with self._lock:
            self.rcThrottle = 1800

    def decrease_height(self) -> None:
        print("Decreasing height")
        with self._lock:
            self.rcThrottle = 1300

    def take_off(self) -> None:
        print("Take off")
        self.disarm()
        self.box_arm()
        with self._lock:
            self.command_type = self.TAKE_OFF

    def land(self) -> None:
        print("Land")
        with self._lock:
            self.command_type = self.LAND

    def rc_values(self) -> list[int]:
        return [self.rcRoll, self.rcPitch, self.rcThrottle, self.rcYaw,
                self.rcAUX1, self.rcAUX2, self.rcAUX3, self.rcAUX4]

    def motor_speed(self, index: int, value: int) -> None:
        print(f"Set motor {index} speed to {value}")
        if 0 <= index < 4:
            motor_speeds = [1000, 1000, 1000, 1000]
            motor_speeds[index] = value
            
            self.send_request_msp(self.create_packet_msp(MSP_SET_MOTOR, motor_speeds))
        else:
            print("Invalid motor index. Must be between 0 and 3.")

    def trim(self, roll: int, pitch: int) -> None:
        roll = max(min(roll, TRIM_MAX), TRIM_MIN)
        pitch = max(min(pitch, TRIM_MAX), TRIM_MIN)
        
        self.send_request_msp(self.create_packet_msp(MSP_ACC_TRIM, [roll, pitch]))
            
    def send_request_msp(self, data):
       if self.connected:
           self.client.send(bytes.fromhex(data))
       else:
           if not hasattr(self, 'connection_error_logged'):
               print("Error: Not connected to server")
               self.connection_error_logged = True

    def create_packet_msp(self, msp, payload):
        bf = ""
        bf += MSP_HEADER_IN

        checksum = 0
        if (msp == MSP_SET_COMMAND):
            pl_size = 1
        else:
            pl_size = len(payload) * 2

        bf += '{:02x}'.format(pl_size & 0xFF)
        checksum ^= pl_size

        bf += '{:02x}'.format(msp & 0xFF)
        checksum ^= msp

        for k in payload:
            if (msp == MSP_SET_COMMAND):
                bf += '{:02x}'.format(k & 0xFF)
                checksum ^= k & 0xFF
            else:
                bf += '{:02x}'.format(k & 0xFF)
                checksum ^= k & 0xFF
                bf += '{:02x}'.format((k >> 8) & 0xFF)
                checksum ^= (k >> 8) & 0xFF

        bf += '{:02x}'.format(checksum)

        return bf

    def send_request_msp_set_raw_rc(self, channels):
        self.send_request_msp(self.create_packet_msp(MSP_SET_RAW_RC, channels))

    def send_request_msp_set_command(self, command_type):
        self.send_request_msp(self.create_packet_msp(MSP_SET_COMMAND, [command_type]))

    def send_request_msp_get_debug(self, requests):
        for i in range(len(requests)):
            self.send_request_msp(self.create_packet_msp(requests[i], []))

    def send_request_msp_set_acc_trim(self, trim_roll, trim_pitch):
        self.send_request_msp(self.create_packet_msp(MSP_ACC_TRIM, [trim_roll, trim_pitch]))

    def send_request_msp_acc_trim(self):
        if self.connected:
            self.send_request_msp(self.create_packet_msp(MSP_ACC_TRIM, []))
        else:
            print("Error: Not connected to server")

    def send_request_msp_eeprom_write(self):
        self.send_request_msp(self.create_packet_msp(MSP_EEPROM_WRITE, []))

    def send_request_msp_set_motor(self, motor_speeds):
        self.send_request_msp(self.create_packet_msp(MSP_SET_MOTOR, motor_speeds))

    def write_function(self):
        requests = [MSP_RC, MSP_ATTITUDE, MSP_RAW_IMU, MSP_ALTITUDE, MSP_ANALOG]
        self.send_request_msp_acc_trim()

        while self.connected and not self._stop_event.is_set():
            with self._lock:
                self.droneRC[:] = self.rc_values()
                cmd_to_send = self.command_type
                if cmd_to_send != self.NONE_COMMAND:
                    self.command_type = self.NONE_COMMAND

            self.send_request_msp_set_raw_rc(self.droneRC)
            self.send_request_msp_get_debug(requests)
            if cmd_to_send != self.NONE_COMMAND:
                self.send_request_msp_set_command(cmd_to_send)

            time.sleep(0.022)

    def get_height(self) -> float:
        self.send_request_msp(self.create_packet_msp(MSP_ALTITUDE, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 109:
                j += 1
            if j + 3 < len(data):
                height = self.read16(data[j + 1:j + 3])
                print(f"height: {height} cm")
                return height
        return 0.0

    def get_vario(self):
        self.send_request_msp(self.create_packet_msp(MSP_ALTITUDE, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 109:
                j += 1
            if j + 7 < len(data):
                return self.read16(data[j + 5:j + 7])

    def get_roll(self) -> float:
        self.send_request_msp(self.create_packet_msp(MSP_ATTITUDE, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 108:
                j += 1
            if j + 3 < len(data):
                roll = self.read16(data[j + 1:j + 3]) / 10
                print(f"roll: {roll} degrees")
                return roll
        return 0.0

    def get_pitch(self) -> float:
        self.send_request_msp(self.create_packet_msp(MSP_ATTITUDE, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 108:
                j += 1
            if j + 5 < len(data):
                pitch = self.read16(data[j + 3:j + 5]) / 10
                print(f"pitch: {pitch} degrees")
                return pitch
        return 0.0

    def get_yaw(self) -> float:
        self.send_request_msp(self.create_packet_msp(MSP_ATTITUDE, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 108:
                j += 1
            if j + 7 < len(data):
                yaw = self.read16(data[j + 5:j + 7])
                print(f"yaw: {yaw} degrees")
                return float(yaw)
        return 0.0

    def get_acc_x(self) -> int:
        self.send_request_msp(self.create_packet_msp(MSP_RAW_IMU, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 102:
                j += 1
            if j + 3 < len(data):
                return self.read16(data[j + 1:j + 3])
        return 0

    def get_acc_y(self) -> int:
        self.send_request_msp(self.create_packet_msp(MSP_RAW_IMU, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 102:
                j += 1
            if j + 5 < len(data):
                return self.read16(data[j + 3:j + 5])
        return 0

    def get_acc_z(self) -> int:
        self.send_request_msp(self.create_packet_msp(MSP_RAW_IMU, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 102:
                j += 1
            if j + 7 < len(data):
                return self.read16(data[j + 5:j + 7])
        return 0

    def get_gyro_x(self) -> int:
        self.send_request_msp(self.create_packet_msp(MSP_RAW_IMU, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 102:
                j += 1
            if j + 9 < len(data):
                return self.read16(data[j + 7:j + 9])
        return 0

    def get_gyro_y(self) -> int:
        self.send_request_msp(self.create_packet_msp(MSP_RAW_IMU, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 102:
                j += 1
            if j + 11 < len(data):
                return self.read16(data[j + 9:j + 11])
        return 0

    def get_gyro_z(self) -> int:
        self.send_request_msp(self.create_packet_msp(MSP_RAW_IMU, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 102:
                j += 1
            if j + 13 < len(data):
                return self.read16(data[j + 11:j + 13])
        return 0

    def get_mag_x(self) -> int:
        self.send_request_msp(self.create_packet_msp(MSP_RAW_IMU, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 102:
                j += 1
            if j + 15 < len(data):
                return self.read16(data[j + 13:j + 15])
        return 0

    def get_mag_y(self) -> int:
        self.send_request_msp(self.create_packet_msp(MSP_RAW_IMU, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 102:
                j += 1
            if j + 17 < len(data):
                return self.read16(data[j + 15:j + 17])
        return 0

    def get_mag_z(self) -> int:
        self.send_request_msp(self.create_packet_msp(MSP_RAW_IMU, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 102:
                j += 1
            if j + 19 < len(data):
                return self.read16(data[j + 17:j + 19])
        return 0

    def calibrate_acceleration(self) -> None:
        self.send_request_msp(self.create_packet_msp(MSP_ACC_CALIBRATION, []))

    def calibrate_magnetometer(self) -> None:
        self.send_request_msp(self.create_packet_msp(MSP_MAG_CALIBRATION, []))

    def get_battery(self) -> float:
        self.send_request_msp(self.create_packet_msp(MSP_ANALOG, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 110:
                j += 1
            if j + 1 < len(data):
                return self.read8(data[j + 1]) / 10.0
        return 0.0

    def get_battery_percentage(self) -> float:
        self.send_request_msp(self.create_packet_msp(MSP_ANALOG, []))
        for _ in range(RETRY_COUNT):
            data = self.receive_packet()
            j = 0
            while j < len(data) and data[j] != 110:
                j += 1
            if j + 1 < len(data):
                voltage = self.read8(data[j + 1]) / 10.0
                percentage = ((voltage - 3.7) / (4.2 - 3.7)) * 100
                return max(0.0, min(100.0, percentage))
        return 0.0
            

    def receive_packet(self):
        try:
            data = self.client.recv(4096)
            if not data:
                return b''
            
            if self.dev_mode_enabled:
                self.check_and_print_debug_msg(data)
                
            return data
        except socket.timeout:
            return b''
        except Exception as e:
            if self.connected:
                print(f"Receive error: {e}")
            return b''

    def check_and_print_debug_msg(self, data: bytes) -> None:
        if not self.dev_mode_enabled or not data:
            return
        self.debug_buffer.extend(data)
        
        if len(self.debug_buffer) > 4096:
             self.debug_buffer = self.debug_buffer[-2048:]
            
        while True:
            idx_msp = self.debug_buffer.find(b'$D')
            
            idx_newline = -1
            try:
                for i in range(len(self.debug_buffer)):
                    if self.debug_buffer[i] == 10:
                        idx_newline = i
                        break
            except Exception:
                pass

            
            if idx_msp != -1:
                if idx_newline != -1 and idx_newline < idx_msp:
                    line_data = self.debug_buffer[:idx_newline+1]
                    try:
                        line = line_data.decode('utf-8', errors='ignore').strip()
                        if line and len(line) > 1 and not line.startswith('$'):
                            print(f"[SERIAL] {line}")
                    except Exception: pass
                    self.debug_buffer = self.debug_buffer[idx_newline+1:]
                    continue

                if idx_msp + 3 <= len(self.debug_buffer):
                    payload_size = self.debug_buffer[idx_msp+2]
                    total_packet_size = 4 + payload_size
                    
                    if idx_msp + total_packet_size <= len(self.debug_buffer):
                        payload = self.debug_buffer[idx_msp+3 : idx_msp+3+payload_size]
                        try:
                            debug_msg = payload.decode('utf-8', errors='ignore').strip()
                            if debug_msg and not debug_msg.startswith('~'):
                                timestamp = time.strftime("%H:%M:%S")
                                print(f"[DEBUG {timestamp}] {debug_msg}")
                        except Exception:
                            pass
                        
                        self.debug_buffer = self.debug_buffer[idx_msp + total_packet_size:]
                        continue
                    else:
                        break
                else:
                    break
            
            elif idx_newline != -1:
                line_data = self.debug_buffer[:idx_newline+1]
                try:
                    line = line_data.decode('utf-8', errors='ignore').strip()
                    if line and len(line) > 1:
                        if not line.startswith('$M'): 
                             print(f"[SERIAL] {line}")
                except Exception: pass
                self.debug_buffer = self.debug_buffer[idx_newline+1:]
                continue
                
            break

    def read16(self, arr):
        if (arr[1] & 0x80) == 0:
            return (arr[1] << 8) + (arr[0] & 0xff)
        else:
            return (-65535 + (arr[1] << 8) + (arr[0] & 0xff))
    
    def read8(self, value):
        return value & 0xFF

    
    def get_analog_telemetry(self):
        data = self.receive_packet()
        i = 0
        
        while i < len(data) and data[i] != MSP_ANALOG:
            i += 1
        
        if i >= len(data):
            return None
        
        telemetry = {}
        
        if self.MSP_Protocol_Version == 1:
            if i + 11 < len(data):
                self.vBatComp = self.read16(data[i + 1:i + 3])
                self.mAmpRaw = self.read16(data[i + 3:i + 5])
                self.mAhDrawn = self.read16(data[i + 5:i + 7])
                self.mAhRemain = self.read16(data[i + 7:i + 9])
                self.soc_Fused = self.read8(data[i + 9])
                self.auto_LandMode = self.read8(data[i + 10])
                
                telemetry = {
                    'vBatComp': self.vBatComp / 1000.0,
                    'mAmpRaw': self.mAmpRaw,
                    'mAhDrawn': self.mAhDrawn,
                    'mAhRemain': self.mAhRemain,
                    'soc_Fused': self.soc_Fused,
                    'auto_LandMode': self.auto_LandMode,
                    'protocol_version': 1
                }
        else:
            if i + 7 < len(data):
                self.bytevbat = self.read8(data[i + 1])
                self.pMeterSum = self.read16(data[i + 2:i + 4])
                self.rssi = self.read16(data[i + 4:i + 6])
                self.amperage = self.read16(data[i + 6:i + 8])
                
                telemetry = {
                    'bytevbat': self.bytevbat / 10.0,
                    'pMeterSum': self.pMeterSum,
                    'rssi': self.rssi,
                    'amperage': self.amperage,
                    'protocol_version': self.MSP_Protocol_Version
                }
        
        return telemetry
    
    def get_battery_voltage_compensated(self) -> float:
        self.get_analog_telemetry()
        if self.MSP_Protocol_Version == 1:
            return self.vBatComp / 1000.0
        else:
            return self.bytevbat / 10.0

    def get_current_mA(self) -> int:
        self.get_analog_telemetry()
        if self.MSP_Protocol_Version == 1:
            return self.mAmpRaw
        else:
            return self.amperage

    def get_capacity_drawn_mAh(self) -> int:
        self.get_analog_telemetry()
        return self.mAhDrawn

    def get_capacity_remaining_mAh(self) -> int:
        self.get_analog_telemetry()
        return self.mAhRemain

    def get_state_of_charge(self) -> int:
        self.get_analog_telemetry()
        return self.soc_Fused

    def get_auto_land_status(self) -> int:
        self.get_analog_telemetry()
        return self.auto_LandMode
    
    def get_rssi(self):
        self.get_analog_telemetry()
        return self.rssi
    
    def get_power_meter_sum(self):
        self.get_analog_telemetry()
        return self.pMeterSum
    
    def get_battery_info(self) -> Optional[Dict[str, Union[str, int, float, str]]]:
        telemetry = self.get_analog_telemetry()
        if not telemetry:
            return None
            
        if self.MSP_Protocol_Version == 1:
             return {
                'voltage': f"{telemetry['vBatComp']:.2f}V",
                'current': f"{telemetry['mAmpRaw']}mA",
                'capacity_drawn': f"{telemetry['mAhDrawn']}mAh",
                'capacity_remaining': f"{telemetry['mAhRemain']}mAh",
                'state_of_charge': f"{telemetry['soc_Fused']}%",
                'auto_land_mode': telemetry['auto_LandMode'],
                'protocol': "V1 (Enhanced)"
            }
        else:
             return {
                'voltage': f"{telemetry['bytevbat']:.2f}V",
                'current': f"{telemetry.get('amperage', 0)}mA",
                'rssi': telemetry['rssi'],
                'power_sum': telemetry['pMeterSum'],
                'protocol': "Legacy"
            }
    
    def get_battery_level_status(self) -> str:
        soc = self.get_state_of_charge()
        
        if soc >= 70:
            return 'FULL'
        elif soc >= 40:
            return 'TWO_BAR'
        elif soc >= 20:
            return 'ONE_BAR'
        else:
            return 'EMPTY'
    
    def get_auto_land_status_text(self) -> str:
        auto_land = self.get_auto_land_status()
        
        if auto_land == 0:
            return 'NORMAL'
        elif auto_land == 1:
            return 'LOW_BATTERY_WARNING'
        elif auto_land == 2:
            return 'AUTO_LANDING'
        else:
            return f'UNKNOWN_{auto_land}'
    
    def is_battery_critical(self) -> bool:
        soc = self.get_state_of_charge()
        return soc < 20
    
    def is_battery_low(self) -> bool:
        soc = self.get_state_of_charge()
        return soc < 40
    
    def should_auto_land(self) -> bool:
        return self.auto_LandMode == 2
    
    def get_battery_status_summary(self) -> Dict[str, Union[str, bool, List[str]]]:
        if self.MSP_Protocol_Version != 1:
            return {
                'error': 'Enhanced telemetry only available in Protocol V1',
                'voltage': self.get_battery_voltage_compensated(),
                'protocol': self.MSP_Protocol_Version
            }
        
        voltage = self.get_battery_voltage_compensated()
        soc = self.get_state_of_charge()
        capacity_remaining = self.get_capacity_remaining_mAh()
        battery_level = self.get_battery_level_status()
        auto_land_status = self.get_auto_land_status_text()
        
        if battery_level == 'FULL':
            icon = '🔋'
        elif battery_level == 'TWO_BAR':
            icon = '🔋'
        elif battery_level == 'ONE_BAR':
            icon = '🪫'
        else:
            icon = '🪫'
        
        warnings = []
        if auto_land_status == 'AUTO_LANDING':
            warnings.append('⚠️ AUTO LANDING IN PROGRESS!')
        elif auto_land_status == 'LOW_BATTERY_WARNING':
            warnings.append('⚠️ LOW BATTERY - Please Land')
        
        if soc < 20:
            warnings.append('🔴 CRITICAL - Land Immediately!')
        elif soc < 40:
            warnings.append('🟡 LOW - Consider Landing')
        
        return {
            'icon': icon,
            'voltage': f"{voltage:.2f}V",
            'soc': f"{soc}%",
            'capacity_remaining': f"{capacity_remaining}mAh",
            'battery_level': battery_level,
            'auto_land_status': auto_land_status,
            'warnings': warnings,
            'is_critical': self.is_battery_critical(),
            'is_low': self.is_battery_low(),
            'should_auto_land': self.should_auto_land()
        }
