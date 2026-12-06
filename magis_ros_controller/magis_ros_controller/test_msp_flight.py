#!/usr/bin/env python3
import time
import threading
import signal
import sys
from MSP_comms.plutoComms import COMMS


class PlutoMSPTest:
    def __init__(self):
        signal.signal(signal.SIGINT, self.shutdown_handler)

        print("Connecting to Simulated Pluto MagisV2 FC at 127.0.0.1:2323...")
        self.comms = COMMS(IP='127.0.0.1', Port=2323, debug=False, key_file='')

        self.IMUQueue = []
        self.imuLock = threading.Lock()
        self.commandLock = threading.Lock()

        self.writeThread = threading.Thread(target=self.comms.write, args=[self.commandLock])
        self.readThread = threading.Thread(target=self.comms.read, args=[self.IMUQueue, self.imuLock])
        self.writeThread.start()
        self.readThread.start()
        print("MSP Read/Write Threads Started at 25 Hz!")

    def set_rc(self, roll=1500, pitch=1500, throttle=1500, yaw=1500, aux4=1500):
        self.commandLock.acquire()
        self.comms.paramsSet["Roll"] = int(roll)
        self.comms.paramsSet["Pitch"] = int(pitch)
        self.comms.paramsSet["Throttle"] = int(throttle)
        self.comms.paramsSet["Yaw"] = int(yaw)
        self.comms.paramsSet["Aux4"] = int(aux4)
        self.commandLock.release()

    def print_telemetry(self, stage_name):
        self.imuLock.acquire()
        if len(self.IMUQueue) > 0:
            latest = self.IMUQueue[-1]
            print(
                f"[{stage_name:12s}] "
                f"MSP_ATTITUDE -> Roll: {latest['Roll']:6.1f} deg | "
                f"Pitch: {latest['Pitch']:6.1f} deg | "
                f"Yaw: {latest['Yaw']:6.1f} deg | "
                f"ToF Alt: {latest['Altitude']:5.2f} m"
            )
            self.IMUQueue.clear()
        self.imuLock.release()

    def run_flight_test(self):
        print("\n1. Arming drone (Aux4=1500, Throttle=1000)...")
        for _ in range(20):
            self.set_rc(roll=1500, pitch=1500, throttle=1000, yaw=1500, aux4=1500)
            self.print_telemetry("ARMED_IDLE")
            time.sleep(0.1)

        print("\n2. Lifting off (Throttle=1545, Level Roll/Pitch=1500)...")
        for _ in range(30):
            self.set_rc(roll=1500, pitch=1500, throttle=1545, yaw=1500, aux4=1500)
            self.print_telemetry("CLIMBING")
            time.sleep(0.1)

        print("\n3. Hovering with IMU + Mag Attitude Stabilization (Throttle=1525)...")
        for _ in range(40):
            self.set_rc(roll=1500, pitch=1500, throttle=1525, yaw=1500, aux4=1500)
            self.print_telemetry("HOVER")
            time.sleep(0.1)

        print("\n4. Testing Forward Pitch Command (Pitch=1580)...")
        for _ in range(15):
            self.set_rc(roll=1500, pitch=1580, throttle=1528, yaw=1500, aux4=1500)
            self.print_telemetry("PITCH_FWD")
            time.sleep(0.1)

        print("\n5. Re-leveling (Roll=1500, Pitch=1500)...")
        for _ in range(20):
            self.set_rc(roll=1500, pitch=1500, throttle=1525, yaw=1500, aux4=1500)
            self.print_telemetry("RE-LEVEL")
            time.sleep(0.1)

        print("\n6. Landing & Disarming...")
        for _ in range(25):
            self.set_rc(roll=1500, pitch=1500, throttle=1420, yaw=1500, aux4=1500)
            self.print_telemetry("LANDING")
            time.sleep(0.1)

        self.set_rc(roll=1500, pitch=1500, throttle=1000, yaw=1500, aux4=1000)
        time.sleep(0.5)
        self.cleanup()

    def cleanup(self):
        print("Closing MSP connection...")
        self.comms.readLoop = False
        self.comms.writeLoop = False
        time.sleep(0.1)
        self.writeThread.join(timeout=1.0)
        self.readThread.join(timeout=1.0)
        self.comms.mySocket.close()
        sys.exit(0)

    def shutdown_handler(self, sig, frame):
        print("\nCtrl+C detected! Disarming and closing...")
        self.set_rc(roll=1500, pitch=1500, throttle=1000, yaw=1500, aux4=1000)
        time.sleep(0.2)
        self.cleanup()


if __name__ == '__main__':
    tester = PlutoMSPTest()
    tester.run_flight_test()
