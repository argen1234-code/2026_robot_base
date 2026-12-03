import os
import serial
import time
class kws_mic:
    def __init__(self, port,kwsquence, baudrate=115200, timeout=1):

        self.ser = None
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.running = False
        self.kws_queue = kwsquence
    def open(self):
        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout
            )
            if self.ser.is_open:
                print(f"serial {self.port} open", flush=True)
                self.running = True
        except Exception as e:
            print(f"open serial fail: {e}", flush=True)

    def close(self):
        if self.ser and self.ser.is_open:
            self.running = False
            self.ser.close()
            print(f"serial {self.port} close")

    def send_data(self, data):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(data.encode('utf-8')) 
            except Exception as e:
                print(f"send fial: {e}")

    def receive_data(self):
        buffer = bytearray()
        while self.running:
            if self.ser and self.ser.is_open:
                try:
                    data = self.ser.read(max(1, self.ser.in_waiting))
                    if data:
                        buffer.extend(data)
                        while len(buffer) >= 5:
                            if (buffer[:2] == b'\xaa\x55' and
                                    1 <= buffer[2] <= 6 and buffer[3:5] == b'\x00\xfb'):
                                print("kws detected", flush=True)
                                self.kws_queue.put("resonse_1")
                                del buffer[:5]
                            else:
                                del buffer[0]

                except Exception as e:
                    print(f"recvice fail: {e}")
                    time.sleep(0.1)
            else:
                time.sleep(0.1)


