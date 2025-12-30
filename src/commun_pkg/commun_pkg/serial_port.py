# serial_port.py
import threading
import queue
import serial

# Change absolute imports to relative imports
from . import crc
from . import converts

# ... rest of the file remains the same ...


# import threading

# import crc
# import queue

# import serial

# import converts



seq = 0
sleep_time = 0.1
SOF = b'\xA5'



def Add_SOF(length: int) -> bytes:
    buff = SOF + converts.int22bytes(length)+converts.int21bytes(seq)
    crc_buff = crc.GetCRC8CheckSum(buff)
    crc_buff = converts.int21bytes(crc_buff)
    buff = buff + crc_buff
    return buff

def Add_TOF(buff: bytes) -> bytes:
    return converts.int22bytes(crc.GetCRC16CheckSum(buff))

def Add_SOF_CX() -> bytes:
    return SOF

def Add_TOF_CX(buff:bytes) -> bytes:
    return converts.int21bytes(crc.GetCRC8CheckSum(buff))

class serial_port:
    def __init__(self, port: str,rx_able:bool = True,tx_able:bool = True,transmit_callback_func=None,receive_callback_func = None) -> None:
        '''init a serial port'''
        self.sp = serial.Serial(port, baudrate=115200)
        self.receive_callback_func = receive_callback_func
        self.transmit_callback_func = transmit_callback_func
        self.stop_event = threading.Event()
        if rx_able == True:
            self.rx_buff = queue.Queue()
            self.rx_thread = threading.Thread(target=self.__receive_thread,args=(self.stop_event,),daemon=True)
            self.rx_thread.start()
        if tx_able == True:
            self.tx_buff = queue.Queue()
            self.tx_thread = threading.Thread(target=self.__write_thread,args=(self.stop_event,),daemon=True)
            self.tx_thread.start()

    def read_rx(self,timeout = 500) -> bytes:
        buff = self.rx_buff.get(timeout)
        return buff

    def write_tx(self, message: bytes) -> None:
        if self.sp.is_open == False:
            self.sp.open()
        self.tx_buff.put(message)

    def __write_thread(self,stop_event:threading.Event):
        while self.sp.is_open == False:
            pass
        print('transmit thread is running')
        while True:
            buff = self.tx_buff.get()
            buff = Add_SOF_CX() + buff
            print(Add_TOF_CX(buff))
            buff = buff + Add_TOF_CX(buff)
            print(buff)
            self.sp.write(buff)
            self.sp.flushOutput()
            if self.transmit_callback_func != None:
                self(self.transmit_callback_func(buff))
            if stop_event.is_set():
                break
        print('stopping transmit thread')
            

    def __private_get_a_frame(self):
        sof = bytes()
        buff = bytes()
        # sof = self.sp.read(1)
        buff = self.sp.read(61)
        tof = self.sp.read(1)
        if converts.hex2int8(tof) == crc.GetCRC8CheckSum(SOF+buff):
            self.receive_callback_func(buff)
        # if sof[3] == crc.GetCRC8CheckSum(SOF+sof[:3]):
        #     length = sof[1] << 8 | sof[0]
        #     buff = self.sp.read(length+4)
        #     if self.decode_func != None:
        #         self.receive_callback_func(buff)

    def __receive_thread(self,stop_event:threading.Event):
        print('receive thread is running')
        while True:
            buff = self.sp.read(1)
            if buff == SOF:
                self.__private_get_a_frame()
            if stop_event.is_set():
                break
        print('stopping receive thread')