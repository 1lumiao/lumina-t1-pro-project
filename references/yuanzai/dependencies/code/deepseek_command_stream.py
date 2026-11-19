"""Periodic publisher independent of ROS subscription/service callback scheduling."""
import threading
import time


class CommandStream:
    def __init__(self,publish,on_error,period=.01,clock=time.monotonic):
        self.publish,self.on_error,self.period,self.clock=publish,on_error,period,clock
        self.stop_event=threading.Event()
        self.thread=threading.Thread(target=self.run,daemon=True)

    def start(self):self.thread.start()

    def run(self):
        tick=self.clock()
        while not self.stop_event.is_set():
            try:self.publish()
            except Exception as error:
                self.on_error(error);self.stop_event.set();break
            tick+=self.period
            now=self.clock()
            if tick<now:tick=now+self.period
            self.stop_event.wait(max(0.,tick-now))

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=2)
        if self.thread.is_alive():raise RuntimeError('上肢发布线程尚未结束')
