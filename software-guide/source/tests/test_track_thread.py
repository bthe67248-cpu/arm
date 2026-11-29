import sys, os, json, time, threading
sys.path.insert(0,'/home/user/guide/snippets'); os.chdir('/home/user/guide/snippets')
import track
class FakeSer:
    def __init__(self): self.n=0
    def readline(self):
        time.sleep(0.2); self.n+=1
        if self.n%2: return b'\r{"type":0,"name":"INVOKE","code":0}\n'
        return b'\r'+json.dumps({"type":1,"name":"INVOKE","code":0,"data":{"boxes":[[120,110,20,20,90,0]]}}).encode()+b'\n'
from vision_ai import VisionAI
cam=VisionAI.__new__(VisionAI); cam.ser=FakeSer()
class Bus:
    def __init__(self): self.calls=[]
    def move_many(self,t): self.calls.append((time.monotonic(),t))
bus=Bus()
th=threading.Thread(target=track.run,args=(bus,cam),daemon=True); th.start()
time.sleep(2.0)
ts=[c[0] for c in bus.calls]; gaps=[b-a for a,b in zip(ts,ts[1:])]
print('calls',len(bus.calls),'max gap ms %.1f'%(max(gaps)*1000), 'last', bus.calls[-1][1])
assert len(bus.calls)>80 and max(gaps)<0.05
print('threaded run OK')
