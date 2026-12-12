import json
import time
import unittest
from unittest.mock import patch
from odderon_innova_bridge.bounded_battery import BoundedClient, capture


class FakeClient:
    def __init__(self): self.mode='closed'; self.requests=[]; self.commands=[]; self.speed=0
    def send_cmd(self, command):
        self.commands.append(command)
        if command=='V': return 'V0101'
        if command=='~DHOLD': self.mode='closed'; return 'DIAGNOSTIC_HOLD'
        if command=='O': self.mode='obd_readonly'
        if command=='?': return json.dumps({'diagnostic_hold':True,'pro_unlocked':False,
            'wireless':'off','bus':'hscan_p6_14','bitrate':500000,'can1_esr':'0x0','mode':self.mode})
        return ''
    def query(self, pid):
        self.requests.append(pid)
        supported={0:[0x0D,0x20],0x20:[0x40],0x40:[0x42,0x5B,0x60],
                   0x60:[0x80],0x80:[0x9A,0xA0],0xA0:[0xB7]}
        if pid in supported:
            mask=sum(1 << (32-(p-pid)) for p in supported[pid]); raw=mask.to_bytes(4,'big')
        elif pid==0x0D: raw=bytes([self.speed])
        elif pid==0x5B: raw=b'\x35'
        elif pid==0x42: raw=b'\x38\xb5'
        else: raw=b'\x00'*7
        return {'0x18daf110':bytes([0x41,pid])+raw}


class BoundedBatteryTests(unittest.TestCase):
    def confirmation(self):
        return {'park':True,'parking_brake':True,'ignition':'ON_NOT_READY','confirmed_epoch':time.time()}

    def test_exact_supported_queries_are_bounded_and_spaced(self):
        client=FakeClient(); now=[0.0]; sleeps=[]
        def sleep(seconds): sleeps.append(seconds); now[0]+=seconds
        result=capture(client,self.confirmation(),lambda event:None,clock=lambda:now[0],sleep=sleep)
        self.assertEqual(client.requests,[0,0x20,0x40,0x60,0x80,0xA0,0x0D,0x5B,0x42,0x9A,0xB7])
        self.assertEqual(result['9A']['status'],'captured')
        self.assertEqual(sleeps,[0]+[1]*10)
        self.assertTrue(set(client.commands)<={'V','~DHOLD','?','S6','O'})

    def test_confirmation_and_motion_stop_before_battery_queries(self):
        client=FakeClient(); confirmation=self.confirmation(); confirmation['confirmed_epoch']-=301
        with self.assertRaises(ValueError): capture(client,confirmation,lambda event:None)
        self.assertEqual(client.commands,[])
        client.speed=1
        with self.assertRaisesRegex(RuntimeError,'zero speed'):
            capture(client,self.confirmation(),lambda event:None,sleep=lambda seconds:None)
        self.assertNotIn(0x5B,client.requests)

    def test_real_isotp_reassembly_sends_only_query_and_matched_flow_control(self):
        client=object.__new__(BoundedClient); client.fd=999; client.pending=set()
        client.record=lambda event:None; client._drain=lambda:None
        batches=iter([['Z','T18DAF11081008419A06004B00'],['Z','T18DAF110821FF855555555555']])
        client.tokens=lambda seconds:iter(next(batches,[]))
        sent=[]; clock=[0.0]
        def tick(): clock[0]+=.05; return clock[0]
        with patch('odderon_innova_bridge.slcan_bridge.os.write',side_effect=lambda fd,data:sent.append(data)), \
             patch('odderon_innova_bridge.slcan_bridge.time.monotonic',side_effect=tick):
            result=client.query(0x9A)
        self.assertEqual(result['0x18daf110'],bytes.fromhex('419A06004B00FF85'))
        self.assertEqual(len(sent),2)
        self.assertTrue(sent[0].startswith(b'T18DB33F18'))
        self.assertTrue(sent[1].startswith(b'T18DA10F1830'))

    def test_negative_stale_and_non_response_addresses(self):
        client=object.__new__(BoundedClient); client.pid=0x5B; client.pending=set(); client.record=lambda e:None
        for line in ('T18DAF1108037F011255555555','T18DAF110804414238B5555555'):
            client.tokens=lambda seconds,frame=line:iter([frame])
            with self.assertRaises(RuntimeError): client.read_lines(.01)
        client.tokens=lambda seconds:iter(['T18DA10F1803415B3555555555'])
        self.assertEqual(client.read_lines(.01),[])


if __name__=='__main__': unittest.main()
