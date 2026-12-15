import json
import time
import unittest
from unittest.mock import patch
from odderon_innova_bridge.bounded_battery import BoundedClient, capture, decode_battery_sample
from odderon_innova_bridge.vci_protocol import decode_mode01_value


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
        elif pid==0x9A: raw=bytes.fromhex('06004B00FF85')
        else: raw=bytes.fromhex('073C5046000000')
        return {'0x18daf110':bytes([0x41,pid])+raw}


class BoundedBatteryTests(unittest.TestCase):
    def test_supported_fields_use_documented_signed_scaling_and_keep_unavailable_fields(self):
        values=decode_battery_sample(0x9A,bytes.fromhex('419A06004B00FF85'))
        self.assertEqual(values,{'charging_state_raw':None,'pack_voltage_v':300.0,'pack_current_a':-12.3,'pack_power_kw_raw_polarity':-3.69})
        values_chg=decode_battery_sample(0x9A,bytes.fromhex('419A07024B00FF85'))
        self.assertEqual(values_chg,{'charging_state_raw':2,'pack_voltage_v':300.0,'pack_current_a':-12.3,'pack_power_kw_raw_polarity':-3.69})
        self.assertEqual(decode_battery_sample(0x9A,bytes.fromhex('419A00004B00FF85')),
                         {'charging_state_raw':None,'pack_voltage_v':None,'pack_current_a':None,'pack_power_kw_raw_polarity':None})
        temps=decode_battery_sample(0xB7,bytes.fromhex('41B7073C5046000000'))
        self.assertEqual(temps,{'cell_min_c':20,'cell_max_c':40,'cell_avg_c':30,
                               'bus_bar_c':None,'battery_coolant_c':None,'thermal_state_raw':None,'cell_temperature_spread_c':20})
        temps_ts=decode_battery_sample(0xB7,bytes.fromhex('41B7273C5046000003'))
        self.assertEqual(temps_ts['thermal_state_raw'],3)
        self.assertAlmostEqual(decode_battery_sample(0x5B,bytes.fromhex('415B35'))['soc_pct'],20.7843137)
        self.assertEqual(decode_battery_sample(0x42,bytes.fromhex('414238B5'))['ecu_supply_v'],14.517)
        # Parity with generic vci_protocol Mode 01 decoder (support-bit-gated)
        vci_9a = decode_mode01_value(0x9A, bytes.fromhex('07024B00FF85'))
        self.assertEqual((vci_9a['charging_state_raw'], vci_9a['pack_voltage_v'], vci_9a['pack_current_a']), (2, 300.0, -12.3))
        vci_9a_unsup = decode_mode01_value(0x9A, bytes.fromhex('00024B00FF85'))
        self.assertEqual((vci_9a_unsup['charging_state_raw'], vci_9a_unsup['pack_voltage_v'], vci_9a_unsup['pack_current_a']), (None, None, None))
        vci_b7 = decode_mode01_value(0xB7, bytes.fromhex('273C5046000003'))
        self.assertEqual((vci_b7['cell_min_c'], vci_b7['cell_max_c'], vci_b7['cell_avg_c'], vci_b7['bus_bar_c'], vci_b7['thermal_state_raw']), (20.0, 40.0, 30.0, None, 3))

    def test_truncated_and_misaddressed_payloads_cannot_be_scaled(self):
        for payload in ('419A06004B00','415B06004B00FF85'):
            with self.assertRaises(ValueError): decode_battery_sample(0x9A,bytes.fromhex(payload))

    def confirmation(self):
        return {'park':True,'parking_brake':True,'ignition':'ON_NOT_READY','confirmed_epoch':time.time()}

    def test_exact_supported_queries_are_bounded_and_spaced(self):
        client=FakeClient(); now=[0.0]; sleeps=[]
        def sleep(seconds): sleeps.append(seconds); now[0]+=seconds
        result=capture(client,self.confirmation(),lambda event:None,clock=lambda:now[0],sleep=sleep)
        self.assertEqual(client.requests,[0,0x20,0x40,0x60,0x80,0xA0,0x0D,0x5B,0x42,0x9A,0xB7])
        self.assertEqual(result['9A']['status'],'captured')
        self.assertEqual(len(sleeps),11)
        self.assertAlmostEqual(sleeps[0],0)
        for delay in sleeps[1:]: self.assertAlmostEqual(delay,1.10)
        self.assertTrue(set(client.commands)<={'V','~DHOLD','?','S6','O'})

    def test_confirmation_and_motion_stop_before_battery_queries(self):
        client=FakeClient(); confirmation=self.confirmation(); confirmation['confirmed_epoch']-=301
        with self.assertRaises(ValueError): capture(client,confirmation,lambda event:None)
        self.assertEqual(client.commands,[])
        client.speed=1
        with self.assertRaisesRegex(RuntimeError,'zero speed'):
            capture(client,self.confirmation(),lambda event:None,sleep=lambda seconds:None)
        self.assertNotIn(0x5B,client.requests)

    def test_cleanup_checks_closed_status_before_completion_and_always_closes_fd(self):
        client = object.__new__(BoundedClient)
        client.fd = 999
        client.held = True
        client.record = lambda event: None
        fake = FakeClient()
        client.send_cmd = lambda command, timeout=1: fake.send_cmd(command)
        with patch('odderon_innova_bridge.bounded_battery.os.close') as close_fd:
            client.__exit__(None, None, None)
            self.assertEqual(fake.commands, ['C', '?'])
            close_fd.assert_called_once_with(999)
        fake.mode = 'obd_readonly'
        with patch('odderon_innova_bridge.bounded_battery.os.close') as close_fd:
            with self.assertRaisesRegex(RuntimeError, 'Unsafe or unexpected scanner state'):
                client.__exit__(None, None, None)
            close_fd.assert_called_once_with(999)

    def test_speed_reply_must_be_advertised_by_responding_ecu(self):
        client = FakeClient()
        query = client.query
        client.query = lambda pid: {'0x18daf102': b'\x41\x0d\x00'} if pid == 0x0D else query(pid)
        with self.assertRaisesRegex(RuntimeError, 'zero speed from advertised responders'):
            capture(client, self.confirmation(), lambda event: None, sleep=lambda seconds: None)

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

    def test_multi_ecu_simultaneous_first_frames_pace_flow_controls_and_reassemble(self):
        client=object.__new__(BoundedClient); client.fd=999; client.pending=set()
        client.record=lambda event:None; client._drain=lambda:None
        batches=iter([
            ['Z','T18DAF10781008419A06004B00','T18DAF11081008419A06004B10'],
            ['Z','Z','T18DAF107821FF855555555555','T18DAF110821000A5555555555'],
        ])
        client.tokens=lambda seconds:iter(next(batches,[]))
        sent=[]; sleeps=[]; clock=[0.0]
        def tick(): clock[0]+=.05; return clock[0]
        with patch('odderon_innova_bridge.slcan_bridge.os.write',side_effect=lambda fd,data:sent.append(data)), \
             patch('odderon_innova_bridge.slcan_bridge.time.sleep',side_effect=lambda s:sleeps.append(s)), \
             patch('odderon_innova_bridge.slcan_bridge.time.monotonic',side_effect=tick):
            result=client.query(0x9A)
        self.assertEqual(result['0x18daf107'],bytes.fromhex('419A06004B00FF85'))
        self.assertEqual(result['0x18daf110'],bytes.fromhex('419A06004B10000A'))
        self.assertEqual(len(sent),3)
        self.assertTrue(sent[1].startswith(b'T18DA07F1830'))
        self.assertTrue(sent[2].startswith(b'T18DA10F1830'))
        self.assertEqual(sleeps,[0.003])

    def test_conditional_0xc0_bitmap_and_battery_watchlist_summary(self):
        client=FakeClient(); orig_query=client.query; events=[]
        def query_with_c0(pid):
            if pid==0xA0:
                client.requests.append(pid)
                mask=sum(1 << (32-(p-0xA0)) for p in (0xB2,0xB7,0xBF,0xC0))
                return {'0x18daf107':bytes([0x41,0xA0])+mask.to_bytes(4,'big')}
            if pid==0xC0:
                client.requests.append(pid)
                mask=sum(1 << (32-(p-0xC0)) for p in (0xC1,))
                return {'0x18daf107':bytes([0x41,0xC0])+mask.to_bytes(4,'big')}
            if pid==0xB7:
                res=orig_query(pid)
                return {'0x18daf107':next(iter(res.values()))}
            return orig_query(pid)
        client.query=query_with_c0
        now=[0.0]
        def sleep(seconds): now[0]+=seconds
        result=capture(client,self.confirmation(),events.append,clock=lambda:now[0],sleep=sleep)
        self.assertEqual(client.requests,[0,0x20,0x40,0x60,0x80,0xA0,0xC0,0x0D,0x5B,0x42,0x9A,0xB7])
        self.assertEqual(result['B7']['status'],'captured')
        summary=next(e for e in events if 'advertised_battery_watchlist' in e)
        self.assertEqual(summary['advertised_battery_watchlist']['B2'],['0x18daf107'])
        self.assertEqual(summary['advertised_battery_watchlist']['BF'],['0x18daf107'])
        self.assertEqual(summary['advertised_battery_watchlist']['C1'],['0x18daf107'])


if __name__=='__main__': unittest.main()
