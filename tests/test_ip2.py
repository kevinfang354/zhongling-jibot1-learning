import unittest
from unittest.mock import Mock
from test_twin_teach import make_bridge

class IP2Tests(unittest.TestCase):
    def setUp(self):
        self.b,self.s=make_bridge(dict.fromkeys(range(6),1497))
    def test_probe(self):
        for reply,n in [(b"@IPV2!\r\n",2),(b"@IPV1!",1),(b"",0),(b"@IPV21!",0)]:
            self.b._query=Mock(return_value=reply)
            self.assertEqual(self.b._probe_ip(),n)
            self.b._query.assert_called_once_with(b"$IPV!",.20,False)
    def test_ip2_fast(self):
        self.b.ip_version=2
        self.assertEqual(self.b._read_base(),1497)
        self.assertEqual(self.b.device.frames,[b"#000PRAD!"])
        self.assertTrue(self.s.ok[0])
    def test_legacy(self):
        for n in (0,1):
            self.b.ip_version=n
            self.assertEqual(self.b._read_base(),1497)
        self.assertEqual(self.b.device.frames,[b"$BUS:000!"]*2)
    def test_fallback(self):
        self.b.ip_version=2
        raw=b"@000P-P1497!"
        diag=b"@BUS:000:TX=1:RX=12:ERR=00:MS=5:HEX="+raw.hex().encode()+b"!"
        for bad in (b"",b"@PRAD_FAILED:000!",b"#000PRAD!",b"#001P2222!",b"#000P2501!"):
            self.b._query=Mock(side_effect=[bad,diag])
            self.assertEqual(self.b._read_base(),1497)
            self.assertEqual(self.b._query.call_args_list[1].args[0],b"$BUS:000!")
        for err in (b"",diag.replace(b"ERR=00",b"ERR=08"),diag.replace(b"TX=1",b"TX=0")):
            self.b._query=Mock(side_effect=[b"",err])
            self.assertIsNone(self.b._read_base())
            self.assertFalse(self.s.ok[0])
    def test_teach(self):
        self.b.ip_version=2
        self.s.teaching=True
        for _ in range(2):
            self.b._poll_cycle()
        self.assertEqual(self.b.device.frames.count(b"#000PRAD!"),2)
        self.assertNotIn(b"$BUS:000!",self.b.device.frames)
    def test_special(self):
        self.b.ip_version=2
        self.b._query=Mock(return_value=b"@000P-P0500!")
        self.assertEqual(self.b._read_base(),500)
        self.assertEqual(self.b._query.call_count,1)

