import unittest, struct
from unittest.mock import patch
import numpy as np
import sick,mapper

A=b'sRA LMDscandata 1 DIST1 3F800000 0 0 2710 3 3E8 0 7D0'
B=b'sSN LMDscandata '+bytes(36)+b'DIST1'+struct.pack('>ffiHH3H',1,0,0,10000,3,1000,0,2000)

class Tests(unittest.TestCase):
    def test_stream(self):
        blob=sick.frame(A)+sick.frame(B,True)
        for i in range(len(blob)):
            self.assertEqual(list(sick.packets([blob[:i],blob[i:]])),[(A,False),(B,True)])
    def test_hex(self):
        for data,b in [(A,False),(B,True)]:
            self.assertEqual(sick.parse_line(sick.frame(data,b).hex(' ')),(data,b))
            np.testing.assert_allclose(sick.decode(data,b),[[0,1,2],[1,0,2]])
    def test_invalid(self):
        with self.assertRaises(ValueError):
            list(sick.packets([sick.frame(B,True)[:-1]+b'\x01']))
        with self.assertRaises(ValueError):
            sick.decode(A[:-4],False)
    def test_geometry(self):
        p=sick.project((A,False),90,1,0)
        self.assertEqual(p.shape,(2,3))
        np.testing.assert_allclose(p[0],[0,0,2],atol=1e-10)
        layers=[sick.project(s,t,h) for t,h,s in mapper.demo()]
        self.assertEqual(np.vstack(layers).shape,(38411,3))
        self.assertAlmostEqual(np.vstack(layers)[:,2].max(),2.8)
        self.assertEqual(sick.decode(*next(mapper.demo())[2])[0][0],-45)
    def test_request(self):
        for data,b in [(A,False),(B,True)]:
            with patch('socket.create_connection') as connect:
                conn=connect.return_value.__enter__.return_value
                packet=sick.frame(data,b)
                conn.recv.side_effect=[packet[:6],packet[6:]]
                self.assertEqual(next(sick.request('localhost',2111,b)),(data,b))
                conn.sendall.assert_called_once_with(sick.frame(b'sRN LMDscandata',b))

if __name__=='__main__':
    unittest.main()
