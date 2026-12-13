import pathlib
import sys
import threading
import time
import unittest
from xmlrpc.server import SimpleXMLRPCServer
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]/'src'))
from qdog_c1_interface.publisher_check import query_publishers, validate_publishers


class PublisherCheckTests(unittest.TestCase):
    def test_only_exact_self_is_allowed_and_foreign_or_unknown_is_refused(self):
        self.assertTrue(validate_publishers([[['/cmd_vel',['/guard']]],[],[]],'/cmd_vel','/guard')[0])
        for state in [None,[],[[],[],[]],[[['/cmd_vel',None]],[],[]],
                      [[['/cmd_vel',['/guard','/another_controller']]],[],[]]]:
            with self.subTest(state=state):
                self.assertFalse(validate_publishers(state,'/cmd_vel','/guard')[0])

    def test_real_loopback_master_rpc_accepts_self_and_fails_closed_on_bad_reply(self):
        server=SimpleXMLRPCServer(('127.0.0.1',0),logRequests=False,allow_none=True)
        response=[1,'ok',[[['/qdog_c1_mock/cmd_vel',['/guard']]],[],[]]]
        delay=[0]
        server.register_function(lambda caller:(time.sleep(delay[0]),response)[1],'getSystemState')
        server.handle_error=lambda request,address:None
        worker=threading.Thread(target=server.serve_forever,daemon=True);worker.start()
        uri='http://127.0.0.1:'+str(server.server_address[1])
        try:
            self.assertTrue(query_publishers(uri,'/qdog_c1_mock/cmd_vel','/guard')[0])
            response[:]=[-1,'unavailable',None]
            self.assertFalse(query_publishers(uri,'/qdog_c1_mock/cmd_vel','/guard')[0])
            response[:]=[1,'ok',[[['/qdog_c1_mock/cmd_vel',['/guard']]],[],[]]]
            delay[0]=.15
            self.assertFalse(query_publishers(uri,'/qdog_c1_mock/cmd_vel','/guard',timeout=.02)[0])
        finally:
            server.shutdown();server.server_close();worker.join()
        self.assertFalse(query_publishers(uri,'/qdog_c1_mock/cmd_vel','/guard',timeout=.05)[0])

if __name__=='__main__':unittest.main(verbosity=2)
