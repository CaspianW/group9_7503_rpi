"""The prepared-start command must report rejection and timeouts as failures."""
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
pytest.importorskip('rclpy')
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import begin_mission


@pytest.mark.parametrize('case',['accepted','rejected','unavailable','timeout','exception'])
def test_request_start_checks_service_response_and_timeout(monkeypatch,case):
    node=Mock();client=node.create_client.return_value
    client.wait_for_service.return_value=case!='unavailable'
    future=client.call_async.return_value
    future.done.return_value=case!='timeout'
    future.result.return_value=SimpleNamespace(success=case=='accepted',message='response')
    if case=='exception':future.result.side_effect=RuntimeError('service failed')
    spin=Mock();monkeypatch.setattr(begin_mission.rclpy,'spin_until_future_complete',spin)
    if case=='accepted':
        assert begin_mission.request_start(node,timeout=.2)=='response'
    else:
        with pytest.raises(RuntimeError):begin_mission.request_start(node,timeout=.2)
    if case=='unavailable':
        client.call_async.assert_not_called()
    else:
        assert spin.call_args.kwargs['timeout_sec']==.2
    if case=='timeout':future.cancel.assert_called_once()


@pytest.mark.skipif(sys.platform!='linux',reason='requires Linux/Jazzy shell')
@pytest.mark.parametrize('accepted',[True,False])
def test_begin_shell_propagates_real_dds_service_response(accepted):
    import subprocess
    import threading
    from std_srvs.srv import Trigger
    import rclpy
    rclpy.init()
    node=rclpy.create_node('prepared_start_test_server')
    called=[]
    def respond(request,response):
        called.append(request)
        response.success=accepted
        response.message='Prepared test response' if accepted else 'Still preparing'
        return response
    node.create_service(Trigger,'/mission/start',respond)
    stop=threading.Event()
    def serve():
        while not stop.is_set():rclpy.spin_once(node,timeout_sec=.05)
    worker=threading.Thread(target=serve)
    worker.start()
    try:
        result=subprocess.run(['bash',str(Path(__file__).resolve().parents[1]/'begin_online.sh')],
            capture_output=True,text=True,timeout=25)
        assert len(called)==1
        assert result.returncode==(0 if accepted else 1),result.stdout+result.stderr
        assert ('Prepared test response' if accepted else 'Still preparing') in result.stdout
    finally:
        stop.set();worker.join();node.destroy_node();rclpy.try_shutdown()
