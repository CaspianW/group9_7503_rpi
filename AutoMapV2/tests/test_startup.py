"""The asynchronous map/camera startup gate, without ROS or hardware imports."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock
import numpy as np
from auto_v2.feedback import localization_covariance_ok,LIFT_DOWN


def prepare_method():
    source=Path(__file__).resolve().parents[1]/'auto_v2/ros.py'
    tree=ast.parse(source.read_text(encoding='utf-8'))
    main=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='main')
    adapter=next(n for n in main.body if isinstance(n,ast.ClassDef) and n.name=='Adapter')
    method=next(n for n in adapter.body if isinstance(n,ast.FunctionDef) and n.name=='prepare')
    world=NS(width=2,height=1,resolution=.02,origin=(0.,0.),grid=np.array([[0,0]]))
    namespace={'world':world,'Bool':NS,'json':__import__('json'),'LIFT_DOWN':LIFT_DOWN}
    exec(compile(ast.Module(body=[method],type_ignores=[]),'prepare_under_test','exec'),namespace)
    return namespace['prepare'],world


class StartupTests(unittest.TestCase):
    def test_recorded_amcl_roundoff_variance_is_accepted(self):
        covariance=[0.]*36
        covariance[0]=5.650941645924167e-13
        covariance[7]=-6.959946840050324e-14
        covariance[35]=5.0182080713057707e-14
        self.assertTrue(localization_covariance_ok(covariance))

    def test_invalid_or_excessive_covariance_remains_rejected(self):
        for value in (-1e-6,float('nan'),.001):
            covariance=[0.]*36;covariance[7]=value
            self.assertFalse(localization_covariance_ok(covariance))

    def make_node(self,provide_map):
        clock=[0.]
        node=NS(now=lambda:clock[0],stop=Mock(),sample={},health=Mock(),wall_map=None,
                camera_at=-100.,nomotion=NS(service_is_ready=lambda:True),ready=False,
                set_payload=Mock(),end_gate=NS(publish=Mock()),lift=Mock())
        def poll(dt):
            clock[0]+=dt
            if provide_map and clock[0]>=.20:
                node.wall_map=NS(header=NS(frame_id='map'),data=[0,0],info=NS(
                    width=2,height=1,resolution=.02,origin=NS(position=NS(x=0.,y=0.))))
            if clock[0]>=.30:node.camera_at=clock[0]
        node.poll=poll
        return node,clock

    def test_healthy_hardware_waits_for_delayed_map_and_camera(self):
        node,clock=self.make_node(True);method,world=prepare_method()
        method(node,world)
        self.assertGreaterEqual(clock[0],.30)
        self.assertTrue(node.ready)
        node.lift.assert_called_once_with(LIFT_DOWN)

    def test_missing_map_times_out_without_issuing_a_lift(self):
        node,clock=self.make_node(False);method,world=prepare_method()
        with self.assertRaisesRegex(RuntimeError,'Waiting for the active map'):
            method(node,world)
        self.assertFalse(node.ready);node.lift.assert_not_called()


if __name__=='__main__':unittest.main()
