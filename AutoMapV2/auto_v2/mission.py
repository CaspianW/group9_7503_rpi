"""New mission state machine. The adapter supplies real or explicitly simulated IO."""
import json
import math
from dataclasses import replace

from .geometry import Pose,Velocity,wrap,segment_distance
from .planner import Planner
from .controller import Controller,Limits,MotionFault,Progress,require_sweep
from .feedback import qr_matches,LIFT_UP,LIFT_DOWN


class Mission:
    def __init__(self,world,adapter):
        self.world=world;self.io=adapter;self.planner=Planner(world)
        self.obstacles=dict(world.initial)
        self.loaded=False;self.carried=None;self.delivered=[];self.codes={}
        self.started=None;self.events=[];self.paths=[]

    def state(self,name,**details):
        event=dict(state=name,time=self.io.now(),loaded=self.loaded,delivered=list(self.delivered),**details)
        self.events.append(event);self.io.event(event)

    def move(self,path,label,loaded=False,leg_only=None,fixed=False,speed=None):
        limits=Limits(speed=speed if speed is not None else (.03 if fixed else (.065 if loaded else .08)),
                      xy_tolerance=.003 if fixed else .008,yaw_tolerance=.008 if fixed else .025)
        self.paths.append(dict(id=label,loaded=loaded,poses=[p.values() for p in path.poses]))
        self.state('MOVING',leg=label,waypoints=[p.values() for p in path.poses])
        self.io.set_obstacles(self.obstacles,leg_only,self.loaded,self.carried)
        for origin,target in zip(path.poses,path.poses[1:]):
            controller=Controller(limits);progress=Progress(self.io.now())
            deadline=self.io.now()+12.+origin.distance(target)/limits.speed*3.+abs(wrap(target.yaw-origin.yaw))/limits.angular*3.
            stationary_at=None;last=self.io.now()
            while self.io.now()<deadline:
                self.io.poll(.05)
                now=self.io.now();dt=now-last;last=now
                self.io.require_localization()
                current=self.io.pose();measured=self.io.velocity()
                if current.distance(origin)>2.5:
                    raise MotionFault('LOCALIZATION_JUMP: implausible displacement')
                if segment_distance(current,origin,target)>.025:
                    raise MotionFault('CROSS_TRACK: more than 25 mm from planned segment')
                command,arrived=controller.step(current,target,measured,dt)
                if fixed:
                    local=current.relative(target)
                    direction=origin.relative(target).x
                    if abs(command.y)>.012 or command.x*direction < -1e-8:
                        raise MotionFault('ENTRY_EXIT_DIRECTION: correction exceeds fixed corridor')
                require_sweep(self.world,current,command,measured,self.obstacles,
                              loaded=loaded,leg_only=leg_only,carried=self.carried)
                self.io.guard_scan(current,command,loaded,self.carried)
                self.io.command(command)
                if arrived and measured.linear<=.005 and abs(measured.yaw)<=.015:
                    stationary_at=stationary_at if stationary_at is not None else now
                    if now-stationary_at>=.20:break
                else:stationary_at=None
                progress.check(current,target,now)
            else:raise MotionFault('MOTION_TIMEOUT: '+label)
            self.io.command(Velocity())
            settled=self.io.pose()
            if settled.distance(target)>.012 or abs(wrap(settled.yaw-target.yaw))>.04:
                raise MotionFault('SETTLED_POSE: '+label)
        self.io.stop()

    def navigate(self,spec):
        rack,kind=spec['id'].split('.')
        if kind=='place' and self.carried is not None:
            # Place the measured carried rack at its landmark, rather than assuming
            # the rack is always perfectly centred on the chassis.
            base=self.world.stations[rack]['landed_rack'].compose(self.carried.relative(Pose(0,0,0)))
            spec={**spec,'end_pose':base.values()}
        path=self.planner.leg(spec,self.io.pose(),self.obstacles,self.carried)
        self.move(path,spec['id'],self.loaded,rack if kind in ('insert','withdraw') else None,spec['fixed_heading'])

    def start_sequence(self):
        self.state('PREPARING')
        self.io.prepare(self.world)
        self.state('V2_OUTSIDE_READY',message='Keep session powered; call /auto_v2/enter after placement')
        self.io.wait_entry()
        self.state('V2_LOCALIZE')
        measured=self.io.localize_start(self.world)
        nominal=Pose.of(self.world.model['start_nominal'])
        if measured.distance(nominal)>.18 or abs(wrap(measured.yaw-nominal.yaw))>math.radians(15):
            raise MotionFault('START_PLACEMENT: put within 18 cm and 15 degrees of surveyed START')
        # Global paths are replanned from live localization. No pinned-path
        # joining requirement justifies translating to the nominal start mark.
        route_start=Pose(measured.x,measured.y,nominal.yaw)
        southwest=Pose(measured.x,measured.y,wrap(nominal.yaw+math.pi/4))
        self.move(self.planner.plan(self.io.pose(),southwest,self.obstacles),'START.scan_turn',speed=.04)
        self.state('WAIT_START')
        observed=self.io.confirm_qr('START',None)
        if not qr_matches(observed,'START'):raise MotionFault('START_QR: unexpected code')
        self.started=self.io.now()
        self.codes['START']=observed
        self.move(self.planner.plan(self.io.pose(),route_start,self.obstacles),'START.restore',speed=.04)
        if self.io.pose().distance(route_start)>.04 or abs(wrap(self.io.pose().yaw-nominal.yaw))>.045:
            raise MotionFault('START_RESTORE: position or heading changed after START scan')
        self.state('READY')

    def dock(self,spec,rack):
        """Servo on fresh laser leg fits. No odometry-only lift authorization."""
        self.state('DOCK',rack=rack)
        self.io.set_obstacles(self.obstacles,rack,False,None)
        prior=self.obstacles[rack];target=Pose.of(spec['end_pose'])
        deadline=self.io.now()+35.;progress=Progress(self.io.now())
        controller=Controller(Limits(speed=.03,angular=.12,xy_tolerance=.001,yaw_tolerance=.003))
        stable=None;last=self.io.now();last_stamp=-math.inf
        while self.io.now()<deadline:
            self.io.poll(.05);self.io.require_localization();now=self.io.now();dt=now-last;last=now
            current=self.io.pose();observed,stamp=self.io.rack_observation(self.world,prior)
            if stamp<=last_stamp:
                self.io.command(Velocity());continue
            last_stamp=stamp
            measured_map=current.compose(observed)
            if measured_map.distance(prior)>.025 or abs(wrap(measured_map.yaw-prior.yaw))>.06:
                raise MotionFault('RACK_MOVED: laser pose disagrees with surveyed rack')
            error=Pose(observed.x-self.world.offset,observed.y,wrap(target.yaw-current.yaw))
            aligning=abs(error.y)>.0015 or abs(error.yaw)>.006
            local_target=current.compose(Pose(0.,error.y,error.yaw) if aligning else error)
            cmd,arrived=controller.step(current,local_target,self.io.velocity(),dt)
            # Finish lateral/heading alignment before advancing between the legs.
            if aligning:
                cmd=Velocity(0.,cmd.y,cmd.yaw)
                controller.previous=cmd
            arrived=abs(error.x)<=.006 and abs(error.y)<=.003 and abs(error.yaw)<=.008
            if segment_distance(current,Pose.of(spec['start_pose']),target)>.015:
                raise MotionFault('DOCK_CORRIDOR: more than 15 mm from entry centreline')
            require_sweep(self.world,current,cmd,self.io.velocity(),self.obstacles,leg_only=rack)
            self.io.guard_scan(current,cmd,False,None)
            self.io.command(cmd)
            if arrived and self.io.velocity().linear<=.005 and abs(self.io.velocity().yaw)<=.015:
                stable=stable if stable is not None else now
                if now-stable>=.25:
                    self.io.stop()
                    if current.distance(target)>.02:raise MotionFault('DOCK_FINAL_POSE: not at surveyed pickup')
                    self.carried=observed
                    return
            else:stable=None
            progress.check_score(abs(error.x)+3*abs(error.y)+.15*abs(error.yaw),now)
        raise MotionFault('DOCK_TIMEOUT: fresh rack geometry did not settle')

    def verify_release(self,rack):
        self.io.require_localization()
        if self.carried is None:raise MotionFault('No verified carried rack pose')
        landed=self.io.pose().compose(self.carried)
        expected=self.world.stations[rack]['landed_rack']
        if landed.distance(expected)>.022 or abs(wrap(landed.yaw-expected.yaw))>.055:
            raise MotionFault('RELEASE_POSE: rack differs from surveyed drop')
        if not self.world.landed_ok(landed,self.obstacles):
            raise MotionFault('RELEASE_CLEARANCE: outside drop region or too close to another rack')
        # Validate BOTH reverse paths before lowering; retain the 25 mm margin.
        occupied={**self.obstacles,rack:landed};current=self.io.pose()
        for suffix in ('withdraw','clear'):
            spec=next(p for p in self.world.model['phases'] if p['id']==rack+'.'+suffix)
            self.planner.leg(spec,current,occupied)
            current=Pose.of(spec['end_pose'])
        return landed

    def run(self,stop_after=None):
        if stop_after is not None and stop_after not in 'ABCD':raise ValueError('Invalid delivery stop boundary')
        error=None;success=False
        try:
            self.start_sequence()
            for spec in self.world.model['phases']:
                rack,kind=spec['id'].split('.')
                if kind=='insert':
                    self.dock(spec,rack)
                    self.state('LIFT',rack=rack)
                    # Conservative state persists if acknowledgement or motion completion is lost.
                    self.loaded=True;self.io.set_payload(True)
                    self.io.lift(LIFT_UP)
                    self.obstacles.pop(rack)
                else:
                    self.navigate(spec)
                    if kind=='approach_scan':
                        expected='RACKA_75CS' if rack=='A' else 'RACK'+rack+'_'
                        self.state('CONFIRM_QR',expected=expected)
                        code=self.io.confirm_qr(expected,8.)
                        if not qr_matches(code,expected):raise MotionFault('WRONG_RACK_QR: '+str(code))
                        if code in self.codes.values():raise MotionFault('QR_DUPLICATE: '+code)
                        self.codes[rack]=code
                    elif kind=='place':
                        landed=self.verify_release(rack)
                        self.state('RELEASE',rack=rack)
                        self.io.lift(LIFT_DOWN)
                        self.loaded=False;self.carried=None;self.io.set_payload(False)
                        self.obstacles[rack]=landed
                    elif kind=='clear':
                        self.delivered.append(rack);self.state('DELIVERED',rack=rack)
                        if rack==stop_after:break
            if stop_after is not None:
                if self.delivered!=list('ABCD')[:'ABCD'.index(stop_after)+1] or self.loaded:
                    raise MotionFault('TEST_BOUNDARY: rack not released and cleared')
                self.state('DELIVERY_TEST_DONE',stop_after=stop_after);success=True
            else:
                if self.delivered!=list('ABCD'):raise MotionFault('DELIVERY_ORDER: incomplete rack sequence')
                self.state('FINISH_SCAN')
                self.codes['END']=self.io.confirm_qr('END',8.)
                if not qr_matches(self.codes['END'],'END'):raise MotionFault('END_QR: unexpected code')
                self.state('DONE');success=True
        except (Exception,KeyboardInterrupt) as exc:
            error=f'{type(exc).__name__}: {exc}'
            self.state('FAILED',reason=error)
        finally:
            self.io.stop()
        return dict(success=success,reason=error,mode=self.io.mode,
                    mission_completed=success and stop_after is None,stop_after=stop_after,
                    evidence='synthetic' if self.io.mode=='simulation' else 'live sensor observations',
                    delivered=self.delivered,carrying=self.loaded,codes=self.codes,
                    elapsed_s=None if self.started is None else self.io.now()-self.started,
                    events=self.events,paths=self.paths)
