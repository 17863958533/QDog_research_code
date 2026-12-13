"""Bounded one-turn collection motion. Completion never means localization success."""
import math


class RotationScan:
    def __init__(self, max_rate=.20, acceleration=.25, timeout=75., sensor_timeout=.30,
                 max_translation=.25, angle_tolerance=.06, settle_seconds=.5):
        values=(max_rate,acceleration,timeout,sensor_timeout,max_translation,angle_tolerance,settle_seconds)
        if any(type(v) not in (int,float) or not math.isfinite(v) or v <= 0 for v in values):
            raise ValueError('finite positive scan limits required')
        if max_rate > .25 or angle_tolerance > .15:
            raise ValueError('scan rate/tolerance exceeds development limit')
        self.max_rate,self.acceleration,self.timeout,self.sensor_timeout=values[:4]
        self.max_translation,self.tolerance,self.settle_seconds=values[4:]
        self.state='idle';self.reason='not_started';self.progress=0.;self.command=0.
        self.initial_yaw=None;self.started=None;self.last_sample=None;self.last_tick=None
        self.origin=None;self.last_yaw=None;self.settled_at=None

    @property
    def active(self):
        return self.state in ('running','settling')

    def finish(self,state,reason):
        self.state,self.reason,self.command=state,reason,0.

    def cancel(self,reason='operator_cancelled'):
        if self.active:self.finish('cancelled',reason)

    def sensor_error(self,now,yaw,position,odom_at,imu_wz,imu_at):
        if not isinstance(position,(list,tuple)) or len(position)!=3:return 'scan_sensor_invalid'
        values=(now,yaw,odom_at,imu_wz,imu_at)+tuple(position)
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in values):
            return 'scan_sensor_invalid'
        if not 0 <= now-odom_at <= self.sensor_timeout:return 'scan_odometry_stale'
        if not 0 <= now-imu_at <= self.sensor_timeout:return 'scan_upper_imu_stale'
        if abs(imu_wz)>.6:return 'scan_angular_velocity_excessive'
        return None

    def start(self,now,yaw,position,odom_at,imu_wz,imu_at):
        error=self.sensor_error(now,yaw,position,odom_at,imu_wz,imu_at)
        if error:return False,error
        if self.active:return False,'scan_already_active'
        if abs(imu_wz)>.08:return False,'robot_must_be_stationary_before_scan'
        self.state,self.reason='running','one_turn_collection'
        self.started=self.last_tick=now;self.last_sample=odom_at
        self.initial_yaw=self.last_yaw=yaw;self.origin=tuple(position)
        self.progress=self.command=0.;self.settled_at=None
        return True,'scan_started'

    def step(self,now,yaw,position,odom_at,imu_wz,imu_at):
        if not self.active:return None
        error=self.sensor_error(now,yaw,position,odom_at,imu_wz,imu_at)
        if error:self.finish('failed',error);return None
        if now < self.last_tick or now-self.started>self.timeout:
            self.finish('failed','scan_timeout_or_clock_reversal');return None
        if math.dist(self.origin,position)>self.max_translation:
            self.finish('failed','scan_body_translation_excessive');return None
        if odom_at < self.last_sample:
            self.finish('failed','scan_odometry_clock_reversed');return None
        if odom_at>self.last_sample:
            delta=math.atan2(math.sin(yaw-self.last_yaw),math.cos(yaw-self.last_yaw))
            dt=odom_at-self.last_sample
            if abs(delta)>.65*dt+.04:
                self.finish('failed','scan_yaw_discontinuity');return None
            self.progress+=delta;self.last_yaw=yaw;self.last_sample=odom_at
        if self.progress<-.15 or self.progress>2*math.pi+.15:
            self.finish('failed','scan_wrong_direction_or_overshoot');return None
        remaining=2*math.pi-self.progress
        if remaining<=self.tolerance:
            self.state='settling';self.command=0.
            error=abs(math.atan2(math.sin(yaw-self.initial_yaw),math.cos(yaw-self.initial_yaw)))
            if abs(imu_wz)<=.08 and error<=self.tolerance:
                if self.settled_at is None:self.settled_at=now
                if now-self.settled_at>=self.settle_seconds:self.finish('completed','one_turn_finished_relocalization_still_required')
            else:self.settled_at=None
        elif self.state=='settling':
            self.finish('failed','scan_settle_position_changed');return None
        else:
            target=min(self.max_rate,max(.03,.6*remaining))
            self.command=min(target,self.command+self.acceleration*(now-self.last_tick))
        self.last_tick=now
        return (0.,0.,self.command) if self.active else None

    def snapshot(self):
        return {'state':self.state,'active':self.active,'reason':self.reason,
                'progress_deg':math.degrees(self.progress),'remaining_deg':max(0.,360-math.degrees(self.progress)),
                'initial_yaw':self.initial_yaw,'command_wz':self.command,'localization_confirmed':False}
