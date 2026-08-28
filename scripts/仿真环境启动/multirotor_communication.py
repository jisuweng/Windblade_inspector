import rospy
from mavros_msgs.msg import Altitude, PositionTarget, ParamValue, State
from mavros_msgs.srv import CommandBool, CommandLong, SetMode, ParamPull, ParamSet
from geometry_msgs.msg import PoseStamped, Pose, Twist
from std_msgs.msg import Float32, String
from pyquaternion import Quaternion

import math
import sys
import time

class Communication:

    AUTO_IDLE = 'IDLE'
    AUTO_PRESTREAM_TAKEOFF = 'PRESTREAM_TAKEOFF'
    AUTO_WAIT_FOR_HEIGHT = 'WAIT_FOR_HEIGHT'
    AUTO_PRESTREAM_OFFBOARD = 'PRESTREAM_OFFBOARD'
    AUTO_VERIFY_OFFBOARD = 'VERIFY_OFFBOARD'
    AUTO_ACTIVE = 'ACTIVE'

    MAV_CMD_NAV_TAKEOFF = 22

    def __init__(self, vehicle_type, vehicle_id):
        
        self.vehicle_type = vehicle_type
        self.vehicle_id = vehicle_id
        self.current_position = None
        self.current_yaw = 0
        self.hover_flag = 0
        self.coordinate_frame = 1
        self.target_motion = PositionTarget()
        self.target_motion.coordinate_frame = self.coordinate_frame
        self.arm_state = False
        self.motion_type = 0
        self.flight_mode = None
        self.mission = None
        self.last_cmd = None
        self.current_state = None
        self.altitude_amsl = float('nan')

        # This process is deliberately the only publisher of
        # mavros/setpoint_raw/local. Adding another publisher for the one-button
        # workflow would interleave setpoints and make the OFFBOARD handover
        # unsafe.
        self.auto_takeoff_state = self.AUTO_IDLE
        self.auto_takeoff_height = None
        self.auto_takeoff_start_z = None
        self.auto_takeoff_target_z = None
        self.auto_state_started_at = None
        self.auto_height_stable_since = None
        self.auto_offboard_requests = 0
        self.auto_armed_observed = False
        self.auto_prestream_seconds = max(1.0, rospy.get_param('~auto_prestream_seconds', 1.5))
        self.auto_height_tolerance = max(0.05, rospy.get_param('~auto_height_tolerance', 0.15))
        self.auto_height_stable_seconds = max(0.0, rospy.get_param('~auto_height_stable_seconds', 1.0))
        self.auto_climb_timeout = max(5.0, rospy.get_param('~auto_climb_timeout', 60.0))
        self.auto_mode_timeout = max(2.0, rospy.get_param('~auto_mode_timeout', 8.0))
        self.auto_arm_timeout = max(1.0, rospy.get_param('~auto_arm_timeout', 5.0))
        self.auto_max_height = max(0.1, rospy.get_param('~auto_max_height', 100.0))
        self.auto_configure_sitl_failsafes = rospy.get_param(
            '~auto_configure_sitl_failsafes', True)
        self.auto_param_service_timeout = max(
            1.0, rospy.get_param('~auto_param_service_timeout', 12.0))
        self.auto_failsafes_configured = False
        
        
        # MAVROS Connection Check
        mavros_state = rospy.wait_for_message(self.vehicle_type+'_'+self.vehicle_id+"/mavros/state", State)
        if not mavros_state.connected:
            rospy.logwarn(self.vehicle_type+'_'+self.vehicle_id+": No connection to FCU. Check mavros!")
            exit(0)
        self.current_state = mavros_state

        ####################
        ## ROS Interfaces ##
        ####################
        self.state_sub = rospy.Subscriber(self.vehicle_type+'_'+self.vehicle_id+"/mavros/state", State, self.state_callback,queue_size=1)
        self.local_pose_sub = rospy.Subscriber(self.vehicle_type+'_'+self.vehicle_id+"/mavros/local_position/pose", PoseStamped, self.local_pose_callback,queue_size=1)
        self.altitude_sub = rospy.Subscriber(self.vehicle_type+'_'+self.vehicle_id+"/mavros/altitude", Altitude, self.altitude_callback,queue_size=1)
        self.cmd_sub = rospy.Subscriber("/xtdrone/"+self.vehicle_type+'_'+self.vehicle_id+"/cmd",String,self.cmd_callback,queue_size=3)
        self.auto_takeoff_sub = rospy.Subscriber("/xtdrone/"+self.vehicle_type+'_'+self.vehicle_id+"/auto_takeoff_offboard", Float32, self.auto_takeoff_callback,queue_size=1)
        self.cmd_pose_flu_sub = rospy.Subscriber("/xtdrone/"+self.vehicle_type+'_'+self.vehicle_id+"/cmd_pose_flu", Pose, self.cmd_pose_flu_callback,queue_size=1)
        self.cmd_pose_enu_sub = rospy.Subscriber("/xtdrone/"+self.vehicle_type+'_'+self.vehicle_id+"/cmd_pose_enu", Pose, self.cmd_pose_enu_callback,queue_size=1)
        self.cmd_vel_flu_sub = rospy.Subscriber("/xtdrone/"+self.vehicle_type+'_'+self.vehicle_id+"/cmd_vel_flu", Twist, self.cmd_vel_flu_callback,queue_size=1)
        self.cmd_vel_enu_sub = rospy.Subscriber("/xtdrone/"+self.vehicle_type+'_'+self.vehicle_id+"/cmd_vel_enu", Twist, self.cmd_vel_enu_callback,queue_size=1)
        self.cmd_accel_flu_sub = rospy.Subscriber("/xtdrone/"+self.vehicle_type+'_'+self.vehicle_id+"/cmd_accel_flu", Twist, self.cmd_accel_flu_callback,queue_size=1)
        self.cmd_accel_enu_sub = rospy.Subscriber("/xtdrone/"+self.vehicle_type+'_'+self.vehicle_id+"/cmd_accel_enu", Twist, self.cmd_accel_enu_callback,queue_size=1)
            
        ''' 
        ros publishers
        '''
        self.target_motion_pub = rospy.Publisher(self.vehicle_type+'_'+self.vehicle_id+"/mavros/setpoint_raw/local", PositionTarget, queue_size=1)
        self.auto_takeoff_status_pub = rospy.Publisher("/xtdrone/"+self.vehicle_type+'_'+self.vehicle_id+"/auto_takeoff_offboard/status", String, queue_size=1, latch=True)

        '''
        ros services
        '''
        self.armService = rospy.ServiceProxy(self.vehicle_type+'_'+self.vehicle_id+"/mavros/cmd/arming", CommandBool)
        self.commandService = rospy.ServiceProxy(self.vehicle_type+'_'+self.vehicle_id+"/mavros/cmd/command", CommandLong)
        self.flightModeService = rospy.ServiceProxy(self.vehicle_type+'_'+self.vehicle_id+"/mavros/set_mode", SetMode)
        self.set_param_srv = rospy.ServiceProxy(self.vehicle_type+'_'+self.vehicle_id+"/mavros/param/set", ParamSet)
        self.pull_param_srv = rospy.ServiceProxy(
            self.vehicle_type+'_'+self.vehicle_id+"/mavros/param/pull", ParamPull)

        print(self.vehicle_type+'_'+self.vehicle_id+": "+"communication initialized")
        self._publish_auto_status(self.AUTO_IDLE, 'ready')

    def start(self):
        '''
        main ROS thread
        '''
        rate = rospy.Rate(30)
        while not rospy.is_shutdown():
            self._update_auto_takeoff()
            self.target_motion_pub.publish(self.target_motion)
            rate.sleep()

    def state_callback(self, msg):
        self.current_state = msg

    def local_pose_callback(self, msg):
        self.current_position = msg.pose.position
        self.current_yaw = self.q2yaw(msg.pose.orientation)

    def altitude_callback(self, msg):
        self.altitude_amsl = msg.amsl

    def auto_takeoff_callback(self, msg):
        """Start QGC-equivalent takeoff and hand over to OFFBOARD once stable."""
        requested_height = float(msg.data)
        if not math.isfinite(requested_height) or requested_height <= 0.0 or requested_height > self.auto_max_height:
            self._auto_fail('invalid_height_{:.3f}'.format(requested_height))
            return
        if self.auto_takeoff_state != self.AUTO_IDLE:
            rospy.logwarn('%s: one-button takeoff ignored while state is %s', self._vehicle_name(), self.auto_takeoff_state)
            return
        if self.current_state is None or not self.current_state.connected:
            self._auto_fail('mavros_not_connected')
            return
        if self.current_position is None:
            self._auto_fail('local_pose_not_ready')
            return
        if not math.isfinite(self.altitude_amsl):
            self._auto_fail('amsl_altitude_not_ready')
            return
        if self.current_state.armed:
            self._auto_fail('vehicle_already_armed')
            return
        if not self._configure_sitl_failsafes():
            self._auto_fail('sitl_failsafe_configuration_failed')
            return

        self.auto_takeoff_height = requested_height
        self.auto_takeoff_start_z = self.current_position.z
        self.auto_takeoff_target_z = self.auto_takeoff_start_z + requested_height
        self.auto_height_stable_since = None
        self.auto_offboard_requests = 0
        self.auto_armed_observed = False
        self._hold_current_pose()
        self._set_auto_state(self.AUTO_PRESTREAM_TAKEOFF, 'streaming_hold_setpoint')

    def _vehicle_name(self):
        return self.vehicle_type+'_'+self.vehicle_id

    def _set_auto_state(self, state, detail):
        self.auto_takeoff_state = state
        self.auto_state_started_at = time.monotonic()
        self._publish_auto_status(state, detail)

    def _publish_auto_status(self, state, detail):
        status = '{}: {} {}'.format(self._vehicle_name(), state, detail)
        self.auto_takeoff_status_pub.publish(String(data=status))
        rospy.loginfo(status)

    def _auto_fail(self, detail):
        self._publish_auto_status('FAILED', detail)
        self.auto_takeoff_state = self.AUTO_IDLE
        self.auto_takeoff_height = None
        self.auto_takeoff_start_z = None
        self.auto_takeoff_target_z = None
        self.auto_state_started_at = None
        self.auto_height_stable_since = None
        self.auto_offboard_requests = 0
        self.auto_armed_observed = False

    def _configure_sitl_failsafes(self):
        """Configure and verify the PX4 settings required by unattended SITL.

        MAVROS fills its parameter cache asynchronously.  The previous eager
        parameter write happened before that cache was ready, so PX4 rejected
        it and a no-RC/no-datalink failsafe caused an RTL during takeoff.
        """
        if not self.auto_configure_sitl_failsafes or self.auto_failsafes_configured:
            return True

        param_root = self.vehicle_type+'_'+self.vehicle_id+"/mavros/param"
        try:
            rospy.wait_for_service(param_root + '/pull',
                                   timeout=self.auto_param_service_timeout)
            rospy.wait_for_service(param_root + '/set',
                                   timeout=self.auto_param_service_timeout)
            pulled = self.pull_param_srv(force_pull=True)
        except rospy.ROSException as error:
            rospy.logerr('%s: PX4 parameter service unavailable: %s',
                         self._vehicle_name(), error)
            return False
        except rospy.ServiceException as error:
            rospy.logerr('%s: PX4 parameter pull failed: %s',
                         self._vehicle_name(), error)
            return False
        if not pulled.success:
            rospy.logerr('%s: PX4 parameter pull was rejected', self._vehicle_name())
            return False

        # This process is the Gazebo/PX4 automated-experiment bridge. RC is
        # intentionally absent and no external GCS is required during takeoff.
        settings = (
            ('COM_RC_IN_MODE', 4),   # Disable stick input and RC-loss checks.
            ('COM_RCL_EXCEPT', 7),   # Ignore RC loss in Mission, Hold, Offboard.
            ('NAV_DLL_ACT', 0),      # Disable datalink-loss action in SITL.
            ('COM_DL_LOSS_T', 300),  # Keep residual detection beyond one trial.
        )
        for name, value in settings:
            try:
                response = self.set_param_srv(
                    name, ParamValue(integer=value, real=0.0))
            except rospy.ServiceException as error:
                rospy.logerr('%s: PX4 parameter %s write failed: %s',
                             self._vehicle_name(), name, error)
                return False
            if not response.success:
                rospy.logerr('%s: PX4 rejected %s=%d',
                             self._vehicle_name(), name, value)
                return False

        self.auto_failsafes_configured = True
        rospy.loginfo('%s: SITL failsafes configured after pulling %d PX4 parameters',
                      self._vehicle_name(), pulled.param_received)
        return True

    def _hold_current_pose(self):
        if self.current_position is None:
            return False
        self.coordinate_frame = 1
        self.motion_type = 0
        self.target_motion = self.construct_target(
            x=self.current_position.x,
            y=self.current_position.y,
            z=self.current_position.z,
            yaw=self.current_yaw,
        )
        return True

    def _auto_handover_in_progress(self):
        return self.auto_takeoff_state not in (self.AUTO_IDLE, self.AUTO_ACTIVE)

    def _request_qgc_equivalent_takeoff(self):
        """Send the same MAV_CMD_NAV_TAKEOFF form QGC uses for PX4."""
        takeoff_altitude_amsl = self.altitude_amsl + self.auto_takeoff_height
        try:
            response = self.commandService(
                broadcast=False,
                command=self.MAV_CMD_NAV_TAKEOFF,
                confirmation=0,
                param1=math.nan,
                param2=math.nan,
                param3=0.0,
                param4=math.nan,
                param5=math.nan,
                param6=math.nan,
                param7=takeoff_altitude_amsl,
            )
        except rospy.ServiceException as exc:
            self._auto_fail('takeoff_command_service_error_{}'.format(exc))
            return False

        if not response.success:
            self._auto_fail('takeoff_command_rejected_result_{}'.format(response.result))
            return False

        # QGC arms only after PX4 acknowledges MAV_CMD_NAV_TAKEOFF. CommandLong
        # returns after that acknowledgement, preserving the same ordering.
        if not self.current_state.armed:
            try:
                arm_response = self.armService(True)
            except rospy.ServiceException as exc:
                self._auto_fail('arming_service_error_{}'.format(exc))
                return False
            if not arm_response.success:
                self._auto_fail('arming_rejected')
                return False

        self._set_auto_state(self.AUTO_WAIT_FOR_HEIGHT, 'takeoff_accepted_target_z_{:.2f}'.format(self.auto_takeoff_target_z))
        return True

    def _request_offboard(self):
        self.auto_offboard_requests += 1
        try:
            response = self.flightModeService(custom_mode='OFFBOARD')
        except rospy.ServiceException as exc:
            self._auto_fail('offboard_service_error_{}'.format(exc))
            return False
        if not response.mode_sent:
            self._auto_fail('offboard_mode_command_not_sent')
            return False
        self._set_auto_state(self.AUTO_VERIFY_OFFBOARD, 'mode_request_{}'.format(self.auto_offboard_requests))
        return True

    def _update_auto_takeoff(self):
        state = self.auto_takeoff_state
        if state == self.AUTO_IDLE:
            return
        if state == self.AUTO_ACTIVE:
            # The handover owns the hold setpoint only while it is actually in
            # OFFBOARD. Once a pilot or failsafe changes mode (or disarms), the
            # workflow is released so a later ground takeoff can be requested.
            if self.current_state is None or not self.current_state.armed or self.current_state.mode != 'OFFBOARD':
                self.auto_takeoff_state = self.AUTO_IDLE
                self.auto_takeoff_height = None
                self.auto_takeoff_start_z = None
                self.auto_takeoff_target_z = None
                self.auto_state_started_at = None
                self.auto_height_stable_since = None
                self.auto_offboard_requests = 0
                self.auto_armed_observed = False
                self._publish_auto_status(self.AUTO_IDLE, 'handover_released')
            return
        if self.current_position is None:
            self._auto_fail('local_pose_lost')
            return

        now = time.monotonic()
        if state == self.AUTO_PRESTREAM_TAKEOFF:
            if now - self.auto_state_started_at >= self.auto_prestream_seconds:
                self._request_qgc_equivalent_takeoff()
            return

        if state == self.AUTO_WAIT_FOR_HEIGHT:
            if self.current_state is not None and self.current_state.armed:
                self.auto_armed_observed = True
            elif self.auto_armed_observed:
                self._auto_fail('vehicle_disarmed_during_takeoff')
                return
            elif now - self.auto_state_started_at > self.auto_arm_timeout:
                self._auto_fail('arming_state_timeout')
                return
            if now - self.auto_state_started_at > self.auto_climb_timeout:
                self._auto_fail('takeoff_height_timeout')
                return
            height_error = abs(self.current_position.z - self.auto_takeoff_target_z)
            if height_error <= self.auto_height_tolerance:
                if self.auto_height_stable_since is None:
                    self.auto_height_stable_since = now
                    self._publish_auto_status(state, 'height_in_tolerance')
                elif now - self.auto_height_stable_since >= self.auto_height_stable_seconds:
                    # Capture the actual settled pose before OFFBOARD is enabled.
                    # This avoids a descent to the launch point or a lateral step
                    # at the handover boundary.
                    self._hold_current_pose()
                    self._set_auto_state(self.AUTO_PRESTREAM_OFFBOARD, 'streaming_setpoint_at_settled_pose')
            else:
                self.auto_height_stable_since = None
            return

        if state == self.AUTO_PRESTREAM_OFFBOARD:
            if self.current_state is not None and not self.current_state.armed:
                self._auto_fail('vehicle_disarmed_before_offboard')
                return
            if now - self.auto_state_started_at >= self.auto_prestream_seconds:
                self._request_offboard()
            return

        if state == self.AUTO_VERIFY_OFFBOARD:
            if self.current_state is not None and not self.current_state.armed:
                self._auto_fail('vehicle_disarmed_during_handover')
                return
            if self.current_state is not None and self.current_state.mode == 'OFFBOARD':
                self._set_auto_state(self.AUTO_ACTIVE, 'handover_complete_holding_position')
                return
            if now - self.auto_state_started_at > self.auto_mode_timeout:
                self._auto_fail('offboard_mode_timeout')
            return

    def construct_target(self, x=0, y=0, z=0, vx=0, vy=0, vz=0, afx=0, afy=0, afz=0, yaw=0, yaw_rate=0):
        target_raw_pose = PositionTarget()
        target_raw_pose.coordinate_frame = self.coordinate_frame
        
        target_raw_pose.position.x = x
        target_raw_pose.position.y = y
        target_raw_pose.position.z = z

        target_raw_pose.velocity.x = vx
        target_raw_pose.velocity.y = vy
        target_raw_pose.velocity.z = vz
        
        target_raw_pose.acceleration_or_force.x = afx
        target_raw_pose.acceleration_or_force.y = afy
        target_raw_pose.acceleration_or_force.z = afz

        target_raw_pose.yaw = yaw
        target_raw_pose.yaw_rate = yaw_rate

        if(self.motion_type == 0):
            target_raw_pose.type_mask = PositionTarget.IGNORE_VX + PositionTarget.IGNORE_VY + PositionTarget.IGNORE_VZ \
                            + PositionTarget.IGNORE_AFX + PositionTarget.IGNORE_AFY + PositionTarget.IGNORE_AFZ \
                            + PositionTarget.IGNORE_YAW_RATE
        if(self.motion_type == 1):
            target_raw_pose.type_mask = PositionTarget.IGNORE_PX + PositionTarget.IGNORE_PY + PositionTarget.IGNORE_PZ \
                            + PositionTarget.IGNORE_AFX + PositionTarget.IGNORE_AFY + PositionTarget.IGNORE_AFZ \
                            + PositionTarget.IGNORE_YAW
        if(self.motion_type == 2):
            target_raw_pose.type_mask = PositionTarget.IGNORE_PX + PositionTarget.IGNORE_PY + PositionTarget.IGNORE_PZ \
                            + PositionTarget.IGNORE_VX + PositionTarget.IGNORE_VY + PositionTarget.IGNORE_VZ \
                            + PositionTarget.IGNORE_YAW

        return target_raw_pose

    def cmd_pose_flu_callback(self, msg):
        if self._auto_handover_in_progress():
            return
        self.coordinate_frame = 9
        self.motion_type = 0
        yaw = self.q2yaw(msg.orientation)
        self.target_motion = self.construct_target(x=msg.position.x,y=msg.position.y,z=msg.position.z,yaw=yaw)
 
    def cmd_pose_enu_callback(self, msg):
        if self._auto_handover_in_progress():
            return
        self.coordinate_frame = 1
        self.motion_type = 0
        yaw = self.q2yaw(msg.orientation)
        self.target_motion = self.construct_target(x=msg.position.x,y=msg.position.y,z=msg.position.z,yaw=yaw)
        
    def cmd_vel_flu_callback(self, msg):
        if self._auto_handover_in_progress():
            return
        self.hover_state_transition(msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z)
        if self.hover_flag == 0:
            self.coordinate_frame = 8
            self.motion_type = 1
            self.target_motion = self.construct_target(vx=msg.linear.x,vy=msg.linear.y,vz=msg.linear.z,yaw_rate=msg.angular.z)  
 
    def cmd_vel_enu_callback(self, msg):
        if self._auto_handover_in_progress():
            return
        self.hover_state_transition(msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z)
        if self.hover_flag == 0:
            self.coordinate_frame = 1
            self.motion_type = 1
            self.target_motion = self.construct_target(vx=msg.linear.x,vy=msg.linear.y,vz=msg.linear.z,yaw_rate=msg.angular.z)    

    def cmd_accel_flu_callback(self, msg):
        if self._auto_handover_in_progress():
            return
        self.hover_state_transition(msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z)
        if self.hover_flag == 0:
            self.coordinate_frame = 8
            self.motion_type = 2
            self.target_motion = self.construct_target(ax=msg.linear.x,ay=msg.linear.y,az=msg.linear.z,yaw_rate=msg.angular.z)    
            
    def cmd_accel_enu_callback(self, msg):
        if self._auto_handover_in_progress():
            return
        self.hover_state_transition(msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z)
        if self.hover_flag == 0:
            self.coordinate_frame = 1 
            self.motion_type = 2
            self.target_motion = self.construct_target(ax=msg.linear.x,ay=msg.linear.y,az=msg.linear.z,yaw_rate=msg.angular.z)    
            
    def hover_state_transition(self,x,y,z,w):
        if abs(x) > 0.02 or abs(y)  > 0.02 or abs(z)  > 0.02 or abs(w)  > 0.005:
            self.hover_flag = 0
            self.flight_mode = 'OFFBOARD'
        elif not self.flight_mode == "HOVER":
            self.hover_flag = 1
            self.flight_mode = 'HOVER'
            self.hover()
    def cmd_callback(self, msg):
        if msg.data == self.last_cmd or msg.data == '' or msg.data == 'stop controlling':
            return

        # Keep legacy command sources from changing modes during the automatic
        # launch sequence. Explicit DISARM remains available as an emergency
        # abort and resets the local handover state.
        if self._auto_handover_in_progress() and msg.data not in ('DISARM',):
            rospy.logwarn('%s: ignored legacy command %s while one-button handover is active', self._vehicle_name(), msg.data)
            return

        if msg.data == 'ARM':
            self.arm_state =self.arm()
            print(self.vehicle_type+'_'+self.vehicle_id+": Armed "+str(self.arm_state))

        elif msg.data == 'DISARM':
            self.arm_state = not self.disarm()
            if self._auto_handover_in_progress():
                self._auto_fail('disarmed_by_legacy_command')
            print(self.vehicle_type+'_'+self.vehicle_id+": Armed "+str(self.arm_state))

        elif msg.data[:-1] == "mission" and not msg.data == self.mission:
            self.mission = msg.data
            print(self.vehicle_type+'_'+self.vehicle_id+": "+msg.data)

        else:
            self.flight_mode = msg.data
            self.flight_mode_switch()

        self.last_cmd = msg.data

    def q2yaw(self, q):
        if isinstance(q, Quaternion):
            rotate_z_rad = q.yaw_pitch_roll[0]
        else:
            q_ = Quaternion(q.w, q.x, q.y, q.z)
            rotate_z_rad = q_.yaw_pitch_roll[0]

        return rotate_z_rad
    
    def arm(self):
        if self.armService(True):
            return True
        else:
            print(self.vehicle_type+'_'+self.vehicle_id+": arming failed!")
            return False

    def disarm(self):
        if self.armService(False):
            return True
        else:
            print(self.vehicle_type+'_'+self.vehicle_id+": disarming failed!")
            return False

    def hover(self):
        if self.current_position is None:
            rospy.logwarn_throttle(1.0, '%s: hover requested before local pose is ready',
                                   self._vehicle_name())
            return
        self.coordinate_frame = 1
        self.motion_type = 0
        self.target_motion = self.construct_target(x=self.current_position.x,y=self.current_position.y,z=self.current_position.z,yaw=self.current_yaw)
        print(self.vehicle_type+'_'+self.vehicle_id+":"+self.flight_mode)

    def flight_mode_switch(self):
        if self.flight_mode == 'HOVER':
            self.hover_flag = 1
            self.hover()
        elif self.flightModeService(custom_mode=self.flight_mode):
            print(self.vehicle_type+'_'+self.vehicle_id+": "+self.flight_mode)
            return True
        else:
            print(self.vehicle_type+'_'+self.vehicle_id+": "+self.flight_mode+"failed")
            return False

if __name__ == '__main__':
    if len(sys.argv) != 3:
        raise SystemExit('usage: multirotor_communication.py <vehicle_type> <vehicle_id>')
    rospy.init_node(sys.argv[1]+'_'+sys.argv[2]+"_communication")
    communication = Communication(sys.argv[1],sys.argv[2])
    communication.start()
