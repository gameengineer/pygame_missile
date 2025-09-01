"""
	Questions?  Send to james@towardex.com
"""

# delta-time chunk (aka "dt")-- we do not run simulation faster than 27 frames per second 
# (0.037 second interval)
EXFLINT_TICKTOCK = 0.037

# acceleration due to gravity (9.82 m/ss)
EXFLINT_G = 9.82

# Limit of atmospheric pressure (kPa) in altitude (m)
# This isn't exactly linear, but we'll just use a dumbed down model to fake it in our simulation
EXFLINT_ATM_PRESS_L = 15000.0

# Altitude of endo-atmospheric limit in simulator
EXFLINT_ENDOATMP = 99886.0

# bunch of includes... you can ignore these
from serverimports import *
import FLINT_EX3D__common__ as EX3D_COMMON
import FLINT_EX3D__mathlib__ as math
import sys, linecache, base, wic
import FLINT_guidance__includes__ as FLINT_GCU
import FLINT__includes__
from EX3D_COMMON import StringToInt as s2i


class GBU54( EX3D_COMMON.World.ShooterBase ):
	
	# Initialization block -- basic variables and configurations for the
	# missile being simulated.
	def __init__( self, anIgnoredArgument = None, anOtherIgnoredArgument = None ):
		
		# EX3D / environment world specific stuff -- not very relevant here
		self.initialized = 0
		self.Prop_Steering_Tic = 1
		self.feedback_update_time = 0
		self.Total_Velocity_Vector = math.Vector3( 0, 0, 0 )
		self.MissileStartTime = 0
		self.vMax_Reached = 0
		
		self.ASSERT_Max_Alt = 350
		self.Current_Altitude = 0
		self.My_Speed = 0
		
		# These variables are used for linear interpolation (Lerp), along with the physics integrator.
		self.prev_state = -1
		self.current_state = -1
		self.i_time = 0.0
		
		# Guidance function & seeker parameter variables
		self.PN_Update_Ticket = 0
		self.PN_Required_Direction_Add = 0
		self.PN_Tgt_Pos_Old = 0
		self.PN_Pos_Old = 0
		self.Kill_Distance = 3.2
		self.IRT_EO_Time = 0
		self.IRT_EO_Timeout = 2.0
		
		
		"""
			User configurable parameters
			GBU-54 LJDAM
		"""
		# Bombing units do not accelerate by themselves -- set all thrust parameters to 0.0
		# 	(float) motor burn-time (all boost) in seconds
		self.Propellant_BurnTime = 0.0
		# 	(float) in m/s
		self.Max_Speed = 0.0
		# 	(float) desired rocket exhaust velocity
		self.Isp = 0.0
		
		# (float) Drag multiplier when coasting after motor burnout (between 0.0 to 1.0)
		self.Constant_Drag_Factor = 0.0363
		
		# (float) Navigation Constant for Proportional Navigation
		self.PN_Nav_Constant = 1.5
		
		# (float) Guidance start time -- delay in seconds from missile launch to guidance system activating
		self.PN_Start_Time = 2.5
		
		# (float) Missile seeker boresight limits in radians
		self.IRT_Seeker_Boresight = 0.69
		
		"""
			Lock On After Launch (LOAL)
			INS Mid-Course Guidance
			
			When fired from a longer distance (where seeker head does not acquire target parameter
			immediately upon launch, the munition will perform a 'lofted trajectory' where it will
			pitch up to gain altitude and range.
		"""
		# INS Goal point
		self.PN_Terminal_Basket = -1
		self.GBU_INS_Waypoint = -1
		
		# guidance switch vars
		self.PN_INS_MidCourse = 0
		self.PN_Terminal_Search_Mode = 0
		self.PN_Exemption_EO_Limit = 0
		
		# INS cut-off distance for the GBU to stop lofting 
		self.PN_MDC_Boost_Range = 120.0
		
		# Determination range for whether to do mid-course guidance or go straight to terminal upon
		# munition launch.  If 2D distance to target is lesser than this value, it will go terminal
		# (LOBL) right off the rail.
		self.MDC_INS_Mid_Course_Minimum_Decision_Range = 320.0
		
		# Range at which mid-course guidance will transition to terminal phase
		self.MDC_INS_Mid_Course_Range = 200.0
		
		# Parameters governing lofted trajectory maneuvers
		self.Loft_Peak = 0.35
		self.Loft_Alt = 0.0
		self.Loft_Start_Time = 2.75
		self.Loft_Done = 0
	
		# Cold launch/release animation rendering stuff
		self.gbu_pitch_word = 0.1
		
		# Semi-Active laser homing (SALH) stuff
		self.SALH_PN_Track = -1
		
	# Main routine
	def Main( self ):
		
		# Enforce update timing -- do not update at a rate faster than fixed time delta of 27 frames per second (0.037sec interval)
		if self.feedback_update_time is not 0 and ( ( EX3D_COMMON.GetCurrentTime() - self.feedback_update_time ) < EXFLINT_TICKTOCK ):
			return False
			
		self.feedback_update_time = EX3D_COMMON.GetCurrentTime()
		
		
		# Initialize the missile subsystem upon spawning -- only run this *once* as the missile is spawned for the first time.
		if self.initialized is 0:
			self.EX_WICG_Init()
		
		# Main integration loop
		#
		
		accumulator = 0.0
		if EX3D_COMMON.GetElapsedTime_Between_Frames() > EXFLINT_TICKTOCK:
			accumulator += EX3D_COMMON.GetElapsedTime_Between_Frames()
		else:
			accumulator += EXFLINT_TICKTOCK
			
		# begin while loop
		while accumulator >= EXFLINT_TICKTOCK:
			self.prev_state = math.Vector3( self.current_state )
			
			# Move the projectile forward; scroll down to see the actual function.
			self.Propulsion()
			
			# Gather telemetry data (for inertial navigation and such, when needed)
			self.Update_Telemetry()
			
			# Make sure we don't crash the renderer
			# Note that gravity bombs will self-explode when self.Current_Altitude reaches 0.
			if EX3D_COMMON.ASSERT( self.Current_Altitude, self.ASSERT_Max_Alt ) is False:
				EX3D_COMMON.WICO_FLINT__Terminate()
				return False
			
			# Run the guidance homing loop for our missile seeker; 
			# Scroll down to see the actual function
			self.Guidance_Loop()
			
			# Check warhead detonation parameters
			if self.Warhead_Kill_Distance() is True:
				EX3D_COMMON.WICO_FLINT__Terminate()
				return True
			
			accumulator -= EXFLINT_TICKTOCK
			self.i_time += EXFLINT_TICKTOCK
		
		# end while loop
		
		# Run linear interpolation (Lerp) before we submit our final simulated Vector3 position (state)
		# to the renderer to be rendered to the client (self.Host.Position).
		alpha = float( accumulator / EXFLINT_TICKTOCK )
		self.Host.Position = ( self.current_state * alpha) + ( self.prev_state * (1.0 - alpha) )
		
		
		# Not very relevant, but here, we update the graphical representation of our missile's pitch and heading
		# angles for the renderer (so that missile object is rendered with proper orientation to its velocity vector)
		# graphical presentation wise.
		# 
		if self.Prop_Steering_Tic is 1:
			# Snap physics to missile velocity vector
			Heading_Frame = math.Vector3( self.Total_Velocity_Vector ) * 2.0
			self.AimingForHeading = math.VectorToAngle( Heading_Frame.X, Heading_Frame.Z ) - self.Host.BodyHeading
			self.AimingForHeading = math.CropAngle( self.AimingForHeading )
			
			self.AimingForPitch = -math.asin( Heading_Frame.Y / Heading_Frame.VectorLength() )
			self.Host.SetBodyHeading( math.VectorToAngle( Heading_Frame.X, Heading_Frame.Z ) )
			
			self.Prop_Steering_Tic = 0
		
		# Again, this Main() function is going to get called *every frame* by the world engine.
		# So we can simply return False (or anything for that matter) here.
		return False
	
	
	# Initialize the missile system upon world spawn
	def EX_WICG_Init( self ):
		
		# Fill in current_state for the first time with our missile's rendered world Vector3 coordinates.
		# This is needed for integration loop in Main() loop above.
		self.current_state = math.Vector3( self.Host.Position )
		
		# Also keep a copy of our initial starting position in case we need it for inertial navigation.
		self.IMU_Missile_Start_Position = math.Vector3( self.Host.Position )
		
		# Download target information from launch host.
		self.PN_Terminal_Basket = self.GetTargetPosition()
		
		# Set the 'Y' axis of target location to the actual altitude of the terrain.
		t_gnd = wic.common.GetY( self.GetTargetPosition().X, self.GetTargetPosition().Z, 1, 0 )
		self.PN_Terminal_Basket.Y = t_gnd
		
		TargetDirection = ( math.Vector3(self.PN_Terminal_Basket) - math.Vector3(self.Host.Position) )
			
		# Get the Y-axis of ground level at our present position.
		Ground = wic.common.GetY( self.Host.Position.X, self.Host.Position.Z, 1, 0 )
		
		# Go mid-course or terminal?
		if TargetDirection.Length2D() > self.MDC_INS_Mid_Course_Minimum_Decision_Range:
			# Long range flight, mid-course guidance requested
			self.PN_INS_MidCourse = 1
			self.Loft_Peak = 0.15
		else:
			# LOBL -- Go terminal straight off the rail.
			
			# WiC EX3D world rendering -- change the unit's "Stance" to CRCH -- this triggers LOS to
			# expand for seeker vision.
			ForceSetStance(self.Host.Id, "CROUCH")
			
			# LJDAM -- Search for SALH laser signalling, if valid, use it as guidance source.
			try:
				self.SALH_PN_Track = FLINT_GCU.SALH_EO_Seeker_Acquire(0, 5, self.IRT_Seeker_Boresight, self.MDC_INS_Mid_Course_Minimum_Decision_Range, self.Host.Position)
			except LookupError:
				# unable to search/acquire any valid laser codes.
				# Switch to GPS Assisted INS
				self.SALH_PN_Track = self.PN_Terminal_Basket
		
		self.GBU_INS_Waypoint = self.GetTargetPosition()
		self.GBU_INS_Waypoint.Y = 20.0 + Ground
		
		# We are now being launched!
		# Orient the munition to match the orientation of launch vehicle's rail.
		my_heading = math.Vector3( self.Host.Position ) 
		my_heading.Z += 100.0 * pdmath.cos( self.Host.BodyHeading )
		my_heading.X += 100.0 * pdmath.sin( self.Host.BodyHeading )
		
		launch_rail = my_heading - self.Host.Position
		launch_rail.Y += launch_rail.Length2D() * pdmath.tan( -0.0873 )
		
		# self.Host.Experience variable is used to get a copy of launch vehicle's moving magnitude.
		# Scale our munition's initial TVV with that of vehicle launch speed.
		self.Total_Velocity_Vector = math.Vector3( launch_rail.NormalizeSafe() ) * max( 1.0, self.Host.Experience )
		
		# Make note of when we spawned our missile.  
		# Note that we use simulator's time (self.i_time) rather than renderer engine's time clock.
		self.MissileStartTime = self.i_time
		
		# Signal that we've run this function.  It will not run again.
		self.initialized = 1
		return True
	
	
	# Propulsion / movement code for the missile.
	def Propulsion( self ):
	
		# Here we can customize any propulsion properties we need to (i.e. cold-launched missiles, dual-pulse motor, etc).
		# For this exmaple, we're doing a straight up all-booster setup burning solid fuel for propellant_burntime.
		# We also call the Physics Integrator (Integrate_Verlet() ) function from here.
	
		# self.vMax_Reached = if 1, it means the rocket motor has finished burning and we are coasting.
		
		# GBU is a gravity bomb --> immediately moves to vMax_Reached = 1
		# (rocket motor burned out, unit has no thrust)
		if self.vMax_Reached is 0:
			#   Rocket motor has burned out, set vMax_Reached to 1
			self.vMax_Reached = 1
		
		
		# Run the physics integrator to advance the simulation state forward
		if EXFLINT_Integrate_Verlet( self.current_state, self.vMax_Reached, self.Total_Velocity_Vector, self.PN_Required_Direction_Add, self.PN_Update_Ticket, self.My_Speed, self.Max_Speed, self.Current_Altitude, self.Constant_Drag_Factor, self.Isp, 0 ) is 1:
			self.PN_Update_Ticket = 0
			self.Prop_Steering_Tic = 1
		
		return True	
	
	# Update telemetry information for our missile.
	def Update_Telemetry( self ):
		
		movement_length = ( math.Vector3( self.current_state ) - self.prev_state ).VectorLength()
		try:
			self.My_Speed = movement_length / ( self.i_time - self.Telemetry_Read_Time )
		except ZeroDivisionError:
			# safety/sanity fallback in case i_time - readtime turns out to be zero.
			self.My_Speed = movement_length / EXFLINT_TICKTOCK
		
		my_ground_level = EX3D_COMMON.GetY( self.current_state.X, self.current_state.Z, 1, 1 )
		self.Current_Altitude = ( math.Vector3( self.current_state ).Y - my_ground_level )
		
		self.Telemetry_Read_Time = self.i_time
		
		return True
	
	# Guidance homing loop
	def Guidance_Loop( self ):
		
		# enforce guidance start delay
		msl_run_time = ( self.i_time - self.MissileStartTime )
		if msl_run_time < self.PN_Start_Time:
			return False
			
		if self.PN_Exemption_EO_Limit is 1:
			self.Prop_Steering_Tic = 1
			return False
		
		# Insufficient energy to command lateral acceleration
		if self.vMax_Reached is 1 and self.IMU_Measured_VR < 12:
			self.PN_Exemption_EO_Limit = 1
			return False
			
		Ballistic_Boost = 0
		
		# Mid-Course INS Guidance
		if self.PN_INS_MidCourse is 1:
			RangeTo = ( math.Vector3(self.PN_Terminal_Basket) - self.current_state ).Length()
			RangeFrom = ( math.Vector3( self.current_state ) - self.IMU_Missile_Start_Position ).Length()
			
			if RangeTo <= self.MDC_INS_Mid_Course_Range and self.PN_Terminal_Search_Mode is 0:
				self.PN_Terminal_Search_Mode = 1
			
			if self.PN_Terminal_Search_Mode is 1:
				""" Entering terminal basket: turn on the missile seeker, we're going pitbull.
				"""
				
				# Rendering in game to expand seeker vision
				ForceSetStance(self.Host.Id, "CROUCH")
				
				# LJDAM -- Search for SALH laser signalling, if valid, use it as guidance source.
				try:
					self.SALH_PN_Track = FLINT_GCU.SALH_EO_Seeker_Acquire(0, 5, self.IRT_Seeker_Boresight, self.MDC_INS_Mid_Course_Minimum_Decision_Range, self.Host.Position)
					self.PN_INS_MidCourse = 0
					PN_Track = self.SALH_PN_Track
				except LookupError:
					# unable to search/acquire any valid laser codes.
					# Switch to GPS Assisted INS
					PN_Track = self.PN_Terminal_Basket
			else:
				""" Mid-course flight: we have not yet arrived on our 'basket'
				"""
				
				# Shall we start lofting (ballistic pitch maneuver)
				if msl_run_time > self.Loft_Start_Time:
					if RangeFrom < self.Loft_Peak * RangeTo and self.Loft_Done is 0:
						Ballistic_Boost = 1
					else:
						Ballistic_Boost = 0
						self.Loft_Done = 1
				
				# We still have long way to go toward our basket, let's make sure we aim
				# our bomb's vector some altitude "above" the target area so our seeker
				# can get a bird's eye view when it arrives.  GBU_INS_Waypoint is created
				# earlier (during wicg_init) with 20 wm height off the ground.
				if RangeTo > 1.3 * self.MDC_INS_Mid_Course_Range:
					PN_Track = self.GBU_INS_Waypoint
				else:
					PN_Track = self.PN_Terminal_Basket
				
			Biased_NC = self.PN_Nav_Constant
		else:
			""" LOBL Mode / Terminal Guidance phase
			"""
			
			# SALH_Socket_Maintain (removed from this code to reduce clutter) will check that
			# laser signalling is within seeker limits -- i.e. gimbal/FOV limits, laser distance,
			# validity of the unit lasing the target, etc.
			
			# If the laser parameters are valid, SALH_Socket_Maintain will update self.SALH_PN_Track
			# with that of newly updated lased position for us to guide onto.  If laser parameters
			# are invalid or seeker FOV limits have been overrun, it will return without doing
			# anything -- in this instance, our ordnance will continue to guide along the last
			# updated self.SALH_PN_Track (INS simulation to target).
			self.SALH_Socket_Maintain()
			PN_Track = self.SALH_PN_Track
			
			Biased_NC = self.PN_Nav_Constant
		
		
		""" Proportional Navigation
		"""
		if self.PN_Pos_Old is not 0 and self.PN_Tgt_Pos_Old is not 0:
			myPos_Old = self.PN_Pos_Old
			myPos_New = math.Vector3( self.current_state )
			
			targetPos_Old = self.PN_Tgt_Pos_Old
			
			# Lofted flight trajectory
			if Ballistic_Boost is 1:
				self.Loft_Alt += 0.002
				des_alt = self.Loft_Alt + self.IMU_Missile_Start_Position.Y
				targetPos_New = math.Vector3( PN_Track.X, des_alt, PN_Track.Z )
			else:
				targetPos_New = math.Vector3( PN_Track )
			
			LOS_old = ( targetPos_Old - myPos_Old ).NormalizeSafe()
			LOS_new = ( targetPos_New - myPos_New ).NormalizeSafe()
				
			if LOS_old is math.Vector3(0, 0, 0):
				LOS_Delta = math.Vector3( 0, 0, 0 )
				LOS_Rate = 0.0
			else:
				LOS_Delta = math.Vector3( LOS_new ) - LOS_old
				LOS_Rate = EXFLINT_1D_Kalman_Filter( self.LOS_data, LOS_Delta.Length() )
			
			# Augmented PN:
			# Use LOS rate * frame_rate to substitute target acceleration normal to LOS--
			# pretty ghetto, but cheap & simple.
			APN_bias = LOS_Delta * ( 1.0 / EXFLINT_TICKTOCK ) * (0.5 * Biased_NC)
			self.PN_Required_Direction_Add = LOS_new * LOS_Rate * Biased_NC + APN_bias
			
			self.PN_Update_Ticket = 1
			
		self.PN_Pos_Old = math.Vector3( self.current_state )
		
		if Ballistic_Boost is 1:
			self.PN_Tgt_Pos_Old = math.Vector3(  PN_Track.X, self.IMU_Missile_Start_Position.Y, PN_Track.Z )
		else:
			self.PN_Tgt_Pos_Old = math.Vector3( PN_Track )
		
		return True
