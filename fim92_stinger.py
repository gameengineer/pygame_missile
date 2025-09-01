"""
Questions?  Send to james@towardex.com
"""

from serverimports import *
import FLINT_EX3D__common__ as EX3D_COMMON
import FLINT_EX3D__mathlib__ as math
import sys, linecache, base, wic
from EX3D_COMMON import StringToInt as s2i

class pdFCS_mcu_fim92( wic.game.ShooterBase ):
	""" Change missile direction immediately on launch cmd, use nav constant 2.5 to compensate for terminal call to dll """
	
	def __init__( self, anIgnoredArgument = None, anOtherIgnoredArgument = None ):
		""" FLINT Simulation Parameters
			FIM-92
			
		"""
		
		self.initialized = 0
		self.prev_state = -1
		self.current_state = -1
		self.i_time = 0.0
		
		self.Prop_Steering_Tic = 1
		self.feedback_update_time = 0
		
		# Booster + sustainer time
		self.Propellant_BurnTime = 2.77
		self.Max_Speed = 120.0
		self.Isp = 130.0
		
		self.Cold_Launch_Time = 0.47
		self.Cold_Launch_Speed = 25.0
		self.Cold_Launch_Done = 0
		
		self.Prox_Cache = -1
		
		# Do not touch these
		self.Total_Velocity_Vector = math.Vector3( 0, 0, 0 )
		self.MissileStartTime = 0
		self.vMax_Reached = 0
		self.MyTarget = -1
		
		# Latency-Insensitive Aerodynamics
		# was 1.09 (to update, divide original value by 30)
		self.Constant_Drag_Factor = 0.0363
		
		# Maximum altitude limit in game box. Do not change.
		self.ASSERT_Max_Alt = 350
		
		# IMU Parameters
		# ZEM update
		self.Telemetry_Read_Time = 0
		self.Telemetry_Measured_VR = -1
		self.Telemetry_Current_Alt = 0
		self.Telemetry_ASSERT_Time = 0
		self.Telemetry_Missile_Start_Position = math.Vector3( 0, 0, 0)
		
		# Proportional Navigation - Do not use Nav Constant higher than 600.
		self.PN_Nav_Constant = 3.0
		
		# Do not touch these
		# Hotfix 0902:
		self.PN_Update_Ticket = 0
		self.PN_Required_Direction_Add = 0
		self.PN_Tgt_Pos_Old = 0
		self.PN_Pos_Old = 0
		self.PN_Exemption_EO_Limit = 0
		self.PN_Start_Time = 0.47
		self.PN_Terminal_Basket = math.Vector3( 0, 0, 0 )
		self.Kill_Distance = 3.2
		self.Proxfuse_On = 0
		
		# Missile Seeker Parameters
		self.IRT_Lock_Event = 0
		self.IRT_EO_Time = 0
		self.IRT_EO_Timeout = 2.0
		# Seeker tracking boresight +/- combined in radians (float) Omviz_max
		self.IRT_Seeker_Boresight = 1.05
		
	def Main( self ):
		
		if self.feedback_update_time is not 0 and ( ( wic.common.GetCurrentTime() - self.feedback_update_time ) < EXFLINT_TICKTOCK ):
			return False
		
		self.feedback_update_time = wic.common.GetCurrentTime()
		
		# Initialize wic ice and download mission data from server.
		self.WICO_FLINT__EX_WICG_Socket()
		
		accumulator = 0.0
		if wic.common.GetElapsedTime() > EXFLINT_TICKTOCK:
			accumulator += wic.common.GetElapsedTime()
		else:
			accumulator += EXFLINT_TICKTOCK
			
		# Lerp loop
		while accumulator >= EXFLINT_TICKTOCK:
			self.prev_state = math.Vector3( self.current_state )
			
			# Move the rocket forward
			self.WICO_FLINT__Propulsion()
			
			# Run the inertial measurement unit
			self.Update_Telemetry()
			
			# Make sure we don't crash the game
			if self.Check_Parameters() is False:
				self.WICO_FLINT__Terminate()
				return False
		
			# Run the navigation & guidance software programmed for the missile seeker
			self.WICO_FLINT__Guidance_Section()
		
			# Laser proxmity fuse
			if self.WICO_FLINT__Warhead_Kill_Distance() is True:
				return True
			
			accumulator -= EXFLINT_TICKTOCK
			self.i_time += EXFLINT_TICKTOCK
		
		# interpolate
		alpha = float( accumulator / EXFLINT_TICKTOCK )
		self.Host.Position = ( self.current_state * alpha) + ( self.prev_state * (1.0 - alpha) )
		
		if self.Prop_Steering_Tic is 1:
			# Snap physics to missile velocity vector
			Heading_Frame = math.Vector3( self.Total_Velocity_Vector ) * EXFLINT_TICKTOCK
			self.AimingForHeading = wic.common.math.VectorToAngle( Heading_Frame.X, Heading_Frame.Z ) - self.Host.BodyHeading
			self.AimingForHeading = math.CropAngle( self.AimingForHeading )
			
			self.AimingForPitch = -math.asin( Heading_Frame.Y / Heading_Frame.VectorLength() )
			self.Host.SetBodyHeading( wic.common.math.VectorToAngle( Heading_Frame.X, Heading_Frame.Z ) )
			self.Prop_Steering_Tic = 0
		
		return False
	
	def Update_Telemetry( self ):
		
		move_len = ( math.Vector3( self.current_state ) - self.prev_state ).VectorLength()
		try:
			self.Telemetry_Measured_VR = move_len / ( self.i_time - self.Telemetry_Read_Time )
		except:
			self.Telemetry_Measured_VR = move_len / EXFLINT_TICKTOCK
			
		my_ground = wic.common.GetY( self.current_state.X, self.current_state.Z, 1, 1 )
		self.Telemetry_Current_Alt = ( math.Vector3( self.current_state ).Y - my_ground )
		
		self.Telemetry_Read_Time = self.i_time
		
		return True
		
	def WICO_FLINT__EX_WICG_Socket( self ):
		if self.initialized == 0:
			self.Host.SetInvulnerable( True )
			
			# initp must be set to 1 by Propulsion Software.
			
			# FLINT40 Initialize Missile Segment
			self.current_state = math.Vector3( self.Host.Position )
			self.Telemetry_Missile_Start_Position = math.Vector3( self.Host.Position )
			
			# Initialize the Missile Guidance System
			
			# Get some tone... Lock On Before Launch
			self.IRT_Scan(5, self.GetTargetPosition())
			self.PN_Terminal_Basket = self.GetTargetPosition()
			
			# with stinger, the launch host slews his turret (i.e. infantry or avenger SAM) to the launcher-target LOS
			# give it an initial cold launch velocity before we fire the booster.
			self.Total_Velocity_Vector = ( self.GetTargetPosition() - self.Host.Position ).NormalizeSafe() * self.Cold_Launch_Speed
			self.MissileStartTime = self.i_time
			
		return True
		
		
	def WICO_FLINT__Warhead_Kill_Distance( self ):
		if self.Proxfuse_On is 1:
			try:
				# Impact Fuse 
				# In WIC FLINT, there is no game function available to us to sense whether our missile has "collided" onto the target.
				# So, we have to jury-rig this by using a small kill-distance and checking our distance to "assume" whether we've collided.
				if ( math.Vector3( wic.game.Units[self.Prox_Cache].Position ) - self.Host.Position ).VectorLength() <= self.Kill_Distance:
					wic.game.Units[self.Prox_Cache].Invulnerable = False
					return True
				
				self.Prox_Cache = -1
			except:
				return False
		
		return False

	def WICO_FLINT__Terminate( self ):
		self.Host.Invulnerable = False
		self.Host.SetHealth( 0 )
		return True
		
	def Check_Parameters( self ):
		if self.initialized is 0:
			return True

		# FLINT40
		if ( wic.common.GetCurrentTime() - self.Telemetry_ASSERT_Time ) > 0.1:
			if self.Host.Move ( self.Host.Position, False, 0.0, False ) is False:
				return False
				
			self.Telemetry_ASSERT_Time = wic.common.GetCurrentTime()
			
			# FLINT40
			if self.Telemetry_Current_Alt < 0.2 or self.Telemetry_Current_Alt > self.ASSERT_Max_Alt:
				return False
		
		# EO Time
		if self.IRT_EO_Time > 0:
			eo_time_len = ( self.i_time - self.IRT_EO_Time )
			
			if eo_time_len > self.IRT_EO_Timeout:
				return False
			elif eo_time_len > 0.5 * self.IRT_EO_Timeout:
				# countermeasure endurance
				self.PN_Exemption_EO_Limit = 1
		
		return True
	
	def WICO_FLINT__Propulsion( self ):
		""" Missile Propulsion Section
		
			Very basic way of representing missile's forward velocity and managing of energy.
			
		"""
		
		if self.vMax_Reached is 0:
			startT = ( self.i_time - self.MissileStartTime )
			if startT > self.Propellant_BurnTime:
				self.vMax_Reached = 1
			
			# Cold launch section
			if self.Cold_Launch_Done is 0:
				EXFLINT_Integrate_Verlet( self.current_state, 0, self.Total_Velocity_Vector, 0, 0, self.Telemetry_Measured_VR, self.Host.Experience, self.Telemetry_Current_Alt, self.Constant_Drag_Factor, 0.0, 0 )
				self.Prop_Steering_Tic = 1
				# Now boosting.
				if startT > self.Cold_Launch_Time:
					self.Cold_Launch_Done = 1
			else:
				# booster ignition
				if EXFLINT_Integrate_Verlet( self.current_state, self.vMax_Reached, self.Total_Velocity_Vector, self.PN_Required_Direction_Add, self.PN_Update_Ticket, self.Telemetry_Measured_VR, self.Max_Speed, self.Telemetry_Current_Alt, self.Constant_Drag_Factor, self.Isp, 0 ) is 1:
					self.PN_Update_Ticket = 0
					self.Prop_Steering_Tic = 1
		else:
			if EXFLINT_Integrate_Verlet( self.current_state, self.vMax_Reached, self.Total_Velocity_Vector, self.PN_Required_Direction_Add, self.PN_Update_Ticket, self.Telemetry_Measured_VR, self.Max_Speed, self.Telemetry_Current_Alt, self.Constant_Drag_Factor, self.Isp, 0 ) is 1:
				self.PN_Update_Ticket = 0
				self.Prop_Steering_Tic = 1
		
		# Required
		self.initialized = 1
		
		return True

	def WICO_FLINT__Guidance_Section( self ):
		msl_run_time = ( self.i_time - self.MissileStartTime )
		if msl_run_time < self.PN_Start_Time:
			return True
			
		if self.PN_Exemption_EO_Limit is 1:
			return True
		
		# Insufficient energy to command lateral acceleration
		if self.vMax_Reached is 1 and self.Telemetry_Measured_VR < 15:
			self.PN_Exemption_EO_Limit = 1
			return False
		
		# Terminal phase
		try:
			life_check = wic.game.Units[self.MyTarget]
		except wic.game.UnitExceptionError:
			# game is telling us target is dead.
			self.PN_Exemption_EO_Limit = 1
			return False
		
		# check seeker FOV/gimbal constraints
		if self.IRT_Seeker_Maintain_Lock( self.MyTarget ) is False:
			return False
		
		PN_Track = wic.game.Units[self.MyTarget].Position
		Biased_NC = self.PN_Nav_Constant
		
		# Proportional Navigation 
		if self.PN_Pos_Old is not 0 and self.PN_Tgt_Pos_Old is not 0:
			# TPN/BPN
			myPos_Old = self.PN_Pos_Old
			myPos_New = math.Vector3( self.current_state )
			
			targetPos_Old = self.PN_Tgt_Pos_Old
			targetPos_New = math.Vector3( PN_Track )
			
			LOS_old = ( targetPos_Old - myPos_Old ).NormalizeSafe()
			LOS_new = ( targetPos_New - myPos_New )
			Range = LOS_new.VectorLength()
			
			if self.Proxfuse_On is 0 and Range < 50:
				self.Proxfuse_On = 1
			
			LOS_new.NormalizeSafe()
			
			if LOS_old is math.Vector3(0, 0, 0):
				LOS_Delta = math.Vector3( 0, 0, 0 )
				LOS_Rate = 0.0
			else:
				LOS_Delta = math.Vector3( LOS_new ) - LOS_old
				LOS_Rate = LOS_Delta.VectorLength()
			
			Vc = -LOS_Rate
			
			APN_bias = LOS_Delta * ( 1.0 / EXFLINT_TICKTOCK ) * (0.5 * Biased_NC)
			self.PN_Required_Direction_Add = LOS_new * Biased_NC * Vc * LOS_Rate + APN_bias
			
			# Hotfix 0902:
			self.PN_Update_Ticket = 1

		self.PN_Pos_Old = math.Vector3( self.current_state )
		self.PN_Tgt_Pos_Old = math.Vector3( PN_Track )
		
		return True


	def FireProjectile( self ):
		"""
		"""
		self.Host.Invulnerable = False
		self.Host.SetHealth( 0 )
		return True
	
	def IRT_Seeker_Maintain_Lock( self, aUnitID ):
		# performance optimization
		if self.IRT_EO_Time is not 0 and ( self.i_time - self.IRT_EO_Time ) < 0.1:
			self.Prox_Cache = aUnitID
			return True
				
		try:
			irt_scope = wic.game.GetVisibleEnemyUnitsInArea( self.Host.Team, wic.game.Units[aUnitID].Position, 5 )
		except:
			return False
		
		if len(irt_scope) > 0:
			for i in irt_scope:
				if wic.game.Units[i].MetaType is 0:
					toTarget = math.Vector3( wic.game.Units[i].Position ) - self.current_state
					
					if math.AngleDiff( math.atan2( toTarget.X, toTarget.Z ), self.Host.BodyHeading ) > self.IRT_Seeker_Boresight:
						# Gimbal Limits
						# impact fuse physics still works here.
						self.Prox_Cache = aUnitID
						return False
					
					test = -math.asin( toTarget.Y / toTarget.VectorLength() )
					if math.AngleDiff( test, self.CurrentAimingPitch ) > self.IRT_Seeker_Boresight:
						self.Prox_Cache = aUnitID
						return False
					
					self.IRT_EO_Time = self.i_time
					self.Prox_Cache = aUnitID
					return True
		
		self.Prox_Cache = aUnitID
		return True
			
	def IRT_Scan( self, aRads, aTargetVector ):
		""" Sector Scan
			get a list of all units in terminal area and check the units
			to compare with the one we are supposed to be attacking.
		"""
		
		trackList = wic.game.GetVisibleEnemyUnitsInArea( self.Host.Team, aTargetVector, aRads )
		nx = len( trackList )
		
		if nx > 0:
			for item in trackList:
				if wic.game.Units[item].MetaType == 0:
					self.MyTarget = wic.game.Units[item].Id
					return True
					
		return False
		
