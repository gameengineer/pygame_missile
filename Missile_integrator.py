"""
	Example missile time-integration code written in Python -- taken from FLINT Missile Simulator environment
	Dec 3, 2013
	
	Questions?  Send to james@towardex.com
"""

# delta-time chunk (aka "dt")-- we do not run simulation faster than 27 frames per second
# (0.037 second interval)
import wic
import base
import linecache
import sys
from EX3D_COMMON import StringToInt as s2i
import FLINT_EX3D__mathlib__ as math
import FLINT_EX3D__common__ as EX3D_COMMON
from serverimports import *
EXFLINT_TICKTOCK = 0.037

# acceleration due to gravity (m/ss)
EXFLINT_G = 9.82

# Limit of atmospheric pressure (kPa) in altitude (m)
# This isn't exactly linear, but we'll just use a dumbed down model to fake it in our simulation
EXFLINT_ATM_PRESS_L = 15000.0

# Altitude of endo-atmospheric limit in simulator
EXFLINT_ENDOATMP = 99886.0

# bunch of includes... you can ignore these


class Example_Missile_Integrator(EX3D_COMMON.World.ShooterBase):

    # Initialization block -- basic variables and configurations for the
    # missile being simulated.
    def __init__(self, anIgnoredArgument=None, anOtherIgnoredArgument=None):

        # EX3D / environment world specific stuff -- not very relevant here
        self.initialized = 0
        self.Prop_Steering_Tic = 1
        self.feedback_update_time = 0
        self.Total_Velocity_Vector = math.Vector3(0, 0, 0)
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
        self.PN_Track = math.Vector3(0, 0, 0)
        self.Kill_Distance = 3.2
        self.IRT_EO_Time = 0
        self.IRT_EO_Timeout = 2.0

        """
			User configurable parameters
		
			AGM-114 Hellfire; Basic kinematics from known public data:
			  - Solid rocket booster burn-time is between 2.5 to 3 seconds 
			  - Maximum speed is known to be roughly Mach 1.39-1.4		  
		"""
        # (float) motor burn-time (all boost) in seconds
        self.Propellant_BurnTime = 2.5

        # (float) in m/s
        self.Max_Speed = 472.6

        # (float) desired rocket exhaust velocity
        self.Isp = 130.0

        # (float) Drag multiplier when coasting after motor burnout (between 0.0 to 1.0)
        self.Constant_Drag_Factor = 0.0363

        # (float) Navigation Constant for Proportional Navigation
        self.PN_Nav_Constant = 3.0

        # (float) Guidance start time -- delay in seconds from missile launch to guidance system activating
        self.PN_Start_Time = 0.25

        # (float) Missile seeker boresight limits in radians
        self.IRT_Seeker_Boresight = 0.69

    # Main routine
    def Main(self):

        # NOTE/IMPORTANT:
        #
        # This "Main()" function is called by the renderer engine *every frame*.   We enforce the rate
        # at which this function is run to our delta-time chunk (EXFLINT_TICKTOCK) below for performance
        # reasons.  When running frame rate drops below that of delta-time rate (i.e. renderer is lagging
        # badly), Lerp kicks in.
        #
        # Main() can return anything it wants and it won't matter -- True/False/junk/Null/whatever.
        # The world engine will still run Main() at every frame, regardless of what this function returns.
        #
        # What matters however is self.Host.Position -- this is the Vector3 coordinate of our missile
        # that the renderer uses to render it in the 3D world scene.  We will update self.Host.Position
        # at each run in Main() as part of our integration process.
        #

        # Enforce update timing -- do not update at a rate faster than fixed time delta of 27 frames per second (0.037sec interval)
        if self.feedback_update_time is not 0 and ((EX3D_COMMON.GetCurrentTime() - self.feedback_update_time) < EXFLINT_TICKTOCK):
            return False

        self.feedback_update_time = EX3D_COMMON.GetCurrentTime()

        # Initialize the missile subsystem upon spawning -- only run this *once* as the missile is spawned for the first time.
        if self.initialized is 0:
            self.EX_WICG_Init()

        # Main integration loop
        #
        # We free the physics from running frame rate.  Make note of key variables here:
        #
        # - EXFLINT_TICKTOCK:
        # This is the "delta-time" ("dt").  In our setup, we use fixed delta-time of 27 frames per second or roughly
        # 0.037 second intervals.
        #
        #   - self.prev_state and self.current_state:
        #        the simulated 3D vector positions (previous and current) of our missile as run by the integration loop.
        # We store both the current and previous position coordinates (states), in order for us to linearly interpolate
        # between positions -- this is important to "free" our physics from environment's running frame rate.
        #
        #   - self.Host.Position:
        # This is the final 3D world (EX3D in our case) position of our missile that should be rendered to the client.
        # We run Lerp first and then submit the final position coordinate by updating this variable.
        #
        #   - self.i_time:
        # In order to free the physics from running frame rate, we need to run our own tracking clock to make our
        # 		 timing determinations.  Instead of using renderer engine's clock, we keep track of our own clock time by
        # adding delta-time (EXFLINT_TICKTOCK) to self.i_time during each iteration of the loop.
        #
        # Pay close attention to the use of "accumulator" variable below and the 'while' loop:
        # **The renderer produces time and simulation consumes it in discrete "dt" (aka EXFLINT_TICKTOCK) sized chunks.**
        #

        accumulator = 0.0
        if EX3D_COMMON.GetElapsedTime_Between_Frames() > EXFLINT_TICKTOCK:
            accumulator += EX3D_COMMON.GetElapsedTime_Between_Frames()
        else:
            accumulator += EXFLINT_TICKTOCK

        # begin while loop
        while accumulator >= EXFLINT_TICKTOCK:
            self.prev_state = math.Vector3(self.current_state)

            # Move the projectile forward; scroll down to see the actual function.
            self.Propulsion()

            # Gather telemetry data (for inertial navigation and such, when needed)
            self.Update_Telemetry()

            # Make sure we don't crash the renderer
            if EX3D_COMMON.ASSERT(self.Current_Altitude, self.ASSERT_Max_Alt) is False:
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
        alpha = float(accumulator / EXFLINT_TICKTOCK)
        self.Host.Position = (self.current_state * alpha) + \
            (self.prev_state * (1.0 - alpha))

        # Not very relevant, but here, we update the graphical representation of our missile's pitch and heading
        # angles for the renderer (so that missile object is rendered with proper orientation to its velocity vector)
        # graphical presentation wise.
        #
        if self.Prop_Steering_Tic is 1:
            # Snap physics to missile velocity vector
            Heading_Frame = math.Vector3(
                self.Total_Velocity_Vector) * EXFLINT_TICKTOCK
            self.AimingForHeading = math.VectorToAngle(
                Heading_Frame.X, Heading_Frame.Z) - self.Host.BodyHeading
            self.AimingForHeading = math.CropAngle(self.AimingForHeading)

            self.AimingForPitch = - \
                math.asin(Heading_Frame.Y / Heading_Frame.VectorLength())
            self.Host.SetBodyHeading(math.VectorToAngle(
                Heading_Frame.X, Heading_Frame.Z))

            self.Prop_Steering_Tic = 0

        # Again, this Main() function is going to get called *every frame* by the world engine.
        # So we can simply return False (or anything for that matter) here.
        return False

    # Initialize the missile system upon world spawn

    def EX_WICG_Init(self):

        # Fill in current_state for the first time with our missile's rendered world Vector3 coordinates.
        # This is needed for integration loop in Main() loop above.
        self.current_state = math.Vector3(self.Host.Position)

        # Also keep a copy of our initial starting position in case we need it for inertial navigation.
        self.IMU_Missile_Start_Position = math.Vector3(self.Host.Position)

        # Get the initial target position ("fire control data") for our missile to home into;
        # In practice, we would want to write an intuitive function to search and acquire for laser illumination,
        # or perhaps initialize inertial navigation for "lock on after launch" or "fire and update" situations.
        #
        # But for sake of simplicity in this example demonstration, we're just going to get the target's position
        # directly using GetTargetPosition().
        self.PN_Track = self.GetTargetPosition()

        # Establish the initial orientation and total velocity vector of our missile, as it currently sits
        # and is oriented toward our target on the missile launch rail.
        #
        #  NOTE:  This line below assumes that our launch rail has been oriented along the Line of Sight
        #  toward our target (hence GetTargetPosition() - My Position, then normalized to unit vector).
        #  In practice, M299 launcher for Hellfire is generally aligned to aircraft's orientation (with a
        #  little bit of pitch angle that can be controlled).  You will want to make sure that our starting
        #  orientation is properly set to the launch rail's current orientation; but for this exmaple, we'll
        #  dumb it down and assume that launcher is somehow magically pointing straight at the target.
        self.Total_Velocity_Vector = (
            self.GetTargetPosition() - self.Host.Position).NormalizeVector()

        # Give the initial "launch velocity" to our missile's starting velocity vector, by scaling the
        # normalized orientation with the launch speed value.  It's probable that the host unit that
        # launched our missile is probably flying/moving in the air so we need to account for that.
        self.Total_Velocity_Vector *= min(1.0, self.Host.GetLauncherSpeed())

        # Make note of when we spawned our missile.
        # Note that we use simulator's time (self.i_time) rather than renderer engine's time clock.
        self.MissileStartTime = self.i_time

        # Signal that we've run this function.  It will not run again.
        self.initialized = 1
        return True

    # Propulsion / movement code for the missile.
    def Propulsion(self):

        # Here we can customize any propulsion properties we need to (i.e. cold-launched missiles, dual-pulse motor, etc).
        # For this exmaple, we're doing a straight up all-booster setup burning solid fuel for propellant_burntime.
        # We also call the Physics Integrator (Integrate_Verlet() ) function from here.

        # self.vMax_Reached = if 1, it means the rocket motor has finished burning and we are coasting.
        if self.vMax_Reached is 0:
            if (self.i_time - self.MissileStartTime) > self.Propellant_BurnTime:
                #   Rocket motor has burned out, set vMax_Reached to 1
                self.vMax_Reached = 1

        # Run the physics integrator to advance the simulation state forward
        if self.Integrate_Verlet(self.current_state, self.vMax_Reached, self.Total_Velocity_Vector,
                                 self.PN_Required_Direction_Add, self.PN_Update_Ticket, self.My_Speed,
                                 self.Max_Speed, self.Current_Altitude, self.Constant_Drag_Factor, self.Isp, 0) is 1:
            self.PN_Update_Ticket = 0
            self.Prop_Steering_Tic = 1

        return True

    # Integrator to move simulation state forward
    def Integrate_Verlet(current_state, vMax_Reached, TVV, Guidance_Cmd, Guidance_Tic, Measured_Vr,
                         Max_Speed, Alt, drag_factor, Isp, cold_eject_var):
        """
                Here, we use very dumbed down fake aerodynamics for simple simulation, but this is where
                you'd want to implement any aerodynamic properties such as aerodynamic pressure, angle of attack,
                lift, acceleration due to gravity, etc.

                Input variables:
                - vMax_Reached: (1 or 0) specify whether the rocket has finished burning propellant
                - TVV:  projectile's total velocity vector (function returns modified TVV)
                - Guidance_Cmd:  steering acceleration command for the projectile (i.e. homing missile)
                - Measured_vr:  current speed of the projectile (best supplied by IMU)
                - drag_factor:  slow down the rate of atmospheric pressure when coasting (for game balance)
                - Isp:  rocket specific impulse or desired exhaust velocity
                - cold_eject_var:  cold launch ejection parameter - added to vector, 0 to disable

        """

        Pa = (1.0 - min(Alt, EXFLINT_ATM_PRESS_L)/EXFLINT_ATM_PRESS_L)
        dt = EXFLINT_TICKTOCK
        rtn_var = 0

        # Very simple, fake aerodynamic model for demonstration purposes.
        # Please modify this section with proper aerodynamic and force/mass/ calculations as needed.
        if vMax_Reached is 1:
            # Coasting / free-flight
            drag = -math.Vector3(TVV) * (drag_factor / dt) * (dt * Pa)
            drag.Y -= EXFLINT_G

            acc = drag + math.Vector3(TVV).NormalizeVector()
        else:
            # Powered flight / booster running

            # Pa = ambient/atmospheric pressure
            # Isp = rocket specific impulse
            # Ve = propellant ejection velocity/effective exhaust velocity mesured
            # g = acceleration due to gravity

            drag = -math.Vector3(TVV) * (dt * Pa)
            if Measured_Vr < Max_Speed:
                acc = (drag + math.Vector3(TVV).NormalizeVector() * Isp)
            else:
                acc = drag + math.Vector3(TVV).NormalizeVector()

        # Get the acceleration value based on the current aerodynamic situation
        acceleration = acc * dt

        # Apply steering command to the missile as given by our Guidance/homing function.
        if Guidance_Cmd is not 0 and Guidance_Tic is 1:
            # Get the magnitude of existing velocity vector
            new_magnitude = TVV.VectorLength()

            # scale the guidance command to the full force of available aerodynamic energy at the
            # moment's derivative of time (dT)
            Guidance_Cmd.NormalizeVector()
            Guidance_Cmd *= new_magnitude * dt

            # add the steering command to the missile velocity vector
            TVV += Guidance_Cmd

            # Guidance commands should not generate phantom acceleration or deceleration of the projectile
            r = TVV.VectorLength() / new_magnitude
            if r > 1:
                TVV *= (1.0 / r)

            rtn_var = 1

        # Now, apply acceleration power to the projectile -- advance physics simulation forward.

        ### Velocity-Verlet integration ###
        # http://lolengine.net/blog/2011/12/14/understanding-motion-in-games
        old_tvv = math.Vector3(TVV)
        TVV += acceleration
        current_state += (old_tvv + TVV) * 0.5 * dt

        return rtn_var

    # Update telemetry information for our missile.
    def Update_Telemetry(self):

        movement_length = (math.Vector3(self.current_state) -
                           self.prev_state).VectorLength()
        try:
            self.My_Speed = movement_length / \
                (self.i_time - self.Telemetry_Read_Time)
        except ZeroDivisionError:
            # safety/sanity fallback in case i_time - readtime turns out to be zero.
            self.My_Speed = movement_length / EXFLINT_TICKTOCK

        my_ground_level = EX3D_COMMON.GetY(
            self.current_state.X, self.current_state.Z, 1, 1)
        self.Current_Altitude = (math.Vector3(
            self.current_state).Y - my_ground_level)

        self.Telemetry_Read_Time = self.i_time

        return True

    # Guidance homing loop
    def Guidance_Loop(self):

        # enforce guidance start delay
        msl_run_time = (self.i_time - self.MissileStartTime)
        if msl_run_time < self.PN_Start_Time:
            return False

        # Update target position; usually this is done with more elaborate function for things like
        # semi-active laser homing, etc, but we are just going to use GetTargetPosition() for simplicity
        # sake in this demo.  The actual process of target acquisition is left up to the reader to decide.
        self.PN_Track = self.GetTargetPosition()

        # GIMBAL LIMITS: Is the target LOS within the missile seeker's boresight/gimbal limits?
        toTarget = math.Vector3(self.PN_Track) - self.current_state
        if math.AngleDiff(math.atan2(toTarget.X, toTarget.Z), self.Host.BodyHeading) > self.IRT_Seeker_Boresight:
            return False
        elif math.AngleDiff(-math.asin(toTarget.Y / toTarget.VectorLength()), self.CurrentAimingPitch) > self.IRT_Seeker_Boresight:
            return False
        else:
            # update seeker acquisition time mark.

            self.IRT_EO_Time = self.i_time
            # Although self.IRT_EO_Time is not used in this demonstration code, we use this variable in
            # FLINT missiles to keep track of "seeker timeout".  If IRT_EO_Time is not updated for x amount
            # of seocnds, that means, the missile seeker has lost track of the target for longer than a
            # specific timeout value -- in that case, we turn off the guidance system (missile is dead),
            # or we program the missile seeker to do other things, such as search for new target, switch
            # to inertial navigation, etc.

        # you should probably add other sanity checks here, such as -- is the target visible to the missile?
        #  (i.e. is it releasing countermeasures, evading/jamming, etc)

        """
			Proportional Navigation (PN) for Collision ("Lead-Pursuit") Homing Guidance
			http://en.wikipedia.org/wiki/Proportional_navigation
			
				Required_Acceleration = NC * LOS_Rate * CV
				
				NC = Navigation Constant (usually 3 is optimal for most cases)
				LOS_Rate = LOS Rotation Rate
				CV = Closing Velocity (rate of closure between the target and the missile)
			
			
			Standard PN above assumes constant air speed and no target acceleration.
			However in practice, even for dumbed down/fake simulation environments,
			targets do accelerate; moreover, physics environments which account for
			gravity would produce a sensible acceleration of 1G on even 
			non-maneuvering targets.  To account for this, in real-life, modern 
			PN-guided missiles (such as Hellfire, Stinger, etc) use a form of 
			"augmented" proportional navigation ("APN").
			
			Just like in the real world, we will also use APN by adding an additional term to
			our formula here:
			
				( NC / 2 ) * aT
				aT = target's sensible acceleration (estimated) normal to missile-target LOS
			
			
			So, in conclusion, our finalized Augmented Proportional Navigation (APN) formula
			will be:
			
				Required_Acceleration = NC * LOS_Rate * CV + ( NC / 2 ) * aT
			
			
			When APN is properly implemented, you should see your missile "violently maneuver"
			toward the target (looks like over-leading) to quickly align itself to the collision
			route immediately upon missile launch.  As the missile comes closer to the target,
			steering commands/acceleration requirements should be minimal -- the two should
			appear to be on a mid-air collision.
			
			On Standard PN, you'll note that missile makes effort to lead, but still appears to
			fall behind near the end, though acceleration requirements are much less than 
			tail-chase/pure-pursuit navigation. 
			
		"""
        if self.PN_Pos_Old is not 0 and self.PN_Tgt_Pos_Old is not 0:
            myPos_Old = self.PN_Pos_Old
            myPos_New = math.Vector3(self.current_state)

            targetPos_Old = self.PN_Tgt_Pos_Old
            targetPos_New = math.Vector3(self.PN_Track)

            LOS_old_normalized = (targetPos_Old - myPos_Old).NormalizeVector()
            LOS_new_normalized = (targetPos_New - myPos_New).NormalizeVector()

            # sanity check to avoid ValueError
            if LOS_old_normalized is math.Vector3(0, 0, 0):
                LOS_Delta = math.Vector3(0, 0, 0)
                LOS_Rate = 0.0
            else:
                # Get the LOS Rotation Rate
                LOS_Delta = math.Vector3(
                    LOS_new_normalized) - LOS_old_normalized
                LOS_Rate = LOS_Delta.VectorLength()

            # Get the Closing Velocity ("CV")
            #
            # On range-denied missiles (which would be most missiles that use PN guidance)
            # such as Sidewinder, Hellfire, Stinger, etc, we will need to "estimate" closing
            # velocity.  The easiest and effective way to estimate closing velocity is simple:
            # it is the negative opposite of the LOS rotation rate (since missile and target
            # are coming closer).
            CV = -LOS_Rate

            # Get the Sensible Target Acceleration normal to LOS ("aT")
            #
            # Typically, you will want to get an accurate target acceleration figure, i.e.
            # capture the target position vectors, normalize it and multiply by GetTargetSpeed().
            #
            # However, for simulating range-denied missiles (where missile seeker has no idea of
            # target's range, nor position, other than strict line of sight -- these would be
            # heatseeking missiles like Sidewinder, semi-active laser homers like Hellfire, etc),
            # we may want to "fake" it by producing a more dumbed down estimate of target's
            # sensible acceleration -- this would produce a more beliavable/authentic behavior.
            #
            # We are going to "fake-estimate" the target's sensible acceleration by substituting
            # it with LOS Rotation Rate scaled to 1.0 second time length.
            aT = LOS_Delta * (1.0 / EXFLINT_TICKTOCK)

            # APN addition term = ( NC / 2 ) * aT
            APN_term = aT * (0.5 * NC)

            # Now finally, generate the Required Acceleration, aka "Steering Command" for our
            # Integrate_Verlet() function to apply to our missile's velocity vector.
            self.PN_Required_Direction_Add = LOS_new_normalized * \
                Biased_NC * CV * LOS_Rate + APN_term

            # signal that we've generated a steering command to be applied to the missile velocity
            # vector.
            self.PN_Update_Ticket = 1

        # Update the missile and target positions so that LOS rate can be calculated when we're called
        # again at the next update time step/frame.
        self.PN_Pos_Old = math.Vector3(self.current_state)
        self.PN_Tgt_Pos_Old = math.Vector3(PN_Track)

        return True
