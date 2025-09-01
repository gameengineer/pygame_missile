	"""
	Questions?  Send to james@towardex.com
"""

	def Warhead_Kill_Distance( self ):
		# return values:
		#    False:  do not detonate warhead
		#    True:  parameters met, detonate warhead
		
		if self.Proxfuse_On is 0:
			return False
		
		try:
			distance_to_target = ( math.Vector3( wic.game.Units[self.Proxfuse_Target].Position ) - self.Host.Position )
			
			if distance_to_target.VectorLength() <= self.Kill_Distance:
				distance_to_target.NormalizeVector()
				
				# get the dot product of target-missile LOS and TVV -- we want to make sure the missile's proximity fuse sensors
				# have acquired the target by checking that missile body is at least somewhat "passing" thru the target, rather
				# than detonating in front of the target.   This is for anti-aircraft use only.  For anti-missile scenario, 
				# we will need to account for explosive blast being able to "catch" the target in time.
				front_or_back = distance_to_target.Dot( math.Vector3( self.Total_Velocity_Vector ).NormalizeVector() )
				
				if front_or_back <= 0.5:
					# if the target unit is using "invulnerability/god mode" cheat (as some projectiles do, for performance reasons),
					# clear it, so that it can be destroyed.
					wic.game.Units[self.Proxfuse_Target].Invulnerable = False
					
					# now, return True--we will now detonate/destruct the missile.
					return True
		
		except wic.game.UnitException:
			pass
		
		return False
		
	