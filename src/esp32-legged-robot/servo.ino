float testAngle = 0;
float testAngleInc = 0.5;
bool testAngleWay = true;
bool isServoReady = false;

void initServo()
{
	if (xPortGetCoreID() != MOTOR_CORE) {
		return;
	}

	Serial.print("Servo on core");
	Serial.print(xPortGetCoreID());
	Serial.print(" ");
	initServoHAL();
	
	// Initialize smoothed PWM values to prevent jerky startup
	for (uint8_t i = 0; i < LEG_NUM; i++) {
		for (uint8_t j = 0; j < LEG_DOF; j++) {
			servoPulseCurrent[i][j] = servoMainProfile.deg90; // Start at center position
		}
	}
	
	Serial.println();
	isServoReady = true;
}

/**
 * Set servo to init robot calibration position
 */
void setMotorsToCalibratePosition()
{
	for (uint8_t i = 0; i < LEG_NUM; i++) {
		legs[i].angle.alpha = legs[i].calibrate.alpha;
		legs[i].angle.beta  = legs[i].calibrate.beta;
		#if LEG_DOF > 2
			legs[i].angle.gamma = legs[i].calibrate.gamma;
		#endif
		#if LEG_DOF > 3
			legs[i].angle.delta    = legs[i].calibrate.delta;
			legs[i].angle.epsilon  = legs[i].calibrate.epsilon;
			legs[i].angle.zeta     = legs[i].calibrate.zeta;
		#endif
		setLegPWM(legs[i]);
	}
}

// Smoothing factor (0.0 to 1.0). Lower values = smoother but slower response
// 0.1 = very smooth, 0.5 = medium, 1.0 = no smoothing (instant)
#ifndef SERVO_SMOOTHING_FACTOR
#define SERVO_SMOOTHING_FACTOR 0.15  // Default: smooth movement
#endif

void servoSet()
{
	for (uint8_t i = 0; i < LEG_NUM; i++) {
		setLegPWM(legs[i]);
	}
	
	// Apply smoothing to reduce jerky movements
	smoothServoPulse();
}

void smoothServoPulse()
{
	// Smooth transition from current to target PWM values
	for (uint8_t i = 0; i < LEG_NUM; i++) {
		for (uint8_t j = 0; j < LEG_DOF; j++) {
			int16_t target = servoPulse[i][j];
			int16_t current = servoPulseCurrent[i][j];
			
			// Calculate difference
			int16_t diff = target - current;
			
			// Apply smoothing: move only a fraction of the difference
			if (abs(diff) > 1) {  // Only update if difference is significant (>1 microsecond)
				servoPulseCurrent[i][j] = current + (int16_t)(diff * SERVO_SMOOTHING_FACTOR);
			} else {
				servoPulseCurrent[i][j] = target;  // Close enough, set directly
			}
		}
	}
}

void doMotors()
{
  for (uint8_t i = 0; i < LEG_NUM; i++) {
    doLeg(legs[i]);
  }
}

bool servoReady()
{
	return isServoReady;
}

uint16_t angleToPulse(double angleRad) {
  double angleDeg = radToDeg(angleRad);

  if (angleDeg < servoMainProfile.minAngle) angleDeg = servoMainProfile.minAngle;
  if (angleDeg > servoMainProfile.maxAngle) angleDeg = servoMainProfile.maxAngle;

  // TODO how to make it better???

  if (angleDeg < 30) {
    return mapf(angleDeg, servoMainProfile.minAngle, 30, servoMainProfile.degMin, servoMainProfile.deg30);
  }

  if (angleDeg < 50) {
    return mapf(angleDeg, 30, 50, servoMainProfile.deg30, servoMainProfile.deg50);
  }

  if (angleDeg < 70) {
    return mapf(angleDeg, 50, 70, servoMainProfile.deg50, servoMainProfile.deg70);
  }

  if (angleDeg < 90) {
    return mapf(angleDeg, 70, 90, servoMainProfile.deg70, servoMainProfile.deg90);
  }

  if (angleDeg < 110) {
    return mapf(angleDeg, 90, 110, servoMainProfile.deg90, servoMainProfile.deg110);
  }

  if (angleDeg < 130) {
    return mapf(angleDeg, 110, 130, servoMainProfile.deg110, servoMainProfile.deg130);
  }

  if (angleDeg < 150) {
    return mapf(angleDeg, 130, 150, servoMainProfile.deg130, servoMainProfile.deg150);
  }

  if (angleDeg <= servoMainProfile.maxAngle) {
    return mapf(angleDeg, 150, servoMainProfile.maxAngle, servoMainProfile.deg150, servoMainProfile.degMax);
  }


  return servoMainProfile.deg90;  // TODO actualy we should fail here...
}
